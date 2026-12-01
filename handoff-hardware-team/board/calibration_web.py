#!/usr/bin/env python3
"""Board-local 3D calibration workbench. HTTP starts disconnected; no model execution.

The main thread is the only UART owner. HTTP threads enqueue explicit commands.
Existing calibrate_control/zero_pose guards and calibration writers are reused.
"""
import argparse
import copy
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
import json
import math
import mimetypes
from pathlib import Path
import queue
import re
import signal
import socket
import struct
import subprocess
import threading
import time
import uuid
from urllib.parse import urlsplit

import calibrate_imu as imu_tool
import calibrate_zero as zero_tool
from calibrate_control import Session, ControlBus, PARTS, ReleaseRequested, release
from zero_pose import calibration, check_processes, COUNTS_PER_DEG, NAMES

VERSION = 'calibration-web-v3-imu-level'
ROOT = Path(__file__).resolve().parent
LEASE_SECONDS = 5.
# Exact radians from the deployed native source duck-control/src/model.rs
# DEFAULT_POSITION (native-sts-fix-20261015); keep init and web targets aligned.
HOME_RADIANS = {
    20:0., 21:-.0873, 22:-.4579, 23:-.0049, 24:.4530,
    30:.3491, 31:.3491, 32:0., 33:0., 34:0.,
    10:0., 11:.0873, 12:.4579, 13:.0049, 14:-.4530,
}


def home_goals(joints):
    # Calibration::goal(None): zero + round(sign * radians / RAD_PER_COUNT).
    # Validate every absolute goal before torque-on; never clamp/wrap silently.
    return {sid:c['zero']+round(c['sign']*HOME_RADIANS[sid]*4096/(2*math.pi))
            for sid,c in joints.items()}


def stamp():
    return datetime.now(timezone.utc).isoformat()


def json_bytes(value):
    return (json.dumps(value, ensure_ascii=False, allow_nan=False, indent=2)+'\n').encode()


class Workbench:
    def __init__(self, args):
        self.args = args
        self.lock = threading.RLock()
        self.commands = queue.Queue(maxsize=1)
        self.stop = threading.Event()
        self.urgent = None
        self.owner = None
        self.heartbeat = 0.
        self.generation = 0
        self.bus = self.session = None
        self.pending = self.busy = False
        self.message = '服务已启动；点击连接后读取实机。连接前请支撑机身、卸力并停止其他串口程序。'
        self.error = ''
        self.job = None
        self.imu = None
        self.imu_error = '尚未连接'
        self.imu_read_at = self.counter_at = 0.
        self.counter = None
        self.imu_misses = 0
        self.next_imu = 0.
        self.first = self.candidate = None
        self.imu_run = None
        self.capture_progress = None
        self.last_backup = None
        self.session_message = ''
        self.cached = {}
        self.publish()

    def request(self, client, action, data):
        if not re.fullmatch(r'[a-zA-Z0-9_-]{16,80}', client or ''):
            raise ValueError('页面会话无效，请刷新页面')
        allowed = {'connect','disconnect','release_all','lock_all','lock','release','jog',
                   'settings','zero','zero_all','home','record','record_all','save_joints',
                   'discard_joints','imu_first','imu_upright','imu_level','save_imu','discard_imu'}
        if action not in allowed:
            raise ValueError('未知操作')
        with self.lock:
            if action != 'connect' and (self.owner != client or self.session is None):
                raise ValueError('本页面未连接实机，或串口已由另一页面接管')
            if action == 'connect' and self.owner is not None:
                raise ValueError('串口已连接；请使用原页面或先断开')
            self.heartbeat = time.monotonic()
            if action in ('release_all','disconnect'):
                self.urgent = action if action == 'disconnect' or self.urgent != 'disconnect' else self.urgent
                return
            if self.pending or self.busy or self.urgent:
                raise ValueError('上一操作尚未完成，请稍候；全部卸力随时可用')
            self.pending = True
            self.commands.put_nowait((client, self.generation, action, data))

    def snapshot(self, client):
        with self.lock:
            if self.owner == client:
                self.heartbeat = time.monotonic()
            result = copy.deepcopy(self.cached)
            result.update(is_owner=self.owner == client and self.session is not None,
                          busy=self.busy or self.pending, message=self.message, error=self.error)
            result['heartbeat_timeout_s'] = LEASE_SECONDS
            return result

    def publish(self):
        s = self.session
        now = time.monotonic()
        rows = []
        if s:
            for sid in sorted(s.cal):
                r = s.rows.get(sid)
                item = {'id':sid, 'name':NAMES[sid], 'label':PARTS[sid],
                        'zero':s.cal[sid]['zero'], 'sign':s.cal[sid]['sign'],
                        'draft':s.draft.get(sid, {}).get('zero'),
                        'held':sid in s.targets, 'goal':s.targets.get(sid),
                        'limits':s.configs[sid]['limits'], 'valid':r is not None}
                if r:
                    item.update(r)
                    item['angle_deg'] = (r['raw']-s.cal[sid]['zero'])*s.cal[sid]['sign']/COUNTS_PER_DEG
                rows.append(item)
        imu = copy.deepcopy(self.imu) if self.imu else {}
        imu['valid'] = bool(self.imu and not self.imu_error and now-self.imu_read_at < .6 and now-self.counter_at < .5)
        imu['error'] = self.imu_error or ('样本计数超过0.5秒未更新' if self.imu and now-self.counter_at >= .5 else '')
        imu['age_s'] = now-self.imu_read_at if self.imu else None
        imu['misses'] = self.imu_misses
        mount = self.active_mount() if s else None
        if self.imu and mount:
            g = imu_tool.unit(imu_tool.rotate(mount,self.imu['gravity_sensor']))
            imu['gravity'] = g
            imu['gyro'] = imu_tool.rotate(mount,[v*.0175 for v in self.imu['gyro_raw']])
            imu['forward_deg'] = math.degrees(math.atan2(g[0],-g[2])) if math.hypot(g[0],g[2]) >= .1 else None
            imu['left_deg'] = math.degrees(math.atan2(g[1],-g[2])) if math.hypot(g[1],g[2]) >= .1 else None
            # Rows of sensor->body matrix are body axes expressed in sensor frame.
            cols = [imu_tool.rotate(mount,v) for v in ([1,0,0],[0,1,0],[0,0,1])]
            imu['mount_matrix'] = [list(row) for row in zip(*cols)]
        with self.lock:
            self.cached = {'version':VERSION, 'connected':bool(s), 'server_time':stamp(),
                'serial':self.args.serial, 'calibration':str(self.args.calibration),
                'sha256':s.sha if s else None, 'rows':rows, 'imu':imu,
                'mount':mount, 'mount_source':'candidate' if self.candidate else 'saved',
                'step':s.step if s else 1, 'speed':s.speed if s else 10,
                'moving':bool(s and s.motion), 'draft_count':len(s.draft) if s else 0,
                'first':self.first, 'candidate':self.candidate, 'capture':self.capture_progress,
                'last_backup':self.last_backup, 'job':self.job,
                'session_dir':str(s.folder) if s else None}

    def active_mount(self):
        return self.candidate['mount'] if self.candidate else imu_tool.mount_span(self.session.source)[1][2]

    def interrupt_check(self):
        with self.lock:
            timeout = bool(self.owner and time.monotonic()-self.heartbeat > LEASE_SECONDS)
            interrupted = self.urgent or self.stop.is_set() or timeout
        if interrupted:
            if timeout:
                self.error = '页面心跳超过5秒未更新，已停止接管并执行卸力；后台标签页也可能暂停心跳。'
            raise ReleaseRequested()
        self.publish()

    def read_imu(self):
        before = time.monotonic()
        try:
            row = imu_tool.read_imu(self.bus.fd)
            xyz = list(struct.unpack_from('<3e',bytes.fromhex(row['payload_hex']),6))
            row['quat_wxyz'] = imu_tool.unit([math.sqrt(max(0.,1-imu_tool.dot(xyz,xyz))),*xyz])
            row['read_ms'] = (time.monotonic()-before)*1000
            self.imu, self.imu_error, self.imu_read_at = row, '', time.monotonic()
            if row['counter'] != self.counter:
                self.counter = row['counter']; self.counter_at = self.imu_read_at
            return row
        except ValueError as exc:
            self.imu_error = str(exc); self.imu_misses += 1
            return {'error':str(exc), 'read_ms':(time.monotonic()-before)*1000}

    def connect(self, client):
        check_processes()
        target = self.args.calibration
        source = target.read_bytes()
        cal, sha = calibration(target)
        if zero_tool.digest(source) != sha:
            raise ValueError('读取期间校准文件发生变化，请重试')
        imu_tool.mount_span(source)
        bus = ControlBus(self.args.serial,cal)
        try:
            opts = argparse.Namespace(step=1., speed=10., max_spread_deg=1.,
                                      output_dir=self.args.state_dir/'joints')
            s = Session(bus,opts,target,source,cal,sha)
        except BaseException:
            bus.close()
            raise
        self.bus,self.session = bus,s
        self.session_message = s.message
        s.keyboard = True
        s.poll_emergency = self.interrupt_check
        with self.lock:
            self.owner = client; self.heartbeat = time.monotonic()
        self.first = self.candidate = None
        self.imu = None; self.counter = None; self.imu_error = ''; self.imu_misses = 0
        self.next_imu = 0.
        self.message = '已连接，舵机保持卸力。3D显示实测关节；锁定前请支撑机身。'

    def disconnect(self, reason='已断开并释放串口'):
        s, bus = self.session,self.bus
        failure = None
        try:
            if s and s.touched:
                s.motion = None
                release(bus,bus.ids)
                s.targets.clear()
                s.event('web_disconnect_released',ids=list(bus.ids))
        except Exception as exc:
            failure = '卸力尚未确认：'+str(exc)+'；请支撑机身并检查供电/总线'
        finally:
            if bus:
                bus.close()
            self.session = self.bus = None
            with self.lock:
                self.owner = None; self.generation += 1
            self.first = self.candidate = None
            self.imu = None; self.imu_error = '已断开'
        self.message = reason
        if failure:
            self.error = failure

    def emergency(self, disconnect=False):
        s = self.session
        with self.lock:
            self.urgent = None; self.generation += 1
            while not self.commands.empty():
                try:self.commands.get_nowait()
                except queue.Empty:break
            self.pending = False
        if not s:return
        s.motion = None
        s.poll_emergency = None
        try:
            if disconnect:
                self.disconnect('已卸力并断开；草稿和备份保留在会话目录')
            else:
                s.unlock(list(s.cal))
                self.message = s.message
        finally:
            if self.session:self.session.poll_emergency = self.interrupt_check

    def ensure_idle(self):
        if self.session.motion:
            raise ValueError('正在移动，等动作完成后再操作；全部卸力可立即取消')

    def ensure_unloaded(self):
        self.ensure_idle()
        if self.session.targets:
            raise ValueError('IMU标定需要全部卸力，请先支撑机身并点击全部卸力')
        self.session.sample()

    def ensure_stationary(self):
        # Keeps current torque/targets; sample and tick only READ when idle.
        self.ensure_idle()
        self.session.sample()

    def imu_capture(self, pose, *, keep_pose=False):
        check_pose = self.ensure_stationary if keep_pose else self.ensure_unloaded
        check_pose()
        rows = []
        self.capture_progress = {'pose':pose,'phase':'静置','count':0,'total':60}
        try:
            # Reuse the CLI's 1-second settle and 60 samples at a nominal 20Hz.
            for i in range(80):
                started = time.monotonic()
                self.interrupt_check()
                self.session.tick()
                row = self.read_imu()
                if i >= 20:
                    rows.append({'t':time.monotonic(),**row})
                self.capture_progress = {'pose':pose,'phase':'静置' if i<20 else '采样',
                                         'count':max(0,i-19),'total':60}
                self.publish()
                self.stop.wait(max(0.,.05-(time.monotonic()-started)))
            check_pose()
            path = self.imu_run/(pose+'-'+uuid.uuid4().hex[:8]+'.json')
            report = {'pose':pose,'utc':stamp(),'samples':rows}
            try:
                result = imu_tool.quality(rows)
            except ValueError as exc:
                report['rejected'] = str(exc)
                zero_tool.write_new(path,json_bytes(report))
                raise
            report['summary'] = result
            zero_tool.write_new(path,json_bytes(report))
            return {'file':str(path),**result}
        finally:
            self.capture_progress = None

    def first_imu(self, pose):
        if pose not in ('prone','supine'):
            raise ValueError('第一姿态只能为俯趴或仰躺')
        self.ensure_unloaded()
        self.first = self.candidate = None
        self.imu_run = self.args.state_dir/('imu-'+time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8])
        self.imu_run.mkdir(parents=True)
        zero_tool.write_new(self.imu_run/'previous.toml',self.session.source)
        result = self.imu_capture(pose)
        self.first = {'pose':pose,'source_sha':self.session.sha,**result}
        self.message = '第一姿态已记录；现在扶住白色躯干摆成直立，再采集第二姿态。'

    def upright_imu(self):
        if not self.first:
            raise ValueError('请先采集俯趴或仰躺姿态')
        if self.first['source_sha'] != self.session.sha:
            raise ValueError('校准文件已更新，请重新采集第一姿态')
        self.candidate = None
        result = self.imu_capture('upright')
        q,fit = imu_tool.fit_mount(self.first['gravity_sensor'],result['gravity_sensor'],self.first['pose'])
        self.make_imu_candidate(q,fit,self.first['pose']+'-upright-two-reference',
                                first=self.first,upright=result)
        self.message = '新mount已计算，3D正在预览候选。轻轻前倾、左倾核对方向，再点击保存IMU。'

    def level_imu(self, data):
        if data.get('level_confirmed') is not True:
            raise ValueError('请先确认白色躯干实际已水平、静止，再勾选水平确认；HOME名称不代表实际水平')
        self.ensure_stationary()
        zero_tool.unchanged(self.session.target,self.session.sha)
        self.first = self.candidate = None
        self.imu_run = self.args.state_dir/('imu-level-'+time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8])
        self.imu_run.mkdir(parents=True)
        zero_tool.write_new(self.imu_run/'previous.toml',self.session.source)
        result = self.imu_capture('level',keep_pose=True)
        old = imu_tool.mount_span(self.session.source)[1][2]
        q,fit = imu_tool.level_mount(old,result['gravity_sensor'])
        self.make_imu_candidate(q,fit,'level-trim',level=result)
        self.message = '水平修正已算出，当前倾角和3D使用候选预览；点击保存IMU校准后才写入文件。舵机保持原姿势。'

    def make_imu_candidate(self, q, fit, method, **references):
        s = self.session
        zero_tool.unchanged(s.target,s.sha)
        text,(a,b,old) = imu_tool.mount_span(s.source)
        rendered = '['+', '.join(f'{v:.9f}' for v in q)+']'
        content = (text[:a]+rendered+text[b:]).encode('utf-8')
        path = self.imu_run/('candidate-'+uuid.uuid4().hex[:8]+'.toml')
        zero_tool.write_new(path,content)
        if calibration(path)[0] != s.cal:
            raise RuntimeError('IMU候选意外改变舵机零位，拒绝保存')
        imu_tool.mount_span(content)
        report = {'mount':q,'old_mount':old,'fit':fit,**references,
                  'file':str(path),'source_sha':s.sha,'sha256':zero_tool.digest(content),
                  'method':method,'utc':stamp()}
        zero_tool.write_new(self.imu_run/('result-'+uuid.uuid4().hex[:8]+'.json'),json_bytes(report))
        self.candidate = report

    def save_imu(self):
        if not self.candidate:raise ValueError('尚无IMU候选，请先进行水平修正或两姿态采样')
        s = self.session;c = self.candidate
        # Level trim can be saved while holding HOME; it changes no servo goals.
        if c['method'] == 'level-trim':self.ensure_stationary()
        else:self.ensure_unloaded()
        if c['source_sha'] != s.sha:raise ValueError('校准已改变，请重新采样')
        zero_tool.unchanged(s.target,s.sha)
        path = Path(c['file']);data = path.read_bytes()
        if zero_tool.digest(data) != c['sha256']:raise ValueError('候选文件校验失败')
        zero_tool.install_candidate(s.target,path,s.sha,self.imu_run/'previous.toml')
        s.source,s.sha,s.cal = data,c['sha256'],calibration(path)[0]
        zero_tool.write_new(self.imu_run/'applied.json',json_bytes({'utc':stamp(),'sha256':s.sha}))
        self.last_backup = str(self.imu_run/'previous.toml')
        self.first = self.candidate = None
        self.message = 'IMU已保存到 '+str(s.target)+'；舵机zero/sign保持。下次启动robotd加载。'

    @staticmethod
    def supported(data):
        if data.get('supported') is not True:
            raise ValueError('请先支撑机身，并勾选页面上的支撑确认')

    def act(self, client, action, data):
        if action == 'connect':return self.connect(client)
        s = self.session
        if not s or client != self.owner:raise ValueError('本页面未接管串口')
        if action in ('lock_all','lock','jog','zero','zero_all','home'):
            self.supported(data)
            zero_tool.unchanged(s.target,s.sha)
        if action in ('lock_all','lock','zero','zero_all','home','save_joints','discard_joints'):
            self.ensure_idle()
        sid = data.get('id')
        if action in ('lock','release','jog','zero','record'):
            if type(sid) is not int or sid not in s.cal:raise ValueError('请选择有效的舵机ID')
            s.selected = sid
        if action == 'lock_all':s.lock(list(s.cal))
        elif action == 'lock':s.lock([sid])
        elif action == 'release':s.unlock([sid])
        elif action == 'jog':
            direction = data.get('direction')
            if type(direction) is not int or direction not in (-1,1):raise ValueError('微调方向无效')
            s.jog(direction)
        elif action == 'settings':
            step,speed = data.get('step'),data.get('speed')
            if any(type(v) not in (float,int) or not math.isfinite(v) for v in (step,speed)):
                raise ValueError('步长和速度需要有限数值')
            if not .1<=step<=10 or not 1<=speed<=30:raise ValueError('步长0.1..10°；速度1..30°/s')
            s.step,s.speed = step,speed;s.say(f'步长{step:g}°，速度{speed:g}°/s')
        elif action in ('zero','zero_all'):
            if s.draft:raise ValueError('存在未保存零位，请先保存或丢弃草稿，再归已保存零位')
            s.zero([sid] if action=='zero' else list(s.cal))
        elif action == 'home':
            if s.draft:raise ValueError('存在未保存零位，请先保存或丢弃草稿，再归HOME')
            goals = home_goals(s.cal)
            s.validate_goals(goals)
            s.lock(list(s.cal))
            duration = s.start_motion(goals)
            s.event('home', goals=goals, source_sha256=s.sha, home_radians=HOME_RADIANS)
            s.say(f'实机归HOME：全部{len(goals)}颗，按{ s.speed:g}°/s上限缓慢移动，约{duration:.1f}s；到位后保持。')
        elif action in ('record','record_all'):
            if data.get('model_zero') is not True:raise ValueError('请确认已按模型零位摆放；此操作将当前位置记为0°')
            s.record([sid] if action=='record' else list(s.cal))
        elif action == 'save_joints':
            if self.candidate:raise ValueError('先保存或丢弃IMU候选，再保存舵机草稿')
            s.save();self.last_backup = str(s.saved/'previous.toml');self.first=None
        elif action == 'discard_joints':s.draft.clear();s.records.clear();s.say('已清除待保存舵机草稿，活动文件不变')
        elif action == 'imu_first':return self.first_imu(data.get('pose','prone'))
        elif action == 'imu_upright':return self.upright_imu()
        elif action == 'imu_level':return self.level_imu(data)
        elif action == 'save_imu':return self.save_imu()
        elif action == 'discard_imu':
            self.first=self.candidate=None;self.message='已退出IMU候选预览，显示已保存mount；采样文件仍保留';return
        else:raise ValueError('未知操作')
        self.message = s.message
        self.session_message = s.message

    def fail(self, exc):
        self.error = str(exc)
        if self.session:
            try:self.session.report_fault(str(exc))
            except Exception as log_error:print('故障日志写入失败：'+str(log_error),flush=True)
        self.disconnect('发生故障，已停止控制；查看上方错误及故障快照')

    def run(self):
        try:
            while not self.stop.is_set():
                with self.lock:
                    urgent = self.urgent
                    expired = self.owner and time.monotonic()-self.heartbeat > LEASE_SECONDS
                if urgent or expired:
                    if expired:self.error='页面心跳超过5秒未更新；已卸力并断开'
                    try:self.emergency(disconnect=urgent=='disconnect' or bool(expired))
                    except Exception as exc:self.fail(exc)
                try:cmd = self.commands.get_nowait()
                except queue.Empty:cmd = None
                if cmd:
                    client,generation,action,data = cmd
                    with self.lock:
                        self.pending=False;self.busy=True;self.error=''
                    self.job={'action':action,'started':stamp(),'done':False}
                    try:
                        if generation != self.generation:raise ValueError('旧操作已取消，请重新点击')
                        self.act(client,action,data)
                    except ReleaseRequested:
                        self.emergency(disconnect=self.urgent=='disconnect' or self.stop.is_set() or time.monotonic()-self.heartbeat>LEASE_SECONDS)
                    except ValueError as exc:self.error=str(exc)
                    except Exception as exc:self.fail(exc)
                    finally:
                        self.job['done']=True
                        with self.lock:self.busy=False
                if self.session:
                    try:
                        self.interrupt_check()
                        self.session.tick()
                        if self.session.message != self.session_message:
                            self.message = self.session_message = self.session.message
                        if time.monotonic() >= self.next_imu:
                            self.read_imu();self.next_imu=time.monotonic()+.05
                    except ReleaseRequested:
                        self.emergency(disconnect=self.urgent=='disconnect' or self.stop.is_set() or time.monotonic()-self.heartbeat>LEASE_SECONDS)
                    except Exception as exc:self.fail(exc)
                self.publish()
                self.stop.wait(.01)
        finally:
            self.disconnect('服务已退出')
            self.publish()


def local_addresses():
    values = {'127.0.0.1','localhost',socket.gethostname()}
    try:
        result = subprocess.run(['hostname','-I'],capture_output=True,text=True,timeout=2)
        for value in result.stdout.split():
            if ipaddress.ip_address(value).version == 4:values.add(value)
    except (OSError,ValueError,subprocess.TimeoutExpired):pass
    return values


def make_server(wb, args):
    hosts = {f'{host}:{args.port}' for host in local_addresses()}
    if args.advertise:hosts.add(f'{args.advertise}:{args.port}')
    static = ROOT/'calibration-web'
    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            super().setup();self.connection.settimeout(5)
        def log_message(self,*args):pass
        def end_headers(self):
            self.send_header('Cache-Control','no-store')
            self.send_header('X-Content-Type-Options','nosniff')
            self.send_header('Referrer-Policy','no-referrer')
            self.send_header('X-Frame-Options','DENY')
            super().end_headers()
        def send(self, body, content_type='application/json; charset=utf-8', code=200, download=False):
            self.send_response(code);self.send_header('Content-Type',content_type)
            self.send_header('Content-Length',str(len(body)))
            if download:self.send_header('Content-Disposition','attachment; filename="calibration.toml"')
            self.end_headers()
            try:self.wfile.write(body)
            except (BrokenPipeError,ConnectionResetError):pass
        def jsend(self,value,code=200):self.send(json_bytes(value),code=code)
        def valid_host(self):
            if self.headers.get('Host') not in hosts:
                self.jsend({'error':'请通过本板IP或启动参数 --advertise 指定的地址访问'},403);return False
            return True
        def do_GET(self):
            if not self.valid_host():return
            path=urlsplit(self.path).path
            if path=='/api/status':
                return self.jsend(wb.snapshot(self.headers.get('X-Calibration-Client','')))
            if path=='/api/calibration':
                return self.send(args.calibration.read_bytes(),'application/toml',download=True)
            name = {'/':'index.html','/app.js':'app.js','/style.css':'style.css','/canvas-view.js':'canvas-view.js'}.get(path)
            if path.startswith('/assets/'):name='ref'+path
            if path.startswith('/ref/'):name=path[1:]
            if name is None:return self.jsend({'error':'资源不存在'},404)
            dest=(static/name).resolve()
            if static.resolve() not in dest.parents or not dest.is_file():return self.jsend({'error':'资源不存在'},404)
            mime = 'application/javascript' if dest.suffix=='.js' else mimetypes.guess_type(str(dest))[0] or 'application/octet-stream'
            self.send(dest.read_bytes(),mime)
        def do_POST(self):
            if not self.valid_host():return
            if self.headers.get('Origin') not in (None,'http://'+self.headers.get('Host','')) or self.headers.get('Sec-Fetch-Site')=='cross-site':
                return self.jsend({'error':'拒绝跨站控制请求'},403)
            if urlsplit(self.path).path!='/api/action':return self.jsend({'error':'接口不存在'},404)
            if self.headers.get('Content-Type','').split(';')[0]!='application/json':return self.jsend({'error':'需要JSON请求'},400)
            try:
                length=int(self.headers.get('Content-Length','0'))
                if not 1<=length<=4096:raise ValueError('请求长度无效')
                data=json.loads(self.rfile.read(length))
                if not isinstance(data,dict):raise ValueError('请求格式无效')
                action=data.pop('action',None)
                wb.request(self.headers.get('X-Calibration-Client',''),action,data)
                self.jsend({'accepted':True},202)
            except (ValueError,TypeError,KeyError) as exc:self.jsend({'error':str(exc)},400)
    server=ThreadingHTTPServer((args.bind,args.port),Handler)
    server.daemon_threads=True
    return server


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--bind',default='0.0.0.0')
    p.add_argument('--port',type=int,default=8094,help='网页端口，默认8094')
    p.add_argument('--serial',default='/dev/ttyS0')
    p.add_argument('--calibration',type=Path,default=ROOT/'calibration.toml')
    p.add_argument('--state-dir',type=Path,default=ROOT/'web-calibrations')
    p.add_argument('--advertise',help='额外允许访问的主机名或IP；本机IP自动识别')
    args=p.parse_args(argv)
    if not 1<=args.port<=65535:p.error('端口需为1..65535')
    args.calibration=args.calibration.resolve();args.state_dir=args.state_dir.resolve()
    calibration(args.calibration);imu_tool.mount_span(args.calibration.read_bytes())
    wb=Workbench(args);server=make_server(wb,args)
    def stop(*_):wb.stop.set()
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):signal.signal(sig,stop)
    thread=threading.Thread(target=server.serve_forever,kwargs={'poll_interval':.1},daemon=True)
    thread.start()
    addresses=sorted(a for a in local_addresses() if a not in ('localhost',socket.gethostname()))
    print(VERSION+' | '+', '.join(f'http://{a}:{args.port}/' for a in addresses),flush=True)
    print('服务已启动，串口尚未打开。局域网直接访问；网页心跳超时5秒/退出服务会卸力。',flush=True)
    try:wb.run()
    finally:server.shutdown();server.server_close();thread.join(timeout=2)


if __name__=='__main__':
    try:main()
    except (OSError,ValueError,RuntimeError) as exc:raise SystemExit('启动失败：'+str(exc))
