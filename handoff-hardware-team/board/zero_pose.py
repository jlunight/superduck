#!/usr/bin/env python3
"""HD1910 model-zero pose: preview by default; --execute moves and holds.

Only calibrated joints are used. No IMU, model, EEPROM or gain writes.
Ctrl+C / SIGTERM / SIGHUP releases claimed servos and restores motion profiles.
"""
import argparse
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import termios
import time
import uuid

import scan_bus

NAMES = dict(zip((20,21,22,23,24,30,31,32,33,34,10,11,12,13,14), (
    'left_hip_yaw','left_hip_roll','left_hip_pitch','left_knee','left_ankle',
    'neck_pitch','head_pitch','head_yaw','head_roll','mouth',
    'right_hip_yaw','right_hip_roll','right_hip_pitch','right_knee','right_ankle')))
COUNTS_PER_DEG = 4096 / 360


def calibration(path):
    """Read the handoff's explicit inline joint tables, including on Python 3.9/3.10.

    Deliberately accepts only the documented zero/sign integer format, never eval.
    An unsupported joints-table format is rejected rather than partially loaded.
    """
    data = Path(path).read_bytes()
    section = None
    rows = {}
    seen = False
    for no, raw in enumerate(data.decode('utf-8-sig').splitlines(), 1):
        line = raw.split('#', 1)[0].strip()
        if not line:
            continue
        if line.startswith('['):
            section = line
            if section == '[joints]':
                if seen:
                    raise ValueError('重复的 [joints] 段')
                seen = True
            continue
        if section != '[joints]':
            continue
        m = re.fullmatch(r'([a-z_]+)\s*=\s*\{(.*)\}', line)
        if not m or m[1] not in NAMES.values() or m[1] in rows:
            raise ValueError(f'校准第 {no} 行无效、未知或重复；需要 name = {{ zero = 整数, sign = ±1 }}')
        values = {}
        for item in m[2].split(','):
            v = re.fullmatch(r'\s*(zero|sign)\s*=\s*([+-]?\d+)\s*', item)
            if not v or v[1] in values:
                raise ValueError(f'校准第 {no} 行 zero/sign 格式错误')
            values[v[1]] = int(v[2])
        if set(values) != {'zero', 'sign'} or not 0 <= values['zero'] <= 4095 or values['sign'] not in (-1, 1):
            raise ValueError(f'校准第 {no} 行需要 zero=0..4095、sign=±1')
        rows[m[1]] = values
    missing = [name for sid, name in NAMES.items() if sid != 34 and name not in rows]
    if not seen or missing:
        raise ValueError('校准缺少关节：' + ', '.join(missing))
    return {sid: rows[name] for sid, name in NAMES.items() if name in rows}, hashlib.sha256(data).hexdigest()


def check_processes():
    for name in ('robotd', 'guard.sh'):
        r = subprocess.run(['pgrep', '-x', name], capture_output=True, text=True)
        if r.returncode == 0:
            raise RuntimeError(f'{name} 仍在运行（PID {r.stdout.strip()}）；先支撑机身并停止它，再运行归零脚本')
        if r.returncode != 1:
            raise RuntimeError('无法核实进程占用：' + r.stderr.strip())


class Bus:
    def __init__(self, port, ids):
        self.ids = tuple(ids)
        self.fd = scan_bus.open_port(port)

    def close(self):
        try:
            fcntl.ioctl(self.fd, termios.TIOCNXCL)
        finally:
            os.close(self.fd)

    def read(self, sid, addr, width):
        for _ in range(3):
            data = scan_bus.checked_reply(self.fd, sid, 2, bytes((addr, width)), width, .03)
            if data is not None:
                return data
        raise RuntimeError(f'ID {sid} 读取 {addr}/{width} 无有效应答')

    def sync(self, addr, values):
        if not values:
            return
        widths = {len(v) for v in values.values()}
        if len(widths) != 1 or not set(values) <= set(self.ids):
            raise ValueError('写入 ID/长度错误')
        width = next(iter(widths))
        if (addr, width) not in ((40,1), (41,7), (41,1), (44,4)):
            raise ValueError('仅允许力矩、目标及临时速度/加速度写入')
        params = bytes((addr, width)) + b''.join(bytes((sid,)) + values[sid] for sid in values)
        req = scan_bus.packet(254, 0x83, params)
        if os.write(self.fd, req) != len(req):
            raise OSError('串口写入不完整')

    def configs(self):
        out = {}
        for sid in self.ids:
            d = self.read(sid, 3, 38)
            cfg = {'model': int.from_bytes(d[:2], 'little'), 'mode': d[30],
                   'phase': d[15], 'limits': [int.from_bytes(d[6:8], 'little'), int.from_bytes(d[8:10], 'little')]}
            if cfg['model'] != 7946 or cfg['mode'] not in (0, 4):
                raise RuntimeError(f'ID {sid} 型号/位置模式不支持：{cfg}')
            if not 0 <= cfg['limits'][0] < cfg['limits'][1] <= 4095:
                raise RuntimeError(f'ID {sid} 舵机限位无效：{cfg["limits"]}')
            out[sid] = cfg
        return out

    def feedback(self):
        # Include RAM profile/gains, torque and present health in one coherent reply.
        request = scan_bus.packet(254, 0x82, bytes((40,31)) + bytes(self.ids))
        replies = scan_bus.exchange(self.fd, request, {sid:31 for sid in self.ids}, .04)
        out = {}
        for sid, (status, d) in replies.items():
            if status:
                raise RuntimeError(f'ID {sid} 协议状态错误 0x{status:02x}')
            r = {'raw': int.from_bytes(d[16:18], 'little'), 'torque': d[0],
                 'volts': d[22] / 10, 'temp': d[23], 'status': d[25],
                 'current_ma': (int.from_bytes(d[29:31], 'little') & 0x7fff) * 6.5,
                 'acc': d[1], 'profile_hex': d[4:8].hex(), 'gains': list(d[10:13])}
            if not 0 <= r['raw'] <= 4095 or r['torque'] not in (0,1):
                raise RuntimeError(f'ID {sid} 位置或力矩状态无效：{r}')
            out[sid] = r
        return out

    def goals(self, targets, configs, speed):
        values = {}
        for sid, goal in targets.items():
            if not configs[sid]['limits'][0] <= goal <= configs[sid]['limits'][1]:
                raise ValueError(f'ID {sid} 目标 raw {goal} 超出舵机限位')
            # Phase bit 2: 0.0146 RPM/unit, otherwise 0.732 RPM/unit.
            unit = .0146 if configs[sid]['phase'] & 4 else .732
            word = max(1, math.ceil(speed / 6 / unit))
            values[sid] = b'\0' + int(goal).to_bytes(2,'little') + b'\0\0' + word.to_bytes(2,'little')
        self.sync(41, values)

    def release(self, before):
        """Never write goal positions after torque-off: HD1910 goals may enable torque."""
        pending = set(self.ids)
        for _ in range(3):
            self.sync(40, {sid:b'\0' for sid in pending})
            time.sleep(.02)
            for sid in list(pending):
                try:
                    if self.read(sid,40,1) == b'\0':
                        pending.remove(sid)
                except (OSError,RuntimeError):
                    pass
            if not pending:
                break
        if pending:
            raise RuntimeError('未能确认卸力的 ID：'+str(sorted(pending))+'；请保持支撑并检查供电/总线')
        # Restore only speed/time and acceleration; keep the last target untouched.
        self.sync(41, {sid:bytes((r['acc'],)) for sid,r in before.items()})
        self.sync(44, {sid:bytes.fromhex(r['profile_hex']) for sid,r in before.items()})
        for sid,r in before.items():
            if self.read(sid,41,1) != bytes((r['acc'],)) or self.read(sid,44,4).hex() != r['profile_hex']:
                raise RuntimeError(f'已卸力，但 ID {sid} 原速度/加速度恢复未通过回读')
            if self.read(sid,50,3) != bytes(r['gains']):
                raise RuntimeError(f'已卸力，但 ID {sid} 增益与接管前不同；本脚本没有写增益')
        return len(self.ids)


class Monitor:
    def __init__(self, ids):
        self.ids = tuple(ids)
        self.misses = dict.fromkeys(ids, 0)
        self.low = {}
        self.tracking = {}

    def check(self, rows, goals=None, now=None, powered=False, require_all=False):
        now = time.monotonic() if now is None else now
        for sid in self.ids:
            if sid not in rows:
                self.misses[sid] += 1
                self.low.pop(sid, None)
                self.tracking.pop(sid, None)
                if require_all or self.misses[sid] >= 3:
                    raise RuntimeError(f'ID {sid} 连续未应答 {self.misses[sid]} 次')
                continue
            self.misses[sid] = 0
            r = rows[sid]
            if r['status'] or r['temp'] >= 60 or r['current_ma'] >= 10000:
                raise RuntimeError(f'ID {sid} 状态/温度/电流异常：{r}')
            if r['volts'] <= 5.0 or r['volts'] > 8.4:
                raise RuntimeError(f'ID {sid} 电压异常：{r["volts"]:.1f}V')
            if r['volts'] < 5.8:
                start,n = self.low.get(sid, (now,0));self.low[sid] = (start,n+1)
                if n+1 >= 3 and now-start >= .3:
                    raise RuntimeError(f'ID {sid} 持续低压 {r["volts"]:.1f}V 超过 0.3 秒')
            else:
                self.low.pop(sid, None)
            if powered and r['torque'] != 1:
                raise RuntimeError(f'ID {sid} 未保持上力')
            error = abs(r['raw']-goals[sid])/COUNTS_PER_DEG if goals else 0
            if error > 15:
                self.tracking.setdefault(sid, now)
                if now-self.tracking[sid] >= 1:
                    raise RuntimeError(f'ID {sid} 持续落后目标 {error:.1f}°；检查支撑、卡阻或原有增益')
            else:
                self.tracking.pop(sid, None)


def plan(configs, rows, cal, speed):
    if set(rows) != set(cal):
        raise RuntimeError('开始前反馈不完整，缺少 ID '+str(sorted(set(cal)-set(rows))))
    targets = {sid:c['zero'] for sid,c in cal.items()}
    for sid, goal in targets.items():
        lo,hi = configs[sid]['limits']
        if not lo <= goal <= hi:
            raise ValueError(f'ID {sid} 零位 raw {goal} 超出舵机实际限位 {lo}..{hi}；未写入')
    # Smoothstep's peak slope is 1.5; duration accounts for it to respect --speed.
    max_deg = max(abs(rows[sid]['raw']-goal)/COUNTS_PER_DEG for sid,goal in targets.items())
    return targets, max(2., 1.5*max_deg/speed)


def ramp(start, targets, elapsed, duration):
    u = min(1., max(0., elapsed/duration))
    alpha = u*u*(3-2*u)
    return {sid:round(start[sid]+alpha*(target-start[sid])) for sid,target in targets.items()}


def move_and_hold(bus, configs, before, targets, args, emit):
    monitor = Monitor(targets)
    start = {sid:r['raw'] for sid,r in before.items()}
    _,duration = plan(configs, before, {sid:{'zero':v} for sid,v in targets.items()}, args.speed)
    # Fresh present positions are written before explicit enable, including already-on servos.
    bus.goals(start,configs,args.speed)
    bus.sync(40,{sid:b'\1' for sid in targets})
    rows = bus.feedback()
    monitor.check(rows,start,powered=True,require_all=True)
    real_start = last = time.monotonic()
    progress = 0.; next_feedback = next_print = last; ramp_done = held_at = None; settled = 0
    sent = start
    while True:
        now = time.monotonic()
        # Do not catch up a scheduling pause with a large target jump.
        progress += min(.04, max(0.,now-last));last = now
        sent = ramp(start,targets,progress,duration)
        bus.goals(sent,configs,args.speed)
        if progress >= duration and ramp_done is None:
            ramp_done = now
        if now >= next_feedback:
            rows = bus.feedback();stamp = time.monotonic()
            monitor.check(rows,sent,now=stamp,powered=True)
            err = max((abs(rows[sid]['raw']-targets[sid])/COUNTS_PER_DEG for sid in rows), default=float('inf'))
            all_close = len(rows)==len(targets) and err<=args.tolerance_deg
            settled = settled+1 if ramp_done is not None and all_close else 0
            if held_at is None and settled>=3:
                held_at=stamp
                print('已回读确认到达模型零位，保持中；Ctrl+C 卸力退出。',flush=True)
                emit('zero_reached',rows=rows)
            if held_at is None and ramp_done is not None and stamp-ramp_done>args.settle_seconds:
                raise RuntimeError(f'尚未到达零位，最大偏差 {err:.1f}°；检查支撑、卡阻或原有增益')
            emit('sample',elapsed=stamp-real_start,goals=sent,rows=rows)
            next_feedback=stamp+.1
            if stamp>=next_print:
                volts=min((r['volts'] for r in rows.values()),default=0)
                print(f'{stamp-real_start:5.1f}s | 应答 {len(rows)}/{len(targets)} | 距零位最大 {err:.1f}° | 最低电压 {volts:.1f}V',flush=True)
                next_print=stamp+1
        if held_at is not None and args.hold_seconds>0 and time.monotonic()-held_at>=args.hold_seconds:
            return
        time.sleep(max(0., .02-(time.monotonic()-now)))


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port',default='/dev/ttyS0')
    p.add_argument('--calibration',type=Path,default=Path(__file__).resolve().with_name('calibration.toml'))
    p.add_argument('--execute',action='store_true',help='实际归零并保持；省略时只读预览')
    p.add_argument('--speed',type=float,default=10,help='最大目标速度，1..60 °/s，默认10')
    p.add_argument('--hold-seconds',type=float,default=0,help='到位后保持秒数；0=直到Ctrl+C')
    p.add_argument('--tolerance-deg',type=float,default=3,help='到位回读容差，默认3°')
    p.add_argument('--settle-seconds',type=float,default=8,help='目标到零位后的最长到位等待，默认8秒')
    a=p.parse_args(argv)
    if not all(math.isfinite(x) for x in (a.speed,a.hold_seconds,a.tolerance_deg,a.settle_seconds)) or not 1<=a.speed<=60 or a.hold_seconds<0 or not .2<=a.tolerance_deg<=10 or not 1<=a.settle_seconds<=60:
        p.error('速度1..60，保持时间≥0，容差0.2..10，等待时间1..60；均须为有限数')
    bus=log=None;armed=False;before={};handlers={};rc=0
    def emit(kind,**fields):
        if log:
            log.write(json.dumps({'event':kind,'time':time.time(),**fields},ensure_ascii=False)+'\n');log.flush()
    def interrupted(signum,frame):
        raise KeyboardInterrupt
    try:
        cal,digest=calibration(a.calibration);check_processes()
        bus=Bus(a.port,cal);configs=bus.configs();before=bus.feedback()
        monitor=Monitor(cal);monitor.check(before,require_all=True)
        targets,duration=plan(configs,before,cal,a.speed)
        print(f'校准：{a.calibration.resolve()}\nSHA256：{digest}\n串口：{a.port}，1 Mbps；{len(cal)} 个已校准关节。')
        if 34 not in cal:
            print('校准文件没有 mouth：ID 34 不参与，本脚本不会读写它。')
        print('ID  关节                  当前raw  零位raw  移动角度   当前P/D/I')
        for sid in cal:
            r=before[sid]
            print(f'{sid:2}  {NAMES[sid]:22} {r["raw"]:5}   {targets[sid]:5}   {(targets[sid]-r["raw"])/COUNTS_PER_DEG:+7.1f}°  {r["gains"]}')
        print(f'预计归零 {duration:.1f} 秒，速度上限 {a.speed:g}°/s；不需要 IMU，不运行模型。',flush=True)
        if not a.execute:
            print('只读预览完成，没有写入舵机。实际动作请添加 --execute，并支撑机身。')
            return 0
        root=Path(__file__).resolve().parent/'zero-logs';root.mkdir(exist_ok=True)
        path=root/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8]+'.jsonl')
        log=path.open('x');emit('before',calibration=str(a.calibration.resolve()),sha256=digest,configs=configs,rows=before,targets=targets,args=vars(a)|{'calibration':str(a.calibration)})
        print('请支撑机身并减轻腿部承重；结束、Ctrl+C 或异常都会卸力。日志：'+str(path),flush=True)
        for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
            handlers[sig]=signal.signal(sig,interrupted)
        for n in (3,2,1):
            print(f'{n} 秒后归零；Ctrl+C 取消。',flush=True);time.sleep(1)
        if calibration(a.calibration)[1]!=digest:
            raise RuntimeError('校准文件已变化，未执行动作；请重新预览')
        before=bus.feedback();Monitor(cal).check(before,require_all=True)
        plan(configs,before,cal,a.speed)
        emit('takeover',rows=before)
        armed=True  # Even a partial first goal write may have enabled HD1910 torque.
        move_and_hold(bus,configs,before,targets,a,emit)
    except KeyboardInterrupt:
        print('\n停止归零/保持。',flush=True);rc=130
    except (OSError,ValueError,RuntimeError) as exc:
        print('错误：'+str(exc),file=sys.stderr,flush=True);emit('fault',message=str(exc));rc=1
    finally:
        if armed:
            for sig in handlers:signal.signal(sig,signal.SIG_IGN)
            try:
                count=bus.release(before)
                print(f'已回读确认 {count}/{len(before)} 关节卸力；原速度/加速度已恢复，最后目标保留。',flush=True)
                emit('released',count=count)
            except (OSError,RuntimeError,ValueError) as exc:
                print('清理异常：'+str(exc),file=sys.stderr,flush=True);emit('cleanup_fault',message=str(exc));rc=2
        if log:log.close()
        if bus:bus.close()
        for sig,handler in handlers.items():signal.signal(sig,handler)
    return rc


if __name__=='__main__':
    raise SystemExit(main())
