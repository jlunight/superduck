#!/usr/bin/env python3
"""Bounded stand/get-up -> walk trial, through robotd IPC only. --check never moves."""
import argparse
import fcntl
import hashlib
import json
import math
import os
import re
from pathlib import Path
import select
import signal
import socket
import stat
import struct
import subprocess
import sys
import time

BASE = Path(__file__).resolve().parent
STAND = '2026-10-26_21-53-17_microduck_stand.onnx'
WALK = '2026-11-20_15-44-12_velocity_swizzle.onnx'
HASHES = {
    STAND: '2328c7e146a35f538ae7d73b73f2dc2767fafffd023d9b08f6e8a632bec4e990',
    WALK: '72f6af2687d7372d96a247273b695f179b923f24352073ff3425e727a752915a',
}


class Client:
    def __init__(self, path, log):
        self.sock = socket.socket(socket.AF_UNIX)
        self.sock.settimeout(1)
        try:
            self.sock.connect(path)
        except BaseException:
            self.sock.close()
            raise
        self.buf = b''
        self.seq = 0
        self.responses = {}
        self.state = None
        self.state_at = 0
        self.log = log

    def record(self, kind, data):
        self.log.write(json.dumps({'time': time.time(), 'kind': kind, 'data': data}, ensure_ascii=False)+'\n')
        self.log.flush()

    def poll(self, timeout=.05):
        if not select.select([self.sock], [], [], timeout)[0]:
            return
        data = self.sock.recv(65536)
        if not data:
            raise RuntimeError('robotd 已断开连接')
        self.buf += data
        if len(self.buf) > 4*1024*1024:
            raise RuntimeError('robotd 消息超过允许大小')
        while b'\n' in self.buf:
            line, self.buf = self.buf.split(b'\n', 1)
            if not line.strip():
                continue
            msg = json.loads(line)
            if msg.get('method') == 'robot.state':
                state = msg['params']
                if self.state is None or state['t'] > self.state['t']:
                    self.state, self.state_at = state, time.monotonic()
                self.record('state', state)
            elif 'id' in msg:
                self.responses[msg['id']] = msg

    def call(self, method, params=None):
        self.seq += 1
        ident = self.seq
        self.sock.sendall((json.dumps({'jsonrpc': '2.0', 'id': ident, 'method': method,
                                       'params': params or {}})+ '\n').encode())
        deadline = time.monotonic()+1
        while ident not in self.responses:
            if time.monotonic() >= deadline:
                raise RuntimeError(method+' 应答超时')
            self.poll(.05)
        msg = self.responses.pop(ident)
        if 'error' in msg:
            raise RuntimeError(f'{method}: {msg["error"]}')
        result = msg['result']
        if isinstance(result, dict) and result.get('accepted') is False:
            raise RuntimeError(f'{method}: {result.get("reason", result)}')
        return result

    def sample(self):
        if self.state is None or time.monotonic()-self.state_at > .5:
            raise RuntimeError('超过 0.5 秒未收到新的机器人状态')
        return self.state


def posture(state):
    g = state['safety']['gravity']
    gyro = state['gyro']
    if len(g) != 3 or len(gyro) != 3 or not all(math.isfinite(v) for v in g+gyro):
        raise RuntimeError('IMU 姿态或角速度无效')
    n = math.sqrt(sum(v*v for v in g))
    if not .8 < n < 1.2:
        raise RuntimeError('IMU 重力向量异常')
    tilt = math.degrees(math.acos(max(-1, min(1, -g[2]/n))))
    rate = math.sqrt(sum(v*v for v in gyro))
    return tilt, rate


def check_health(h):
    # Keep existing electrical/thermal protection. 6.6 V is guard.sh's threshold.
    v = (h.get('battery') or {}).get('volts')
    temp = (h.get('motors') or {}).get('max_c')
    if v is None or temp is None or not math.isfinite(v) or not math.isfinite(temp):
        raise RuntimeError('电压或舵机温度读数缺失')
    if v < 5.6:
        raise RuntimeError(f'电压 {v:.2f} V 低于 guard.sh 的 6.6 V 门槛')
    if temp > 55:
        raise RuntimeError(f'舵机温度 {temp:.1f} ℃ 超过 55 ℃')
    if h.get('bus', {}).get('consecutive_errors', 0) > 10:
        raise RuntimeError('总线连续错误超过 10 次')
    imu = h.get('imu') or {}
    if not imu.get('ready') or imu.get('consecutive_stale_blocks', 999) >= 25:
        raise RuntimeError('IMU 未就绪或数据持续陈旧')
    reason = str(h.get('reason') or '')
    # Allow a lower loop rate during get-up attempts, but still reject stale control.
    loop_floor_only = reason.startswith('control loop at ')
    if h.get('control_loop', {}).get('last_tick_age_ms', 9999) > 500:
        raise RuntimeError('控制服务不健康：'+str(h.get('reason', h)))
    if not h.get('healthy') and not loop_floor_only:
        raise RuntimeError('控制服务不健康：'+str(h.get('reason', h)))
    return v, temp


def check_models(c):
    p = c.call('robot.policies')
    if p.get('mode') != 'walk' or not p.get('enabled') or p.get('change_error'):
        raise RuntimeError('策略未就绪：'+str(p))
    slots = {s['slot']: s for s in p['slots']}
    for slot, name in [('stand', STAND), ('walk', WALK)]:
        s = slots.get(slot, {})
        path = Path(s.get('path') or '')
        if s.get('error') or path.resolve() != (BASE/'policies'/name).resolve():
            raise RuntimeError(f'{slot} 未加载指定模型；请先使用 sh run.sh stand-walk：{s}')
        if hashlib.sha256(path.read_bytes()).hexdigest() != HASHES[name]:
            raise RuntimeError(f'{name} 内容发生变化，请重新核对模型')
    c.record('models', p)
    return p



def daemon_plan(c):
    """Read-only decision, also usable to inspect why an existing daemon is replaced."""
    pid, uid, _ = struct.unpack('3i', c.sock.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
    proc = Path('/proc')/str(pid)
    if uid != os.getuid() or (proc/'exe').resolve() != (BASE/'robotd').resolve():
        raise RuntimeError('控制接口不属于本目录、当前用户的 robotd，拒绝接管')
    argv = (proc/'cmdline').read_bytes().decode().strip('\0').split('\0')
    config = None
    for i, arg in enumerate(argv):
        if arg == '--params' and i+1 < len(argv):
            config = argv[i+1]
        elif arg.startswith('--params='):
            config = arg.split('=', 1)[1]
    if config:
        config = Path(config)
        if not config.is_absolute():
            config = (proc/'cwd').resolve()/config
        config = str(config.resolve())
    policies = c.call('robot.policies')
    slots = {v['slot']: v for v in policies.get('slots', [])}
    matches = policies.get('enabled') and policies.get('mode') == 'walk' and not policies.get('change_error')
    for slot, name in [('stand', STAND), ('walk', WALK)]:
        item = slots.get(slot, {})
        matches = matches and not item.get('error') and item.get('path') == str(BASE/'policies'/name)
    restart = config != str(BASE/'robotd-stand-walk.toml') or not matches
    return {'pid': pid, 'config': config, 'policies': policies, 'restart': bool(restart)}


def replace_daemon(c, plan):
    """Only the identified daemon; confirm its own torque-off log before SIGTERM."""
    pid = plan['pid']
    proc = Path('/proc')/str(pid)
    if any(line.rsplit('/', 1)[-1].strip().endswith('.service')
           for line in (proc/'cgroup').read_text().splitlines()):
        raise RuntimeError('旧 robotd 由服务管理，请先停止对应服务，避免自动重启争用串口')
    c.call('robot.subscribe', {'hz': 20})
    until = time.monotonic()+1
    while c.state is None and time.monotonic() < until:
        c.poll()
    if c.sample()['policy'] != 'held':
        raise RuntimeError('旧 robotd 正在执行动作，拒绝中途切换；请先结束原动作程序')
    check_health(c.call('robot.health'))
    # pidfd pins this exact process even if it exits and its numeric PID gets reused.
    with (proc/'fd/1').open('rb', buffering=0) as daemon_log:
        if not stat.S_ISREG(os.fstat(daemon_log.fileno()).st_mode):
            raise RuntimeError('旧服务日志不是可读取文件，无法确认卸力，停止自动切换')
        pidfd = os.pidfd_open(pid)
        try:
            c.record('daemon_switch', plan)
            old_config = Path(plan['config']) if plan['config'] else None
            if old_config and old_config.is_file():
                (Path(c.log.name).parent/'previous-robotd.toml').write_bytes(old_config.read_bytes())
            print(f'发现旧配置 {plan["config"]}；将卸力并切换站立/行走服务，请支撑机身。', flush=True)
            for left in (3, 2, 1):
                print(f'{left} 秒后切换；Ctrl+C 取消。', flush=True)
                until = time.monotonic()+1
                while time.monotonic() < until:
                    c.poll(.05)
                    if c.sample()['policy'] != 'held':
                        raise RuntimeError('倒计时期间出现其它动作，已取消切换')
            daemon_log.seek(0, 2)
            c.call('robot.stop')
            c.call('robot.relax')
            until, tail = time.monotonic()+3, b''
            while b'robot.relax: torque off' not in tail:
                tail = (tail+daemon_log.read())[-65536:]
                if b'robot.relax: torque off' in tail:
                    break
                if time.monotonic() >= until:
                    raise RuntimeError('旧服务未确认卸力，未重启；请检查机器人和日志')
                c.poll(.05)
            signal.pidfd_send_signal(pidfd, signal.SIGTERM)
            if not select.select([pidfd], [], [], 5)[0]:
                raise RuntimeError('旧 robotd 未退出，未启动第二个服务')
            print('旧服务已报告卸力并退出，正在载入新配置。', flush=True)
        finally:
            os.close(pidfd)


def ensure_daemon(path, log):
    """Reuse the requested configuration, replace an idle old one, or start missing."""
    # Validate the intended assets before stopping any existing service.
    for name, digest in HASHES.items():
        if hashlib.sha256((BASE/'policies'/name).read_bytes()).hexdigest() != digest:
            raise RuntimeError(f'{name} 内容发生变化，请重新核对模型')
    try:
        c = Client(path, log)
    except (FileNotFoundError, ConnectionRefusedError):
        c = None
    if c:
        try:
            plan = daemon_plan(c)
            if not plan['restart']:
                return False
            if path != '/tmp/robotd.sock':
                raise RuntimeError('自动切换仅支持 /tmp/robotd.sock')
            replace_daemon(c, plan)
        finally:
            c.sock.close()
    if path != '/tmp/robotd.sock':
        raise RuntimeError('自动启动仅支持 /tmp/robotd.sock')
    if subprocess.run(['pgrep', '-x', 'robotd'], stdout=subprocess.DEVNULL).returncode == 0:
        raise RuntimeError('仍有 robotd 运行，未启动第二个服务；请查看 robotd.log')
    config = (BASE/'robotd-stand-walk.toml').read_text()
    match = re.search(r'^\s*port\s*=\s*"([^"\n]+)"', config, re.MULTILINE)
    if not match:
        raise RuntimeError('配置中找不到串口 port')
    port = Path(match.group(1)).resolve(strict=True)
    owner = subprocess.run(['fuser', str(port)], capture_output=True, text=True, timeout=3)
    if owner.returncode == 0:
        raise RuntimeError(f'{port} 被进程 {owner.stdout.strip()} 占用；请先断开校准网页/串口工具')
    if owner.returncode != 1:
        raise RuntimeError(f'无法检查串口占用：{owner.stderr.strip() or owner.returncode}')
    subprocess.run(['sh', str(BASE/'run.sh'), 'stand-walk'], cwd=BASE, check=True)
    return True


def main():
    ap = argparse.ArgumentParser(description='Bounded stand/get-up -> walk trial; Ctrl+C requests torque off.')
    ap.add_argument('--socket', default='/tmp/robotd.sock')
    ap.add_argument('--walk-seconds', type=float, default=4)
    ap.add_argument('--tilt-threshold-deg', type=float, default=15)
    ap.add_argument('--quiet-rate-threshold', type=float, default=.5)
    ap.add_argument('--check', action='store_true', help='只检查配置/模型/健康状态，不发送任何动作')
    ap.add_argument('--start', action='store_true', help='若未运行则自动启动 stand-walk robotd；已运行旧配置则安全切换')
    ap.add_argument('--stand-only', action='store_true', help='只起身，不行走')
    a = ap.parse_args()
    if a.stand_only:
        a.walk_seconds = 0

    logdir = BASE/'exp'/('stand-walk-'+time.strftime('%Y%m%d-%H%M%S'))
    logdir.mkdir(parents=True, exist_ok=True)
    logfile = logdir/'events.jsonl'
    with logfile.open('w', encoding='utf-8') as log:
        started = False
        try:
            if a.start:
                started = ensure_daemon(a.socket, log)
            c = Client(a.socket, log)
            with c.sock:
                c.call('robot.subscribe', {'hz': 30})
                until = time.monotonic()+1
                while c.state is None and time.monotonic() < until:
                    c.poll()
                st = c.sample()
                check_models(c)
                v, temp = check_health(c.call('robot.health'))
                tilt, rate = posture(st)
                print(f'模型正确：stand={STAND}；walk={WALK}\n当前倾角 {tilt:.1f}°，电压 {v:.2f} V，最高舵机温 {temp:.0f} ℃', flush=True)
                if a.check:
                    print('只读检查通过，未发送上力、init、enable 或速度指令。')
                    return 0
                print('开始起身：从卸力状态启用时，robotd 先用约 2 秒进入 HOME 关节姿态，再由站立模型起身。')
                print('直立倾角 ≤15°、角速度 ≤0.5 rad/s 连续 2 秒才行走。Ctrl+C 请求卸力。')
                c.call('robot.enable', {'on': True})
                deadline = time.monotonic()+20
                walking_since = None
                while True:
                    c.poll(.05)
                    st = c.sample()
                    h = c.call('robot.health')
                    volts, temp = check_health(h)
                    tilt, rate = posture(st)
                    pol = st['policy']
                    walk_t = 0 if walking_since is None else time.monotonic()-walking_since
                    print(f'{pol:6} | {st["phase"]:10} | 倾角 {tilt:5.1f}° | {volts:.2f} V | {temp:.0f} ℃ | 行走 {walk_t:.1f}/{a.walk_seconds}s', flush=True)
                    if tilt <= a.tilt_threshold_deg and rate <= a.quiet_rate_threshold:
                        if walking_since is None:
                            walking_since = time.monotonic()
                        if time.monotonic()-walking_since >= 2:
                            break
                    else:
                        walking_since = None
                    if time.monotonic() >= deadline:
                        raise RuntimeError('起身超时，未达到稳定直立')
                if a.walk_seconds <= 0:
                    print('起身通过，按 stand-only 结束，不下发行走命令。', flush=True)
                    c.call('robot.stop')
                    return 0
                c.call('robot.walk', {'x': .4, 'y': 0, 'yaw': 0})
                until = time.monotonic()+a.walk_seconds
                while time.monotonic() < until:
                    c.poll(.05)
                    st = c.sample()
                    h = c.call('robot.health')
                    volts, temp = check_health(h)
                    tilt, _ = posture(st)
                    print(f'walk   | {st["phase"]:10} | 倾角 {tilt:5.1f}° | {volts:.2f} V | {temp:.0f} ℃', flush=True)
                c.call('robot.stop')
                return 0
        except KeyboardInterrupt:
            print('用户中断；请求卸力。', flush=True)
            try:
                c.call('robot.relax')
            except BaseException:
                pass
            return 130
        except Exception as e:
            print('停止：'+str(e), flush=True)
            try:
                c.call('robot.relax')
                print('robotd 已接受卸力请求；若通信异常或实物未卸力，请及时切断舵机电源。', flush=True)
            except BaseException:
                pass
            return 1
        finally:
            print(f'本次日志：{logdir}', flush=True)


if __name__ == '__main__':
    raise SystemExit(main())
