"""Interactive calibration for calibrate_zero.py. Only RAM torque/goal writes.

P/D/I, profiles, EEPROM, sign and IMU mounting are never written by this module.
The operator supports the body. Only explicit lock/move/zero commands enable torque.
"""
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import select
import shlex
import signal
import sys
import termios
import time
import uuid

import calibrate_zero as capture_tool
import scan_bus
from zero_pose import Bus, Monitor, NAMES, COUNTS_PER_DEG, calibration, check_processes

PARTS = {
    10:'右髋转向', 11:'右髋侧摆', 12:'右髋前后', 13:'右膝屈伸', 14:'右踝俯仰',
    20:'左髋转向', 21:'左髋侧摆', 22:'左髋前后', 23:'左膝屈伸', 24:'左踝俯仰',
    30:'颈部俯仰', 31:'头部俯仰', 32:'头部转向', 33:'头部侧倾', 34:'嘴部开合',
}

HELP = '''
lock                 锁住全部已配置舵机的当前位置
lock 13              只锁 ID13 的当前位置
release              全部卸力（先支撑机身）
release 13           只卸力 ID13，可手动摆它
13 / select 13       选中 ID13
+ / -                当前关节按步长正/反向调整；方向沿用 sign
move -5              当前关节相对调整 -5°
raw 2048             当前关节缓慢到指定 raw，范围以舵机自身限位为准
zero                 当前关节归到校准文件中已保存的零位并保持
zero 13 / zero all   指定关节 / 全部关节归到已保存零位；自动锁定后缓慢移动
step 0.5             调整 +/- 步长（0.1..10°）
speed 10             目标速度（1..30°/s）
record               将选中关节的实际位置记录为模型零位草稿
record all           将所有关节实际位置记录为模型零位草稿
save                 备份并启用草稿；未记录的关节保留原 zero
status / help        查看位置、锁定/草稿状态，或本帮助
quit / Ctrl+C        全部卸力并退出；未 save 的草稿保留在会话目录
'''


class ControlBus(Bus):
    def positions(self, goals):
        if not goals or not set(goals) <= set(self.ids):
            raise ValueError('目标 ID 不在配置中')
        if any(type(v) is not int or not 0 <= v <= 4095 for v in goals.values()):
            raise ValueError('目标 raw 必须为 0..4095 的整数')
        params = bytes((42, 2)) + b''.join(bytes((sid,)) + v.to_bytes(2, 'little')
                                         for sid, v in goals.items())
        req = scan_bus.packet(254, 0x83, params)
        if os.write(self.fd, req) != len(req):
            raise OSError('目标位置写入不完整')


def release(bus, ids):
    """Never write any goal after torque-off: HD1910 goals can re-enable torque."""
    pending = set(ids)
    for _ in range(3):
        bus.sync(40, {sid:b'\0' for sid in sorted(pending)})
        time.sleep(.02)
        for sid in tuple(pending):
            try:
                if bus.read(sid, 40, 1) == b'\0':
                    pending.remove(sid)
            except (OSError, RuntimeError):
                pass
        if not pending:
            return
    raise RuntimeError('未确认卸力的 ID：'+str(sorted(pending))+'；保持支撑并检查总线/供电')


class Session:
    def __init__(self, bus, args, target, source, cal, sha):
        self.bus, self.args, self.target = bus, args, target
        self.source, self.cal, self.sha = source, cal, sha
        self.configs = bus.configs()
        self.monitor = Monitor(bus.ids)
        self.targets = {}
        self.motion = None
        self.touched = False
        self.rows = bus.feedback()
        self.feedback_utc = datetime.now(timezone.utc).isoformat()
        self.monitor.check(self.rows, require_all=True)
        if any(row['torque'] for row in self.rows.values()):
            raise RuntimeError('存在已上力关节；先支撑机身，用 --release-all 卸力，再进入交互模式')
        self.selected = min(cal)
        self.step, self.speed = args.step, args.speed
        self.draft, self.records = {}, {}
        self.sequence = 0
        root = args.output_dir.resolve()
        root.mkdir(parents=True, exist_ok=True)
        self.folder = root/('control-'+time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8])
        self.folder.mkdir()
        capture_tool.write_new(self.folder/'previous.toml', source)
        self.next_feedback = 0.
        self.saved = None
        self.keyboard = False
        self.message = '先支撑机身，按 L 锁定全部；所有按键无需回车。'
        self.poll_emergency = None

    def say(self, message, *, flush=True):
        if self.keyboard:
            self.message = message
        else:
            print(message, flush=flush)

    def event(self, kind, **data):
        with (self.folder/'events.jsonl').open('a') as out:
            out.write(json.dumps({'event':kind, 'utc':datetime.now(timezone.utc).isoformat(), **data},
                                 ensure_ascii=False)+'\n')

    def check(self, rows, *, complete=False):
        goals = {sid:self.targets.get(sid, row['raw']) for sid,row in rows.items()}
        # Retain the triggering frame even when the monitor raises below.
        self.rows = rows
        self.feedback_utc = datetime.now(timezone.utc).isoformat()
        self.monitor.check(rows, goals, require_all=complete)
        for sid, row in rows.items():
            if row['torque'] != int(sid in self.targets):
                raise RuntimeError(f'ID {sid} 力矩状态与本次锁定状态不符')
        self.rows = rows
        if self.poll_emergency:
            self.poll_emergency()

    def report_fault(self, error):
        snapshot = {'error':error, 'feedback_utc':self.feedback_utc,
                    'rows':self.rows, 'sent_targets':self.targets,
                    'end_targets':self.motion['goals'] if self.motion else {},
                    'calibration_sha256':self.sha}
        path = self.folder/'fault.json'
        capture_tool.write_new(path, (json.dumps(snapshot, ensure_ascii=False, indent=2)+'\n').encode())
        print(f'卸力前最后反馈（{self.feedback_utc}）：', flush=True)
        print('ID 部位       实测raw 目标raw 跟随差° 温度℃ 电压V 电流mA', flush=True)
        for sid in sorted(self.cal):
            row = self.rows.get(sid)
            if not row:
                print(f'{sid:2} {PARTS[sid]}  本轮无应答', flush=True)
                continue
            goal = self.targets.get(sid)
            error_deg = f"{abs(goal-row['raw'])/COUNTS_PER_DEG:.1f}" if goal is not None else '-'
            print(f'{sid:2} {PARTS[sid]} {row["raw"]:7} {str(goal if goal is not None else "-"):>7} '
                  f'{error_deg:>7} {row["temp"]:5} {row["volts"]:5.1f} {row["current_ma"]:7.0f}', flush=True)
        print(f'故障快照：{path}', flush=True)

    def sample(self):
        for _ in range(3):
            self.check(self.bus.feedback())
            if set(self.rows) == set(self.bus.ids):
                return self.rows
            time.sleep(.02)
        raise RuntimeError('未取得全部关节反馈')

    def ids(self, value=None):
        if value in (None, 'all'):
            return list(self.cal)
        sid = int(value)
        if sid not in self.cal:
            raise ValueError(f'ID {sid} 不在校准文件中')
        return [sid]

    def lock(self, ids):
        # Two fresh position reads avoid arming a stale snapshot after hand movement.
        old = self.sample()
        time.sleep(.02)
        rows = self.sample()
        for sid in ids:
            if abs(old[sid]['raw']-rows[sid]['raw']) > 2*COUNTS_PER_DEG:
                raise ValueError(f'ID {sid} 还在移动，请扶稳后重试 lock')
            lo,hi = self.configs[sid]['limits']
            if not lo <= rows[sid]['raw'] <= hi:
                raise ValueError(f'ID {sid} 当前位置超出舵机自身限位')
        self.motion = None
        goals = {sid:rows[sid]['raw'] for sid in ids}
        self.touched = True  # even a partial goal packet can enable an HD1910
        self.targets.update(goals)
        self.bus.positions(goals)
        self.bus.sync(40, {sid:b'\1' for sid in ids})
        self.sample()
        self.event('lock', goals=goals)
        self.say('已锁定当前位置：'+', '.join(map(str, ids)), flush=True)

    def unlock(self, ids):
        self.motion = None
        self.touched = True
        release(self.bus, ids)
        for sid in ids:
            self.targets.pop(sid, None)
        self.sample()
        self.event('release', ids=ids)
        self.say('已回读确认卸力：'+', '.join(map(str, ids)), flush=True)

    def validate_goals(self, goals):
        for sid, goal in goals.items():
            lo,hi = self.configs[sid]['limits']
            if not lo <= goal <= hi:
                raise ValueError(f'ID {sid} 目标 raw {goal} 超出舵机自身限位 {lo}..{hi}')

    def start_motion(self, goals):
        if self.motion:
            raise ValueError('正在移动；等完成后再调整，或 release 立即卸力')
        for sid in goals:
            if sid not in self.targets:
                raise ValueError(f'ID {sid} 尚未锁定；先执行 lock {sid} 或 lock')
        self.validate_goals(goals)
        self.sample()
        starts = {sid:self.targets[sid] for sid in goals}
        # Smoothstep peaks at 1.5; all joints finish together within the speed cap.
        travel = max(abs(goals[sid]-starts[sid]) for sid in goals)
        duration = max(.2, 1.5*travel/COUNTS_PER_DEG/self.speed)
        self.motion = {'starts':starts, 'goals':dict(goals), 'duration':duration,
                       'elapsed':0., 'last':time.monotonic()}
        self.event('move', **self.motion)
        return duration

    def move(self, goal):
        sid = self.selected
        duration = self.start_motion({sid:goal})
        self.say(f'ID {sid} → raw {goal}，约 {duration:.1f}s；仅该舵机目标变化。', flush=True)

    def zero(self, ids):
        if self.motion:
            raise ValueError('正在移动；等完成后再归零，或 release 立即卸力')
        # Validate every saved goal before any torque/position write. Drafts are excluded.
        capture_tool.unchanged(self.target, self.sha)
        goals = {sid:self.cal[sid]['zero'] for sid in ids}
        self.validate_goals(goals)
        self.lock(ids)
        duration = self.start_motion(goals)
        self.event('zero', goals=goals, source_sha256=self.sha)
        scope = f'全部 {len(ids)} 颗' if len(ids)==len(self.cal) else ', '.join(f'ID{sid} {PARTS[sid]}' for sid in ids)
        self.say(f'归已保存零位：{scope}，约 {duration:.1f}s；完成后保持。草稿需保存才生效。', flush=True)

    def jog(self, direction):
        sid = self.selected
        if sid not in self.targets:
            raise ValueError(f'ID{sid} 未锁定；按 K 锁定当前关节，或 L 锁定全部')
        if self.motion and self.motion.get('kind') != 'jog':
            raise ValueError('正在归零，请等完成后微调；空格可取消并卸力')
        old_goals = self.motion['goals'] if self.motion else {}
        base = old_goals.get(sid, self.targets[sid])
        goal = round(base + direction*self.step*self.cal[sid]['sign']*COUNTS_PER_DEG)
        self.validate_goals({sid:goal})
        if not self.motion:
            self.motion = {'kind':'jog', 'goals':{}, 'positions':{}, 'last':time.monotonic()}
        self.motion['positions'].setdefault(sid, float(self.targets[sid]))
        self.motion['goals'][sid] = goal
        self.event('jog', id=sid, goal=goal, step=self.step)
        self.say(f'ID{sid} 目标 → raw {goal}；可继续按 +/-，目标会累加。')

    def tick(self):
        now = time.monotonic()
        if self.motion:
            m = self.motion
            dt = min(.04, max(0., now-m['last']))
            m['last'] = now
            if m.get('kind') == 'jog':
                step = self.speed*COUNTS_PER_DEG*dt
                for sid,goal in m['goals'].items():
                    old = m['positions'][sid]
                    m['positions'][sid] = old + max(-step, min(step, goal-old))
                goals = {sid:round(pos) for sid,pos in m['positions'].items()}
                complete = all(m['positions'][sid] == goal for sid,goal in m['goals'].items())
            else:
                m['elapsed'] += dt
                u = min(1., m['elapsed']/m['duration'])
                alpha = u*u*(3-2*u)
                goals = {sid:round(start+alpha*(m['goals'][sid]-start))
                         for sid,start in m['starts'].items()}
                complete = u >= 1
            self.bus.positions(goals)
            self.targets.update(goals)
            if complete:
                self.motion = None
                self.sample()
                errors = ', '.join(f"ID{sid} {(goal-self.rows[sid]['raw'])/COUNTS_PER_DEG:+.2f}°"
                                   for sid,goal in goals.items())
                self.say(f'目标发送完成，实际距目标：{errors}；记录取实际位置。')
        if now >= self.next_feedback:
            self.check(self.bus.feedback())
            self.next_feedback = time.monotonic()+.1

    def record(self, ids):
        if self.motion:
            raise ValueError('正在移动，请待实际姿势稳定后再 record')
        self.sample()
        measured, frames, attempts = capture_tool.capture(
            self.bus, self.configs, self.args.max_spread_deg, ids=ids,
            torque_states={sid:int(sid in self.targets) for sid in ids}, check=self.check)
        for sid in ids:
            self.draft[sid] = measured[sid]
            self.records[sid] = {'measured':measured[sid], 'frames':[
                {'elapsed_s':f['elapsed_s'], 'joint':f['joints'][sid]} for f in frames],
                'attempts':attempts, 'recorded_utc':datetime.now(timezone.utc).isoformat()}
        self.sequence += 1
        path = self.folder/f'draft-{self.sequence:03d}.json'
        capture_tool.write_new(path, (json.dumps({'source_sha256':self.sha,
            'measured':self.draft, 'records':self.records}, ensure_ascii=False, indent=2)+'\n').encode())
        self.event('record', ids=ids, measured=measured, draft=str(path))
        self.say('已记录零位草稿：'+', '.join(f'{sid}={measured[sid]["zero"]}' for sid in ids)+
              '；save 后启用。', flush=True)

    def save(self):
        if not self.draft:
            raise ValueError('没有待保存草稿；先摆到实物模型零位，再 record 或 record all')
        if self.motion:
            raise ValueError('正在移动，请完成后再保存')
        check_processes()
        capture_tool.unchanged(self.target, self.sha)
        stamp = datetime.now(timezone.utc).isoformat()
        candidate = capture_tool.render_candidate(self.source, self.draft, self.target,
                                                  self.sha, stamp, partial=True)
        folder = self.args.output_dir.resolve()/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8])
        folder.mkdir()
        old, new = folder/'previous.toml', folder/'calibration.toml'
        capture_tool.write_new(old, self.source)
        capture_tool.write_new(new, candidate)
        new_cal, new_sha = calibration(new)
        expected = {sid:{'zero':self.draft.get(sid, row)['zero'], 'sign':row['sign']}
                    for sid,row in self.cal.items()}
        if new_cal != expected:
            raise RuntimeError('生成的校准校验失败，未启用')
        report = {'created_utc':stamp, 'source_path':str(self.target), 'source_sha256':self.sha,
                  'new_sha256':new_sha, 'method':'interactive actual positions, 20 stable samples',
                  'physical_reference':'operator-declared model-zero for recorded joints only',
                  'updated_ids':sorted(self.draft), 'old_joints':self.cal,
                  'measured':self.draft, 'records':self.records, 'configs':self.configs,
                  'session':str(self.folder), 'apply_requested':True}
        capture_tool.write_new(folder/'capture.json', (json.dumps(report, ensure_ascii=False, indent=2)+'\n').encode())
        self.sample()
        handlers = {sig:signal.signal(sig, signal.SIG_IGN)
                    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
        try:
            capture_tool.install_candidate(self.target, new, self.sha, old)
            self.source, self.sha, self.cal = candidate, new_sha, new_cal
            self.draft, self.records = {}, {}
        finally:
            for sig, handler in handlers.items():
                signal.signal(sig, handler)
        self.saved = folder
        self.event('save', folder=str(folder), sha256=new_sha)
        self.say(f'已启用：{self.target}\n旧校准备份：{old}\n保持当前锁定状态；下次启动 robotd 加载新校准。', flush=True)

    def status(self):
        self.sample()
        self.say('ID  关节                  raw   锁定   原zero  草稿zero', flush=True)
        for sid in sorted(self.cal):
            self.say(f'{sid:2}  {NAMES[sid]:22} {self.rows[sid]["raw"]:4}  '
                  f'{"是" if sid in self.targets else "否"}     {self.cal[sid]["zero"]:4}    '
                  f'{self.draft.get(sid,{}).get("zero","-")}')
        self.say(f'选中 ID{self.selected}；步长 {self.step:g}°；目标速度 {self.speed:g}°/s；记录目录 {self.folder}', flush=True)

    def command(self, line):
        words = shlex.split(line)
        if not words:
            return True
        op, *args = words
        if op.isdecimal():
            args,op = [op], 'select'
        if op in ('quit', 'exit', 'q') and not args:
            return False
        if op in ('help','h','?') and not args:
            self.say(HELP, flush=True)
        elif op == 'status' and not args:
            self.status()
        elif op in ('lock','release') and len(args)<=1:
            ids = self.ids(args[0] if args else None)
            (self.lock if op=='lock' else self.unlock)(ids)
        elif op in ('select','id') and len(args)==1:
            if args[0]=='all':
                raise ValueError('select 需要一个数字 ID')
            self.selected = self.ids(args[0])[0]
            self.say(f'选中 ID{self.selected} {PARTS[self.selected]}', flush=True)
        elif op in ('step','speed') and len(args)==1:
            value = float(args[0]);lo,hi = (.1,10) if op=='step' else (1,30)
            if not math.isfinite(value) or not lo<=value<=hi:
                raise ValueError(f'{op} 范围为 {lo}..{hi}')
            setattr(self, op, value)
            self.say(f'{op} = {value:g}', flush=True)
        elif (op in ('+','-') and not args) or (op=='move' and len(args)==1):
            deg = float(args[0]) if op=='move' else self.step*(1 if op=='+' else -1)
            if not math.isfinite(deg) or abs(deg)>360:
                raise ValueError('相对调整角度必须在 -360..360°')
            base = self.targets.get(self.selected, self.rows[self.selected]['raw'])
            self.move(round(base + self.cal[self.selected]['sign']*deg*COUNTS_PER_DEG))
        elif op=='raw' and len(args)==1:
            self.move(int(args[0]))
        elif op=='zero' and len(args)<=1:
            self.zero(self.ids(args[0]) if args else [self.selected])
        elif op=='record' and len(args)<=1:
            self.record(self.ids(args[0]) if args else [self.selected])
        elif op=='save' and not args:
            self.save()
        else:
            raise ValueError('命令不正确；输入 help 查看用法')
        return True


class ReleaseRequested(Exception):
    """Escape from a blocking capture/lock when Space is received."""


class KeyDecoder:
    """Discard ANSI keys/pasted text; their trailing A/D/R must not actuate joints."""
    def __init__(self):
        self.escape = b''
        self.paste = False

    def feed(self, data):
        keys = []
        for byte in data:
            if byte == 3:
                keys.append('\x03')
                self.escape, self.paste = b'', False
            elif self.escape:
                self.escape += bytes((byte,))
                if self.escape in (b'\x1b[', b'\x1bO'):
                    continue
                if len(self.escape) >= 3 and self.escape[:2] in (b'\x1b[', b'\x1bO'):
                    if 0x40 <= byte <= 0x7e:
                        if self.escape == b'\x1b[200~':
                            self.paste = True
                        elif self.escape == b'\x1b[201~':
                            self.paste = False
                        self.escape = b''
                    elif len(self.escape) > 32:
                        self.escape = b''
                else:
                    self.escape = b''
            elif byte == 27:
                self.escape = b'\x1b'
            elif not self.paste and (32 <= byte < 127 or byte == 4):
                keys.append(chr(byte))
        return keys


class Keyboard:
    def __init__(self, session):
        self.session = session
        self.fd = sys.stdin.fileno()
        self.decoder = KeyDecoder()
        self.next_draw = 0.

    def read(self):
        data = os.read(self.fd, 4096)
        return self.decoder.feed(data) if data else ['\x04']

    def poll_emergency(self):
        # Called once per feedback frame inside record/lock/save. Drop other keys
        # while busy, so typed adjustments cannot unexpectedly run after capture.
        if select.select([self.fd], [], [], 0)[0]:
            keys = self.read()
            if any(k in keys for k in ('q', 'Q', '\x03', '\x04')):
                raise KeyboardInterrupt
            if ' ' in keys:
                raise ReleaseRequested

    def release(self):
        self.session.poll_emergency = None
        self.session.unlock(self.session.ids())

    def key(self, key):
        s = self.session
        ids = sorted(s.cal)
        lower = key.lower()
        if lower in ('a', 'd'):
            index = (ids.index(s.selected) + (-1 if lower == 'a' else 1)) % len(ids)
            s.selected = ids[index]
            s.say(f'选中 ID{s.selected} {PARTS[s.selected]}；按 +/- 调整。')
        elif key in ('+', '=', '-'):
            s.jog(-1 if key == '-' else 1)
        elif key in ('1', '2', '3'):
            s.step = {'1':.5, '2':1., '3':3.}[key]
            s.say(f'步长 {s.step:g}°')
        elif key in (',', '.'):
            s.speed = max(1., min(30., s.speed + (-5 if key == ',' else 5)))
            s.say(f'目标速度 {s.speed:g}°/s')
        elif lower == 'l':
            s.lock(ids)
        elif lower == 'k':
            s.lock([s.selected])
        elif lower == 'u':
            s.unlock([s.selected])
        elif lower == 'z':
            s.zero(ids)
        elif lower == 'x':
            s.zero([s.selected])
        elif key in ('r', 'R'):
            s.record(ids if key == 'R' else [s.selected])
        elif lower == 's':
            s.save()
        elif lower in ('h', '?'):
            s.say('A/D选关节；Z全部归零，X当前归零；r记当前，Shift+R记全部；S保存；空格卸力。')

    def render(self):
        import unicodedata
        s = self.session
        try:
            size = os.get_terminal_size(self.fd)
            width, height = size.columns or 80, size.lines or 24
        except OSError:
            width, height = 80, 24
        def clip(text):
            out, cells = '', 0
            for ch in text.replace('\n', ' | '):
                cells += 2 if unicodedata.east_asian_width(ch) in ('W', 'F') else 1
                if cells > width-1:
                    break
                out += ch
            return out
        healthy = list(s.rows.values())
        summary = (f'最低{min(r["volts"] for r in healthy):.1f}V '
                   f'最高{max(r["temp"] for r in healthy)}℃ '
                   f'最大{max(r["current_ma"] for r in healthy):.0f}mA') if healthy else '暂无反馈'
        lines = [f'即时按键调零 v4 | 应答{len(s.rows)}/{len(s.cal)} | {summary}',
                 f'选中 ID{s.selected} {PARTS[s.selected]} | 步长{s.step:g}°  速度{s.speed:g}°/s',
                 'A/D选关节  +/-调整(=也可加)  1/2/3步长0.5/1/3°  ,/.速度',
                 'L锁全部  K/U锁/放当前  空格全部卸力  Q/Ctrl+C退出',
                 'Z全部归零  X当前归零  r记当前 / Shift+R记全部  S保存',
                 ' ID 部位       实测raw 目标raw 跟随差° 温度℃ 电压V 电流mA 状态']
        output = [clip(line) for line in lines]
        ids = sorted(s.cal)
        count = max(1, min(len(ids), height-9))
        start = max(0, min(ids.index(s.selected)-count//2, len(ids)-count))
        for sid in ids[start:start+count]:
            row = s.rows.get(sid)
            raw = row['raw'] if row else '-'
            goal = s.targets.get(sid)
            error = abs(goal-raw)/COUNTS_PER_DEG if row and goal is not None else None
            error_text = f'{error:.1f}' if error is not None else '-'
            temp = str(row['temp']) if row else '-'
            volts = f"{row['volts']:.1f}" if row else '-'
            current = f"{row['current_ma']:.0f}" if row else '-'
            state = '锁定' if sid in s.targets else '卸力'
            line = clip(f'{">" if sid==s.selected else " "}{sid:2} {PARTS[sid]:<5} {str(raw):>6} '
                        f'{str(goal if goal is not None else "-"):>6} {error_text:>7} '
                        f'{temp:>5} {volts:>5} {current:>6} {state}')
            color = '\x1b[1;31m' if error is not None and error > 15 else '\x1b[1;33m' if sid==s.selected else ''
            output.append(color+line+('\x1b[0m' if color else ''))
        selected = s.rows.get(s.selected)
        angle = f'{(selected["raw"]-s.cal[s.selected]["zero"])*s.cal[s.selected]["sign"]/COUNTS_PER_DEG:+.1f}°' if selected else '-'
        end = s.motion['goals'].get(s.selected, '-') if s.motion else s.targets.get(s.selected, '-')
        detail = (f'当前ID{s.selected}: 角度{angle} 已存zero={s.cal[s.selected]["zero"]} '
                  f'草稿={s.draft.get(s.selected, {}).get("zero", "-")} 终点raw={end} 待保存{len(s.draft)}颗')
        output += [clip('提示：'+s.message), clip(detail)]
        sys.stdout.write('\x1b[H'+'\n'.join(output)+'\x1b[J')
        sys.stdout.flush()
        self.next_draw = time.monotonic()+.2

    def run(self):
        old = termios.tcgetattr(self.fd)
        attrs = list(old); attrs[6] = list(old[6])
        attrs[3] &= ~(termios.ECHO | termios.ICANON | termios.ISIG | termios.IEXTEN)
        attrs[0] &= ~(termios.IXON | termios.ICRNL | termios.INLCR)
        attrs[6][termios.VMIN], attrs[6][termios.VTIME] = 1, 0
        s = self.session
        try:
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            s.keyboard = True
            sys.stdout.write('\x1b[?2004h\x1b[?25l\x1b[2J')
            self.render()
            while True:
                if select.select([self.fd], [], [], .02)[0]:
                    keys = self.read()
                    if any(k in keys for k in ('\x03', '\x04')):
                        raise KeyboardInterrupt
                    if any(k in keys for k in ('q', 'Q')):
                        break
                    if ' ' in keys:
                        self.release()
                        keys = []  # discard pending adjustments/lock keys after emergency release
                    for key in keys:
                        try:
                            s.poll_emergency = self.poll_emergency
                            self.key(key)
                        except ReleaseRequested:
                            self.release()
                            break
                        except ValueError as exc:
                            s.say(str(exc))
                        finally:
                            s.poll_emergency = None
                    self.next_draw = 0.
                s.tick()
                if time.monotonic() >= self.next_draw:
                    self.render()
        finally:
            s.keyboard = False
            s.poll_emergency = None
            termios.tcsetattr(self.fd, termios.TCSANOW, old)
            sys.stdout.write('\x1b[?2004l\x1b[?25h\n')
            sys.stdout.flush()


def line_loop(session):
    print('命令行调零：命令后按回车；终端即时按键模式请去掉 --line-input。', flush=True)
    print(HELP, flush=True)
    session.status()
    print('zero> ', end='', flush=True)
    buffer = b''
    running = True
    while running:
        session.tick()
        ready,_,_ = select.select([sys.stdin], [], [], .02)
        if not ready:
            continue
        chunk = os.read(sys.stdin.fileno(), 4096)
        if not chunk:
            break
        buffer += chunk
        if len(buffer)>65536:
            raise ValueError('输入行过长')
        while b'\n' in buffer and running:
            line,buffer = buffer.split(b'\n',1)
            try:
                running = session.command(line.decode('utf-8').strip())
            except ValueError as exc:
                print('提示：'+str(exc), flush=True)
            if running:
                print('zero> ', end='', flush=True)


def run(args):
    bus = session = None
    handlers = {}
    rc = 0
    fault = None
    def interrupted(signum, frame):
        raise KeyboardInterrupt
    try:
        target = args.calibration.resolve()
        source = target.read_bytes()
        cal, sha = calibration(target)
        if capture_tool.digest(source) != sha:
            raise RuntimeError('读取校准时文件发生变化，请重新运行')
        check_processes()
        bus = ControlBus(args.port, cal)
        if args.release_all:
            # Once requested, attempt every release/readback even if a second Ctrl+C arrives.
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                handlers[sig] = signal.signal(sig, signal.SIG_IGN)
            release(bus, cal)
            print(f'已回读确认 {len(cal)}/{len(cal)} 舵机卸力。', flush=True)
            return 0
        session = Session(bus, args, target, source, cal, sha)
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            handlers[sig] = signal.signal(sig, interrupted)
        if sys.stdin.isatty() and not args.line_input:
            Keyboard(session).run()
        else:
            line_loop(session)
    except (KeyboardInterrupt, EOFError):
        print('\n退出交互调零。', flush=True)
        rc = 130
    except (OSError, ValueError, RuntimeError) as exc:
        fault = str(exc)
        print('错误：'+fault, file=sys.stderr, flush=True)
        rc = 1
    finally:
        if session and session.touched:
            for sig in handlers:
                signal.signal(sig, signal.SIG_IGN)
            try:
                release(bus, bus.ids)
                session.event('exit_released', ids=list(bus.ids))
                print(f'已回读确认 {len(bus.ids)}/{len(bus.ids)} 舵机卸力。', flush=True)
            except (OSError, RuntimeError) as exc:
                print('卸力未确认：'+str(exc), file=sys.stderr, flush=True)
                rc = 2
        if session and fault:
            try:
                session.report_fault(fault)
            except (OSError, ValueError) as exc:
                print('故障快照保存失败：'+str(exc), file=sys.stderr, flush=True)
        if session and session.draft:
            print(f'还有 {len(session.draft)} 个未 save 的零位，原文件未因这些草稿改变；草稿：{session.folder}', flush=True)
        if bus:
            bus.close()
        for sig,previous in handlers.items():
            signal.signal(sig, previous)
    return rc
