#!/usr/bin/env python3
"""Capture joint zeros; --interactive provides supported, individual adjustment.

Place the unloaded robot in the physical model-zero pose, then press Enter.
Default: save a new calibration + old file + measurements in calibration-captures/.
--apply also installs the new file after backup. Signs and IMU settings are inherited.
--interactive: immediate keys (A/D select, +/- adjust, R record, S save).
--release-all: release all configured servos without sending position targets.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import re
import signal
from statistics import median
import sys
import tempfile
import time
import uuid

from zero_pose import Bus, NAMES, COUNTS_PER_DEG, calibration, check_processes

SAMPLES = 20
INTERVAL = .05


def digest(data):
    return hashlib.sha256(data).hexdigest()


def unchanged(path, expected):
    if digest(path.read_bytes()) != expected:
        raise RuntimeError('采集期间原校准文件被修改；未覆盖，请重新运行')


def capture(bus, configs, max_spread_deg, *, ids=None, torque_states=None, check=None):
    """20 stable snapshots; default requires all joints off. Always read-only."""
    ids = tuple(bus.ids if ids is None else ids)
    if not ids or not set(ids) <= set(bus.ids):
        raise ValueError("采集 ID 为空或不在配置中")
    torque_states = dict.fromkeys(ids, 0) if torque_states is None else torque_states
    frames = []
    misses = dict.fromkeys(ids, 0)
    attempts = 0
    started = time.monotonic()
    for _ in range(SAMPLES + 10):
        before = time.monotonic()
        rows = bus.feedback()
        if check:
            check(rows)
        attempts += 1
        for sid in ids:
            if sid not in rows:
                misses[sid] += 1
                if misses[sid] >= 3:
                    raise RuntimeError(f'ID {sid} 连续 3 次未应答；没有生成校准文件')
                continue
            misses[sid] = 0
            row = rows[sid]
            if row['torque'] != torque_states[sid]:
                if torque_states[sid] == 0:
                    raise RuntimeError(f'ID {sid} 仍在上力；请支撑机身并卸力后手摆零位，脚本不会自动卸力')
                raise RuntimeError(f'ID {sid} 采集期间力矩状态发生变化')
            if row['status']:
                raise RuntimeError(f'ID {sid} 反馈状态异常：0x{row["status"]:02x}')
            lo, hi = configs[sid]['limits']
            if not lo <= row['raw'] <= hi:
                raise RuntimeError(f'ID {sid} 当前位置 {row["raw"]} 超出舵机自身限位 {lo}..{hi}')
        if set(ids) <= set(rows):
            frames.append({'elapsed_s': time.monotonic()-started,
                           'joints': {sid:rows[sid] for sid in ids}})
            if len(frames) == SAMPLES:
                break
        time.sleep(max(0., INTERVAL-(time.monotonic()-before)))
    if len(frames) != SAMPLES:
        raise RuntimeError(f'采集不完整：{len(frames)}/{SAMPLES} 轮；没有生成校准文件')
    result = {}
    for sid in ids:
        values = [f['joints'][sid]['raw'] for f in frames]
        span = max(values)-min(values)
        if span / COUNTS_PER_DEG > max_spread_deg:
            raise RuntimeError(f'ID {sid} 采集期间变化 {span/COUNTS_PER_DEG:.2f}°，超过 {max_spread_deg:g}°；请保持姿势稳定（跨 raw 0/4095 也会拒绝）')
        result[sid] = {'zero': round(median(values)), 'min_raw': min(values),
                       'max_raw': max(values), 'spread_deg': span/COUNTS_PER_DEG}
    return result, frames, attempts


def render_candidate(source, measured, source_path, source_sha, stamp, *, partial=False):
    # Preserve sections/settings/comments exactly except the captured zero integers.
    # Replace the old provenance header: it may incorrectly say this is an old export.
    lines = source.decode('utf-8-sig').splitlines(keepends=True)
    first = next(i for i, line in enumerate(lines) if line.lstrip().startswith('['))
    section = None
    out = []
    seen = set()
    by_name = {NAMES[sid]: row for sid, row in measured.items()}
    for line in lines[first:]:
        clean = line.split('#', 1)[0].strip()
        if clean.startswith('['):
            section = clean
        if section == '[joints]' and clean and not clean.startswith('['):
            name = clean.split('=', 1)[0].strip()
            # The complete source was validated with zero_pose.calibration first.
            if name not in by_name:
                if not partial:
                    raise ValueError('未知的采集关节：'+name)
            else:
                line, count = re.subn(r'(\bzero\s*=\s*)[+-]?\d+',
                                     lambda m: m[1]+str(by_name[name]['zero']), line, count=1)
                if count != 1:
                    raise ValueError('无法更新 zero：'+name)
                seen.add(name)
        out.append(line)
    if seen != set(by_name):
        raise ValueError('生成校准的关节不完整')
    method = ('# Updated joint IDs: '+', '.join(map(str, sorted(measured)))+'.\n'
              '# zero = median of 20 stable actual readings; torque states in capture.json.\n'
              '# Unrecorded joints are preserved from the previous calibration.\n') if partial else (
              '# zero = median of 20 stable, torque-off encoder readings.\n')
    header = (f'# Captured joint-zero positions at {stamp}.\n'
              '# Physical MODEL ZERO pose declared by the operator; NOT HOME/init.\n'
              + method +
              '# sign and all other settings (including IMU, if present) are inherited.\n'
              '# Direction and IMU mounting were NOT verified by this capture.\n'
              f'# Previous calibration: {json.dumps(str(source_path), ensure_ascii=True)}\n'
              f'# Previous SHA256: {source_sha}\n'
              '# Exact previous file and raw samples are saved alongside this file.\n\n')
    return (header+''.join(out)).encode('utf-8')


def write_new(path, data):
    with path.open('xb') as out:
        out.write(data)
        out.flush()
        os.fsync(out.fileno())


def sync_directory(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def install_candidate(target, candidate, expected, backup):
    """Back up before an atomic replacement; refuse stale calibration data."""
    unchanged(target, expected)
    if digest(backup.read_bytes()) != expected:
        raise RuntimeError('旧文件备份校验失败；未覆盖校准')
    sync_directory(backup.parent)
    sync_directory(backup.parent.parent)
    mode = target.stat().st_mode & 0o777
    fd, tmp = tempfile.mkstemp(prefix='.calibration-', suffix='.tmp', dir=target.parent)
    try:
        with os.fdopen(fd, 'wb') as out:
            out.write(candidate.read_bytes())
            os.fchmod(out.fileno(), mode)
            out.flush()
            os.fsync(out.fileno())
        unchanged(target, expected)
        os.replace(tmp, target)
        sync_directory(target.parent)
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', default='/dev/ttyS0')
    p.add_argument('--calibration', type=Path, default=Path(__file__).resolve().with_name('calibration.toml'))
    p.add_argument('--output-dir', type=Path, default=Path(__file__).resolve().parent/'calibration-captures')
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--preview', action='store_true', help='只读检查当前位置和稳定性，不生成文件')
    mode.add_argument('--apply', action='store_true', help='采集完成后备份旧文件，并启用新校准；不执行动作')
    mode.add_argument('--interactive', action='store_true', help='即时按键调零：A/D选关节、+/-调整、R记录、S保存，无需回车')
    mode.add_argument('--release-all', action='store_true', help='只卸力全部已配置关节，回读确认后退出')
    p.add_argument('--line-input', action='store_true', help='交互模式使用旧版命令行输入（命令后按回车）')
    p.add_argument('--step', type=float, default=1., help='交互 +/- 步长，0.1..10°，默认1°')
    p.add_argument('--speed', type=float, default=10., help='交互目标速度，1..30°/s，默认10°/s')
    p.add_argument('--ready', action='store_true', help='声明已手摆模型零位并保持；省去按 Enter 的提示')
    p.add_argument('--max-spread-deg', type=float, default=1., help='采集窗口内最大位置变化，默认1°，允许0.1..3°')
    a = p.parse_args(argv)
    if not math.isfinite(a.max_spread_deg) or not .1 <= a.max_spread_deg <= 3:
        p.error('--max-spread-deg 需要 0.1..3 的有限数')
    if not math.isfinite(a.step) or not .1 <= a.step <= 10 or not math.isfinite(a.speed) or not 1 <= a.speed <= 30:
        p.error('--step 需要0.1..10°；--speed 需要1..30°/s')
    if a.line_input and not a.interactive:
        p.error('--line-input 需配合 --interactive')
    if a.interactive or a.release_all:
        from calibrate_control import run
        return run(a)
    target = a.calibration.resolve()
    bus = None
    handlers = {}
    def interrupted(signum, frame):
        raise KeyboardInterrupt
    try:
        source = target.read_bytes()
        cal, source_sha = calibration(target)
        if source_sha != digest(source):
            raise RuntimeError('读取时校准文件已变化，请重试')
        print(f'校准文件：{target}\n串口：{a.port}；采集 {len(cal)} 个关节。', flush=True)
        print('只更新 zero；sign 和 IMU 配置原样保留，本次不验证方向。', flush=True)
        if 34 not in cal:
            print('文件未配置 mouth：本次不采集 ID 34。')
        check_processes()
        if not a.preview:
            print('请先支撑并卸力，手动摆成模型 0° 参考姿势（不是 init/HOME）。\n采集约 1 秒，保持所有关节不动；脚本只读取，不会上力。', flush=True)
            if not a.ready:
                if not sys.stdin.isatty():
                    raise RuntimeError('需要终端中按 Enter 确认模型零位；已摆好时可显式使用 --ready')
                input('摆好后按 Enter 一次记录全部关节；Ctrl+C 取消：')
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            handlers[sig] = signal.signal(sig, interrupted)
        check_processes()
        unchanged(target, source_sha)
        bus = Bus(a.port, cal)
        configs = bus.configs()
        print('正在读取并检查位置稳定性…', flush=True)
        measured, frames, attempts = capture(bus, configs, a.max_spread_deg)
        print('ID  关节                    原zero  本次raw  差值(counts)  波动(°)  sign')
        for sid, old in cal.items():
            r = measured[sid]
            print(f'{sid:2}  {NAMES[sid]:22} {old["zero"]:5}   {r["zero"]:5}   {r["zero"]-old["zero"]:+7}       {r["spread_deg"]:.2f}    {old["sign"]:+d}')
        unchanged(target, source_sha)
        if a.preview:
            print('只读检查通过；没有生成或修改校准文件，未向舵机发送写指令。')
            return 0
        stamp = datetime.now(timezone.utc).isoformat()
        candidate = render_candidate(source, measured, target, source_sha, stamp)
        root = a.output_dir.resolve()
        root.mkdir(parents=True, exist_ok=True)
        folder = root/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8])
        folder.mkdir()
        old_path, new_path = folder/'previous.toml', folder/'calibration.toml'
        write_new(old_path, source)
        write_new(new_path, candidate)
        new_cal, new_sha = calibration(new_path)
        if set(new_cal) != set(cal) or any(new_cal[sid] != {'zero':measured[sid]['zero'], 'sign':cal[sid]['sign']} for sid in cal):
            raise RuntimeError('生成文件校验失败；未修改原校准')
        report = {'created_utc':stamp, 'host':platform.node(), 'port':a.port,
                  'source_path':str(target), 'source_sha256':source_sha,
                  'new_sha256':new_sha, 'previous_file':str(old_path),
                  'physical_reference':'operator-declared model-zero pose',
                  'direction':'inherited, not verified', 'imu':'inherited, not measured',
                  'sample_count':SAMPLES, 'attempts':attempts,
                  'max_spread_deg':a.max_spread_deg, 'old_joints':cal,
                  'measured':measured, 'configs':configs, 'frames':frames,
                  'apply_requested':a.apply}
        write_new(folder/'capture.json', (json.dumps(report, ensure_ascii=False, indent=2)+'\n').encode())
        sync_directory(folder)
        sync_directory(root)
        unchanged(target, source_sha)
        print(f'新校准：{new_path}\n旧文件备份：{old_path}\n采集记录：{folder/"capture.json"}', flush=True)
        if a.apply:
            # Keep the exclusive UART claim until the new file is installed.
            check_processes()
            # Avoid interrupting the small atomic file-commit step after the backup exists.
            for sig in handlers:
                signal.signal(sig, signal.SIG_IGN)
            install_candidate(target, new_path, source_sha, old_path)
            print(f'已启用：{target}；下次启动 robotd 时加载。未执行 init 或模型。')
        else:
            print('新文件已生成；原 calibration.toml 保持不变。加 --apply 可在下次采集时备份并启用。')
        return 0
    except (KeyboardInterrupt, EOFError):
        print('\n已取消采集。未向舵机发送写指令。', flush=True)
        return 130
    except (OSError, ValueError, RuntimeError) as exc:
        print('错误：'+str(exc), file=sys.stderr, flush=True)
        return 1
    finally:
        if bus:
            bus.close()
        for sig, previous in handlers.items():
            signal.signal(sig, previous)


if __name__ == '__main__':
    raise SystemExit(main())
