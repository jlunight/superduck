#!/usr/bin/env python3
"""IMU ID 200 只读监测，适用于本机已实测的地址 56 / 20 字节布局。

偏移 0..5: gyro 三个 i16 LE；6..11: 四元数 xyz 三个 binary16 LE；
12..17: accel 三个 i16 LE；18: 8 位计数；19: 固件状态原值。
状态位定义尚无固件源码确认，不将 0x01 或其它非零值直接判故障。
重力方向由四元数按项目约定重建，保留传感器坐标，不套用机身安装旋转。
此程序只向 ID 200 发送 READ，不写寄存器，不启动/停止 robotd。
"""
from __future__ import annotations
import argparse
from datetime import datetime
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import select
import stat
import statistics
import struct
import sys
import termios
import time
import serial

VERSION = '2026-10-15-imu20-board-v3'

def checksum(body: bytes) -> int:
    return (~sum(body)) & 0xFF

def read_frame(device_id: int, address: int, length: int) -> bytes:
    body = bytes((device_id, 4, 2, address, length))
    return b"\xff\xff" + body + bytes((checksum(body),))

def pop_status(buf: bytearray, expected_id=None, expected_len=None) -> tuple[int, int, bytes, bytes] | None:
    """从杂字节中寻找校验正确的状态帧，包括假帧头之后的真帧。"""
    first_partial = None
    for start in range(len(buf)):
        if buf[start] != 0xFF:
            continue
        if start + 1 >= len(buf):
            first_partial = start if first_partial is None else first_partial
            break
        if buf[start + 1] != 0xFF:
            continue
        if start + 3 >= len(buf):
            first_partial = start if first_partial is None else first_partial
            continue
        candidate_id = buf[start + 2]
        if candidate_id >= 254 or (expected_id is not None and candidate_id != expected_id):
            continue
        length = buf[start + 3]
        if expected_len is not None and length != expected_len + 2:
            continue
        if not 2 <= length <= 64:
            continue
        end = start + length + 4
        if end > len(buf):
            first_partial = start if first_partial is None else first_partial
            continue
        raw = bytes(buf[start:end])
        if raw[-1] != checksum(raw[2:-1]):
            continue
        del buf[:end]
        return raw[2], raw[4], raw[5:-1], raw
    if first_partial is None:
        buf.clear()
    elif first_partial:
        del buf[:first_partial]
    return None

def exchange(ser: serial.Serial, request: bytes, device_id: int,
             expected_len: int, timeout_s: float) -> tuple[int, bytes, float] | None:
    """非阻塞读取，用 select 等待应答；收到匹配帧立即结束本笔。"""
    ser.reset_input_buffer()
    start = time.monotonic()
    written = ser.write(request)
    if written != len(request):
        raise serial.SerialException("请求未完整写入串口")
    # 不调用 flush()/tcdrain()：驱动等待发送排空可能额外耗费多个毫秒。
    # 请求排入发送队列后即等应答；有效应答已证明请求传输完成。
    deadline = start + timeout_s
    received = bytearray()
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return None
        ready, _, _ = select.select([ser.fileno()], [], [], remaining)
        if not ready:
            return None
        chunk = ser.read(ser.in_waiting or 1)
        if not chunk:
            continue
        received.extend(chunk)
        while True:
            reply = pop_status(received, expected_id=device_id, expected_len=expected_len)
            if reply is None:
                break
            reply_id, error, payload, _raw = reply
            if reply_id == device_id and len(payload) == expected_len:
                return error, payload, (time.monotonic() - start) * 1000.0

def port_conflicts(port: str) -> list[str]:
    """直接查 /proc，不在高速循环中启动 fuser/lsof 子进程。"""
    target = os.stat(port)
    if not stat.S_ISCHR(target.st_mode):
        raise ValueError(f"{port} 不是串口字符设备")
    conflicts = []
    for proc in Path("/proc").iterdir():
        if not proc.name.isdecimal() or int(proc.name) == os.getpid():
            continue
        try:
            name = (proc / "comm").read_text().strip()
            # robotd 连接失败时会反复关闭/重开端口，瞬间查 fd 可能漏掉它。
            # 这个脚本用于本机实物总线，检测到 robotd 就拒绝抢占。
            if name == "robotd":
                conflicts.append(f"{proc.name}(robotd 仍在运行)")
                continue
            for fd in (proc / "fd").iterdir():
                try:
                    opened = fd.stat()
                except OSError:
                    continue
                if stat.S_ISCHR(opened.st_mode) and opened.st_rdev == target.st_rdev:
                    conflicts.append(f"{proc.name}({name})")
                    break
        except (OSError, ValueError):
            continue
    return conflicts


def decode_block(data):
    if len(data) != 20:
        raise ValueError(f'需要 20 字节，实际 {len(data)}')
    xyz = list(struct.unpack_from('<3e', data, 6))
    valid = all(math.isfinite(v) for v in xyz)
    norm_sq = sum(v * v for v in xyz)
    valid = valid and norm_sq <= 1.02
    quat, gravity = None, None
    if valid:
        x, y, z = xyz
        w = math.sqrt(max(0.0, 1.0 - norm_sq))
        norm = math.sqrt(w*w + norm_sq)
        w, x, y, z = (v/norm for v in (w, x, y, z))
        quat = [w, x, y, z]
        gravity = [2*(w*y-x*z), -2*(w*x+y*z), -(1-2*(x*x+y*y))]
    return {
        'gyro_raw': list(struct.unpack_from('<3h', data, 0)),
        'accel_raw': list(struct.unpack_from('<3h', data, 12)),
        'sample_count': data[18],
        'flags_raw': data[19],
        'quat_valid_numeric': valid,
        'quat_xyz_bits': list(struct.unpack_from('<3H', data, 6)),
        'quat_all_zero_bytes': data[6:12] == bytes(6),
        'quat_wxyz': quat,
        'gravity_sensor': gravity,
        'payload_hex': data.hex(),
    }


def phase(t):
    if t < 5: return '直立保持'
    if t < 10: return '缓慢前倾并保持'
    if t < 15: return '回到直立'
    if t < 20: return '向机器人左侧倾斜并保持'
    return '回到直立并保持'


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', default='/dev/ttyS0')
    parser.add_argument('--baud', type=int, default=1000000)
    parser.add_argument('--hz', type=float, default=20, help='IMU 读取频率，默认 20 Hz')
    parser.add_argument('--display-hz', type=float, default=5, help='终端刷新频率，默认 5 Hz')
    parser.add_argument('--seconds', type=float, default=30, help='默认 30 秒，0 为持续读取')
    parser.add_argument('--timeout-ms', type=float, default=20)
    parser.add_argument('--guided', action='store_true', help='按时间显示直立/前倾/左倾提示；不驱动任何舵机')
    parser.add_argument('--calibration', type=Path, default=Path(__file__).resolve().with_name('calibration.toml'), help='只将现有校准文件存入日志，不修改或自动校准')
    parser.add_argument('--log', help='可选 JSONL 日志路径；存在时拒绝覆盖')
    args = parser.parse_args()
    if any(not math.isfinite(v) or v <= 0 for v in (args.hz, args.display_hz, args.timeout_ms)) or args.baud <= 0:
        parser.error('频率、波特率和超时必须为有限正数')
    if not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error('--seconds 必须为有限非负数')
    if args.hz > 100:
        parser.error('--hz 最大 100；本脚本默认 20 Hz')
    ser = log = None
    tty_locked = False
    summary = {'requests': 0, 'replies': 0, 'timeouts': 0, 'protocol_errors': 0,
               'invalid_quaternions': 0, 'counter_changes': 0, 'max_same_counter_run': 0}
    rtts = []
    flags = set()
    previous_count = None
    same_run = 0
    previous_phase = None
    interrupted = False
    try:
        occupied = port_conflicts(args.port)
        if occupied:
            raise RuntimeError('串口正在使用，请先退出相应程序：' + ', '.join(occupied))
        ser = serial.Serial(args.port, args.baud, timeout=0, write_timeout=.05, exclusive=True)
        fcntl.ioctl(ser.fileno(), termios.TIOCEXCL)
        tty_locked = True
        occupied = port_conflicts(args.port)
        if occupied:
            raise RuntimeError('打开串口时发现其他使用者：' + ', '.join(occupied))
        if args.log:
            log = open(os.path.expanduser(args.log), 'x', encoding='utf-8')
        started_at = datetime.now().astimezone().isoformat()
        meta = {'type': 'metadata', 'version': VERSION, 'started_at': started_at,
                'port': args.port, 'resolved_port': os.path.realpath(args.port),
                'id': 200, 'address': 56, 'length': 20, 'requested_hz': args.hz,
                'frame': 'sensor', 'flags_semantics': 'unknown', 'guided': args.guided}
        if args.calibration.is_file():
            calibration_bytes = args.calibration.read_bytes()
            meta['calibration_snapshot'] = {'path': str(args.calibration.resolve()),
                'sha256': hashlib.sha256(calibration_bytes).hexdigest(),
                'text': calibration_bytes.decode('utf-8-sig')}
        if log:
            log.write(json.dumps(meta, ensure_ascii=False, allow_nan=False) + '\n')
        print(f'IMU 只读监测 {VERSION} | ID 200 | {args.port} | READ 56/20', flush=True)
        print('计数=偏移18；flags=偏移19原值，位定义未确认；G 为传感器坐标系的重力单位向量。', flush=True)
        print('gyro/accel 显示原始计数。读取时不会向舵机发送指令。Ctrl+C 退出。', flush=True)
        if args.guided:
            print('托住白色躯干，保持舵机卸力；按提示明显但缓慢地前倾、向机器人自身左侧倾斜，再停住。无需测量角度；整体倾斜，不掰关节。', flush=True)
        start = time.monotonic()
        next_tick = next_display = start
        period = 1.0 / args.hz
        display_period = 1.0 / min(args.hz, args.display_hz)
        try:
            while True:
                now = time.monotonic()
                if args.seconds and now - start >= args.seconds:
                    break
                delay = next_tick - now
                if delay > 0:
                    time.sleep(min(delay, max(0, start + args.seconds - now)) if args.seconds else delay)
                now = time.monotonic()
                if args.seconds and now - start >= args.seconds:
                    break
                t = now - start
                prompt = phase(t) if args.guided else None
                if prompt and prompt != previous_phase:
                    print(f'\n>>> {t:.1f}s：{prompt}', flush=True)
                    previous_phase = prompt
                reply = exchange(ser, read_frame(200, 56, 20), 200, 20, args.timeout_ms/1000)
                summary['requests'] += 1
                row = {'type': 'sample', 't': round(t, 6), 'phase_prompt': prompt,
                       'answered': reply is not None}
                if reply is None:
                    summary['timeouts'] += 1
                    msg = f'{t:6.2f}s 未应答，累计 {summary["timeouts"]} 次'
                else:
                    error, data, rtt = reply
                    summary['replies'] += 1
                    rtts.append(rtt)
                    row.update({'protocol_error': error, 'rtt_ms': rtt, 'payload_hex': data.hex()})
                    if error:
                        summary['protocol_errors'] += 1
                        msg = f'{t:6.2f}s 应答协议错误=0x{error:02X}'
                    else:
                        d = decode_block(data)
                        row.update(d)
                        flags.add(d['flags_raw'])
                        count = d['sample_count']
                        delta = None if previous_count is None else (count-previous_count) % 256
                        row['counter_delta_mod256'] = delta
                        if delta is not None:
                            same_run = same_run+1 if delta == 0 else 0
                            summary['counter_changes'] += int(delta != 0)
                            summary['max_same_counter_run'] = max(summary['max_same_counter_run'], same_run)
                        previous_count = count
                        g = d['gravity_sensor']
                        if g is None:
                            summary['invalid_quaternions'] += 1
                        gv = '无效四元数' if g is None else '(' + ','.join(f'{v:+.3f}' for v in g) + ')'
                        msg = (f'{t:6.2f}s count={count:3d} Δ={str(delta):>4} flags=0x{d["flags_raw"]:02X} '
                               f'gyro={d["gyro_raw"]} accel={d["accel_raw"]} G={gv} {rtt:.2f}ms')
                if log:
                    log.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + '\n')
                if now >= next_display or reply is None or (reply and reply[0]):
                    print(msg, flush=True)
                    next_display = now + display_period
                    if log: log.flush()
                next_tick += period
                if next_tick < time.monotonic() - period:
                    next_tick = time.monotonic()
        except KeyboardInterrupt:
            interrupted = True
        elapsed = time.monotonic() - start
        summary.update({'type': 'summary', 'elapsed_seconds': elapsed,
                        'achieved_hz': summary['requests']/elapsed if elapsed else 0,
                        'flags_raw_values': sorted(flags), 'interrupted': interrupted,
                        'mean_rtt_ms': statistics.mean(rtts) if rtts else None})
        if log:
            log.write(json.dumps(summary, ensure_ascii=False, allow_nan=False) + '\n')
        print(f'\n结束：应答 {summary["replies"]}/{summary["requests"]}，超时 {summary["timeouts"]}，'
              f'协议错误 {summary["protocol_errors"]}，读取 {summary["achieved_hz"]:.1f} Hz；'
              f'flags 原值 {", ".join(f"0x{x:02X}" for x in sorted(flags))}。', flush=True)
        if args.log: print('日志：' + str(Path(args.log).expanduser().resolve()), flush=True)
        return int(bool(summary['timeouts'] or summary['protocol_errors'] or summary['invalid_quaternions']))
    except (OSError, RuntimeError, serial.SerialException, ValueError) as exc:
        print('读取停止：' + str(exc), file=sys.stderr)
        return 2
    finally:
        if log: log.close()
        if ser:
            try:
                if tty_locked: fcntl.ioctl(ser.fileno(), termios.TIOCNXCL)
            finally:
                ser.close()


if __name__ == '__main__':
    raise SystemExit(main())
