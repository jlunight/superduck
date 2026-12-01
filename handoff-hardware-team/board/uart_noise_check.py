#!/usr/bin/env python3
"""只读 Feetech 总线抓包：区分有效应答、回显、杂字节和未应答。仅发送 READ/SYNC_READ。"""
import argparse
from collections import Counter
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import select
import subprocess
import sys
import termios
import time


def packet(sid, instruction, params):
    body = bytes((sid, len(params) + 2, instruction)) + params
    return b'\xff\xff' + body + bytes((~sum(body) & 255,))


def parse_ids(value):
    ids = []
    for item in value.split(','):
        ends = item.strip().split('-')
        if len(ends) == 1:
            ids.append(int(ends[0]))
        elif len(ends) == 2:
            first, last = map(int, ends)
            if first > last:
                raise ValueError('ID 范围起点不能大于终点')
            ids.extend(range(first, last + 1))
        else:
            raise ValueError('ID 示例：10,12,20 或 10-14,20-24')
    if not ids or any(i < 0 or i > 253 for i in ids):
        raise ValueError('ID 必须在 0..253')
    return sorted(set(ids))


def analyze(raw, tx, expected):
    """Never discard input. Every byte belongs to a frame, echo, noise or incomplete tail."""
    frames, echoes, noise, incomplete = [], [], [], []
    i = 0
    while i < len(raw):
        if tx and raw.startswith(tx, i):
            echoes.append({'offset': i, 'hex': tx.hex(' ')})
            i += len(tx)
            continue
        if raw[i:i+2] == b'\xff\xff' and i + 4 <= len(raw):
            sid, length = raw[i+2:i+4]
            end = i + length + 4
            if sid <= 253 and length >= 2 and end <= len(raw):
                frame = raw[i:end]
                if sum(frame[2:]) & 255 == 255:
                    frames.append({'offset': i, 'id': sid, 'status': frame[4],
                                   'expected': sid in expected and len(frame)-6 == expected[sid],
                                   'data_hex': frame[5:-1].hex(' '), 'hex': frame.hex(' ')})
                    i = end
                    continue
        # Keep scanning byte by byte: a corrupt length must not hide a valid nested frame.
        noise.append(i)
        i += 1
    # A plausible incomplete suffix is not proof of noise; retain it separately.
    noise_set = set(noise)
    for start in noise:
        tail = raw[start:]
        if not all(j in noise_set for j in range(start, len(raw))):
            continue
        plausible = tail == b'\xff' or tail == b'\xff\xff'
        if len(tail) >= 3 and tail[:2] == b'\xff\xff' and tail[2] in expected:
            plausible = len(tail) == 3 or (tail[3] == expected[tail[2]] + 2 and len(tail) < tail[3] + 4)
        if plausible:
            incomplete = list(range(start, len(raw)))
            noise = [j for j in noise if j < start]
            break
    replies = {f['id']: f for f in frames if f['expected']}
    valid = [f for f in frames if f['expected']]
    return {'replies': replies, 'missing': sorted(set(expected) - set(replies)),
            'status_errors': {sid: f['status'] for sid, f in replies.items() if f['status']},
            'frames': frames, 'echoes': echoes, 'echo_bytes': sum(len(e['hex'].split()) for e in echoes),
            'unexpected_frames': sum(not f['expected'] for f in frames),
            'duplicates': len(valid) - len(replies),
            'noise_bytes': len(noise), 'noise_offsets': noise,
            'noise_hex': bytes(raw[j] for j in noise).hex(' '),
            'incomplete_bytes': len(incomplete),
            'incomplete_hex': bytes(raw[j] for j in incomplete).hex(' ')}


def open_port(path):
    real = os.path.realpath(path)
    users = subprocess.run(['fuser', real], capture_output=True, text=True)
    if users.returncode == 0:
        raise RuntimeError(f'{real} 被进程 {users.stdout.strip()} 占用。先停用 robotd，并断开网页串口。')
    if users.returncode != 1:
        raise RuntimeError('无法确认串口占用：' + users.stderr.strip())
    fd = os.open(real, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.ioctl(fd, termios.TIOCEXCL)
        old = termios.tcgetattr(fd)
        attrs = termios.tcgetattr(fd)
        attrs[0] = attrs[1] = attrs[3] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[4] = attrs[5] = termios.B1000000
        attrs[6][termios.VMIN] = attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        return fd, old
    except BaseException:
        os.close(fd)
        raise


def drain(fd):
    data = bytearray()
    while len(data) < 65536:
        try:
            block = os.read(fd, 4096)
        except BlockingIOError:
            break
        if not block:
            break
        data.extend(block)
    return bytes(data)


def capture(fd, tx, expected, timeout, settle):
    # Record pre-request bytes too, rather than silently flushing evidence.
    before = drain(fd)
    start = time.monotonic()
    if os.write(fd, tx) != len(tx):
        raise RuntimeError('串口指令未完整写出')
    deadline = start + timeout
    raw = bytearray()
    chunks = []
    complete = False
    while time.monotonic() < deadline and len(raw) < 65536:
        ready, _, _ = select.select([fd], [], [], max(0, deadline-time.monotonic()))
        if not ready:
            break
        try:
            data = os.read(fd, 4096)
        except BlockingIOError:
            continue
        if not data:
            break
        raw.extend(data)
        chunks.append({'ms': round((time.monotonic()-start)*1000, 3), 'hex': data.hex(' ')})
        result = analyze(raw, tx, expected)
        if not complete and not result['missing']:
            complete = True
            deadline = min(deadline, time.monotonic() + settle)
    result = analyze(raw, tx, expected)
    result.update({'timestamp': datetime.now().isoformat(timespec='milliseconds'),
                   'tx_hex': tx.hex(' '), 'rx_hex': raw.hex(' '), 'chunks': chunks,
                   'pre_rx_hex': before.hex(' '), 'pre_rx_bytes': len(before),
                   'duration_ms': round((time.monotonic()-start)*1000, 3)})
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', default='/dev/ttyS0')
    p.add_argument('--ids', '--id', default='10-14,20-24,30-34', help='剩余舵机 ID，如 10,12 或 10-14')
    p.add_argument('--mode', choices=('sync', 'single'), default='sync', help='sync=广播同步读；single=逐个单读')
    p.add_argument('--hz', type=float, default=5, help='每秒扫描轮数，默认5')
    p.add_argument('--seconds', type=float, default=0, help='0=持续到Ctrl+C')
    p.add_argument('--timeout-ms', type=float, default=40)
    p.add_argument('--settle-ms', type=float, default=2, help='全部应答后继续收包的时间')
    p.add_argument('--address', type=int, default=56, help='默认56=反馈块；型号使用3')
    p.add_argument('--length', type=int, default=15, help='默认15字节；型号使用2')
    p.add_argument('--log', type=Path)
    a = p.parse_args()
    try:
        ids = parse_ids(a.ids)
    except ValueError as e:
        p.error(str(e))
    if not 0 < a.hz <= 100 or a.seconds < 0 or not 1 <= a.timeout_ms <= 1000 or not 0 <= a.settle_ms <= a.timeout_ms:
        p.error('hz需在0..100，seconds>=0，timeout需1..1000ms，settle不能超过timeout')
    if not 0 <= a.address <= 255 or not 1 <= a.length <= 249 or a.address + a.length > 256:
        p.error('寄存器地址/长度超出范围')
    if a.mode == 'sync' and len(ids) > 251:
        p.error('单次同步读取最多251个ID')
    log_path = a.log or Path(__file__).resolve().with_name('uart-noise-' + datetime.now().strftime('%Y%m%d-%H%M%S') + '.jsonl')
    # Exclusive creation avoids overwriting another diagnostic run.
    with log_path.open('x', encoding='utf-8', buffering=1) as log:
        fd, old = open_port(a.port)
        totals = Counter()
        absent = Counter()
        start = time.monotonic()
        rounds = 0
        log.write(json.dumps({'type': 'metadata', 'version': 1, 'args': {**vars(a), 'log': str(log_path)}, 'ids': ids}, ensure_ascii=False)+'\n')
        print(f'只读抓包 {a.port} | 1Mbps | {a.mode} | ID {ids} | 目标 {a.hz:g} 轮/秒', flush=True)
        print(f'日志：{log_path}\n只发送读取指令，不改变舵机位置、力矩或参数。Ctrl+C结束。', flush=True)
        try:
            while not a.seconds or time.monotonic()-start < a.seconds:
                round_start = time.monotonic()
                rounds += 1
                groups = [ids] if a.mode == 'sync' else [[sid] for sid in ids]
                current = Counter()
                missing = []
                statuses = {}
                for group in groups:
                    expected = {sid: a.length for sid in group}
                    tx = packet(254, 0x82, bytes((a.address, a.length)) + bytes(group)) if a.mode == 'sync' else packet(group[0], 2, bytes((a.address, a.length)))
                    r = capture(fd, tx, expected, a.timeout_ms/1000, a.settle_ms/1000)
                    log.write(json.dumps({'type': 'transaction', 'round': rounds, **r}, ensure_ascii=False)+'\n')
                    current['answers'] += len(r['replies'])
                    for name in ('noise_bytes', 'echo_bytes', 'incomplete_bytes', 'pre_rx_bytes', 'unexpected_frames', 'duplicates'):
                        current[name] += r[name]
                    missing.extend(r['missing'])
                    statuses.update(r['status_errors'])
                    if r['noise_bytes'] or r['echo_bytes'] or r['incomplete_bytes'] or r['pre_rx_bytes'] or r['unexpected_frames']:
                        totals['unusual_transactions'] += 1
                        print(f"  RX异常：杂/损坏={r['noise_hex'] or '-'} | 回显={len(r['echoes'])}包 | 不完整尾部={r['incomplete_hex'] or '-'} | 发送前残留={r['pre_rx_bytes']}字节", flush=True)
                totals.update(current)
                absent.update(missing)
                elapsed = time.monotonic()-start
                print(f'{datetime.now():%H:%M:%S} 第{rounds}轮 应答{current["answers"]}/{len(ids)} | 杂/损坏{current["noise_bytes"]}B(累计{totals["noise_bytes"]}) | 回显{current["echo_bytes"]}B | 尾部未完整{current["incomplete_bytes"]}B | 非预期包{current["unexpected_frames"]}/重复{current["duplicates"]} | 未答{missing or "无"} | 状态错误{statuses or "无"} | 扫描{(time.monotonic()-round_start)*1000:.1f}ms', flush=True)
                remaining = 1/a.hz - (time.monotonic()-round_start)
                if a.seconds:
                    remaining = min(remaining, a.seconds-(time.monotonic()-start))
                if remaining > 0:
                    time.sleep(remaining)
        except KeyboardInterrupt:
            pass
        finally:
            termios.tcsetattr(fd, termios.TCSANOW, old)
            os.close(fd)
            elapsed = time.monotonic()-start
            summary = {'type': 'summary', 'rounds': rounds, 'elapsed_seconds': round(elapsed, 3), 'actual_hz': round(rounds/max(elapsed, .001), 2), 'totals': dict(totals), 'missing_by_id': dict(absent)}
            log.write(json.dumps(summary, ensure_ascii=False)+'\n')
            print(f'结束：{rounds}轮，实测{summary["actual_hz"]}轮/秒，杂/损坏累计{totals["noise_bytes"]}字节，回显{totals["echo_bytes"]}字节；未答统计{dict(absent)}。')
            print('杂/损坏=未匹配完整校验正确帧的字节；仅凭本脚本不能判断是电气毛刺还是收发切换。')
            print(f'完整原始收发记录：{log_path}')


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError) as e:
        print('错误：'+str(e), file=sys.stderr)
        raise SystemExit(2)
