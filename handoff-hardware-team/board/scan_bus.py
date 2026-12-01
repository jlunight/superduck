#!/usr/bin/env python3
"""Read-only Feetech bus check. Run only when robotd/workbench has released UART.

Usage: python3 scan_bus.py [port] [sync_rounds] [--timeout-ms 30] [--sync-timeout-ms 40]
The two positional arguments retain the handoff scan_bus.py command line.
"""
import argparse
import fcntl
import os
import select
import subprocess
import sys
import termios
import time
from collections import Counter
from statistics import median

SERVOS = tuple(range(10, 15)) + tuple(range(20, 25)) + tuple(range(30, 35))
IMU = 200


def packet(sid, instruction, params=b''):
    body = bytes((sid, len(params) + 2, instruction)) + params
    return b'\xff\xff' + body + bytes(((~sum(body)) & 255,))


def pop_reply(buf, expected, echo):
    """Return only a valid status packet with expected ID and payload length."""
    partial = None
    for at in range(len(buf)):
        if buf[at] != 255:
            continue
        if at + 3 >= len(buf):
            partial = at if partial is None else partial
            continue
        if buf[at + 1] != 255:
            continue
        sid, length = buf[at + 2:at + 4]
        if sid not in expected or length != expected[sid] + 2:
            continue
        end = at + length + 4
        if end > len(buf):
            partial = at if partial is None else partial
            continue
        raw = bytes(buf[at:end])
        if sum(raw[2:]) & 255 != 255 or raw == echo:
            continue
        del buf[:end]
        return sid, raw[4], raw[5:-1]
    if partial is None:
        buf.clear()
    elif partial:
        del buf[:partial]
    return None


def exchange(fd, request, expected, timeout):
    termios.tcflush(fd, termios.TCIFLUSH)
    if os.write(fd, request) != len(request):
        raise OSError('serial request was only partially written')
    deadline = time.monotonic() + timeout
    buf = bytearray()
    replies = {}
    while len(replies) < len(expected):
        while True:
            reply = pop_reply(buf, expected, request)
            if reply is None:
                break
            sid, error, data = reply
            replies[sid] = (error, data)
        if len(replies) == len(expected):
            break
        left = deadline - time.monotonic()
        if left <= 0:
            break
        ready, _, _ = select.select([fd], [], [], left)
        if ready:
            try:
                buf.extend(os.read(fd, 4096))
            except BlockingIOError:
                pass
    return replies


def open_port(path):
    real = os.path.realpath(path)
    users = subprocess.run(['fuser',real], capture_output=True, text=True)
    if users.returncode == 0:
        raise RuntimeError(f'{real} 正被其它进程占用：{users.stdout.strip()}；先断开工作台或停掉 robotd')
    if users.returncode != 1:
        raise RuntimeError('无法核实串口占用：'+users.stderr.strip())
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.ioctl(fd, termios.TIOCEXCL)
        attrs = termios.tcgetattr(fd)
        attrs[0] = attrs[1] = attrs[3] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[4] = attrs[5] = termios.B1000000
        attrs[6][termios.VMIN] = attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIOFLUSH)
        return fd
    except Exception:
        os.close(fd)
        raise


def checked_reply(fd, sid, instruction, params, length, timeout):
    reply = exchange(fd, packet(sid, instruction, params), {sid:length}, timeout).get(sid)
    return reply[1] if reply is not None and reply[0] == 0 else None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port', nargs='?', default='/dev/ttyS0')
    parser.add_argument('sync_rounds', nargs='?', type=int, default=300)
    parser.add_argument('--timeout-ms', type=float, default=30)
    parser.add_argument('--sync-timeout-ms', type=float, default=40)
    args = parser.parse_args(argv)
    if args.sync_rounds < 0 or not 1 <= args.timeout_ms <= 500 or not 1 <= args.sync_timeout_ms <= 1000:
        parser.error('sync_rounds must be >=0; timeouts must be positive')
    fd = open_port(args.port)
    try:
        print(f'{args.port} at 1 Mbps (exclusive; status packets checked, echo ignored)', flush=True)
        status = {}
        timeout = args.timeout_ms / 1000
        for sid in SERVOS + (IMU,):
            ping = checked_reply(fd, sid, 1, b'', 0, timeout) is not None
            model = checked_reply(fd, sid, 2, bytes((3, 2)), 2, timeout)
            position = checked_reply(fd, sid, 2, bytes((56, 2)), 2, timeout) if sid != IMU else None
            raw = int.from_bytes(position, 'little') if position is not None else None
            if raw is not None and not 0 <= raw <= 4095:
                raw = None
            status[sid] = (ping, model is not None, raw is not None)
            name = f'ID {sid:3d}: ping {"OK" if ping else "MISS"}, model '
            name += f'{int.from_bytes(model, "little")} ' if model is not None else '? '
            if sid != IMU:
                name += f'position {raw if raw is not None else "?"}'
            print(name, flush=True)
        print(f'position read {sum(status[i][2] for i in SERVOS)}/15; '
              f'ping {sum(status[i][0] for i in SERVOS)}/15; '
              f'IMU ping {"OK" if status[IMU][0] else "MISS"}', flush=True)
        if not args.sync_rounds:
            return
        expected = {sid:15 for sid in SERVOS}
        sync = packet(254, 0x82, bytes((56, 15)) + bytes(SERVOS))
        missing = Counter()
        times = []
        for _ in range(args.sync_rounds):
            start = time.monotonic()
            answers = exchange(fd, sync, expected, args.sync_timeout_ms / 1000)
            times.append((time.monotonic() - start) * 1000)
            for sid in SERVOS:
                if sid not in answers or answers[sid][0] != 0:
                    missing[sid] += 1
            time.sleep(.005)
        print(f'sync read x{args.sync_rounds} of 15 servos: '
              f'missing {sum(missing.values())}/{args.sync_rounds * 15}, '
              f'median {median(times):.1f} ms, max {max(times):.1f} ms')
        if missing:
            print('missing by ID: '+', '.join(f'{sid}:{missing[sid]}' for sid in SERVOS if missing[sid]))
    finally:
        os.close(fd)


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError) as exc:
        print('error:', exc, file=sys.stderr)
        raise SystemExit(2)
