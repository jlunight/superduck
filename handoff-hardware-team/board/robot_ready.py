#!/usr/bin/env python3
"""Wait for real control-loop readiness; receiving an init command is not completion."""
import argparse
import json
from pathlib import Path
import re
import socket
import sys
import time


def health(path, timeout=1.0):
    with socket.socket(socket.AF_UNIX) as s:
        s.settimeout(timeout)
        s.connect(path)
        s.sendall(b'{"jsonrpc":"2.0","id":1,"method":"robot.health","params":{}}\n')
        buf = b''
        while len(buf) < 1024*1024:
            block = s.recv(65536)
            if not block:
                raise RuntimeError('robotd closed the health connection')
            buf += block
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                msg = json.loads(line)
                if msg.get('id') == 1:
                    if 'error' in msg:
                        raise RuntimeError(str(msg['error']))
                    return msg['result']
        raise RuntimeError('oversized robot.health reply')


def readiness(h, require_imu=False):
    bus = h.get('bus') or {}
    loop = h.get('control_loop') or {}
    imu = h.get('imu') or {}
    if not h.get('healthy'):
        return h.get('reason') or 'robotd reports unhealthy'
    if bus.get('startup_failures', 0):
        return 'motor bus startup is still failing'
    if bus.get('consecutive_errors', 0):
        return f"motor bus read errors: {bus['consecutive_errors']}"
    if not loop.get('ticks') or loop.get('last_tick_age_ms', 999999) > 500:
        return 'no recent control-loop samples'
    if require_imu and (not imu.get('ready') or imu.get('consecutive_stale_blocks', 999999) >= 25):
        return 'IMU is not ready or its samples are stale'
    return None


def log_text(path, offset=0):
    try:
        with path.open('rb') as f:
            f.seek(offset)
            return re.sub(r'\x1b\[[0-9;]*m', '', f.read().decode('utf-8', 'replace'))
    except FileNotFoundError:
        return ''


def wait_ready(sock, stage, log, offset, timeout):
    deadline = time.monotonic()+timeout
    streak = 0
    last_tick = None
    reason = 'waiting for robotd socket'
    while time.monotonic() < deadline:
        try:
            h = health(sock, min(1, max(.01, deadline-time.monotonic())))
            reason = readiness(h, require_imu=stage == 'home')
            ticks = (h.get('control_loop') or {}).get('ticks')
            if reason is None and ticks == last_tick:
                reason = 'control-loop tick counter is not advancing'
            last_tick = ticks
            if reason is None and stage == 'home':
                text = log_text(log, offset)
                # Only this init's fresh log region counts, never a previous home marker.
                marker = text.rfind('at the home pose;')
                if marker < 0:
                    reason = 'init accepted but HOME ramp has not completed'
                elif any(x in text[marker:] for x in ('going limp', 'torque off', 'control loop stopped')):
                    reason = 'robot stopped holding HOME after the ramp'
            streak = streak+1 if reason is None else 0
            if streak >= 3:
                print('bus ready' if stage == 'bus' else 'home reached; bus and IMU ready', flush=True)
                return True
        except (OSError, ValueError, KeyError, RuntimeError) as e:
            reason = str(e)
            streak = 0
        time.sleep(min(.15, max(0, deadline-time.monotonic())))
    print(f'{stage.upper()} FAILED: {reason}', file=sys.stderr)
    lines = log_text(log).splitlines()
    important = [line for line in lines if any(s in line.lower() for s in ('error', 'failed', 'cannot', 'checksum', 'parsing', 'torque', 'waiting', 'imu'))]
    print('\n'.join((important or lines)[-12:]), file=sys.stderr)
    print(f'Full log: {log}', file=sys.stderr)
    return False


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('stage', choices=('bus', 'home'))
    p.add_argument('--socket', default='/tmp/robotd.sock')
    p.add_argument('--log', type=Path, default=Path('robotd.log'))
    p.add_argument('--offset', type=int, default=0)
    p.add_argument('--timeout', type=float, default=20)
    a = p.parse_args()
    if a.timeout <= 0 or a.offset < 0:
        p.error('timeout must be positive and offset non-negative')
    return 0 if wait_ready(a.socket, a.stage, a.log, a.offset, a.timeout) else 1


if __name__ == '__main__':
    sys.exit(main())
