#!/usr/bin/env python3
"""Record live joint min/max ranges from robotd monitor until the user presses q.

Angles from ``robot.state["joints"]`` are joint angles relative to the calibrated
MODEL ZERO / joint zero, not raw encoder counts and not HOME-relative deltas.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import termios
import tty


JOINT_NAMES = (
    "left_hip_yaw",
    "left_hip_roll",
    "left_hip_pitch",
    "left_knee",
    "left_ankle",
    "neck_pitch",
    "head_pitch",
    "head_yaw",
    "head_roll",
    "mouth",
    "right_hip_yaw",
    "right_hip_roll",
    "right_hip_pitch",
    "right_knee",
    "right_ankle",
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Track live joint min/max angles from robotd monitor until q is pressed."
    )
    parser.add_argument("--hz", type=float, default=15.0, help="Monitor sample rate.")
    parser.add_argument(
        "--robot-socket",
        default="/tmp/robotd.sock",
        help="Path to the robotd socket.",
    )
    parser.add_argument(
        "--robotctl",
        default=None,
        help="Path to robotctl. Defaults to ./robotctl next to this script if present.",
    )
    return parser.parse_args()


def robotctl_path(cli_value: str | None) -> str:
    if cli_value:
        return cli_value
    sibling = Path(__file__).resolve().with_name("robotctl")
    if sibling.exists():
        return str(sibling)
    return "robotctl"


def format_deg(rad: float) -> str:
    return f"{math.degrees(rad):7.2f}"


def render_table(current: list[float], mins: list[float], maxs: list[float]) -> str:
    lines = [
        "Move joints to their extremes, then press q to finish.",
        "Angles are relative to calibrated joint zero (MODEL ZERO).",
        "",
        f"{'joint':16s} {'cur0(deg)':>9s} {'min0(deg)':>9s} {'max0(deg)':>9s} {'span':>8s}",
    ]
    for name, cur, lo, hi in zip(JOINT_NAMES, current, mins, maxs):
        span = math.degrees(hi - lo)
        lines.append(
            f"{name:16s} {format_deg(cur)} {format_deg(lo)} {format_deg(hi)} {span:8.2f}"
        )
    return "\x1b[2J\x1b[H" + "\n".join(lines)


def final_report(mins: list[float], maxs: list[float]) -> str:
    lines = ["", "Final recorded ranges relative to calibrated joint zero:"]
    for name, lo, hi in zip(JOINT_NAMES, mins, maxs):
        lines.append(
            f"{name:16s} {math.degrees(lo):7.2f}° .. {math.degrees(hi):7.2f}°"
            f"   (span {math.degrees(hi - lo):6.2f}°)"
        )
    return "\n".join(lines)


def set_cbreak(fd: int) -> list[int]:
    old = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    return old


def restore_term(fd: int, old: list[int] | None) -> None:
    if old is not None:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def main() -> int:
    args = parse_args()
    hz_value = max(1, int(round(args.hz)))
    cmd = [
        robotctl_path(args.robotctl),
        "--robot-socket",
        args.robot_socket,
        "monitor",
        "--json",
        "--hz",
        str(hz_value),
    ]
    proc = subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        bufsize=1,
        preexec_fn=os.setsid,
    )
    fd = sys.stdin.fileno()
    old_term = set_cbreak(fd) if sys.stdin.isatty() else None
    mins: list[float] | None = None
    maxs: list[float] | None = None
    current: list[float] | None = None
    try:
        while True:
            if sys.stdin.isatty():
                ready, _, _ = select.select([fd], [], [], 0.05)
                if ready:
                    ch = os.read(fd, 1)
                    if ch in (b"q", b"Q"):
                        break

            ready_streams = [proc.stdout, proc.stderr]
            ready, _, _ = select.select(ready_streams, [], [], 0.2)
            if proc.stderr in ready:
                err = proc.stderr.readline()
                if err:
                    sys.stderr.write(err)
                    sys.stderr.flush()
            if proc.stdout not in ready:
                if proc.poll() is not None:
                    break
                continue
            line = proc.stdout.readline()
            if not line:
                if proc.poll() is not None:
                    break
                continue
            msg = json.loads(line)
            if msg.get("method") != "robot.state":
                continue
            joints = msg["params"]["joints"]
            if len(joints) != len(JOINT_NAMES):
                raise RuntimeError(f"unexpected joint count: {len(joints)}")
            current = [float(v) for v in joints]
            if mins is None:
                mins = current.copy()
                maxs = current.copy()
            else:
                mins = [min(a, b) for a, b in zip(mins, current)]
                maxs = [max(a, b) for a, b in zip(maxs, current)]
            sys.stdout.write(render_table(current, mins, maxs))
            sys.stdout.flush()
    finally:
        restore_term(fd, old_term)
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=2)
    if mins is None or maxs is None:
        stderr = ""
        if proc.stderr is not None:
            stderr = proc.stderr.read().strip()
        raise RuntimeError(stderr or "No robot.state frame received from robotd.")
    print(final_report(mins, maxs))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
