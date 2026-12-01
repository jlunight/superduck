#!/usr/bin/env python3
"""Run `robot do roulade` on the real robot while streaming robotd state to disk.

The stream is `robotctl monitor --json --hz 200` (full 50 Hz) redirected straight
into stream.jsonl, while a separate fd fsyncs that inode every 200 ms — so a
power cut loses at most ~0.2 s.  The directory is plain SFTP-pullable and does
not need this process again.

  python3 roulade_capture.py                  # 2 s pre-roll, 10 s after trigger
  python3 roulade_capture.py --dry-run        # record only, never trigger
  python3 roulade_capture.py --no-relax       # leave the joints powered
  python3 roulade_capture.py --poweroff       # after relax, sudo -n poweroff
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

HOME = Path.home()
ROBOT = HOME / "robot"
CTL = [str(ROBOT / "robotctl"), "--robot-socket", "/tmp/robotd.sock"]
EXP = ROBOT / "exp"

_stop = threading.Event()
_relaxed = threading.Event()
_proc = None


def ctl(*args, timeout=25):
    try:
        r = subprocess.run(CTL + list(args), capture_output=True, text=True, timeout=timeout)
        return r.returncode, r.stdout.strip(), r.stderr.strip()
    except subprocess.TimeoutExpired:
        return -1, "", "timeout"
    except Exception as e:  # noqa: BLE001
        return -1, "", repr(e)


def relax(reason):
    if _relaxed.is_set():
        return
    _relaxed.set()
    rc, out, err = ctl("robot", "relax", "--yes")
    print(f"[capture] relax ({reason}) rc={rc} {out} {err}", flush=True)


def durabilize(path: Path, stop: threading.Event):
    fd = os.open(str(path), os.O_RDONLY)
    try:
        while not stop.wait(0.2):
            try:
                os.fsync(fd)
            except OSError:
                pass
        os.fsync(fd)
    finally:
        os.close(fd)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir-root", default=str(EXP))
    ap.add_argument("--pre", type=float, default=2.0)
    ap.add_argument("--after", type=float, default=10.0)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--no-relax", action="store_true")
    ap.add_argument("--poweroff", action="store_true")
    args = ap.parse_args()
    global _proc

    ts = time.strftime("%Y%m%d-%H%M%S")
    out = Path(args.dir_root) / f"roulade-live-{ts}"
    out.mkdir(parents=True, exist_ok=False)
    fd_dir = os.open(str(out.parent), os.O_RDONLY)
    os.fsync(fd_dir)
    os.close(fd_dir)

    hud = {}
    for name, cmd in (("health_before", ("health",)),
                      ("policy_list", ("policy", "list")),
                      ("version", ("version",))):
        rc, o, e = ctl(*cmd)
        (out / f"{name}.txt").write_text(o + ("\n[stderr]\n" + e if e else "") + f"\n[rc={rc}]\n")
        hud[name] = o
        print(f"[capture] {name} rc={rc}", flush=True)

    stream = out / "stream.jsonl"
    errf = (out / "monitor.err").open("ab", buffering=0)
    fh = stream.open("ab", buffering=0)
    _proc = subprocess.Popen(CTL + ["monitor", "--json", "--hz", "200"],
                             stdout=fh, stderr=errf)
    stop_dur = threading.Event()
    th_dur = threading.Thread(target=durabilize, args=(stream, stop_dur), daemon=True)
    th_dur.start()
    print(f"[capture] monitor pid={_proc.pid} -> {stream}", flush=True)

    time.sleep(args.pre)
    size0 = stream.stat().st_size
    print(f"[capture] pre-roll bytes={size0}", flush=True)

    trig = None
    if not args.dry_run:
        rc, o, e = ctl("robot", "do", "roulade", timeout=30)
        trig = time.time()
        (out / "trigger.txt").write_text(
            f"cmd: robot do roulade\nrc={rc}\nstdout:\n{o}\nstderr:\n{e}\n")
        print(f"[capture] triggered rc={rc} {o} {e}", flush=True)
    time.sleep(args.after)

    _stop.set()
    _proc.terminate()
    try:
        _proc.wait(timeout=3)
    except subprocess.TimeoutExpired:
        _proc.kill()
    fh.close()
    errf.close()
    stop_dur.set()
    th_dur.join(timeout=3)

    if not args.no_relax:
        relax("end of capture")

    rc, o, e = ctl("health")
    (out / "health_after.txt").write_text(o + ("\n[stderr]\n" + e if e else "") + f"\n[rc={rc}]\n")

    n = 0
    with stream.open() as f:
        for line in f:
            if line.startswith("{"):
                n += 1
    meta = {"start": trig or time.time(), "end": time.time(), "dir": str(out),
            "pre": args.pre, "after": args.after, "frames": n,
            "policy_list": hud.get("policy_list", ""),
            "health_before": hud.get("health_before", ""),
            "health_after": o, "relaxed": not args.no_relax}
    mp = out / "meta.json"
    with mp.open("w") as f:
        json.dump(meta, f, indent=1)
        f.write("\n")
        f.flush()
        os.fsync(f.fileno())
    (out / "DONE").write_text("ok\n")
    fdd = os.open(str(out), os.O_RDONLY)
    os.fsync(fdd)
    os.close(fdd)
    print(f"[capture] done: {n} frames in {out}", flush=True)

    if args.poweroff:
        time.sleep(1.0)
        print("[capture] poweroff", flush=True)
        subprocess.run(["sudo", "-n", "poweroff"], check=False)


if __name__ == "__main__":
    def _sig(_s, _f):
        _stop.set()
        if _proc:
            _proc.terminate()
        relax("signal")

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)
    main()
