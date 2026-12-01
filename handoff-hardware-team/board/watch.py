import json, subprocess, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from rpc import call
import os
RC = os.path.expanduser("~/robot/robotctl")
SOCK = ["--robot-socket", "/tmp/robotd.sock"]
def find(o, key):
    if isinstance(o, dict):
        for k, v in o.items():
            if k == key: return v
            r = find(v, key)
            if r is not None: return r
    elif isinstance(o, list):
        for v in o:
            r = find(v, key)
            if r is not None: return r
def snap():
    h = json.loads(subprocess.run([RC, *SOCK, "health", "--json"], capture_output=True, text=True, timeout=5).stdout)
    return {k: find(h, k) for k in ("volts", "consecutive_errors", "achieved_hz", "consecutive_stale_blocks", "stale_blocks", "ticks", "max_c")}
def abort(why):
    print("ABORT:", why)
    try: print(call("robot.enable", {"on": False}))
    except Exception as e: print("enable off failed:", e)
    subprocess.run([RC, *SOCK, "robot", "relax", "--yes"], timeout=5)
    sys.exit(1)
def check(s):
    if s["volts"] is not None and s["volts"] < 6.0: abort(f"supply sagged to {s['volts']:.2f} V")
    if s["consecutive_errors"] and s["consecutive_errors"] > 10: abort(f"bus failing ({s['consecutive_errors']} consecutive)")
    if s["consecutive_stale_blocks"] and s["consecutive_stale_blocks"] > 25: abort(f"imu stale {s['consecutive_stale_blocks']} ticks running")
    if isinstance(s["max_c"], (int, float)) and s["max_c"] > 55: abort(f"a servo is at {s['max_c']} C (limit 55)")
def line(tag, s):
    f = lambda v, fmt: format(v, fmt) if isinstance(v, (int, float)) else "?"
    print(f"  {tag}: {f(s['volts'], '.2f')} V, bus errors {s['consecutive_errors']}, loop {f(s['achieved_hz'], '.1f')} Hz, "
          f"imu stale {s['stale_blocks']}/{s['ticks']}, motors {s['max_c']} C max", flush=True)
stage = sys.argv[1]
if stage == "init":
    print(subprocess.run([RC, *SOCK, "robot", "init"], capture_output=True, text=True).stdout.strip())
    for _ in range(8):
        time.sleep(0.4); s = snap(); line("holding home", s); check(s)
        if s["volts"] is None: abort("robotd has no bus readings (is the robot powered?)")
elif stage == "enable":
    print(call("robot.enable", {"on": True})["result"])
    t0 = time.time(); low = 99
    while time.time() - t0 < float(sys.argv[2] if len(sys.argv) > 2 else 8):
        time.sleep(0.5); s = snap(); low = min(low, s["volts"] or 99); check(s)
    line(f"policy ran {time.time() - t0:.0f} s, lowest supply {low:.2f} V", s)
    print("time up: policy off ->", call("robot.enable", {"on": False})["result"])
