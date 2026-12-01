import json, math, os, subprocess, sys, time
name = sys.argv[1]; secs = sys.argv[2] if len(sys.argv) > 2 else "5"
d = os.path.expanduser("~/robot/exp"); os.makedirs(d, exist_ok=True); rec = f"{d}/{name}.jsonl"
RC = os.path.expanduser("~/robot/robotctl")
mon = subprocess.Popen(f"timeout {float(secs) + 4} {RC} --robot-socket /tmp/robotd.sock monitor --json --hz 50 > {rec}", shell=True)
time.sleep(1)
watched = subprocess.run(["python3", os.path.expanduser("~/robot/watch.py"), "enable", secs])
if watched.returncode:
    mon.terminate()
    mon.wait()
    print("policy watcher failed; test did not pass", file=sys.stderr)
    sys.exit(watched.returncode)
mon.wait()
home = [0,-0.0873,-0.4579,-0.0049,0.4530,0.3491,0.3491,0,0,0,0,0.0873,0.4579,0.0049,-0.4530]
P = [json.loads(l)["params"] for l in open(rec) if l.strip()]
seg = [p for p in P if p.get("policy") == "stand"]
if not seg: print("no stand frames; test did not pass"); sys.exit(1)
off = lambda p: max(abs(math.degrees(p["targets"][i] - home[i])) for i in range(15) if i != 9)
tilt = lambda p: math.degrees(math.acos(max(-1, min(1, -p["safety"]["gravity"][2]))))
o = [off(p) for p in seg]; t = [tilt(p) for p in seg]
jerk = sum(abs(math.degrees(b["targets"][i] - a["targets"][i])) for a, b in zip(seg, seg[1:]) for i in range(15) if i != 9) / max(1, len(seg) - 1)
falls = subprocess.run(f"grep -c 'falling — going limp' {os.path.expanduser('~/robot/robotd.log')}", shell=True, capture_output=True, text=True).stdout.strip()
print(f"[{name}] {len(seg)} stand frames | target off home: median {sorted(o)[len(o)//2]:.1f} deg, max {max(o):.1f} | "
      f"trunk tilt median {sorted(t)[len(t)//2]:.1f}, max {max(t):.1f} deg | target change per tick (sum over joints) {jerk:.1f} deg | falls detected {falls}")
