import json, math, os, subprocess, sys, time
sys.path.insert(0, os.path.expanduser("~/robot"))
from rpc import call
import watch

RC = os.path.expanduser("~/robot/robotctl")
SOCK = "/tmp/robotd.sock"


def flag_bool(name):
    if name in sys.argv:
        sys.argv.remove(name)
        return True
    return False


def flag_val(name, default):
    if name in sys.argv:
        i = sys.argv.index(name)
        if i + 1 >= len(sys.argv):
            sys.exit(f"{name} 需要一个值")
        v = sys.argv[i + 1]
        del sys.argv[i:i + 2]
        return v
    return default


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# --hold：把航向误差闭环算进 vyaw（轮滑/行走都能用）。不加这个参数时行为与以前完全一致。
HOLD = flag_bool("--hold")
YAW_SIGN = int(flag_val("--yaw-sign", "1"))
HEADING = flag_val("--heading", None)
DEADBAND = float(flag_val("--deadband", "0.02"))
MAX_ERR = float(flag_val("--max-error", "0.5"))
HZ = float(flag_val("--hz", "50"))
# --then NAME：走完后接着触发一个配置好的 one-shot skill（如 crouch），等它跑完再停。
THEN = flag_val("--then", None)
THEN_TIMEOUT = float(flag_val("--then-wait", "15"))

vx = float(sys.argv[1]); secs = float(sys.argv[2])
vy = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
vyaw = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0


def fallen():
    out = subprocess.run(f"timeout 1 {RC} --robot-socket {SOCK} monitor --json --hz 10 | head -1",
                         shell=True, capture_output=True, text=True).stdout
    try:
        return json.loads(out)["params"]["safety"]["fallen"]
    except Exception:
        return None


def abort(why):
    print("ABORT:", why, flush=True)
    try: call("robot.stop", {})
    except Exception as e: print("stop failed:", e)
    watch.abort(why)


def open_state():
    from stand_walk import Client
    c = Client(SOCK, open(os.devnull, "w"))
    c.call("robot.subscribe", {"hz": max(50, int(HZ))})
    until = time.monotonic() + 2
    while c.state is None and time.monotonic() < until:
        c.poll()
    return c


def odom(c):
    o = c.sample().get("odom")
    if not isinstance(o, dict) or "yaw" not in o:
        raise RuntimeError("robot.state 没有 odom，这台 robotd 不能做航向闭环")
    return float(o["yaw"]), [float(v) for v in o["position"]]


def cross_track(pos, origin, heading):
    dx, dy = pos[0] - origin[0], pos[1] - origin[1]
    return -dx * math.sin(heading) + dy * math.cos(heading)


print("enable ->", call("robot.enable", {"on": True})["result"], flush=True)
time.sleep(1.0)

state = None
if HOLD:
    state = open_state()
    yaw0, pos0 = odom(state)
    target = yaw0 if HEADING is None else float(HEADING)
    period = 1.0 / HZ
    print(f"holding heading {target:+.3f} rad (yaw-sign {YAW_SIGN}, {HZ:.0f} Hz), "
          f"vx={vx} vy={vy} for {secs:.0f} s", flush=True)
else:
    print(f"walking vx={vx} vy={vy} vyaw={vyaw} for {secs:.0f} s", flush=True)
if THEN:
    print(f"then: {THEN}", flush=True)

t0 = time.time(); last_check = t0; last_print = t0; next_t = t0
max_cross = 0.0; errs = []
while time.time() - t0 < secs:
    now = time.time()
    if HOLD:
        state.poll(max(0.0, next_t - time.monotonic()))
        yaw, pos = odom(state)
        err = wrap(float(target) - yaw) * YAW_SIGN
        err = max(-MAX_ERR, min(MAX_ERR, err))
        if abs(err) < DEADBAND:
            err = 0.0
        state.call("robot.move", {"vx": vx, "vy": vy, "vyaw": err})
        cross = cross_track(pos, pos0, yaw0)
        max_cross = max(max_cross, abs(cross))
        errs.append(abs(math.degrees(wrap(float(target) - yaw))))
        next_t += period
        if next_t < now:
            next_t = now + period
        if now - last_print >= 1.0:
            last_print = now
            print(f"  yaw={math.degrees(yaw):+7.2f}° err={math.degrees(err):+6.2f}° "
                  f"cross={cross*100:+6.1f}cm", flush=True)
    else:
        call("robot.move", {"vx": vx, "vy": vy, "vyaw": vyaw})
        time.sleep(0.1)

    if time.time() - last_check > 0.5:
        last_check = time.time()
        s = watch.snap()
        watch.check(s)
        if fallen():
            abort("robotd reports a fall")

if HOLD:
    yaw, pos = odom(state)
    rms = math.sqrt(sum(e * e for e in errs) / len(errs)) if errs else 0.0
    print(f"heading: 终末偏航={math.degrees(wrap(float(target)-yaw)):+.1f}° "
          f"最大|误差|={max(errs) if errs else 0:.1f}° RMS={rms:.1f}° "
          f"最大横向={max_cross*100:.1f}cm", flush=True)

if THEN:
    st = state or open_state()
    started = True
    try:
        # Client.call 会在 accepted=false 时抛错；rpc.call 不会，拒绝会被静默吞掉。
        st.call("robot.do", {"skill": THEN})
    except Exception as e:
        print(f"skill {THEN} 被拒绝: {e}", flush=True)
        started = False
    seen = False
    deadline = time.time() + THEN_TIMEOUT
    while started and time.time() < deadline:
        st.call("robot.move", {"vx": 0.0, "vy": 0.0, "vyaw": 0.0})
        p = st.sample().get("policy")
        if p == THEN:
            seen = True
        elif seen:
            break
        time.sleep(0.05)
    if started:
        print(f"skill {THEN}: {'完成' if seen else '未观察到运行（超时）'}", flush=True)

print("stop ->", call("robot.stop", {}).get("result"), flush=True)
time.sleep(2.0)
s = watch.snap(); watch.check(s); watch.line("after walk", s)
if THEN:
    print("留在 stand 策略上保持平衡（不关策略，关掉会回到 HOME 硬撑/摔倒）", flush=True)
else:
    print("policy off ->", call("robot.enable", {"on": False})["result"], flush=True)
