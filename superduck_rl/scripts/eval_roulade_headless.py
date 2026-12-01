"""Headless eval of a roulade checkpoint: post-roll standing stability.

Standing spawns only (mid-roll spawns disabled) so every episode is a full
roll from a standing start. After the roll-completion gate opens, measure the
trunk tilt / height / angular-rate trace that the user calls "unstable".
"""

import argparse
import math

import torch

from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls
from mjlab.utils.torch import configure_torch_backends
from mjlab_superduck.tasks.mdp import _roulade_state

TASK = "Mjlab-Roulade-Flat-SuperDuck"

GATE_LO = math.radians(260.0)
GATE_HI = math.radians(330.0)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("checkpoint")
    p.add_argument("--num-envs", type=int, default=256)
    p.add_argument("--episode-s", type=float, default=None)
    p.add_argument("--steps", type=int, default=0, help="extra steps past episode length")
    p.add_argument("--trace", type=int, default=0, help="dump per-step trace for first N envs")
    p.add_argument("--standing-prob", type=float, default=1.0)
    p.add_argument("--midroll-prob", type=float, default=0.0)
    p.add_argument("--midroll-min-deg", type=float, default=50.0)
    p.add_argument("--midroll-max-deg", type=float, default=340.0)
    args = p.parse_args()

    configure_torch_backends()
    device = "cuda:0" if torch.cuda.is_available() else "cpu"

    env_cfg = load_env_cfg(TASK, play=True)
    agent_cfg = load_rl_cfg(TASK)
    env_cfg.scene.num_envs = args.num_envs
    if args.episode_s is not None:
        env_cfg.episode_length_s = args.episode_s

    spawn = env_cfg.events["set_roulade_state"]
    spawn.params["standing_prob"] = args.standing_prob
    spawn.params["midroll_prob"] = args.midroll_prob
    spawn.params["midroll_pitch_min"] = math.radians(args.midroll_min_deg)
    spawn.params["midroll_pitch_max"] = math.radians(args.midroll_max_deg)
    # curriculum would re-impose the 50/50 spawn mix at step 0
    env_cfg.curriculum.pop("roulade_spawn_mix", None)
    # no early resets from a push / fall term
    env_cfg.terminations.pop("fell_over", None)

    env = ManagerBasedRlEnv(cfg=env_cfg, device=device, render_mode=None)
    env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)

    from dataclasses import asdict

    from mjlab.rl import MjlabOnPolicyRunner

    runner_cls = load_runner_cls(TASK) or MjlabOnPolicyRunner
    runner = runner_cls(env, asdict(agent_cfg), device=device)
    runner.load(args.checkpoint, load_cfg={"actor": True}, strict=True, map_location=device)
    policy = runner.get_inference_policy(device=device)

    base = env.unwrapped
    robot = base.scene["robot"]
    n = base.num_envs
    dt = base.step_dt
    max_steps = int(base.max_episode_length) + args.steps

    def measure():
        quat = robot.data.root_link_quat_w
        w, x, y, z = quat[:, 0], quat[:, 1], quat[:, 2], quat[:, 3]
        # world z-axis of the body frame (third column of R)
        upz = 1.0 - 2.0 * (x * x + y * y)
        tilt = torch.acos(torch.clamp(upz, -1.0, 1.0))
        height = robot.data.root_link_pos_w[:, 2]
        omega = robot.data.root_link_ang_vel_w.norm(dim=1)
        vel_xy = robot.data.root_link_lin_vel_w[:, :2].norm(dim=1)
        return tilt, height, omega, vel_xy

    def yaw_of():
        q = robot.data.root_link_quat_w
        return torch.atan2(2.0 * (q[:, 0] * q[:, 3] + q[:, 1] * q[:, 2]),
                           1.0 - 2.0 * (q[:, 2] ** 2 + q[:, 3] ** 2))

    # Per-env accumulators (reset at episode boundaries)
    rolled = torch.zeros(n, dtype=torch.bool, device=device)
    completed_step = torch.full((n,), -1, dtype=torch.long, device=device)
    t_sum = torch.zeros(n, device=device)
    t_sum_sq = torch.zeros(n, device=device)
    z_sum = torch.zeros(n, device=device)
    w_sum = torch.zeros(n, device=device)
    w_max = torch.zeros(n, device=device)
    tilt_max = torch.zeros(n, device=device)
    n_post = torch.zeros(n, device=device)
    v_sum = torch.zeros(n, device=device)
    final_tilt = torch.zeros(n, device=device)
    final_z = torch.zeros(n, device=device)
    peak_accum = torch.zeros(n, device=device)
    settled_step = torch.full((n,), -1, dtype=torch.long, device=device)
    fall_step = torch.full((n,), -1, dtype=torch.long, device=device)
    x0 = torch.zeros(n, device=device)
    y0 = torch.zeros(n, device=device)
    yaw0 = torch.zeros(n, device=device)
    fwd_min = torch.zeros(n, device=device)
    fwd_max = torch.zeros(n, device=device)
    fwd_final = torch.zeros(n, device=device)
    back_sum = torch.zeros(n, device=device)
    back_steps = torch.zeros(n, device=device)

    results = []  # completed episode dicts

    def close_episode(ids, step):
        for i in ids.tolist():
            if not rolled[i]:
                results.append({"rolled": False, "max_accum_deg": math.degrees(float(peak_accum[i])), "step": step})
                continue
            npst = max(int(n_post[i]), 1)
            results.append({
                "rolled": True,
                "max_accum_deg": math.degrees(float(peak_accum[i])),
                "complete_step": int(completed_step[i]),
                "complete_s": float(completed_step[i]) * dt,
                "post_time_s": float(npst) * dt,
                "tilt_mean_deg": math.degrees(float(t_sum[i] / npst)),
                "tilt_std_deg": math.degrees(float(torch.sqrt(torch.clamp(t_sum_sq[i] / npst - (t_sum[i] / npst) ** 2, min=0)))),
                "tilt_max_deg": math.degrees(float(tilt_max[i])),
                "final_tilt_deg": math.degrees(float(final_tilt[i])),
                "z_mean": float(z_sum[i] / npst),
                "final_z": float(final_z[i]),
                "omega_mean": float(w_sum[i] / npst),
                "omega_max": float(w_max[i]),
                "vel_xy_mean": float(v_sum[i] / npst),
                "settle_s": float(settled_step[i]) * dt if settled_step[i] >= 0 else float("nan"),
                "fall_after_settle": bool(fall_step[i] >= 0),
                "fall_s": float(fall_step[i]) * dt if fall_step[i] >= 0 else float("nan"),
                "fwd_final_cm": float(fwd_final[i]) * 100.0,
                "fwd_min_cm": float(fwd_min[i]) * 100.0,
                "fwd_max_cm": float(fwd_max[i]) * 100.0,
                "rewind_cm": float(fwd_max[i] - fwd_final[i]) * 100.0,
                "back_vel_mean": float(back_sum[i] / max(float(back_steps[i]), 1.0)),
            })
            rolled[i] = False
            completed_step[i] = -1
            t_sum[i] = t_sum_sq[i] = z_sum[i] = w_sum[i] = 0.0
            w_max[i] = tilt_max[i] = n_post[i] = v_sum[i] = 0.0
            final_tilt[i] = final_z[i] = 0.0
            peak_accum[i] = 0.0
            settled_step[i] = fall_step[i] = -1
            fwd_min[i] = fwd_max[i] = fwd_final[i] = back_sum[i] = back_steps[i] = 0.0

    obs, _ = env.reset()
    rews = torch.zeros(n, device=device)
    trace = []
    for step in range(max_steps + 5):
        tilt, height, omega, vel = measure()
        accum, max_accum, _ = _roulade_state(base)
        peak_accum = torch.maximum(peak_accum, max_accum)
        if args.trace:
            trace.append(torch.stack([
                tilt[: args.trace].rad2deg(), height[: args.trace] * 1e3,
                omega[: args.trace], max_accum[: args.trace].rad2deg(),
            ], dim=1).cpu().numpy())

        gate_open = max_accum >= GATE_LO
        newly = gate_open & ~rolled
        completed_step = torch.where(newly, torch.full_like(completed_step, step), completed_step)
        pos_w = robot.data.root_link_pos_w
        yaw_w = yaw_of()
        x0 = torch.where(newly, pos_w[:, 0], x0)
        y0 = torch.where(newly, pos_w[:, 1], y0)
        yaw0 = torch.where(newly, yaw_w, yaw0)
        rolled = rolled | gate_open

        post = rolled & (completed_step >= 0) & (step >= 0)
        # accumulate after the step at which the gate opened
        active = post & (step > completed_step)
        f = active.float()
        t_sum += tilt * f
        t_sum_sq += tilt * tilt * f
        z_sum += height * f
        w_sum += omega * f
        v_sum += vel * f
        w_max = torch.maximum(w_max, omega * f)
        tilt_max = torch.maximum(tilt_max, tilt * f)
        n_post += f
        final_tilt = torch.where(active, tilt, final_tilt)
        final_z = torch.where(active, height, final_z)
        just_settled = active & (settled_step < 0) & (tilt < math.radians(20.0)) & (height > 0.10)
        settled_step = torch.where(just_settled, torch.full_like(settled_step, step), settled_step)
        just_fell = active & (settled_step >= 0) & (fall_step < 0) & (
            (tilt > math.radians(45.0)) | (height < 0.07)
        )
        fall_step = torch.where(just_fell, torch.full_like(fall_step, step), fall_step)

        dfwd = torch.cos(yaw0) * (pos_w[:, 0] - x0) + torch.sin(yaw0) * (pos_w[:, 1] - y0)
        fwd_min = torch.where(active, torch.minimum(fwd_min, dfwd), fwd_min)
        fwd_max = torch.where(active, torch.maximum(fwd_max, dfwd), fwd_max)
        fwd_final = torch.where(active, dfwd, fwd_final)
        v_w = robot.data.root_link_lin_vel_w
        v_fwd = torch.cos(yaw0) * v_w[:, 0] + torch.sin(yaw0) * v_w[:, 1]
        standing = (tilt < math.radians(20.0)) & (height > 0.10)
        back = active & standing & (v_fwd < 0.0)
        back_sum += torch.where(back, -v_fwd, torch.zeros_like(v_fwd))
        back_steps += back.float()

        with torch.no_grad():
            actions = policy(obs)
        obs, reward, dones, extras = env.step(actions)

        done_ids = dones.nonzero(as_tuple=False).flatten()
        if len(done_ids) > 0:
            close_episode(done_ids, step)
        if step == max_steps or int(done_ids.numel()) == n:
            if int(done_ids.numel()) < n:
                close_episode(torch.arange(n, device=device), step)
            break

    env.close()

    def pct(xs, q):
        xs = sorted(xs)
        return xs[min(len(xs) - 1, max(0, int(q * (len(xs) - 1))))]

    rr = [r for r in results if r["rolled"]]
    nr = [r for r in results if not r["rolled"]]
    print("\n" + "=" * 78)
    print(f"checkpoint: {args.checkpoint}")
    print(f"episodes: {len(results)}  rolled: {len(rr)}  did-not-roll: {len(nr)}")
    print("=" * 78)
    if nr:
        print(f"NO-ROLL episodes: {len(nr)}  median max_accum="
              f"{pct([r['max_accum_deg'] for r in nr], 0.5):.0f} deg")
        for r in nr[:6]:
            print("   ", r)
    if rr:
        keys = [
            ("complete_s", "roll-complete time [s]", 1.0),
            ("post_time_s", "observed post-roll time [s]", 1.0),
            ("tilt_mean_deg", "post tilt mean [deg]", 1.0),
            ("tilt_std_deg", "post tilt std [deg]", 1.0),
            ("tilt_max_deg", "post tilt max [deg]", 1.0),
            ("final_tilt_deg", "END tilt [deg]", 1.0),
            ("z_mean", "post height mean [m]", 1e3),
            ("final_z", "END height [m]", 1e3),
            ("omega_mean", "post |w| mean [rad/s]", 1.0),
            ("omega_max", "post |w| max [rad/s]", 1.0),
            ("vel_xy_mean", "post |v_xy| mean [m/s]", 1.0),
            ("fwd_final_cm", "post fwd disp END [cm]", 1.0),
            ("fwd_max_cm", "post fwd disp peak [cm]", 1.0),
            ("rewind_cm", "rewind from peak [cm]", 1.0),
            ("back_vel_mean", "standing back-speed mean [m/s]", 1.0),
        ]
        print(f"{'metric':30s} {'mean':>9s} {'p10':>9s} {'median':>9s} {'p90':>9s}")
        for k, label, mult in keys:
            xs = [r[k] * mult for r in rr]
            m = sum(xs) / len(xs)
            print(f"{label:30s} {m:9.3f} {pct(xs,0.1):9.3f} {pct(xs,0.5):9.3f} {pct(xs,0.9):9.3f}")

        fell = [r for r in rr if r["final_tilt_deg"] > 45.0 or r["final_z"] < 0.07]
        leaned = [r for r in rr if r["final_tilt_deg"] > 20.0]
        shaky = [r for r in rr if r["omega_mean"] > 1.0]
        low = [r for r in rr if r["final_z"] < 0.10]
        ffs = [r for r in rr if r["fall_after_settle"]]
        st = sorted(r["settle_s"] for r in rr if not math.isnan(r["settle_s"]))
        print("\nOUTCOMES (post-roll):")
        print(f"  ended fallen-ish (tilt>45deg or z<7cm): {len(fell):4d}/{len(rr)} ({100*len(fell)/len(rr):.1f}%)")
        print(f"  ended leaning       (tilt>20deg)      : {len(leaned):4d}/{len(rr)} ({100*len(leaned)/len(rr):.1f}%)")
        print(f"  ended low           (z<10cm)          : {len(low):4d}/{len(rr)} ({100*len(low)/len(rr):.1f}%)")
        print(f"  wobbling            (post |w|>1rad/s) : {len(shaky):4d}/{len(rr)} ({100*len(shaky)/len(rr):.1f}%)")
        print(f"  settled then FELL                     : {len(ffs):4d}/{len(rr)} ({100*len(ffs)/len(rr):.1f}%)")
        if st:
            print(f"  reached 'settled' (tilt<20deg,z>10cm): {len(st):4d}/{len(rr)} "
                  f"(median at {st[len(st)//2]:.2f}s, p90 {st[int(0.9*(len(st)-1))]:.2f}s)")
        print(f"  clean (tilt<=20, z>=10cm)             : {len(rr)-len(leaned)-len(low):4d}/{len(rr)}")

        if args.trace:
            import numpy as np

            arr = np.stack(trace)  # [T, N, 4]
            np.savez("/tmp/roulade_trace.npz", trace=arr, dt=dt)
            print(f"\ntrace saved: /tmp/roulade_trace.npz  shape={arr.shape}  "
                  f"cols=[tilt_deg, z_mm, |w|, accum_deg]")


if __name__ == "__main__":
    main()
