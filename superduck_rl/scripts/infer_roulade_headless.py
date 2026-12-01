"""Headless replay of the deployment rehearsal (scripts/infer_policy.py path).

Same model (scene.xml = robot_groundcontact.xml), same BAM M6 actuator, same
50 Hz obs/action loop as `uv run scripts/infer_policy.py --roulade ...`, but
no viewer and no keyboard: the roulade policy is triggered at t=0 and then
holds control for the whole episode (the deployment loop hands back to the
standing policy at 2 s; here we watch the roulade policy alone so the
post-roll standing segment can be measured).
"""

import argparse
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))

import infer_policy as ip  # noqa: E402


def tilt_deg(q):
    w, x, y, z = q
    upz = 1.0 - 2.0 * (x * x + y * y)
    return math.degrees(math.acos(max(-1.0, min(1.0, upz))))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("onnx")
    p.add_argument("--scene", default=str(ROOT / "src/mjlab_superduck/robot/superduck/scene.xml"))
    p.add_argument("--duration", type=float, default=6.0)
    p.add_argument("--kp-fw", type=float, default=ip.BAM_KP_FW)
    p.add_argument("--vin", type=float, default=7.4)
    p.add_argument("--trigger-at", type=float, default=0.0)
    p.add_argument("--repeat", type=int, default=1,
                   help="press R this many times in one run (roll, stand, roll again...)")
    p.add_argument("--gap", type=float, default=2.0,
                   help="seconds of walking/standing between two rolls")
    p.add_argument("--standing", default=None,
                   help="standing policy ONNX: hold it before the roll and after the 2 s handback")
    p.add_argument("--seeds", type=int, default=1)
    p.add_argument("--delay", type=int, nargs="*", default=None,
                   help="actuator action delay, same as infer_policy --delay")
    p.add_argument("--raw-accelerometer", action="store_true")
    p.add_argument("--base", default=None, help="walking policy ONNX used before/after the roll")
    p.add_argument("--cmd-vx", type=float, default=0.0, help="forward command before pressing R")
    p.add_argument("--init-seed", type=int, default=0)
    p.add_argument("--nudge", type=float, default=0.0,
                   help="rad of N(0, sigma) on the initial joint pose + 1 deg base tilt")
    args = p.parse_args()

    bam_model = ip.load_bam_model(args.kp_fw, args.vin, None)
    model, data, bam_ctrl, _names = ip.load_mujoco_with_bam(
        args.scene, bam_model, 0.005, 0.1, ip.BAM_VIN_MIN
    )

    dmin, dmax = 0, 0
    if args.delay is not None:
        if len(args.delay) == 0:
            dmin, dmax = 1, 2
        elif len(args.delay) == 1:
            dmin = dmax = args.delay[0]
        else:
            dmin, dmax = args.delay[0], args.delay[1]

    policy = ip.PolicyInference(
        model, data,
        # In deployment the robot stands under the walk/stand policy, presses R,
        # runs the roulade policy for 2 s, then hands back to that same policy.
        walking_onnx_path=args.base or args.standing or args.onnx,
        standing_onnx_path=args.standing,
        bam_ctrl=bam_ctrl,
        use_projected_gravity=not args.raw_accelerometer,
        new_cmd_obs=True,
        roulade_onnx_path=args.onnx,
        roulade_duration=2.0,
        delay_min_lag=dmin, delay_max_lag=dmax,
    )

    fid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "trunk_base_freejoint")
    qpos_adr = model.jnt_qposadr[fid]

    decimation = 4
    control_dt = decimation * model.opt.timestep
    total_t = max(
        args.duration,
        args.trigger_at + args.repeat * (2.0 + args.gap) + 2.0,
    )
    n_steps = int(round(total_t / control_dt))

    for seed in range(args.seeds):
        np.random.seed(args.init_seed + seed)
        mujoco.mj_resetData(model, data)
        data.qpos[qpos_adr + 0] = 0.0
        data.qpos[qpos_adr + 1] = 0.0
        data.qpos[qpos_adr + 2] = 0.125
        data.qpos[qpos_adr + 3:qpos_adr + 7] = [1, 0, 0, 0]
        for i, qi in enumerate(policy.joint_qpos_indices):
            data.qpos[qi] = policy.default_pose[i] + np.random.normal(0.0, args.nudge)
        if args.nudge:
            ang = np.radians(1.0) * np.random.uniform(-1, 1, 2)
            data.qpos[qpos_adr + 3:qpos_adr + 7] = [
                np.cos(ang[0] / 2), 0.0, np.sin(ang[0] / 2), 0.0]
        bam_ctrl.reset(data.qpos)
        bam_ctrl.model.actuator.q_target_smooth = bam_ctrl.q_target.copy()
        policy.set_position_targets(policy.default_pose)
        policy.behavior_mode = None
        policy.last_action[:] = 0.0
        if args.cmd_vx:
            policy.set_vel_cmd(args.cmd_vx, 0.0, 0.0)
        mujoco.mj_forward(model, data)

        rows = []
        trig_times = [
            args.trigger_at + k * (2.0 + args.gap) for k in range(args.repeat)
        ]
        next_trig = 0
        for k in range(n_steps):
            t = k * control_dt
            policy.update_behavior(control_dt)
            if next_trig < len(trig_times) and t >= trig_times[next_trig] - 1e-9:
                policy.trigger_behavior("roulade")
                next_trig += 1

            action = policy.infer()
            policy.apply_action(action)

            for _ in range(decimation):
                bam_ctrl.update()
                mujoco.mj_step(model, data)

            pos = data.qpos[qpos_adr:qpos_adr + 3]
            quat = data.qpos[qpos_adr + 3:qpos_adr + 7]
            om = float(np.linalg.norm(data.qvel[model.jnt_dofadr[fid] + 3:
                                               model.jnt_dofadr[fid] + 6]))
            rows.append((t, tilt_deg(quat), pos[2], om, float(pos[0]), float(pos[1])))

        arr = np.array(rows)
        print(f"\n--- seed {seed}: {args.onnx} ---")
        print(f"{'t[s]':>5} {'tilt[deg]':>10} {'z[mm]':>8} {'|w|':>7} {'x[mm]':>8} {'y[mm]':>8}")
        for r in arr[:: max(1, int(0.25 / control_dt))]:
            print(f"{r[0]:5.2f} {r[1]:10.1f} {r[2]*1e3:8.1f} {r[3]:7.2f} {r[4]*1e3:8.1f} {r[5]*1e3:8.1f}")

        if len(trig_times) > 1:
            print(f"\nper-trigger summary ({len(trig_times)} presses of R, gap {args.gap:.1f}s):")
            for k, tk in enumerate(trig_times):
                w = arr[(arr[:, 0] >= tk - 1e-9) & (arr[:, 0] < tk + 2.0)]
                if len(w) == 0:
                    continue
                print(
                    f"  R#{k + 1} @ {tk:5.2f}s: max tilt {w[:, 1].max():6.1f} deg  "
                    f"end tilt {w[-1, 1]:5.1f}  z {w[-1, 2] * 1e3:6.1f} mm  "
                    f"move ({w[-1, 4] * 1e3 - w[0, 4] * 1e3:+6.1f},"
                    f"{w[-1, 5] * 1e3 - w[0, 5] * 1e3:+6.1f}) mm"
                )

        # post-roll window: after first time tilt returns below 25deg after
        # having exceeded 70deg (i.e. after the roll)
        rolled = np.where(arr[:, 1] > 70.0)[0]
        if len(rolled):
            after = rolled[-1]
            tail = arr[after:]
            print(f"\nroll detected: first >70deg at t={arr[rolled[0],0]:.2f}s, "
                  f"last >70deg at t={arr[after,0]:.2f}s")
            print(f"post segment ({len(tail)} steps, {len(tail)*control_dt:.2f}s): "
                  f"tilt mean {tail[:,1].mean():.1f} max {tail[:,1].max():.1f} deg; "
                  f"z mean {tail[:,2].mean()*1e3:.1f} min {tail[:,2].min()*1e3:.1f} mm; "
                  f"|w| mean {tail[:,3].mean():.2f} max {tail[:,3].max():.2f}")
            print(f"END tilt {arr[-1,1]:.1f} deg  z {arr[-1,2]*1e3:.1f} mm  "
                  f"drift xy ({arr[-1,4]*1e3:.1f},{arr[-1,5]*1e3:.1f}) mm  "
                  f"REWIND {(tail[:,4].max()-arr[-1,4])*1e3:.1f} mm")
        else:
            print("no roll detected (tilt never >70deg)")
        np.savez(f"/tmp/roulade_deploy_seed{args.init_seed + seed}.npz", arr=arr)


if __name__ == "__main__":
    main()
