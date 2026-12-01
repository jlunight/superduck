import argparse
import os
import subprocess
import sys


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM5")
    parser.add_argument("--baud", type=int, default=1000000)
    parser.add_argument("--id", type=int, default=1)
    parser.add_argument("--motor", default="hd1910")
    parser.add_argument("--kps", default="8,16,32,64")
    parser.add_argument("--trajectories", default="sin_time_square,sin_sin,up_and_down,lift_and_drop")
    parser.add_argument("--trajectory-scale", type=float, default=1.0)
    parser.add_argument("--sample-dt", type=float, default=0.02)
    parser.add_argument("--duration", type=float, default=6.0)
    parser.add_argument("--mass", type=float, required=True)
    parser.add_argument("--arm-mass", type=float, required=True)
    parser.add_argument("--length", type=float, required=True)
    parser.add_argument("--vin", type=float, required=True)
    parser.add_argument("--logdir", required=True)
    parser.add_argument("--center-step", type=int, default=None)
    parser.add_argument("--settle", type=float, default=0.5)
    args = parser.parse_args()

    script_path = os.path.abspath(os.path.join(os.path.dirname(__file__), "hd1910_bam_record.py"))
    kps = [int(x) for x in args.kps.split(",") if x.strip()]
    trajectories = [x.strip() for x in args.trajectories.split(",") if x.strip()]

    for kp in kps:
        for trajectory in trajectories:
            cmd = [
                sys.executable,
                script_path,
                "--port",
                args.port,
                "--baud",
                str(args.baud),
                "--id",
                str(args.id),
                "--trajectory",
                trajectory,
                "--trajectory-scale",
                str(args.trajectory_scale),
                "--sample-dt",
                str(args.sample_dt),
                "--duration",
                str(args.duration),
                "--kp",
                str(kp),
                "--mass",
                str(args.mass),
                "--arm-mass",
                str(args.arm_mass),
                "--length",
                str(args.length),
                "--vin",
                str(args.vin),
                "--logdir",
                args.logdir,
                "--settle",
                str(args.settle),
            ]
            if args.center_step is not None:
                cmd.extend(["--center-step", str(args.center_step)])

            print(f"\n[record] kp={kp} trajectory={trajectory}")
            subprocess.run(cmd, check=True)


if __name__ == "__main__":
    main()
