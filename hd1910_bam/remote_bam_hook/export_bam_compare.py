import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from bam import logs as bam_logs
from bam import simulate
from bam.actuators import actuators
from bam.model import DummyModel, load_model


def sanitize(name: str) -> str:
    return (
        name.replace("\\", "_")
        .replace("/", "_")
        .replace(":", "_")
        .replace(" ", "_")
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--logdir", required=True)
    parser.add_argument("--params", required=True, nargs="+")
    parser.add_argument("--actuator", required=True)
    parser.add_argument("--outdir", required=True)
    parser.add_argument("--contains", default="")
    parser.add_argument("--limit", type=int, default=3)
    parser.add_argument("--reset_period", type=float, default=None)
    args = parser.parse_args()

    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)

    logs = bam_logs.Logs(args.logdir)
    selected = []
    for log in sorted(logs.logs, key=lambda x: x["filename"]):
        if args.contains and args.contains not in log["filename"]:
            continue
        selected.append(log)
        if len(selected) >= args.limit:
            break

    if not selected:
        raise SystemExit("No logs matched the filter")

    dummy = DummyModel()
    dummy.set_actuator(actuators[args.actuator]())

    models = [(Path(param).stem, load_model(param)) for param in args.params]

    for log in selected:
        ts = np.arange(len(log["entries"])) * log["dt"]
        q = np.array([entry["position"] for entry in log["entries"]])
        goal_q = np.array([entry["goal_position"] for entry in log["entries"]])
        speed = np.array([entry.get("speed", 0.0) for entry in log["entries"]])
        has_speed = any("speed" in entry for entry in log["entries"])

        _, _, controls = simulate.Simulator(dummy).rollout_log(log, simulate_control=False)
        torque_enable = np.array([entry["torque_enable"] for entry in log["entries"]])

        all_sim_q = []
        all_sim_speed = []
        all_sim_ctrl = []
        for _, model in models:
            simulator = simulate.Simulator(model)
            sim_q, sim_speed, sim_ctrl = simulator.rollout_log(
                log, reset_period=args.reset_period, simulate_control=True
            )
            all_sim_q.append(np.array(sim_q))
            all_sim_speed.append(np.array(sim_speed))
            all_sim_ctrl.append(np.array(sim_ctrl))

        if has_speed:
            fig, (ax1, ax2, ax3) = plt.subplots(3, sharex=True, figsize=(12, 8))
        else:
            fig, (ax1, ax3) = plt.subplots(2, sharex=True, figsize=(12, 6))
            ax2 = None

        ax1.plot(ts, q, label="real_q", linewidth=2)
        ax1.plot(ts, goal_q, label="goal_q", color="black", linestyle="--", alpha=0.8)
        for (name, _), sim_q in zip(models, all_sim_q):
            ax1.plot(ts, sim_q, label=f"{name}_q", alpha=0.9)
        ax1.set_ylabel("angle [rad]")
        ax1.grid(True)
        ax1.legend()
        ax1.set_title(
            f'{log["trajectory"]} | m={log["mass"]} | l={log["length"]} | kp={log["kp"]}'
        )

        if ax2 is not None:
            ax2.plot(ts, speed, label="real_speed", linewidth=2)
            for (name, _), sim_speed in zip(models, all_sim_speed):
                ax2.plot(ts, sim_speed, label=f"{name}_speed", alpha=0.9)
            ax2.set_ylabel("speed [rad/s]")
            ax2.grid(True)
            ax2.legend()

        numeric_controls = np.array([0.0 if c is None else c for c in controls], dtype=float)
        ax3.plot(ts, numeric_controls, label=dummy.actuator.control_unit(), linewidth=2)
        for (name, _), sim_ctrl in zip(models, all_sim_ctrl):
            ax3.plot(ts, sim_ctrl, label=f"{name}_{dummy.actuator.control_unit()}", alpha=0.9)
        ax3.fill_between(
            ts,
            numeric_controls.min() - 0.02,
            numeric_controls.max() + 0.02,
            where=~torque_enable.astype(bool),
            color="red",
            alpha=0.15,
            label="torque_off",
        )
        ax3.set_ylabel(dummy.actuator.control_unit())
        ax3.set_xlabel("time [s]")
        ax3.grid(True)
        ax3.legend()

        filename = sanitize(Path(log["filename"]).stem) + ".png"
        fig.tight_layout()
        fig.savefig(outdir / filename, dpi=150)
        plt.close(fig)
        print(outdir / filename)


if __name__ == "__main__":
    main()
