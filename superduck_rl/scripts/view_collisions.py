#!/usr/bin/env python3
"""View only active collision geoms for a Superduck MuJoCo scene.

Defaults to the standing / ground-contact scene used by standup-like tasks.
Non-collision visual meshes are hidden entirely so the viewer shows only the
effective collision model:
  - foot collision geoms: green
  - other collision geoms: red
  - floor: faint gray

By default the scene is frozen at the selected keyframe to inspect static
collision envelopes without physics drift.
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import mujoco
import mujoco.viewer


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SCENE = ROOT / "src" / "mjlab_superduck" / "robot" / "superduck" / "scene.xml"
DEFAULT_KEYFRAME = "STAND"

FOOT_RGBA = (0.1, 0.8, 0.1, 0.95)
ROBOT_RGBA = (0.9, 0.15, 0.15, 0.95)
FLOOR_RGBA = (0.7, 0.7, 0.7, 0.18)
HIDDEN_RGBA = (0.0, 0.0, 0.0, 0.0)


def _geom_name(model: mujoco.MjModel, geom_id: int) -> str:
    return mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or f"geom_{geom_id}"


def _is_collision_geom(model: mujoco.MjModel, geom_id: int) -> bool:
    return bool(model.geom_contype[geom_id] or model.geom_conaffinity[geom_id])


def _apply_keyframe(model: mujoco.MjModel, data: mujoco.MjData, key_name: str) -> bool:
    key_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, key_name)
    if key_id < 0:
        return False
    mujoco.mj_resetDataKeyframe(model, data, key_id)
    mujoco.mj_forward(model, data)
    return True


def _paint_collisions(model: mujoco.MjModel, show_floor: bool) -> tuple[list[str], list[str]]:
    visible: list[str] = []
    hidden: list[str] = []
    for geom_id in range(model.ngeom):
        name = _geom_name(model, geom_id)
        rgba = model.geom_rgba[geom_id]
        if not _is_collision_geom(model, geom_id):
            rgba[:] = HIDDEN_RGBA
            hidden.append(name)
            continue
        if name in ("left_foot_collision", "right_foot_collision"):
            rgba[:] = FOOT_RGBA
        elif name == "floor":
            rgba[:] = FLOOR_RGBA if show_floor else HIDDEN_RGBA
        else:
            rgba[:] = ROBOT_RGBA
        if rgba[3] > 0.0:
            visible.append(name)
        else:
            hidden.append(name)
    return visible, hidden


def _print_summary(model: mujoco.MjModel, visible: list[str], hidden: list[str], scene_path: Path, keyframe: str, keyframe_ok: bool) -> None:
    robot_visible = [name for name in visible if name != "floor"]
    print(f"scene: {scene_path}")
    print(f"keyframe: {keyframe}{'' if keyframe_ok else ' (missing, using model default)'}")
    print(f"nbody={model.nbody} njnt={model.njnt} ngeom={model.ngeom}")
    print(f"visible collision geoms: {len(visible)}")
    print(f"robot collision geoms: {len(robot_visible)}")
    print(f"hidden non-collision geoms: {len(hidden)}")
    print("visible names:")
    for name in visible:
        print(f"  - {name}")


def main() -> None:
    parser = argparse.ArgumentParser(description="View only Superduck collision geoms")
    parser.add_argument(
        "--scene",
        type=Path,
        default=DEFAULT_SCENE,
        help="Path to MuJoCo scene XML (default: standup / ground-contact scene)",
    )
    parser.add_argument(
        "--keyframe",
        type=str,
        default=DEFAULT_KEYFRAME,
        help="Keyframe name to load before viewing (default: STAND)",
    )
    parser.add_argument(
        "--show-floor",
        action="store_true",
        help="Keep the floor collision geom visible as faint gray",
    )
    parser.add_argument(
        "--simulate",
        action="store_true",
        help="Advance physics instead of freezing the selected keyframe pose",
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="Load the scene, print collision geom summary, then exit without opening the viewer",
    )
    args = parser.parse_args()

    scene_path = args.scene.expanduser().resolve()
    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    keyframe_ok = _apply_keyframe(model, data, args.keyframe)
    visible, hidden = _paint_collisions(model, args.show_floor)
    _print_summary(model, visible, hidden, scene_path, args.keyframe, keyframe_ok)

    if args.check:
        return

    print("Opening viewer. Non-collision meshes are hidden; group 3 stays enabled.")
    print("Close the viewer window to exit.")
    with mujoco.viewer.launch_passive(model, data, show_left_ui=True, show_right_ui=True) as viewer:
        for group_id in range(6):
            viewer.opt.geomgroup[group_id] = 1
        viewer.opt.sitegroup[3] = 1
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_TRANSPARENT] = True
        while viewer.is_running():
            if args.simulate:
                mujoco.mj_step(model, data)
            else:
                mujoco.mj_forward(model, data)
            viewer.sync()
            time.sleep(0.02)


if __name__ == "__main__":
    main()
