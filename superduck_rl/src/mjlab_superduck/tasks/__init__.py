from mjlab_superduck.train_hook import maybe_submit_to_hf_jobs

# `train <task> ... --hf-jobs` submits to HF Jobs and exits here, before any
# of the cfg imports below: this module is what mjlab's plugin loader pulls
# in, and it is the only train path no install order can take from us (see
# train_hook.py). A no-op without the flag.
maybe_submit_to_hf_jobs()

from mjlab.tasks.registry import register_mjlab_task
from mjlab.tasks.velocity.rl import VelocityOnPolicyRunner


class SuperduckOnPolicyRunner(VelocityOnPolicyRunner):
    def __init__(self, env, train_cfg: dict, log_dir=None, device="cpu", **kwargs):
        super().__init__(env, train_cfg, log_dir, device, **kwargs)
        # resolve_symmetry_config injects _env into train_cfg["algorithm"]["symmetry_cfg"]
        # in-place, sharing the same dict object with self.alg.symmetry.  Replace the
        # train_cfg reference with a copy that omits _env so dump_yaml can serialize the
        # config (MjSpec is not picklable), without touching the PPO's internal reference.
        alg = train_cfg.get("algorithm", {})
        sym = alg.get("symmetry_cfg") if isinstance(alg, dict) else None
        if isinstance(sym, dict) and "_env" in sym:
            alg["symmetry_cfg"] = {k: v for k, v in sym.items() if k != "_env"}


from .superduck_velocity_env_cfg import (
    make_superduck_velocity_env_cfg,
    SuperduckRlCfg,
)
from .superduck_standup_env_cfg import (
    make_superduck_standup_env_cfg,
    SuperduckStandUpRlCfg,
)
from .superduck_velstand_env_cfg import (
    make_superduck_velstand_env_cfg,
    SuperduckVelStandRlCfg,
)
from .superduck_ground_pick_env_cfg import (
    make_superduck_ground_pick_env_cfg,
    SuperduckGroundPickRlCfg,
)
from .superduck_ball_kick_env_cfg import (
    make_superduck_ball_kick_env_cfg,
    SuperduckBallKickRlCfg,
)
from .superduck_sitstand_env_cfg import (
    make_superduck_sitstand_env_cfg,
    SuperduckSitStandRlCfg,
)
from .superduck_velocity_rollers_env_cfg import (
    make_superduck_velocity_rollers_env_cfg,
    SuperduckRollersRlCfg,
)
from .superduck_velocity_swizzle_env_cfg import (
    make_superduck_velocity_swizzle_env_cfg,
    SuperduckSwizzleRlCfg,
)
from .superduck_roller_crouch_env_cfg import (
    make_superduck_roller_crouch_env_cfg,
    SuperduckRollerCrouchRlCfg,
)
from .superduck_roller_slope_env_cfg import (
    make_superduck_roller_slope_env_cfg,
    SuperduckRollerSlopeRlCfg,
)
from .superduck_roller_standup_env_cfg import (
    make_superduck_roller_standup_env_cfg,
    SuperduckRollerStandUpRlCfg,
)
from .superduck_spin_env_cfg import (
    make_superduck_spin_env_cfg,
    SuperduckSpinRlCfg,
)
from .superduck_roulade_env_cfg import (
    make_superduck_roulade_env_cfg,
    SuperduckRouladeRlCfg,
)
from .backlash import make_backlash_variant

# Standard velocity task
register_mjlab_task(
    task_id="Mjlab-Velocity-Flat-SuperDuck",
    env_cfg=make_superduck_velocity_env_cfg(),
    play_env_cfg=make_superduck_velocity_env_cfg(play=True),
    rl_cfg=SuperduckRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

register_mjlab_task(
    task_id="Mjlab-Velocity-Rough-SuperDuck",
    env_cfg=make_superduck_velocity_env_cfg(rough=True),
    play_env_cfg=make_superduck_velocity_env_cfg(play=True, rough=True),
    rl_cfg=SuperduckRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

# VelStand — walking + fall recovery + body pose control in one policy.
register_mjlab_task(
    task_id="Mjlab-VelStand-Flat-SuperDuck",
    env_cfg=make_superduck_velstand_env_cfg(),
    play_env_cfg=make_superduck_velstand_env_cfg(play=True),
    rl_cfg=SuperduckVelStandRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

register_mjlab_task(
    task_id="Mjlab-VelStand-Rough-SuperDuck",
    env_cfg=make_superduck_velstand_env_cfg(rough=True),
    play_env_cfg=make_superduck_velstand_env_cfg(play=True, rough=True),
    rl_cfg=SuperduckVelStandRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

# Stand-up task — robot starts inverted (lying on back) and must stand up
register_mjlab_task(
    task_id="Mjlab-StandUp-Flat-SuperDuck",
    env_cfg=make_superduck_standup_env_cfg(),
    play_env_cfg=make_superduck_standup_env_cfg(play=True),
    rl_cfg=SuperduckStandUpRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

register_mjlab_task(
    task_id="Mjlab-StandUp-Rough-SuperDuck",
    env_cfg=make_superduck_standup_env_cfg(rough=True),
    play_env_cfg=make_superduck_standup_env_cfg(play=True, rough=True),
    rl_cfg=SuperduckStandUpRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

# SitStand task — commanded sit ↔ stand in one policy, gently, head commandable
register_mjlab_task(
    task_id="Mjlab-SitStand-Flat-SuperDuck",
    env_cfg=make_superduck_sitstand_env_cfg(),
    play_env_cfg=make_superduck_sitstand_env_cfg(play=True),
    rl_cfg=SuperduckSitStandRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

register_mjlab_task(
    task_id="Mjlab-SitStand-Rough-SuperDuck",
    env_cfg=make_superduck_sitstand_env_cfg(rough=True),
    play_env_cfg=make_superduck_sitstand_env_cfg(play=True, rough=True),
    rl_cfg=SuperduckSitStandRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

# Ground-pick task — crouch, touch the ground with the mouth tip, return to stand
register_mjlab_task(
    task_id="Mjlab-GroundPick-Flat-SuperDuck",
    env_cfg=make_superduck_ground_pick_env_cfg(),
    play_env_cfg=make_superduck_ground_pick_env_cfg(play=True),
    rl_cfg=SuperduckGroundPickRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

# BallKick task — kick a 70mm/15g ball forward hard with the right foot from a
# standing start (flat terrain only — a ball on rough terrain is another task).
register_mjlab_task(
    task_id="Mjlab-BallKick-Flat-SuperDuck",
    env_cfg=make_superduck_ball_kick_env_cfg(),
    play_env_cfg=make_superduck_ball_kick_env_cfg(play=True),
    rl_cfg=SuperduckBallKickRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

register_mjlab_task(
    task_id="Mjlab-GroundPick-Rough-SuperDuck",
    env_cfg=make_superduck_ground_pick_env_cfg(rough=True),
    play_env_cfg=make_superduck_ground_pick_env_cfg(play=True, rough=True),
    rl_cfg=SuperduckGroundPickRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

# Roller skate velocity task (passive-wheel model; historical task id kept)
register_mjlab_task(
    task_id="Mjlab-Velocity-Flat-SuperDuck-Rollers",
    env_cfg=make_superduck_velocity_rollers_env_cfg(),
    play_env_cfg=make_superduck_velocity_rollers_env_cfg(play=True),
    rl_cfg=SuperduckRollersRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

# Roller SWIZZLE task — clean classic swizzle (symmetric, feet grounded).
register_mjlab_task(
    task_id="Mjlab-Velocity-Swizzle-SuperDuck",
    env_cfg=make_superduck_velocity_swizzle_env_cfg(),
    play_env_cfg=make_superduck_velocity_swizzle_env_cfg(play=True),
    rl_cfg=SuperduckSwizzleRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

register_mjlab_task(
    task_id="Mjlab-RollerCrouch-Flat-SuperDuck",
    env_cfg=make_superduck_roller_crouch_env_cfg(),
    play_env_cfg=make_superduck_roller_crouch_env_cfg(play=True),
    rl_cfg=SuperduckRollerCrouchRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

register_mjlab_task(
    task_id="Mjlab-RollerSlope-Flat-SuperDuck",
    env_cfg=make_superduck_roller_slope_env_cfg(),
    play_env_cfg=make_superduck_roller_slope_env_cfg(play=True),
    rl_cfg=SuperduckRollerSlopeRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

# Roller STANDUP — se relever sur rollers (policy dédiée, départ au sol).
register_mjlab_task(
    task_id="Mjlab-RollerStandUp-Flat-SuperDuck",
    env_cfg=make_superduck_roller_standup_env_cfg(),
    play_env_cfg=make_superduck_roller_standup_env_cfg(play=True),
    rl_cfg=SuperduckRollerStandUpRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

# Spin task — rotation rapide sur place, sur rollers (slot ground-pick).
register_mjlab_task(
    task_id="Mjlab-Spin-Flat-SuperDuck",
    env_cfg=make_superduck_spin_env_cfg(),
    play_env_cfg=make_superduck_spin_env_cfg(play=True),
    rl_cfg=SuperduckSpinRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

# Roulade — forward roll over the flat head top, land back on the feet.
register_mjlab_task(
    task_id="Mjlab-Roulade-Flat-SuperDuck",
    env_cfg=make_superduck_roulade_env_cfg(),
    play_env_cfg=make_superduck_roulade_env_cfg(play=True),
    rl_cfg=SuperduckRouladeRlCfg,
    runner_cls=SuperduckOnPolicyRunner,
)

# Backlash variants — ±1° serial gear play per servo + encoder-through-backlash
# actuator feedback and joint obs (see tasks/backlash.py). Each family keeps its
# base task's collision model: Velocity → robot_walk_backlash.xml,
# VelStand → robot_allcollisions_backlash.xml, StandUp → robot_groundcontact_backlash.xml. Obs/action dims are
# unchanged vs the base tasks.
from mjlab_superduck.robot.superduck_constants import (
    SUPERDUCK_ALLCOLLISIONS_BACKLASH_ROBOT_CFG,
    SUPERDUCK_BACKLASH_ROBOT_CFG,
    SUPERDUCK_ROLLERS_BACKLASH_ROBOT_CFG,
    SUPERDUCK_WALK_BACKLASH_ROBOT_CFG,
)

# (task_id, make_fn, make_kwargs, rl_cfg, backlash robot cfg). Task ids mirror
# the base ids with "-Backlash" inserted. Walk-model tasks get the walk
# backlash robot, roller tasks the wheels+backlash robot, the rest the
# groundcontact backlash robot — same model as their base task in each case.
_BL_GROUNDCONTACT = SUPERDUCK_BACKLASH_ROBOT_CFG
_BL_WALK = SUPERDUCK_WALK_BACKLASH_ROBOT_CFG
_BL_ROLLERS = SUPERDUCK_ROLLERS_BACKLASH_ROBOT_CFG
_BL_ALLCOLLISIONS = SUPERDUCK_ALLCOLLISIONS_BACKLASH_ROBOT_CFG
_BACKLASH_TASKS = (
    ("Mjlab-Velocity-Flat-Backlash-SuperDuck", make_superduck_velocity_env_cfg, {}, SuperduckRlCfg, _BL_WALK),
    ("Mjlab-Velocity-Rough-Backlash-SuperDuck", make_superduck_velocity_env_cfg, {"rough": True}, SuperduckRlCfg, _BL_WALK),
    ("Mjlab-VelStand-Flat-Backlash-SuperDuck", make_superduck_velstand_env_cfg, {}, SuperduckVelStandRlCfg, _BL_ALLCOLLISIONS),
    ("Mjlab-VelStand-Rough-Backlash-SuperDuck", make_superduck_velstand_env_cfg, {"rough": True}, SuperduckVelStandRlCfg, _BL_ALLCOLLISIONS),
    ("Mjlab-StandUp-Flat-Backlash-SuperDuck", make_superduck_standup_env_cfg, {}, SuperduckStandUpRlCfg, _BL_GROUNDCONTACT),
    ("Mjlab-StandUp-Rough-Backlash-SuperDuck", make_superduck_standup_env_cfg, {"rough": True}, SuperduckStandUpRlCfg, _BL_GROUNDCONTACT),
    ("Mjlab-SitStand-Flat-Backlash-SuperDuck", make_superduck_sitstand_env_cfg, {}, SuperduckSitStandRlCfg, _BL_GROUNDCONTACT),
    ("Mjlab-SitStand-Rough-Backlash-SuperDuck", make_superduck_sitstand_env_cfg, {"rough": True}, SuperduckSitStandRlCfg, _BL_GROUNDCONTACT),
    ("Mjlab-GroundPick-Flat-Backlash-SuperDuck", make_superduck_ground_pick_env_cfg, {}, SuperduckGroundPickRlCfg, _BL_GROUNDCONTACT),
    ("Mjlab-GroundPick-Rough-Backlash-SuperDuck", make_superduck_ground_pick_env_cfg, {"rough": True}, SuperduckGroundPickRlCfg, _BL_GROUNDCONTACT),
    ("Mjlab-BallKick-Flat-Backlash-SuperDuck", make_superduck_ball_kick_env_cfg, {}, SuperduckBallKickRlCfg, _BL_GROUNDCONTACT),
    ("Mjlab-Velocity-Flat-Backlash-SuperDuck-Rollers", make_superduck_velocity_rollers_env_cfg, {}, SuperduckRollersRlCfg, _BL_ROLLERS),
    ("Mjlab-Velocity-Swizzle-Backlash-SuperDuck", make_superduck_velocity_swizzle_env_cfg, {}, SuperduckSwizzleRlCfg, _BL_ROLLERS),
    ("Mjlab-RollerCrouch-Flat-Backlash-SuperDuck", make_superduck_roller_crouch_env_cfg, {}, SuperduckRollerCrouchRlCfg, _BL_ROLLERS),
    ("Mjlab-RollerSlope-Flat-Backlash-SuperDuck", make_superduck_roller_slope_env_cfg, {}, SuperduckRollerSlopeRlCfg, _BL_ROLLERS),
)
for _task_id, _make_cfg, _kw, _rl_cfg, _robot_cfg in _BACKLASH_TASKS:
    register_mjlab_task(
        task_id=_task_id,
        env_cfg=make_backlash_variant(_make_cfg(**_kw), _robot_cfg),
        play_env_cfg=make_backlash_variant(_make_cfg(play=True, **_kw), _robot_cfg),
        rl_cfg=_rl_cfg,
        runner_cls=SuperduckOnPolicyRunner,
    )
