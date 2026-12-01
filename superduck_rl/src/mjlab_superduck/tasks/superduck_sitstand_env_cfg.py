"""Superduck *sitstand* task (v1.5, mjlab 1.3.0) — commanded sit ↔ stand, GENTLY.

One policy, both directions, driven by a posture command:
    cmd (twist slot) = [sit_flag, 0, 0]   sit_flag ∈ {0 = STAND, 1 = SIT}
"Stand" is the all-zero command — the same deployment idle as every other
policy. The command flips mid-episode with a dwell time of a few seconds, so
each episode trains descents, seated rest, rises and standing rest, plus
"hold what you're already doing" (reset state × command are independent).

2026-08 rebuild from scratch (the old phase-cycle env predates the 1.3.0
migration and every sit/standup lesson). Design synthesis:
  - Posture-conditioned single-target rewards (mdp posture_*): the sit env's
    minimum-viable "organic discovery" stack, but the target (SIT keyframe +
    SIT_Z vs HOME + STAND_Z) is selected per env from the live command. No
    trajectory, no waypoints, no phase timing — the policy discovers its own
    transition path, in as many steps as it likes (knee-down first, head
    assist, etc. are all allowed: full-collision model, no head-ground
    penalty, no fall termination).
  - Gentleness both ways: descent-speed cap (sit env's proven recipe, -10
    from step 0) AND a mirrored rise-speed cap (introduced by curriculum
    AFTER the rise is discovered — the standup attempt-tax lesson), plus the
    |a_z| shock penalty throughout.
  - Rest quality: posture_stillness (velocity-Gaussian at the commanded
    height, tilt-gated) + posture_composite (multiplicative height·upright·
    pose vs the commanded target — partial-sum exploits like plank/flop/lean
    collapse to ~0).
  - Head commandable in BOTH postures (head_pose command + tracking, exactly
    like velocity/standup), body_command slot zero-padded → 61D obs parity.
  - Sim2real: velocity-parity DR / obs noise / delays / regularisers (the
    transferring recipe), sit env's contact-solver hardening (nconmax=200,
    iters 30/50 — seated contact NaN fix), delayed push ramp (pushes early
    made the sit env unlearn sitting).

Keyframes (stability-verified, keep in sync with sit/standup envs):
  SIT  = knee ±1.35, hip_pitch ∓0.4079, ankle/hip_roll 0, trunk z 0.060
         (swept 2026-07-27 — the old keyframe tipped over; verify TILT in sim
         before changing this pose).
  STAND = HOME joints, trunk z 0.115 (measured standing equilibrium).

Joint layout (14 actuated joints):
    0-4 : left  leg (hip_yaw, hip_roll, hip_pitch, knee, ankle)
    5-8 : neck/head (neck_pitch, head_pitch, head_yaw, head_roll)
    9-13: right leg (hip_yaw, hip_roll, hip_pitch, knee, ankle)
"""

import math
from copy import deepcopy

# Symmetry
ENABLE_SYMMETRY = False

# ── Domain randomisation (matched to the velocity env for sim2real parity) ────
ENABLE_COM_RANDOMIZATION             = True
ENABLE_HEAD_COM_RANDOMIZATION        = True   # match velocity: randomize head-assembly CoM
ENABLE_KP_RANDOMIZATION              = False  # match velocity (OFF)
ENABLE_KD_RANDOMIZATION              = False  # match velocity (OFF)
ENABLE_MASS_INERTIA_RANDOMIZATION    = True   # match velocity: dr.pseudo_inertia (mass+inertia)
ENABLE_JOINT_FRICTION_RANDOMIZATION  = True   # match velocity: FrictionDRBamActuator.friction_scale
ENABLE_ARMATURE_RANDOMIZATION        = True   # match velocity: reflected rotor inertia
ENABLE_VELOCITY_PUSHES               = True
ENABLE_IMU_ORIENTATION_RANDOMIZATION = True   # match velocity: obs-level per-env misalignment
ENABLE_ENCODER_BIAS                  = True   # match velocity: per-env joint encoder offset (actor obs)

# ── Ranges (matched to the velocity env) ──────────────────────────────────────
COM_RANDOMIZATION_RANGE             = 0.003           # ramped to 0.015 via com_range curriculum
HEAD_COM_RANDOMIZATION_RANGE        = 0.003           # ramped to 0.01 via head_com_range curriculum
MASS_INERTIA_RANDOMIZATION_RANGE    = (0.95, 1.05)
ARMATURE_RANDOMIZATION_RANGE        = (0.9, 1.1)
JOINT_FRICTION_RANDOMIZATION_RANGE  = (0.9, 1.1)
ENCODER_BIAS_RANGE                  = (-0.015, 0.015)
KP_RANDOMIZATION_RANGE              = (0.85, 1.15)    # unused (kp DR off)
KD_RANDOMIZATION_RANGE              = (0.9, 1.1)      # unused (kd DR off)
VELOCITY_PUSH_INTERVAL_S            = (3.0, 6.0)
# Final magnitude matches velocity's ±0.3 but the ramp is DELAYED (see the
# push_magnitude curriculum): the sit env's lesson — pushes mid-descent before
# the transition motions have consolidated make the policy unlearn them and
# converge to "just stand doing nothing".
VELOCITY_PUSH_RANGE                 = (-0.3, 0.3)
IMU_ORIENTATION_RANDOMIZATION_ANGLE = 6.0  # match velocity (obs-level, zero-centered random axis)

# Episode length: room for 2-3 posture segments (dwell 3.5-6.5 s each), i.e.
# at least one full sit → rest → rise → rest cycle per episode.
EPISODE_LENGTH_S = 12.0
# Dwell time in each commanded posture before a resample may flip it. The
# lower bound must comfortably exceed a gentle transition (~1.5 s) plus some
# rest, so "arrive, then hold still" is always trained.
POSTURE_DWELL_S  = (3.5, 6.5)
# Probability a resample commands SIT (vs STAND). 0.5 → all four combinations
# of (reset state × command) get equal coverage, including both holds.
SIT_PROB         = 0.5

# ── SIT keyframe (joint_pos index → angle in rad). Single fixed target. ─────
# STABILITY-VERIFIED 2026-07-27 (sit env, scratchpad sweep_sit_pose2.py):
# knee ±1.35, hip_pitch = HOME ∓ 0.05 lean, ankle 0, hip_roll 0 settles at
# 3-5° tilt for 95-100% of noisy resets. The old keyframe (knee ±1.0472,
# hip_pitch HOME) is NOT statically stable — it tips to ~88° in 1 s and
# silently drove the sit env's whole hop/back-flop/plank exploit chain.
# If the robot or keyframe changes, RE-RUN THE SWEEP — verify tilt, not z.
# Keep in sync with superduck_sit_env_cfg.SITTING_TARGET_OVERRIDES and
# superduck_standup_env_cfg.SITTING_JOINT_OVERRIDES.
SITTING_TARGET_OVERRIDES = {
    1:   0.0,      # left  hip_roll   (HOME -0.0873)
    2:  -0.4079,   # left  hip_pitch  (HOME -0.4579; +0.05 = slight fwd lean)
    3:   1.35,     # left  knee       (HOME -0.0049)
    4:   0.0,      # left  ankle      (HOME +0.4530)
    # neck/head intentionally omitted → steered by the head_pose command.
    10:  0.0,      # right hip_roll   (HOME +0.0873)
    11:  0.4079,   # right hip_pitch  (HOME +0.4579)
    12: -1.35,     # right knee       (HOME +0.0049)
    13:  0.0,      # right ankle      (HOME -0.4530)
}

_LEG_JOINTS  = [0, 1, 2, 3, 4, 9, 10, 11, 12, 13]
_NECK_JOINTS = [5, 6, 7, 8]

# Trunk height targets (m) — both MEASURED in sim, never carried across robot
# or keyframe changes (sit run-1 / standup lessons).
STAND_Z = 0.115
SIT_Z   = 0.060

# Upright gating window for ``upright_while_tall``: full upright incentive
# above STAND_UPRIGHT_Z, fades to 0 at SIT_UPRIGHT_Z (committed to the sit).
# Blocks the "tip backward while still high" descent exploit; the always-on
# upright_linear floor covers the seated regime.
STAND_UPRIGHT_Z = 0.10
SIT_UPRIGHT_Z   = 0.075

# Target-ramp duration (s): the command term slews an internal target blend
# STAND↔SIT over this time, and the posture rewards track the MOVING target.
# THE anti-crash mechanism (run-1 failure: near-instant transitions). With a
# binary target, arriving early pays the full goal jackpot (~7/step) for
# every step saved, while the linear speed caps integrate to a bounded
# excess-distance cost (~50 total for an instant drop) — crashing won ~7×.
# With the ramp, being AHEAD of the setpoint zeroes the height/composite
# stack for the ramp remainder, so tracking the slow setpoint is the argmax.
# 55 mm over 2 s ≈ 0.028 m/s, comfortably under both caps below.
POSTURE_RAMP_S = 2.0

# Vertical-speed caps (m/s) — now BACKSTOPS for overshoot/bounce around the
# slewed target (see POSTURE_RAMP_S), not the primary gentleness mechanism.
# The rise cap is looser (rising against gravity needs some momentum to get
# over the heels) and is introduced by curriculum only after the rise motion
# has been discovered — see the rise_speed_weight curriculum.
MAX_DESCENT_SPEED = 0.05
MAX_RISE_SPEED    = 0.08

# Sit-onset nudge (training only): backward velocity push applied when SIT is
# issued from a stand, held for NUDGE_STEPS control steps. 0.10 m/s is ~1/10 of
# the infer harness's P push (1.0 m/s): enough to tip the CoM into the descent
# basin, still well under the ~0.20 m/s that makes the robot slam down and dip
# its head toward the floor. Set NUDGE_STEPS = 0 to A/B it.
NUDGE_SPEED = 0.10
NUDGE_STEPS = 8
# Fraction of SIT flips that get the push. 0.8 keeps a self-started minority so
# the policy cannot learn "wait to be pushed" (deployment has no push), while
# giving the descent plenty of samples (measured 6% -> 43% success at p=1.0).
# NOTE 2026-11-13: a constant 0.8 was NOT enough — see sit_nudge_prob in the
# curriculum, which fades this to 0 once sit_onset_shift supplies the gradient.
NUDGE_PROB = 0.8
# Per-flip magnitude jitter: speed is drawn uniformly in
# [NUDGE_SPEED*(1-j), NUDGE_SPEED*(1+j)] so "exactly 0.10 m/s" never becomes a
# cue. Kept at 0.3 so the upper tail (0.13) stays below the ~0.20 m/s level that
# makes the robot slam down and dip its head into the floor.
NUDGE_JITTER = 0.3

# Rise-onset nudge (training only) — the mirror of the sit nudge. A rise from
# the settled seat stalls or, worse, "launches the legs and tips backward" (the
# 2026-11-12 real-robot fall; reproduced on the @8000 ONNX in the CPU rehearsal:
# pitch -13° at 0.4 s, -38° by 1.0 s, then a 55° backward flop). The root cause
# is that the seated CoM sits ~25 mm BEHIND the foot contact, so the trunk has to
# pitch forward over the feet before the knees extend. A short forward velocity
# push at the STAND flip puts the rollouts in that basin so the policy can learn
# the shift itself. NUDGE_PROB < 1 keeps self-started rises (the only kind
# deployment has) in the sample mix.
RISE_NUDGE_SPEED  = 0.10
RISE_NUDGE_STEPS  = 8
RISE_NUDGE_PROB   = 0.8
RISE_NUDGE_JITTER = 0.3

# ── Seated fall-back hardening (2026-10) ──────────────────────────────────────
# Real robot: an abrupt head move while seated tips it BACKWARD; it stays
# leaned ~30° in the sit pose and the neck servo overloads. Sim battery
# (claude_experiments/sitstand_head_bench.py, r78hyhck@1250): fast head
# wiggles / pitch-down+yaw jumps tip 30-45% of seated robots, none recover,
# neck |τ| 0.13-0.19 Nm vs 0.02 calm. A backward kick of |ω| ≈ 3 rad/s leaves
# 69% stuck leaned (claude_experiments/sitstand_tip_probe.py), ≥ 4 rad/s
# flops to ~65° on the back. Training had neither fast head commands (the
# head command only resamples every few s) nor any leaned-back seated state.
#  - seated_head_jerk: abrupt head-command jumps / sign flips while seated.
#  - seated_tip: backward pitch kicks while seated → recovery frontier.
#  - neck_strain_leaned: neck torque cost while leaned BACK in the sit.
# Both events are introduced by curriculum only once the sit exists (the
# push-ramp lesson: perturbing an unconsolidated transition unlearns it).
ENABLE_SEATED_FALLBACK_HARDENING = True
SEATED_HEAD_JERK_INTERVAL_S = (0.3, 0.8)
SEATED_TIP_INTERVAL_S       = (3.0, 6.0)

from mjlab.envs import ManagerBasedRlEnvCfg
from mjlab.envs.mdp import dr
from mjlab.envs.mdp.actions import JointPositionActionCfg
from mjlab.managers import (
    CurriculumTermCfg,
    EventTermCfg,
    ObservationTermCfg,
    RewardTermCfg,
    TerminationTermCfg,
)
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.rl import (
    RslRlOnPolicyRunnerCfg,
    RslRlModelCfg,
)
from mjlab.sensor import ContactMatch, ContactSensorCfg
from mjlab.tasks.velocity import mdp
from mjlab.tasks.velocity.velocity_env_cfg import make_velocity_env_cfg
from mjlab.utils.noise import UniformNoiseCfg as Unoise

from mjlab_superduck.robot.superduck_constants import SUPERDUCK_STANDUP_ROBOT_CFG
from mjlab_superduck.tasks import mdp as superduck_mdp
from mjlab_superduck.tasks.superduck_velocity_env_cfg import (
    SUPERDUCK_ROUGH_TERRAINS_CFG,
    HEAD_BODY_NAMES,
    HEAD_POSE_CMD_RESAMPLE_S,
)
from mjlab_superduck.tasks.symmetry import PpoWithSymmetryCfg, SYMMETRY_CFG


def make_superduck_sitstand_env_cfg(
    play: bool = False,
    rough: bool = False,
) -> ManagerBasedRlEnvCfg:
    """Create Superduck sitstand environment configuration."""

    feet_ground_cfg = ContactSensorCfg(
        name="feet_ground_contact",
        primary=ContactMatch(
            mode="geom",
            pattern=r"^(left_foot_collision|right_foot_collision)$",
            entity="robot",
        ),
        secondary=ContactMatch(mode="body", pattern="terrain"),
        fields=("found", "force"),
        reduce="netforce",
        num_slots=1,
        track_air_time=True,
    )

    self_collision_cfg = ContactSensorCfg(
        name="self_collision",
        primary=ContactMatch(mode="subtree", pattern="trunk_base", entity="robot"),
        secondary=ContactMatch(mode="subtree", pattern="trunk_base", entity="robot"),
        fields=("found",),
        reduce="none",
        num_slots=1,
    )

    # Head-versus-ground contact. The head may still be used as a third support
    # mid-transition (no termination), but every step of contact is now PRICED.
    # Measured first contact of the 2026-10-23 checkpoint: trunk up-axis 84.6°
    # from vertical, so the impact is a whole-body collapse — a neck-angle limit
    # cannot prevent it, only the event itself can be paid for.
    head_ground_cfg = ContactSensorCfg(
        name="head_ground_contact",
        primary=ContactMatch(
            mode="body",
            pattern=r"^(jaw_soft|bottom_head_shell|yaw_roll_motion|neck_pitch)$",
            entity="robot",
        ),
        secondary=ContactMatch(mode="body", pattern="terrain"),
        fields=("found", "force"),
        reduce="netforce",
        num_slots=1,
    )

    foot_frictions_geom_names = ("left_foot_collision", "right_foot_collision")

    # ── Base config ───────────────────────────────────────────────────────────
    cfg = make_velocity_env_cfg()

    # Standup robot variant: full collision meshes — the body must physically
    # rest on the ground while seated, and knees/head may touch mid-transition.
    cfg.scene.entities = {"robot": SUPERDUCK_STANDUP_ROBOT_CFG}
    cfg.scene.sensors  = (feet_ground_cfg, self_collision_cfg, head_ground_cfg)
    cfg.viewer.body_name = "trunk_base"

    cfg.episode_length_s = EPISODE_LENGTH_S

    # ── Actions ───────────────────────────────────────────────────────────────
    joint_pos_action = cfg.actions["joint_pos"]
    assert isinstance(joint_pos_action, JointPositionActionCfg)
    joint_pos_action.scale = 1.0

    # ── Rewards: drop walking-specific terms ──────────────────────────────────
    for name in [
        "track_linear_velocity",
        "track_angular_velocity",
        "air_time",
        "foot_clearance",
        "foot_swing_height",
        "foot_slip",
        "pose",
    ]:
        if name in cfg.rewards:
            del cfg.rewards[name]

    # ── Rewards: posture-conditioned single-target stack ──────────────────────
    # Every task term below reads the commanded posture and selects its target
    # (SIT keyframe + SIT_Z vs HOME + STAND_Z) per env. Weights mirror the sit
    # env's proven stack (positive task mass ≈ velocity scale, so the shared
    # sim2real regularisers act at the same RELATIVE strength — the standup
    # transfer lesson).

    # Pose target — legs only (head is command-steered). Generous std keeps
    # gradient alive from either end (~1.35 rad knee delta).
    cfg.rewards["posture_pose_legs"] = RewardTermCfg(
        func=superduck_mdp.posture_pose_match,
        weight=4.0,
        params={
            "command_name":  "twist",
            "std":           0.5,
            "joint_indices": _LEG_JOINTS,
            "sit_overrides": SITTING_TARGET_OVERRIDES,
        },
    )

    # Head pose tracking (commandable head control, like velocity/standup) —
    # active in BOTH postures. 1.5 (was 0.75): at 0.75 a half-second head dip
    # cost almost nothing and the real robot knocked its head on the floor.
    # ``fine_std`` prices the small gravity sag of the 38 %-mass head while the
    # wide std keeps gradient alive at far commands.
    cfg.rewards["head_pose_tracking"] = RewardTermCfg(
        func=superduck_mdp.head_pose_tracking,
        weight=1.5,
        params={"command_name": "head_pose", "std": 0.5, "fine_std": 0.15},
    )

    # L1 bootstrap — constant gradient toward the commanded pose.
    cfg.rewards["posture_pose_l1"] = RewardTermCfg(
        func=superduck_mdp.posture_pose_l1,
        weight=1.0,
        params={
            "command_name":  "twist",
            "joint_indices": _LEG_JOINTS,
            "sit_overrides": SITTING_TARGET_OVERRIDES,
        },
    )

    # Trunk height — two-layer Gaussian (standup recipe: wide layer for the
    # bootstrap pull across the 55 mm travel, sharp layer so the final cm has
    # real gradient instead of a saturated plateau) + L1 transition driver.
    cfg.rewards["posture_height"] = RewardTermCfg(
        func=superduck_mdp.posture_height_gaussian,
        weight=1.0,
        params={
            "command_name": "twist",
            "sit_z":        SIT_Z,
            "stand_z":      STAND_Z,
            "std":          0.04,
        },
    )
    cfg.rewards["posture_height_sharp"] = RewardTermCfg(
        func=superduck_mdp.posture_height_gaussian,
        weight=1.0,
        params={
            "command_name": "twist",
            "sit_z":        SIT_Z,
            "stand_z":      STAND_Z,
            "std":          0.015,
        },
    )
    # L1 weight 6.0: between sit's 5.0 and standup's 7.5 — resting in the
    # WRONG posture must be clearly net-negative in both directions (staying
    # seated under a stand command was the standup env's stall mode at low L1).
    cfg.rewards["posture_height_l1"] = RewardTermCfg(
        func=superduck_mdp.posture_height_l1,
        weight=6.0,
        params={
            "command_name": "twist",
            "sit_z":        SIT_Z,
            "stand_z":      STAND_Z,
        },
    )

    # Rise bootstrap — pays for upward motion itself when STAND is commanded
    # and the trunk is below 0.125 (just ABOVE the target so the final cm
    # still pays). Destination-only rewards have zero gradient at zero motion;
    # without this the standup env parked seated. Zero under a SIT command.
    # REVERTED 2026-11-12: 1.5 -> 0.75. Doubling the upward-vz reward bought
    # nothing on the real failure (a CoM problem, not an effort problem) and it
    # pays more for a FAST rise, i.e. it pushes toward the very launch that
    # throws the trunk backward. The CoM fix is RISE_NUDGE_* below.
    cfg.rewards["rise_bootstrap"] = RewardTermCfg(
        func=superduck_mdp.posture_rise_bootstrap,
        weight=0.75,
        params={
            "command_name": "twist",
            "max_height":   0.125,
            "max_vz":       MAX_RISE_SPEED,  # explosive launch can't out-earn a gentle rise
        },
    )

    # Descent bootstrap — mirror of the rise term. Real-robot report: from a
    # quiet stand the SIT command often does nothing until the robot is pushed
    # (the backward CoM shift that starts the descent earns nothing, so the
    # gradient at rest is zero and "keep standing" is a local optimum). It pays
    # for downward motion itself (distance-based, no speed cap: a plunge and a
    # gentle descent earn the same total for the same 55 mm).
    # A full descent (55 mm) is worth ~1.65 total here.
    # At weight 3.0 it was worth 0.17 against an episode return of ~120 — four
    # orders of magnitude too small to pull the policy out of "stand until
    # pushed". 30 puts one descent at ~1.4 % of the return: enough gradient to
    # prefer sitting when told to, still an order below the seated posture terms
    # (composite alone is ~3/step), so it cannot buy a sloppy descent.
    # ABLATION RESULT (2026-11-12): weight 30 -> 0 made the policy stop sitting
    # within 250 iterations (probe on model_6750: no descent at nudge 0 / 0.10 /
    # 0.30; composite 1.20 -> 0.85, stillness 0.86 -> 0.40). This term is the
    # only positive gradient that starts the descent — it must stay.
    # The real bug was the max_vz cap (removed in posture_descent_bootstrap):
    # capping made the total scale with TIME spent descending. Now the total is
    # weight * distance (~1.65 per 55 mm) at any speed, so it starts the motion
    # without subsidising a slow one.
    cfg.rewards["descent_bootstrap"] = RewardTermCfg(
        func=superduck_mdp.posture_descent_bootstrap,
        weight=30.0,
        params={
            "command_name": "twist",
            "sit_z":        SIT_Z,
        },
    )

    # Onset CoM shift — the missing first half of the sit. descent_bootstrap
    # pays for downward vz, but at rest vz = 0: the backward shift behind the
    # feet earns nothing, so "stand until the nudge arrives" stays the argmax.
    # Potential-based (d(phi)/dt of the trunk-behind-feet offset), so it is
    # bounded and un-farmable: 25 mm (measured stand -> seat offset) * 60 =
    # 1.5 total, the same order as a whole descent (1.65) and 4x the height L1
    # cost of NOT sitting (6 * 55 mm = 0.33/s).
    # Only active while the target ramp is running (alpha < 1), so a settled
    # seat cannot collect it by leaning back.
    # A/B: weight 0 here restores the pre-2026-11-13 behaviour exactly.
    cfg.rewards["sit_onset_shift"] = RewardTermCfg(
        func=superduck_mdp.posture_sit_onset_shift,
        weight=60.0,
        params={
            "command_name": "twist",
            "max_shift":    0.03,
        },
    )

    # ── Head dip protection (the 磕头 fix) ─────────────────────────────────────
    # Active from the FIRST step of the SIT segment (min_alpha=0), not only near
    # the seat: the head starts folding ~0.34 s before the trunk moves (measured
    # nudge rollout: neck 0.456 -> 0.740 while trunk z stayed at 0.116).
    #
    # Weights/limits are in BODY-ORIGIN heights, not mesh-lowest: at the seat
    # pose jaw_soft = 0.173, yaw_roll_motion = 0.158, neck_pitch = 0.139 m. So
    # clear_z=0.11 leaves ~3 cm of air under the lowest head body in a good sit
    # and only bites on a real dip/collapse.
    cfg.rewards["head_clearance"] = RewardTermCfg(
        func=superduck_mdp.head_clearance_penalty,
        weight=20.0,
        params={
            "command_name": "twist",
            "clear_z":      0.11,
            "min_alpha":    0.0,
        },
    )
    cfg.rewards["head_motion"] = RewardTermCfg(
        func=superduck_mdp.head_motion_penalty,
        weight=20.0,
        params={
            "command_name": "twist",
            "max_vel":      2.0,    # rad/s; the measured dip whips at ~11
            "min_alpha":    0.0,
        },
    )
    # The hard event: head-vs-ground contact itself. The 2026-10-23 checkpoint
    # hit the floor at trunk tilt 84.6 deg and stayed there 4.6 s of a 6 s
    # rollout — no angle limit prevents that, only paying for contact does.
    cfg.rewards["head_ground_contact"] = RewardTermCfg(
        func=superduck_mdp.head_ground_contact_penalty,
        weight=30.0,
        params={
            "command_name": "twist",
            "sensor_name":  "head_ground_contact",
            "max_force":    5.0,    # N at which the contact share saturates
            "min_alpha":    0.0,
        },
    )
    # Collapse guard: fires while the failure is still developing (measured
    # first contact: trunk z 0.039 vs target 0.060, up-axis 84.6 deg off
    # vertical). Gives gradient BEFORE the head lands.
    cfg.rewards["posture_collapse"] = RewardTermCfg(
        func=superduck_mdp.posture_collapse_penalty,
        weight=15.0,
        params={
            "command_name":   "twist",
            "sit_z":          SIT_Z,
            "z_margin":       0.010,   # over-descent allowed below the seat
            "tilt_limit_deg": 30.0,
            "min_alpha":      0.0,
        },
    )
    # Soft landing: descent_speed is global; this one only bites in the final
    # 25 mm, where the trunk decelerates and the head overshoots.
    # 2026-11-13: max_speed 0.04 -> 0.025 and weight 15 -> 30 — the measured sit
    # crossed this band at 0.43 m/s, i.e. a plop, and paid almost nothing for it.
    cfg.rewards["seated_approach_speed"] = RewardTermCfg(
        func=superduck_mdp.seated_approach_speed_penalty,
        weight=30.0,
        params={
            "command_name": "twist",
            "sit_z":        SIT_Z,
            "band":         0.025,
            "max_speed":    0.025,
        },
    )

    # ── Gentleness (the point of this env) — three complementary signals ─────
    #  - ``descent_speed``: per-step penalty on downward vz beyond 0.05 m/s.
    #    THE anti-brutality term for the sit: a fast drop pays on every step
    #    of the fall so it can't be amortised. -10 from step 0 (sit lesson:
    #    at -5 a crash-sit was net-positive), tightened to -20 by curriculum.
    #  - ``rise_speed``: the mirror cap for the stand-up (0.08 m/s). Starts at
    #    weight 0 and is introduced at iter 750 by curriculum — the standup
    #    lesson: a motion-tax active while the skill is being DISCOVERED makes
    #    exploratory attempts net-negative and the skill is never found. The
    #    sit-keyframe start is easy (no prone flips), so 750 is late enough.
    #  - ``gentle_motion``: |a_z| shock penalty, both directions, always on.
    #
    # ⚠️ POSITIVE weights, deliberately: these three functions ALREADY return
    # negative values (-clamp(...), -|a_z|), same convention as the *_l1_penalty
    # helpers (used with +1/+6 here). Run 7ev90yd9 (2026-08-12) had them at
    # negative weights — the double negative made them REWARDS for violence
    # (wandb: Episode_Reward/descent_speed +4.6, rise_speed +2.1, gentle_motion
    # +0.57, the three biggest positive terms) and trained a butt-hopping,
    # crash-sitting policy. Same bug class roller_standup found in gentle_rise.
    # After any reward change, check wandb Episode_Reward/<penalty> stays ≤ 0.
    # ABLATION (2026-11-12): cap 0.05 -> 0.12. Measured with the 2026-11-12
    # @8500 policy: at nudge 0.30 the descent sat at 0.052 m/s — exactly this
    # cap — and took 0.96 s, while at nudge 0.10 it ran at 0.16 m/s with 0.136 m
    # of head clearance and 0 contacts. So 0.05 was governing the pace at ALL
    # heights, where the head is still >10 cm clear. The last 2.5 cm is already
    # owned by seated_approach_speed (band 25 mm, max 0.04 m/s) and head_* —
    # this global cap was the redundant one. Far more than 0.12 needs the
    # head/collapse terms re-checked (0.5 m/s did put the jaw on the floor).
    cfg.rewards["descent_speed"] = RewardTermCfg(
        func=superduck_mdp.trunk_downward_velocity_penalty,
        weight=40.0,
        params={
            "max_down_vel": 0.12,
            "exponent":     2.0,  # 2026-11-13: linear under-priced the 0.43 m/s plop
            "asset_cfg":    SceneEntityCfg("robot", body_names=("trunk_base",)),
        },
    )
    cfg.rewards["rise_speed"] = RewardTermCfg(
        func=superduck_mdp.trunk_upward_velocity_penalty,
        weight=0.0,
        params={
            "max_up_vel": MAX_RISE_SPEED,
            "asset_cfg":  SceneEntityCfg("robot", body_names=("trunk_base",)),
        },
    )
    # REVERTED (2026-11-12): briefly 2.0 to smooth the rise's a_z spike, which
    # killed the sit from a quiet stand — @10000 (weight 2.0) needed nudge>=0.10
    # to descend at all, @8750 (weight 0.05) sat from nudge 0.00 in 0.86 s.
    # |a_z| is BIDIRECTIONAL: the first thing a SIT does is a backward CoM
    # shift, so this taxed the initiation itself (the motion-tax lesson).
    # Rise smoothing uses rise_speed instead — it only charges UPWARD vz.
    cfg.rewards["gentle_motion"] = RewardTermCfg(
        func=superduck_mdp.trunk_vertical_accel_penalty,
        weight=0.05,
        params={"asset_cfg": SceneEntityCfg("robot", body_names=("trunk_base",))},
    )

    # Two-layer upright pressure (sit env values — the anti-flop calibration):
    #  - always-on linear floor: holds the trunk vertical at BOTH rests; at 2.5
    #    "lie on your back" trails upright rest by ~4.5/step (sit run-2 fix).
    #  - height-gated booster: blocks the "tip backward while tall" descent
    #    exploit; during the rise it doubles as an arrival-uprightness pull.
    cfg.rewards["upright_linear"] = RewardTermCfg(
        func=superduck_mdp.body_upright_linear,
        weight=2.5,
        params={"asset_cfg": SceneEntityCfg("robot", body_names=("trunk_base",))},
    )
    # KEEP AT 1.5 (raised to 2.0 on 2026-11-12, reverted after 800 iterations):
    # this term is NOT command-gated — it pays full for "trunk high + upright"
    # whether STAND or SIT is commanded, so its weight is a direct anti-sit
    # subsidy. At 2.0 the resumed run's posture_height fell 0.93 -> 0.80 and
    # the seated pose drifted shallower (ONNX A/B from a settled stand:
    # z 0.0628 -> 0.0647, knees 74.5/-75.8 -> 67/-72 deg). Do not raise it
    # again to fix the rise; use RISE_NUDGE_* (also below).
    cfg.rewards["upright_while_tall"] = RewardTermCfg(
        func=superduck_mdp.upright_while_tall,
        weight=1.5,
        params={
            "height_low":  SIT_UPRIGHT_Z,
            "height_high": STAND_UPRIGHT_Z,
            "asset_cfg":   SceneEntityCfg("robot", body_names=("trunk_base",)),
        },
    )

    # Rise = "shift the CoM forward first", NOT "go straight up" (2026-11-13).
    # Replaces the earlier symmetric stand_back_pitch charge: that one priced
    # |tilt|, so it taxed the forward transient the rise actually needs (the
    # seated CoM sits ~25 mm behind the foot contact) and demanded a vertical
    # path — hardware result: still kicks and leans back. This one is a positive
    # target instead: mid-rise the trunk should lean ~12 deg FORWARD, fading to
    # upright as the trunk reaches stand height, so the CoM crosses over the
    # feet before/while the knees extend. Zero while seated (window starts above
    # SIT_Z), zero when SIT is commanded, zero at full height — camping mid-rise
    # with a lean still loses the height/composite stack, so it is not a basin.
    cfg.rewards["rise_forward_lean"] = RewardTermCfg(
        func=superduck_mdp.posture_rise_forward_lean,
        weight=0.8,
        params={
            "command_name": "twist",
            "target_deg":   12.0,
            "sigma_deg":    10.0,
            "z_start":      SIT_Z + 0.008,
            "z_full":       STAND_UPRIGHT_Z,
            "z_end":        STAND_UPRIGHT_Z + 0.010,
            "asset_cfg":    SceneEntityCfg("robot", body_names=("trunk_base",)),
        },
    )

    # Stillness at the commanded posture — "arrive, then rest QUIETLY, UPRIGHT"
    # as an explicit positive peak. The z gate is a band around the commanded
    # height (inactive during transitions); the tilt gate pays nothing for a
    # tilted rest (back/face/side flops earn zero — the sit run-2 exploit).
    cfg.rewards["posture_stillness"] = RewardTermCfg(
        func=superduck_mdp.posture_stillness,
        weight=2.0,
        params={
            "command_name":  "twist",
            "sit_z":         SIT_Z,
            "stand_z":       STAND_Z,
            "band_full":     0.012,
            "band_zero":     0.03,
            "vel_std":       0.05,
            "tilt_full_deg": 25.0,
            "tilt_zero_deg": 60.0,
        },
    )

    # Multiplicative goal score vs the COMMANDED target — kills partial-sum
    # farming in both postures (plank, flop, lean, park-1cm-short). Broad stds
    # keep gradient visible far from the goal (standup's proven calibration).
    # head_std adds the neck/head-at-command factor: the first sign-fixed run
    # rested with the head DANGLING to the floor (trunk/legs/z all on target →
    # full composite, only the 0.75 tracking term lost, and the hanging head
    # adds passive stability). With the head factor, the goal state itself
    # requires the head up at its commanded pose; transient head assist
    # mid-transition stays free (composite ≈0 there anyway).
    cfg.rewards["posture_composite"] = RewardTermCfg(
        func=superduck_mdp.posture_composite,
        weight=3.0,
        params={
            "command_name":  "twist",
            "sit_overrides": SITTING_TARGET_OVERRIDES,
            "joint_indices": _LEG_JOINTS,
            "sit_z":         SIT_Z,
            "stand_z":       STAND_Z,
            "height_std":    0.03,
            "upright_std":   0.40,   # ≈ 23° effective — plank (~70°+) scores ~0
            "pose_std":      0.40,
            "head_std":      0.40,   # head fully dropped (~1.2 rad) → factor ~0.01
        },
    )

    # ── Sim2real regularisers — MATCHED to velocity ─────────────────────────
    # velocity's exact set and absolute weights:
    #   • action_rate_l2: -0.1 at stage 0, ramped -0.1 → -1.0 by iter 1500
    #   • body_ang_vel -0.05, angular_momentum -0.02
    #   • soft_landing dropped; joint_torques_l2 / neck_action_rate_l2 not added
    # Plus joint_torque_rate_l2 (anti-jitter), phased in once the transition
    # motions exist. Both caps + |a_z| already push toward slow-careful motion;
    # per the regularizer-type lesson these smoothness terms damp jitter
    # WITHOUT blocking a slow big motion, so heavier-than-velocity would also
    # be defensible — start at parity, tighten only if the real robot shakes.
    cfg.rewards["action_rate_l2"] = RewardTermCfg(func=mdp.action_rate_l2, weight=-0.1)
    cfg.rewards["joint_torque_rate_l2"] = RewardTermCfg(
        func=superduck_mdp.joint_torque_rate_l2, weight=0.0
    )

    # RISE-INSTABILITY FIX (2026-11-12): -0.05 -> -0.30. Measured on the
    # 2026-11-12 @7000 ONNX: the stand-up swings yaw +5.7 -> -9.6 -> +23.4 deg
    # in 0.30 s (33 deg twist) and settles 18 deg off heading, peak |wz| = 5.9
    # rad/s. At -0.05 that wiggle cost ~0.03/step against action_rate_l2's
    # -3.3 total — i.e. free. This env has NO velocity-tracking reward (see the
    # Episode_Reward list), so this term is a pure regulariser: taxing w has no
    # task downside here. The sit's trunk rotation is ~0.5 rad/s (cost 1e-3),
    # only the explosive rise is affected.
    cfg.rewards["body_ang_vel"].params["asset_cfg"].body_names = ("trunk_base",)
    cfg.rewards["body_ang_vel"].weight = -0.30
    cfg.rewards["angular_momentum"].weight = -0.02  # velocity value
    cfg.rewards.pop("soft_landing", None)           # velocity removes it

    # Neck strain while leaned BACK in the sit (the overload symptom). Cost
    # function (≥ 0) → negative weight. ≈ -1.1/step at overload torque
    # (0.15 Nm → (0.15/0.1)² = 2.25), zero when upright / standing / rising /
    # leaning forward, so it never taxes sit or rise discovery → on from 0.
    if ENABLE_SEATED_FALLBACK_HARDENING:
        cfg.rewards["neck_strain_leaned"] = RewardTermCfg(
            func=superduck_mdp.neck_torque_when_tilted,
            weight=-0.5,
            params={
                "command_name":   "twist",
                "tilt_start_deg": 12.0,
                "tilt_full_deg":  25.0,
                "torque_scale":   0.1,
            },
        )

    cfg.rewards["self_collisions"] = RewardTermCfg(
        func=mdp.self_collision_cost,
        weight=-1.0,
        params={"sensor_name": self_collision_cfg.name},
    )

    # Drop the base "upright" Gaussian — replaced by the two-layer upright above.
    if "upright" in cfg.rewards:
        del cfg.rewards["upright"]

    # ── Observations (identical layout to walking / sit / standup policies) ───
    del cfg.observations["actor"].terms["base_lin_vel"]

    cfg.observations["critic"].terms["base_lin_vel"] = ObservationTermCfg(
        func=mdp.base_lin_vel, scale=1.0,
    )
    # mjlab 1.3.0 base template adds sensor-based foot_height + height_scan obs.
    # Sitstand has no terrain-height sensor (and drops the walking foot rewards),
    # so remove these terms. foot_air_time/foot_contact(_forces) use the
    # feet_ground_contact sensor, which sitstand does define, so they stay.
    del cfg.observations["critic"].terms["foot_height"]
    del cfg.observations["actor"].terms["height_scan"]
    del cfg.observations["critic"].terms["height_scan"]

    gravity_term_name = "projected_gravity"
    cfg.observations["actor"].terms[gravity_term_name] = deepcopy(
        cfg.observations["actor"].terms[gravity_term_name]
    )
    cfg.observations["actor"].terms["base_ang_vel"] = deepcopy(
        cfg.observations["actor"].terms["base_ang_vel"]
    )

    # IMU obs delay: max_lag 1 — velocity's 2026-07 audit value (real dxl IMU
    # path is fast, ±20 ms envelope).
    cfg.observations["actor"].terms["base_ang_vel"].delay_min_lag = 0
    cfg.observations["actor"].terms["base_ang_vel"].delay_max_lag = 1
    cfg.observations["actor"].terms["base_ang_vel"].delay_update_period = 64
    cfg.observations["actor"].terms[gravity_term_name].delay_min_lag = 0
    cfg.observations["actor"].terms[gravity_term_name].delay_max_lag = 1
    cfg.observations["actor"].terms[gravity_term_name].delay_update_period = 64

    # Obs noise matched to the velocity env.
    cfg.observations["actor"].terms["base_ang_vel"].noise    = Unoise(n_min=-0.03, n_max=0.03)
    cfg.observations["actor"].terms[gravity_term_name].noise = Unoise(n_min=-0.01, n_max=0.01)
    cfg.observations["actor"].terms["joint_pos"].noise       = Unoise(n_min=-0.001, n_max=0.001)
    cfg.observations["actor"].terms["joint_vel"].noise       = Unoise(n_min=-0.25, n_max=0.25)

    # IMU mounting-misalignment DR (match velocity): per-env constant rotation of
    # the IMU-derived actor obs; critic keeps the true values.
    if ENABLE_IMU_ORIENTATION_RANDOMIZATION:
        av = cfg.observations["actor"].terms["base_ang_vel"]
        av.func = superduck_mdp.base_ang_vel_imu_misaligned
        av.params = {"max_angle_deg": IMU_ORIENTATION_RANDOMIZATION_ANGLE}
        g = cfg.observations["actor"].terms[gravity_term_name]
        g.func = superduck_mdp.projected_gravity_imu_misaligned
        g.params = {"max_angle_deg": IMU_ORIENTATION_RANDOMIZATION_ANGLE}

    # 1-ctrl-step lag on joint_vel (Dynamixel present_velocity is ~1 period old).
    cfg.observations["actor"].terms["joint_vel"] = deepcopy(
        cfg.observations["actor"].terms["joint_vel"]
    )
    cfg.observations["actor"].terms["joint_vel"].delay_min_lag = 1
    cfg.observations["actor"].terms["joint_vel"].delay_max_lag = 1
    cfg.observations["actor"].terms["joint_vel"].delay_update_period = 0

    # Deepcopy joint_pos/joint_vel per group (they share base-template objects) so
    # the encoder-bias `biased` flag below applies to the actor only.
    passive_excluded = SceneEntityCfg("robot", joint_names=(r"^(?!passive_).*",))
    for grp in ("actor", "critic"):
        for term in ("joint_pos", "joint_vel"):
            cfg.observations[grp].terms[term] = deepcopy(cfg.observations[grp].terms[term])
            cfg.observations[grp].terms[term].params["asset_cfg"] = deepcopy(passive_excluded)

    # Encoder-bias DR (match velocity): actor sees joint_pos + per-env bias;
    # critic keeps the true joint pos.
    if ENABLE_ENCODER_BIAS:
        cfg.events["encoder_bias"].params["bias_range"] = ENCODER_BIAS_RANGE
        cfg.observations["actor"].terms["joint_pos"].params["biased"] = True
        cfg.observations["critic"].terms["joint_pos"].params["biased"] = False
    else:
        cfg.events.pop("encoder_bias", None)

    # ── Head pose command (commandable head control, like velocity/standup) ──
    cfg.commands["head_pose"] = superduck_mdp.UniformPoseCommandCfg(
        resampling_time_range=HEAD_POSE_CMD_RESAMPLE_S,
        ranges=(
            (-0.05, 0.05),    # neck_pitch
            (-0.05, 0.05),    # head_pitch
            (-0.07, 0.07),    # head_yaw
            (-0.015, 0.015),  # head_roll
        ),
    )

    # Command obs slots. head_command is the real head_pose command;
    # body_command stays zero-padded (body control not used here).
    # Layout parity with velocity/standup: [twist(3), head_pose(4), body_pose(6)].
    for group in ("actor", "critic"):
        cfg.observations[group].terms["head_command"] = ObservationTermCfg(
            func=mdp.generated_commands, params={"command_name": "head_pose"},
        )
        cfg.observations[group].terms["body_command"] = ObservationTermCfg(
            func=superduck_mdp.zero_command_padding, params={"dim": 6},
        )

    # ── Command: sit/stand posture flag in the twist slot ────────────────────
    # cmd = [sit_flag, 0, 0]; dwell-time resampling flips the posture mid-
    # episode. "Stand" is the all-zero command (deployment idle parity). The
    # runtime drives this by writing 0/1 into the vx slot of the command
    # buffer. Internally the term slews a target blend over POSTURE_RAMP_S
    # that the posture rewards track (see the constant's comment); the OBS
    # stays the raw binary flag.
    command = cfg.commands["twist"]
    command.rel_standing_envs = 0.0
    command.rel_heading_envs  = 0.0
    command.heading_command   = False
    command.ranges.heading    = None
    command.resampling_time_range = POSTURE_DWELL_S
    command.debug_vis = False
    cfg.commands["twist"] = superduck_mdp.SitStandCommandCfg(
        **{
            **vars(command),
            "sit_prob": SIT_PROB,
            "ramp_s":   POSTURE_RAMP_S,
            "sit_z":    SIT_Z,
            "stand_z":  STAND_Z,
            # Training-only sit-onset nudge: SIT issued from a stand gets a
            # gentle 0.06 m/s backward push held for 8 control steps (0.16 s).
            # Without it the descent almost never appears (3% of episodes), the
            # sit-side rewards get no samples, and the policy learns "standing
            # is fine until shoved" — exactly the real-robot complaint. It is a
            # perturbation, not a scripted descent: the policy still has to
            # produce the motion, the nudge just puts the rollouts in the basin.
            "nudge_speed": NUDGE_SPEED,
            "nudge_steps": NUDGE_STEPS,
            "nudge_prob":  NUDGE_PROB,
            "nudge_jitter": NUDGE_JITTER,
            # Rise-onset forward nudge — mirror of the sit nudge (see the
            # RISE_NUDGE_* comment above).
            "rise_nudge_speed": RISE_NUDGE_SPEED,
            "rise_nudge_steps": RISE_NUDGE_STEPS,
            "rise_nudge_prob":  RISE_NUDGE_PROB,
            "rise_nudge_jitter": RISE_NUDGE_JITTER,
        }
    )

    # ── Terminations ──────────────────────────────────────────────────────────
    # No fall termination: wobbles/tips during transitions must play out so the
    # policy experiences the impact/upright costs instead of a truncated episode.
    if "fell_over" in cfg.terminations:
        del cfg.terminations["fell_over"]
    cfg.terminations["nan_state"] = TerminationTermCfg(
        func=superduck_mdp.robot_state_is_nan,
        time_out=False,
    )

    # ── Events ────────────────────────────────────────────────────────────────
    # BAM (mjlab_frictionloss branch) writes per-env dof_frictionloss/dof_damping
    # every step; this no-op event registers those fields for per-world expansion.
    cfg.events["expand_bam_friction_fields"] = EventTermCfg(
        func=superduck_mdp.expand_bam_friction_fields,
        mode="startup",
    )

    cfg.events["reset_action_history"] = EventTermCfg(
        func=superduck_mdp.reset_action_history,
        mode="reset",
    )
    cfg.events["foot_friction"].params["asset_cfg"].geom_names = foot_frictions_geom_names
    cfg.events["foot_friction"].params["ranges"] = (0.7, 1.3)  # match velocity

    # Base reset: standing, just above the measured equilibrium (STAND_Z=0.115).
    cfg.events["reset_base"].params["pose_range"]["z"] = (0.11, 0.12)

    # Reset-state mix: 50% standing / 50% already seated (SIT keyframe with
    # joint/tilt noise). Combined with the independent 50/50 posture command
    # this trains all four cases — sit-from-stand, rise-from-sit, hold-stand,
    # hold-sit — and hands the policy both goal states' values directly (the
    # sit env's discovery-bootstrap lesson, extended to both ends).
    cfg.events["set_ground_state"] = EventTermCfg(
        func=superduck_mdp.set_random_ground_state,
        mode="reset",
        params={
            "face_down_prob":          0.0,
            "face_up_prob":            0.0,
            "sitting_prob":            0.5,
            "standing_prob":           0.5,
            "sitting_joint_overrides": SITTING_TARGET_OVERRIDES,
            "sitting_joint_noise_std": 0.10,           # ≈ 6° per joint
            "sitting_tilt_max":        math.radians(8),
            "sitting_z_min":           0.06,            # settles to the 0.060 rest
            "sitting_z_max":           0.075,
            "standing_z_min":          0.11,
            "standing_z_max":          0.12,
        },
    )

    # MuJoCo physics robustness (sit env's contact NaN fix). The standup XML
    # has full collisions on every body; the seated pose puts trunk + folded
    # legs + head all in close ground/self contact. Default nconmax=35 and
    # solver iters=10 overflow the contact solver on sit attempts → NaN →
    # nan_state terminations that punish the descent itself ("learn then
    # unlearn by iter 500" pattern).
    cfg.sim.nconmax = 200
    cfg.sim.mujoco.iterations = 30
    cfg.sim.mujoco.ls_iterations = 50

    if ENABLE_VELOCITY_PUSHES:
        interval = (0.5, 1.0) if play else VELOCITY_PUSH_INTERVAL_S
        cfg.events["push_robot"] = EventTermCfg(
            func=mdp.push_by_setting_velocity,
            mode="interval",
            interval_range_s=interval,
            params={
                "velocity_range": {
                    "x": VELOCITY_PUSH_RANGE,
                    "y": VELOCITY_PUSH_RANGE,
                },
                "asset_cfg": SceneEntityCfg("robot"),
            },
        )

    if ENABLE_SEATED_FALLBACK_HARDENING:
        # Both start disabled (prob 0 / zero kick) and are ramped by the
        # seated_head_jerk_prob / seated_tip_range curricula below.
        cfg.events["seated_head_jerk"] = EventTermCfg(
            func=superduck_mdp.seated_head_command_jerk,
            mode="interval",
            interval_range_s=SEATED_HEAD_JERK_INTERVAL_S,
            params={"prob": 0.0, "flip_frac": 0.5},
        )
        cfg.events["seated_tip"] = EventTermCfg(
            func=superduck_mdp.seated_backward_tip,
            mode="interval",
            interval_range_s=SEATED_TIP_INTERVAL_S,
            params={
                "ang_vel_range": (0.0, 0.0),
                "prob":          0.5,
                "lateral_frac":  0.3,
            },
        )

    if ENABLE_COM_RANDOMIZATION:
        # mjlab 1.3.0: stock dr.body_ipos (operation="add") reads the compile-time
        # default each reset → non-accumulating natively.
        cfg.events["randomize_com"] = EventTermCfg(
            func=dr.body_ipos,
            mode="reset",
            params={
                "asset_cfg": SceneEntityCfg("robot", body_names=("trunk_base",)),
                "operation": "add",
                "ranges": (-COM_RANDOMIZATION_RANGE, COM_RANDOMIZATION_RANGE),
            },
        )

    if ENABLE_HEAD_COM_RANDOMIZATION:
        cfg.events["randomize_head_com"] = EventTermCfg(
            func=dr.body_ipos,
            mode="reset",
            params={
                "asset_cfg": SceneEntityCfg("robot", body_names=HEAD_BODY_NAMES),
                "operation": "add",
                "ranges": (-HEAD_COM_RANDOMIZATION_RANGE, HEAD_COM_RANDOMIZATION_RANGE),
            },
        )

    if ENABLE_ARMATURE_RANDOMIZATION:
        cfg.events["randomize_armature"] = EventTermCfg(
            func=dr.joint_armature,
            mode="reset",
            params={
                "asset_cfg": SceneEntityCfg("robot", joint_names=(r".*",)),
                "operation": "scale",
                "ranges": ARMATURE_RANDOMIZATION_RANGE,
            },
        )

    if ENABLE_KP_RANDOMIZATION or ENABLE_KD_RANDOMIZATION:
        kp_range = KP_RANDOMIZATION_RANGE if ENABLE_KP_RANDOMIZATION else (1.0, 1.0)
        kd_range = KD_RANDOMIZATION_RANGE if ENABLE_KD_RANDOMIZATION else (1.0, 1.0)
        cfg.events["randomize_motor_gains"] = EventTermCfg(
            func=superduck_mdp.randomize_delayed_actuator_gains,
            mode="reset",
            params={
                "asset_cfg": SceneEntityCfg("robot"),
                "operation": "scale",
                "kp_range": kp_range,
                "kd_range": kd_range,
            },
        )

    if ENABLE_MASS_INERTIA_RANDOMIZATION:
        # match velocity: physics-consistent mass+inertia via pseudo_inertia
        # (alpha scales both by e^(2α), CoM untouched). Startup mode.
        _mi_lo, _mi_hi = MASS_INERTIA_RANDOMIZATION_RANGE
        cfg.events["randomize_mass_inertia"] = EventTermCfg(
            func=dr.pseudo_inertia,
            mode="startup",
            params={
                "asset_cfg": SceneEntityCfg("robot", body_names=("trunk_base",)),
                "alpha_range": (math.log(_mi_lo) / 2.0, math.log(_mi_hi) / 2.0),
            },
        )

    if ENABLE_JOINT_FRICTION_RANDOMIZATION:
        # match velocity: scale BAM's friction budget per-env via the
        # FrictionDRBamActuator hook (dof_frictionloss is zeroed under BAM).
        cfg.events["randomize_joint_friction"] = EventTermCfg(
            func=superduck_mdp.randomize_bam_friction,
            mode="reset",
            params={
                "asset_cfg": SceneEntityCfg("robot"),
                "scale_range": JOINT_FRICTION_RANDOMIZATION_RANGE,
            },
        )

    # NOTE: IMU mounting-misalignment is applied at the OBSERVATION level above
    # (matching velocity) — the old event-based randomize_imu_orientation wrote
    # site_quat, which under mjlab 1.3.0 is neither per-env nor read by the obs.

    # ── Terrain ───────────────────────────────────────────────────────────────
    if not rough:
        cfg.scene.terrain.terrain_type = "plane"
        cfg.scene.terrain.terrain_generator = None
    else:
        cfg.scene.terrain.terrain_type = "generator"
        cfg.scene.terrain.terrain_generator = SUPERDUCK_ROUGH_TERRAINS_CFG
        if play:
            cfg.scene.terrain.terrain_generator.curriculum = False
            cfg.scene.terrain.terrain_generator.num_cols = 5
            cfg.scene.terrain.terrain_generator.num_rows = 5

    # ── Curriculum ────────────────────────────────────────────────────────────
    if not rough:
        del cfg.curriculum["terrain_levels"]
    del cfg.curriculum["command_vel"]

    # Head pose command range curriculum — same per-joint widening as the
    # velocity/standup envs (5% → 100% of each joint's reachable delta).
    cfg.curriculum["head_pose_range"] = CurriculumTermCfg(
        func=superduck_mdp.pose_command_range_curriculum,
        params={
            "command_name": "head_pose",
            "range_stages": [
                {"step": 0,         "ranges": ((-0.05, 0.05),  (-0.05, 0.05),  (-0.07, 0.07),  (-0.015, 0.015))},
                {"step": 500 * 24,  "ranges": ((-0.17, 0.17),  (-0.17, 0.17),  (-0.21, 0.21),  (-0.047, 0.047))},
                {"step": 1000 * 24, "ranges": ((-0.39, 0.39),  (-0.39, 0.39),  (-0.49, 0.49),  (-0.11, 0.11))},
                {"step": 1500 * 24, "ranges": ((-0.72, 0.72),  (-0.72, 0.72),  (-0.91, 0.91),  (-0.20, 0.20))},
                {"step": 2000 * 24, "ranges": ((-1.10, 1.10),  (-1.10, 1.10),  (-1.40, 1.40),  (-0.31, 0.31))},
            ],
        },
    )

    # CoM-randomization range curricula — match velocity (trunk capped at ±15 mm,
    # head at ±10 mm, per the 2026-07 audit).
    if ENABLE_COM_RANDOMIZATION:
        cfg.curriculum["com_range"] = CurriculumTermCfg(
            func=superduck_mdp.com_range_curriculum,
            params={
                "event_name": "randomize_com",
                "range_stages": [
                    {"step": 0,         "range": 0.003},
                    {"step": 500 * 24,  "range": 0.005},
                    {"step": 1000 * 24, "range": 0.01},
                    {"step": 1500 * 24, "range": 0.015},
                ],
            },
        )

    if ENABLE_HEAD_COM_RANDOMIZATION:
        cfg.curriculum["head_com_range"] = CurriculumTermCfg(
            func=superduck_mdp.com_range_curriculum,
            params={
                "event_name": "randomize_head_com",
                "range_stages": [
                    {"step": 0,         "range": 0.003},
                    {"step": 500 * 24,  "range": 0.005},
                    {"step": 1000 * 24, "range": 0.01},
                ],
            },
        )

    # Push curriculum — delayed significantly (sit env lesson): a push
    # mid-transition tips the robot into configurations it can't recover from
    # before the motions have consolidated; early pushes made the sit policy
    # unlearn sitting and converge to "just stand doing nothing".
    if ENABLE_VELOCITY_PUSHES:
        cfg.curriculum["push_magnitude"] = CurriculumTermCfg(
            func=superduck_mdp.push_curriculum,
            params={
                "event_name": "push_robot",
                "push_stages": [
                    {"step": 0,         "velocity_range": {"x": (0.0, 0.0),    "y": (0.0, 0.0)}},
                    {"step": 1000 * 24, "velocity_range": {"x": (-0.05, 0.05), "y": (-0.05, 0.05)}},
                    {"step": 1500 * 24, "velocity_range": {"x": (-0.10, 0.10), "y": (-0.10, 0.10)}},
                    {"step": 2000 * 24, "velocity_range": {"x": (-0.20, 0.20), "y": (-0.20, 0.20)}},
                    {"step": 2500 * 24, "velocity_range": {"x": VELOCITY_PUSH_RANGE, "y": VELOCITY_PUSH_RANGE}},
                ],
            },
        )

    # action_rate curriculum — velocity's exact ramp (-0.1 → -1.0 by iter 1500).
    cfg.curriculum["action_rate_weight"] = CurriculumTermCfg(
        func=superduck_mdp.reward_weight,
        params={
            "reward_name":   "action_rate_l2",
            "weight_stages": [
                {"step": 0,          "weight": -0.1},
                {"step": 500 * 24,   "weight": -0.2},
                {"step": 750 * 24,   "weight": -0.4},
                {"step": 1000 * 24,  "weight": -0.6},
                {"step": 1250 * 24,  "weight": -0.8},
                {"step": 1500 * 24,  "weight": -1.0},
            ],
        },
    )

    # Descent-speed cap: squared excess, so the measured 0.43 m/s plop costs
    # ~4/step instead of ~0.3. POSITIVE weights — the function is self-negating
    # (see the sign-convention warning at the reward definitions).
    cfg.curriculum["descent_speed_weight"] = CurriculumTermCfg(
        func=superduck_mdp.reward_weight,
        params={
            "reward_name":   "descent_speed",
            "weight_stages": [
                {"step": 0,          "weight": 40.0},
                {"step": 500 * 24,   "weight": 60.0},
            ],
        },
    )

    # Rise-speed cap — introduced only AFTER the rise motion exists (the
    # standup attempt-tax lesson: any motion-tax during discovery makes
    # exploratory attempts net-negative and the skill is never found).
    # Pushed 750/1250 → 1500/2500: the rise needs a brief dynamic burst to
    # rock over the heels (vz > 0.08 for a few steps), and the first
    # sign-fixed run stalled in a head-down forward fold — a half-finished
    # rise — consistent with the cap taxing the final weight shift while it
    # was still being consolidated. Sit-direction gentleness doesn't depend
    # on this cap (descent_speed covers it), so late is cheap. If the rise
    # degrades when this kicks in, soften the final stage — never earlier.
    # RISE-INSTABILITY FIX (2026-11-12): final stage 10 -> 40 -> 70. Measured
    # rise on the @8750 ONNX: 0.26 s of near-dead time then a 0.2 s burst at
    # vz 0.30 (12 steps over this 0.08 cap, peak a_z 5.0 m/s^2); the average
    # (0.106 m/s) already matches the sit (0.083), only the burst reads as
    # "launching". rise_speed is the correct tool because it charges UPWARD vz
    # only — it cannot tax the sit's CoM-shift initiation (an |a_z| penalty
    # did, and cost the quiet-stand sit entirely). 70 at 0.30 m/s: ~2.5 total
    # for the burst vs the ~1.2 composite gain for arriving 0.2 s early.
    # 2026-11-12 (2): back to 750/1500 now that RISE_NUDGE_* supplies the CoM
    # shift at discovery — the nudge makes the rise findable, so the burst tax
    # no longer needs to wait; the explosive launch was still winning at 8000.
    cfg.curriculum["rise_speed_weight"] = CurriculumTermCfg(
        func=superduck_mdp.reward_weight,
        params={
            "reward_name":   "rise_speed",
            "weight_stages": [
                {"step": 0,          "weight": 0.0},
                {"step": 750 * 24,   "weight": 5.0},
                {"step": 1500 * 24,  "weight": 70.0},
            ],
        },
    )

    # Sit-nudge annealing — the nudge is a DISCOVERY crutch, not a permanent
    # part of the task. Deployment only writes the binary flag, so a policy that
    # needs the 0.10 m/s push never self-starts (2026-11-13 CPU rehearsal on the
    # @7500 ONNX: no descent with 0 / 0.03 / 0.06 m/s, full sit in 0.56 s at
    # 0.10 m/s). Paired with sit_onset_shift (which gives the shift a gradient),
    # the push is faded out so the un-pushed flips dominate again — the same
    # recipe used for the push_magnitude / action_rate curricula.
    # Steps are common_step_counter units (iterations * 24).
    # If the sit rate collapses when this hits 0, raise the final stage to 0.2
    # and stretch it — never go back to a constant 0.8.
    cfg.curriculum["sit_nudge_prob"] = CurriculumTermCfg(
        func=superduck_mdp.command_prob_curriculum,
        params={
            "command_name": "twist",
            "param":        "nudge_prob",
            "prob_stages": [
                {"step": 0,           "prob": NUDGE_PROB},
                {"step": 7000 * 24,   "prob": 0.3},
                {"step": 7500 * 24,  "prob": 0.0},
            ],
        },
    )

    # Seated fall-back hardening ramps — after the sit/rise exist (the
    # sitstand recipe has both by ~1250) and alongside the head range
    # reaching its full width (2000). Tip kicks ramp from "mostly catchable"
    # (≤ 3 rad/s) to "flops onto the back" (4 rad/s) so the policy learns
    # the catch first, then the recovery. If a seated metric steps DOWN at
    # these boundaries, stretch them — never earlier.
    if ENABLE_SEATED_FALLBACK_HARDENING:
        cfg.curriculum["seated_head_jerk_prob"] = CurriculumTermCfg(
            func=superduck_mdp.event_param_curriculum,
            params={
                "event_name": "seated_head_jerk",
                "param_stages": [
                    {"step": 0,         "params": {"prob": 0.0}},
                    {"step": 1500 * 24, "params": {"prob": 0.2}},
                    {"step": 2000 * 24, "params": {"prob": 0.4}},
                ],
            },
        )
        cfg.curriculum["seated_tip_range"] = CurriculumTermCfg(
            func=superduck_mdp.event_param_curriculum,
            params={
                "event_name": "seated_tip",
                "param_stages": [
                    {"step": 0,         "params": {"ang_vel_range": (0.0, 0.0)}},
                    {"step": 1500 * 24, "params": {"ang_vel_range": (1.0, 2.5)}},
                    {"step": 2000 * 24, "params": {"ang_vel_range": (1.5, 3.25)}},
                    {"step": 2500 * 24, "params": {"ang_vel_range": (2.0, 4.0)}},
                ],
            },
        )

    # Torque-rate anti-jitter — phased in once both transition motions exist.
    cfg.curriculum["torque_rate_weight"] = CurriculumTermCfg(
        func=superduck_mdp.reward_weight,
        params={
            "reward_name":   "joint_torque_rate_l2",
            "weight_stages": [
                {"step": 0,          "weight": 0.0},
                {"step": 750 * 24,   "weight": -5e-4},
                {"step": 1250 * 24,  "weight": -1e-3},
            ],
        },
    )

    return cfg


# ── RL runner config ──────────────────────────────────────────────────────────

SuperduckSitStandRlCfg = RslRlOnPolicyRunnerCfg(
    actor=RslRlModelCfg(
        hidden_dims=(512, 256, 128),
        activation="elu",
        obs_normalization=True,  # matches velocity; normalizer MUST be baked into ONNX by export.py
        distribution_cfg={
            "class_name": "GaussianDistribution",
            "init_std": 1.0,
            "std_type": "scalar",
        },
    ),
    critic=RslRlModelCfg(
        hidden_dims=(512, 256, 128),
        activation="elu",
        obs_normalization=True,
    ),
    algorithm=PpoWithSymmetryCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=0.01,
        num_learning_epochs=5,
        num_mini_batches=4,
        learning_rate=1.0e-3,
        schedule="adaptive",
        gamma=0.99,
        lam=0.95,
        desired_kl=0.01,
        max_grad_norm=1.0,
        symmetry_cfg=SYMMETRY_CFG if ENABLE_SYMMETRY else None,
    ),
    wandb_project="mjlab_superduck",
    experiment_name="superduck_sitstand",
    run_name="superduck_sitstand",
    save_interval=250,
    num_steps_per_env=24,
    max_iterations=15_000,
)
