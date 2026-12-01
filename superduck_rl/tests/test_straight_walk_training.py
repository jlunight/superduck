"""Straight-walk command and reward invariants (no simulation required)."""

from types import SimpleNamespace

import torch

from mjlab_superduck.tasks import mdp
from mjlab_superduck.tasks.superduck_velocity_env_cfg import make_superduck_velocity_env_cfg


class _Commands:
    def __init__(self, term):
        self.term = term

    def get_command(self, name):
        assert name == "twist"
        return self.term.vel_command_b

    def get_term(self, name):
        assert name == "twist"
        return self.term


def _term(cmd, forward, targets):
    term = object.__new__(mdp.RelativeHeadingVelocityCommand)
    term._env = SimpleNamespace(device="cpu", num_envs=len(cmd))
    term.vel_command_b = torch.tensor(cmd, dtype=torch.float32)
    term.is_forward_env = torch.tensor(forward, dtype=torch.bool)
    term.is_standing_env = torch.zeros(len(cmd), dtype=torch.bool)
    term._target_heading_w = torch.tensor(targets, dtype=torch.float32)
    term.command_counter = torch.ones(len(cmd), dtype=torch.long)
    term._heading_max = 0.5
    return term


def test_forward_only_command_uses_starting_heading(monkeypatch):
    term = _term([[0.2, 0, 0], [0.2, 0, 0], [0.2, 0, 0]], [True, True, False], [0, 0, 0])
    term.is_standing_env[1] = True
    yaw = 0.4
    term.robot = SimpleNamespace(
        data=SimpleNamespace(root_link_quat_w=torch.tensor([
            [torch.cos(torch.tensor(yaw / 2)), 0, 0, torch.sin(torch.tensor(yaw / 2))],
            [1, 0, 0, 0],
            [1, 0, 0, 0],
        ]))
    )
    monkeypatch.setattr(mdp.VelocityCommandCommandOnly, "_resample_command", lambda self, ids: None)
    term._resample_command(torch.arange(3))
    # Latch is deferred to _update_command, when the post-reset state is fresh.
    assert term._pending_straight_latch.tolist() == [True, False, False]
    term._target_heading_w[1:] = 0.0  # not straight: keep the sampled target
    term._update_command()
    assert torch.isclose(term._target_heading_w[0], torch.tensor(yaw), atol=1e-6)
    assert torch.all(term.vel_command_b[:, 2] == 0)


def test_forward_reward_stays_active_while_correcting_and_resets_on_resample():
    term = _term([[0.2, 0, 0], [0.2, 0, 0]], [True, False], [0, 0])
    quat = torch.tensor([[1., 0, 0, 0], [1., 0, 0, 0]])
    pos = torch.zeros(2, 3)
    entity = SimpleNamespace(data=SimpleNamespace(root_link_quat_w=quat, root_link_pos_w=pos))
    env = SimpleNamespace(
        scene={"robot": entity}, command_manager=_Commands(term),
        episode_length_buf=torch.tensor([4, 4]), num_envs=2, device="cpu",
    )
    assert torch.allclose(mdp.heading_hold_straight_reward(env), torch.ones(2))

    yaw = 0.3
    entity.data.root_link_quat_w = torch.tensor([
        [torch.cos(torch.tensor(yaw / 2)), 0, 0, torch.sin(torch.tensor(yaw / 2))],
        [1, 0, 0, 0],
    ])
    entity.data.root_link_pos_w = torch.tensor([[0.1, 0.07, 0], [0, 0, 0]])
    term.vel_command_b[0, 2] = -yaw  # Heading error exceeds the old 0.08-rad gate.
    reward = mdp.heading_hold_straight_reward(env)
    assert reward[0] < 0.7
    assert reward[1] == 1  # Turning samples remain outside straight-only rewards.
    penalty = mdp.straight_cross_track_penalty(env)
    assert torch.isclose(penalty[0], torch.tensor(0.07), atol=1e-6)
    assert penalty[1] == 0

    term.command_counter[0] += 1
    term._target_heading_w[0] = yaw
    _, _, heading_err, _, cross_track = mdp._straight_reference_state(
        env, "twist", 0.05, 0.05, 0.08
    )
    assert torch.isclose(heading_err[0], torch.tensor(0.), atol=1e-6)
    assert torch.isclose(cross_track[0], torch.tensor(0.), atol=1e-6)

    entity.data.root_link_pos_w[0, 1] = 1.
    assert torch.isclose(mdp.straight_cross_track_penalty(env)[0], torch.tensor(0.25))


def test_training_cfg_keeps_straight_reward_small_and_forward_samples_explicit():
    cfg = make_superduck_velocity_env_cfg()
    assert cfg.commands["twist"].rel_forward_envs == 0.35
    cross_track = cfg.rewards["straight_cross_track"]
    assert cross_track.weight < 0
    assert cross_track.params["max_error"] == 0.25
    assert cfg.rewards["phase_contact"].params["phase_period"] == 2.0
    assert cfg.rewards["air_time"].params["threshold_min"] == 0.250
    assert cfg.rewards["air_time"].params["threshold_max"] == 0.440
