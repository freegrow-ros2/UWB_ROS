"""Phase 2 — Crazyflie hover RL task (``GrowSpace-CF-Hover-v0``).

A thin specialisation of Isaac Lab's built-in quadcopter hover task
(``isaaclab_tasks.direct.quadcopter``) adapted to the GrowSpace anchor box:

  * goal positions are sampled inside the anchor-box envelope (center-origin),
    not the generic +-2 m box;
  * the "died" ceiling matches the 4 m drone room instead of 2 m.

Everything else (12-dim obs, 4-dim thrust+moment action, distance/velocity
reward, CRAZYFLIE_CFG with rotor spin) is inherited unchanged so we build on a
known-good, debugged dynamics model rather than reinventing one.

This module imports Isaac Lab and therefore is only importable *after*
``SimulationApp`` has launched — import it from a trainer, never from ROS2 /
colcon code. See ``rl/train.py``.

Anchor box (see [[project-anchor-box]]): 6.44 x 6.29 m, center-origin, drone
room 7.04 x 6.89 m with a 4 m ceiling.
"""
from __future__ import annotations

import torch

from isaaclab.utils import configclass
from isaaclab_tasks.direct.quadcopter.quadcopter_env import (
    QuadcopterEnv,
    QuadcopterEnvCfg,
)


@configclass
class GsCfHoverEnvCfg(QuadcopterEnvCfg):
    # Smaller default fleet than the upstream 4096 — tuned for an RTX 3050
    # (4 GB) laptop. Override with --num_envs.
    def __post_init__(self):  # configclass calls this after field init
        if hasattr(super(), "__post_init__"):
            super().__post_init__()
        self.scene.num_envs = 1024

    # --- anchor-box envelope (center-origin, metres) ---
    # Half-extent for goal x/y sampling. Anchor box half is ~3.2 m; inset a bit.
    goal_xy_range: float = 3.0
    # Goal altitude band (well under the 4 m ceiling).
    goal_z_min: float = 0.5
    goal_z_max: float = 2.5
    # Termination bounds.
    floor_death: float = 0.1
    ceiling: float = 4.0

    # --- domain randomization (sim2real robustness; see [[project-isaac-sim-roadmap]]) ---
    # Sampled per-env at every reset. thrust_to_weight variation stands in for
    # both thrust-gain and mass mismatch (both scale accel/weight identically);
    # drag is a body-frame linear coefficient; obs noise models sensor jitter.
    randomize_dynamics: bool = True
    t2w_range: tuple = (1.6, 2.2)        # nominal thrust_to_weight is 1.9
    drag_range: tuple = (0.0, 0.3)       # N per (m/s), body frame
    obs_noise_std: float = 0.01


class GsCfHoverEnv(QuadcopterEnv):
    cfg: GsCfHoverEnvCfg

    def __init__(self, cfg: GsCfHoverEnvCfg, render_mode: str | None = None, **kw):
        super().__init__(cfg, render_mode, **kw)
        # Per-env randomized dynamics (default to nominal until first reset).
        self._t2w = torch.full((self.num_envs,), cfg.thrust_to_weight,
                               device=self.device)
        self._drag = torch.zeros(self.num_envs, device=self.device)

    def _pre_physics_step(self, actions: torch.Tensor):
        # Same actuation as the base env, but with per-env thrust-to-weight and
        # an added body-frame linear drag (domain randomization).
        self._actions = actions.clone().clamp(-1.0, 1.0)
        self._thrust[:, 0, 0] = 0.0
        self._thrust[:, 0, 1] = 0.0
        self._thrust[:, 0, 2] = self._t2w * self._robot_weight * (self._actions[:, 0] + 1.0) / 2.0
        if self.cfg.randomize_dynamics:
            self._thrust[:, 0, :] += -self._drag.unsqueeze(1) * self._robot.data.root_lin_vel_b
        self._moment[:, 0, :] = self.cfg.moment_scale * self._actions[:, 1:]

    def _get_observations(self) -> dict:
        obs = super()._get_observations()
        if self.cfg.randomize_dynamics and self.cfg.obs_noise_std > 0.0:
            p = obs["policy"]
            obs["policy"] = p + torch.randn_like(p) * self.cfg.obs_noise_std
        return obs

    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        time_out = self.episode_length_buf >= self.max_episode_length - 1
        z = self._robot.data.root_pos_w[:, 2]
        died = torch.logical_or(z < self.cfg.floor_death, z > self.cfg.ceiling)
        return died, time_out

    def _reset_idx(self, env_ids: torch.Tensor | None):
        # Let the base class reset robot state + log + resample its own goal,
        # then overwrite the goal with one drawn from the anchor-box envelope.
        super()._reset_idx(env_ids)
        if env_ids is None or len(env_ids) == self.num_envs:
            env_ids = self._robot._ALL_INDICES

        r = self.cfg.goal_xy_range
        self._desired_pos_w[env_ids, :2] = torch.zeros_like(
            self._desired_pos_w[env_ids, :2]).uniform_(-r, r)
        self._desired_pos_w[env_ids, :2] += self._terrain.env_origins[env_ids, :2]
        self._desired_pos_w[env_ids, 2] = torch.zeros_like(
            self._desired_pos_w[env_ids, 2]).uniform_(
                self.cfg.goal_z_min, self.cfg.goal_z_max)

        # Resample per-env randomized dynamics for the new episode.
        if self.cfg.randomize_dynamics:
            n = len(env_ids)
            self._t2w[env_ids] = torch.zeros(n, device=self.device).uniform_(
                *self.cfg.t2w_range)
            self._drag[env_ids] = torch.zeros(n, device=self.device).uniform_(
                *self.cfg.drag_range)
