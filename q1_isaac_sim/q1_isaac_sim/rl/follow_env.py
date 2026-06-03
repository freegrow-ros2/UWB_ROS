"""Phase 2 — Crazyflie follow-me RL task (``GrowSpace-CF-Follow-v0``).

Same drone, obs and action as the hover task, but the goal *moves*: it tracks a
virtual ground target (turtlebot / person) that wanders the anchor box at a
constant follow altitude. The policy must chase and hold station over it.

Built on :class:`GsCfHoverEnv` — only the goal dynamics change:
  * reset samples a start position + a random horizontal target velocity;
  * each control step the goal advances by that velocity and reflects off the
    envelope walls, with z pinned to ``follow_alt``.

The 12-dim observation already contains ``desired_pos_b`` (goal relative to the
body), so a moving goal needs no obs change — the policy sees the target move.
"""
from __future__ import annotations

import torch

from isaaclab.utils import configclass

from .hover_env import GsCfHoverEnv, GsCfHoverEnvCfg


@configclass
class GsCfFollowEnvCfg(GsCfHoverEnvCfg):
    # Constant altitude the drone holds above the moving ground target.
    follow_alt: float = 1.2
    # Horizontal target speed band (m/s).
    target_speed_min: float = 0.3
    target_speed_max: float = 0.8


class GsCfFollowEnv(GsCfHoverEnv):
    cfg: GsCfFollowEnvCfg

    def __init__(self, cfg: GsCfFollowEnvCfg, render_mode: str | None = None, **kw):
        super().__init__(cfg, render_mode, **kw)
        # Horizontal velocity of the virtual target, per env.
        self._target_vel = torch.zeros(self.num_envs, 2, device=self.device)

    def _reset_idx(self, env_ids):
        # Base sets a random goal (xy in +-range, random z) — reuse the xy as the
        # target start, then pin z to follow_alt and sample a wander velocity.
        super()._reset_idx(env_ids)
        if env_ids is None or len(env_ids) == self.num_envs:
            env_ids = self._robot._ALL_INDICES

        self._desired_pos_w[env_ids, 2] = self.cfg.follow_alt

        n = len(env_ids)
        ang = torch.zeros(n, device=self.device).uniform_(-torch.pi, torch.pi)
        spd = torch.zeros(n, device=self.device).uniform_(
            self.cfg.target_speed_min, self.cfg.target_speed_max)
        self._target_vel[env_ids, 0] = spd * torch.cos(ang)
        self._target_vel[env_ids, 1] = spd * torch.sin(ang)

    def _pre_physics_step(self, actions: torch.Tensor):
        # Advance the target, bouncing off the envelope, before applying the
        # action wrench (handled by the base class).
        origin = self._terrain.env_origins[:, :2]
        rel = self._desired_pos_w[:, :2] - origin
        rel = rel + self._target_vel * self.step_dt

        r = self.cfg.goal_xy_range
        over = rel.abs() > r
        self._target_vel = torch.where(over, -self._target_vel, self._target_vel)
        rel = rel.clamp(-r, r)

        self._desired_pos_w[:, :2] = origin + rel
        self._desired_pos_w[:, 2] = self.cfg.follow_alt

        super()._pre_physics_step(actions)
