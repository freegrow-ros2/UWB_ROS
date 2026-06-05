"""Phase 2 — Crazyflie swarm RL task (``GrowSpace-CF-Swarm-v0``).

N Crazyflies share one airspace per env and must (a) hold a square formation
about a common centre and (b) not collide. A single centralised policy commands
all N drones (action = N x 4 thrust+moment; observation = N x per-drone state
plus the nearest-neighbour vector), so it is trained exactly like the hover /
follow tasks with rsl_rl PPO.

This is a from-scratch DirectRLEnv (the upstream QuadcopterEnv is single-robot),
but it mirrors that env's thrust/moment actuation and reward shaping. Built on
the dynamic CRAZYFLIE_CFG (cf2x.usd) like the other tasks.
"""
from __future__ import annotations

import gymnasium as gym
import torch

import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim import SimulationCfg
from isaaclab.terrains import TerrainImporterCfg
from isaaclab.utils import configclass

from isaaclab_assets import CRAZYFLIE_CFG  # isort: skip

# Square formation slot offsets (m) about the swarm centre, at FORM_ALT.
_SLOTS = [(0.6, 0.6), (0.6, -0.6), (-0.6, 0.6), (-0.6, -0.6)]
_N = len(_SLOTS)
_OBS_PER = 15  # lin_vel_b(3)+ang_vel_b(3)+proj_grav_b(3)+slot_rel(3)+nn_rel(3)


@configclass
class GsCfSwarmEnvCfg(DirectRLEnvCfg):
    episode_length_s = 12.0
    decimation = 2
    action_space = _N * 4
    observation_space = _N * _OBS_PER
    state_space = 0

    sim: SimulationCfg = SimulationCfg(dt=1 / 100, render_interval=decimation)
    terrain = TerrainImporterCfg(prim_path="/World/ground", terrain_type="plane",
                                 collision_group=-1, debug_vis=False)
    scene: InteractiveSceneCfg = InteractiveSceneCfg(
        num_envs=512, env_spacing=4.0, replicate_physics=True, clone_in_fabric=True)

    # one ArticulationCfg per drone (distinct prim + start slot)
    robots: list[ArticulationCfg] = [
        CRAZYFLIE_CFG.replace(prim_path=f"/World/envs/env_.*/Robot_{i}")
        for i in range(_N)
    ]

    thrust_to_weight = 1.9
    moment_scale = 0.01

    # envelope / formation
    form_alt = 1.2
    centre_xy_range = 1.8     # where the swarm centre can be sampled
    floor_death = 0.1
    ceiling = 4.0
    collision_dist = 0.30     # min allowed inter-drone distance (m)

    # reward scales
    slot_reward_scale = 15.0
    lin_vel_reward_scale = -0.05
    ang_vel_reward_scale = -0.01
    collision_reward_scale = -2.0

    # domain randomization (per env per drone; sim2real robustness)
    randomize_dynamics = True
    t2w_range: tuple = (1.6, 2.2)
    drag_range: tuple = (0.0, 0.3)
    obs_noise_std: float = 0.01


class GsCfSwarmEnv(DirectRLEnv):
    cfg: GsCfSwarmEnvCfg

    def __init__(self, cfg: GsCfSwarmEnvCfg, render_mode: str | None = None, **kw):
        super().__init__(cfg, render_mode, **kw)
        self._actions = torch.zeros(self.num_envs, gym.spaces.flatdim(self.single_action_space), device=self.device)
        self._thrust = torch.zeros(self.num_envs, _N, 3, device=self.device)
        self._moment = torch.zeros(self.num_envs, _N, 3, device=self.device)
        # Swarm centre per env; slot world goals derived from it.
        self._centre_w = torch.zeros(self.num_envs, 3, device=self.device)
        self._slots = torch.tensor(_SLOTS, device=self.device)  # (N,2)

        self._body_ids = [r.find_bodies("body")[0] for r in self._robots]
        mass = self._robots[0].root_physx_view.get_masses()[0].sum()
        g = torch.tensor(self.sim.cfg.gravity, device=self.device).norm()
        self._weight = (mass * g).item()

        self._episode_sums = {
            k: torch.zeros(self.num_envs, device=self.device)
            for k in ["slot", "lin_vel", "ang_vel", "collision"]
        }

        # Per-env per-drone randomized dynamics (default nominal until reset).
        self._t2w = torch.full((self.num_envs, _N), self.cfg.thrust_to_weight, device=self.device)
        self._drag = torch.zeros(self.num_envs, _N, device=self.device)

    def _setup_scene(self):
        self._robots = [Articulation(c) for c in self.cfg.robots]
        for i, r in enumerate(self._robots):
            self.scene.articulations[f"robot_{i}"] = r
        self.cfg.terrain.num_envs = self.scene.cfg.num_envs
        self.cfg.terrain.env_spacing = self.scene.cfg.env_spacing
        self._terrain = self.cfg.terrain.class_type(self.cfg.terrain)
        self.scene.clone_environments(copy_from_source=False)
        if self.device == "cpu":
            self.scene.filter_collisions(global_prim_paths=[self.cfg.terrain.prim_path])
        light = sim_utils.DomeLightCfg(intensity=2000.0, color=(0.75, 0.75, 0.75))
        light.func("/World/Light", light)

    # -- helpers --
    def _slot_world(self) -> torch.Tensor:
        """(num_envs, N, 3) world goal for each drone's formation slot."""
        goals = self._centre_w.unsqueeze(1).repeat(1, _N, 1)
        goals[:, :, :2] = goals[:, :, :2] + self._slots.unsqueeze(0)
        goals[:, :, 2] = self.cfg.form_alt
        return goals

    def _positions(self) -> torch.Tensor:
        """(num_envs, N, 3) world position of each drone."""
        return torch.stack([r.data.root_pos_w for r in self._robots], dim=1)

    def _pre_physics_step(self, actions: torch.Tensor):
        self._actions = actions.clone().clamp(-1.0, 1.0)
        a = self._actions.view(self.num_envs, _N, 4)
        self._thrust[:, :, 0] = 0.0
        self._thrust[:, :, 1] = 0.0
        self._thrust[:, :, 2] = self._t2w * self._weight * (a[:, :, 0] + 1.0) / 2.0
        if self.cfg.randomize_dynamics:
            vel_b = torch.stack([r.data.root_lin_vel_b for r in self._robots], dim=1)  # (E,N,3)
            self._thrust[:, :, :] += -self._drag.unsqueeze(-1) * vel_b
        self._moment[:, :, :] = self.cfg.moment_scale * a[:, :, 1:]

    def _apply_action(self):
        for i, r in enumerate(self._robots):
            r.permanent_wrench_composer.set_forces_and_torques(
                body_ids=self._body_ids[i],
                forces=self._thrust[:, i:i + 1, :],
                torques=self._moment[:, i:i + 1, :],
            )

    def _get_observations(self) -> dict:
        pos = self._positions()                       # (E,N,3)
        slots = self._slot_world()                    # (E,N,3)
        per = []
        for i, r in enumerate(self._robots):
            slot_rel = slots[:, i, :] - r.data.root_pos_w
            # nearest neighbour relative vector
            d = pos - pos[:, i:i + 1, :]               # (E,N,3)
            dist = torch.linalg.norm(d, dim=-1)        # (E,N)
            dist[:, i] = 1e6
            nn = torch.argmin(dist, dim=1)             # (E,)
            nn_rel = d[torch.arange(self.num_envs), nn]  # (E,3)
            per.append(torch.cat([
                r.data.root_lin_vel_b,
                r.data.root_ang_vel_b,
                r.data.projected_gravity_b,
                slot_rel,
                nn_rel,
            ], dim=-1))
        obs = torch.cat(per, dim=-1)
        if self.cfg.randomize_dynamics and self.cfg.obs_noise_std > 0.0:
            obs = obs + torch.randn_like(obs) * self.cfg.obs_noise_std
        return {"policy": obs}

    def _get_rewards(self) -> torch.Tensor:
        pos = self._positions()
        slots = self._slot_world()
        slot_d = torch.linalg.norm(slots - pos, dim=-1)          # (E,N)
        slot_r = (1 - torch.tanh(slot_d / 0.8)).sum(dim=1)
        lin = torch.stack([torch.sum(r.data.root_lin_vel_b ** 2, 1) for r in self._robots], 1).sum(1)
        ang = torch.stack([torch.sum(r.data.root_ang_vel_b ** 2, 1) for r in self._robots], 1).sum(1)
        # pairwise collision penalty (count of too-close unordered pairs)
        coll = torch.zeros(self.num_envs, device=self.device)
        for i in range(_N):
            for j in range(i + 1, _N):
                dij = torch.linalg.norm(pos[:, i] - pos[:, j], dim=-1)
                coll = coll + (dij < self.cfg.collision_dist).float()
        rewards = {
            "slot": slot_r * self.cfg.slot_reward_scale * self.step_dt,
            "lin_vel": lin * self.cfg.lin_vel_reward_scale * self.step_dt,
            "ang_vel": ang * self.cfg.ang_vel_reward_scale * self.step_dt,
            "collision": coll * self.cfg.collision_reward_scale * self.step_dt,
        }
        for k, v in rewards.items():
            self._episode_sums[k] += v
        return torch.sum(torch.stack(list(rewards.values())), dim=0)

    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        time_out = self.episode_length_buf >= self.max_episode_length - 1
        z = self._positions()[:, :, 2]                # (E,N)
        died = torch.logical_or(z < self.cfg.floor_death, z > self.cfg.ceiling).any(dim=1)
        return died, time_out

    def _reset_idx(self, env_ids):
        if env_ids is None or len(env_ids) == self.num_envs:
            env_ids = self._robots[0]._ALL_INDICES

        extras = dict()
        for key in self._episode_sums.keys():
            extras["Episode_Reward/" + key] = torch.mean(
                self._episode_sums[key][env_ids]) / self.max_episode_length_s
            self._episode_sums[key][env_ids] = 0.0
        self.extras["log"] = dict(extras)

        super()._reset_idx(env_ids)
        if len(env_ids) == self.num_envs:
            self.episode_length_buf = torch.randint_like(
                self.episode_length_buf, high=int(self.max_episode_length))
        self._actions[env_ids] = 0.0

        # Sample a new swarm centre within the envelope.
        r = self.cfg.centre_xy_range
        self._centre_w[env_ids, :2] = torch.zeros_like(self._centre_w[env_ids, :2]).uniform_(-r, r)
        self._centre_w[env_ids, :2] += self._terrain.env_origins[env_ids, :2]
        self._centre_w[env_ids, 2] = self.cfg.form_alt

        # Resample per-drone randomized dynamics.
        if self.cfg.randomize_dynamics:
            shape = (len(env_ids), _N)
            self._t2w[env_ids] = torch.zeros(shape, device=self.device).uniform_(*self.cfg.t2w_range)
            self._drag[env_ids] = torch.zeros(shape, device=self.device).uniform_(*self.cfg.drag_range)

        # Reset each drone to its slot (about the centre) with zero velocity.
        for i, rob in enumerate(self._robots):
            joint_pos = rob.data.default_joint_pos[env_ids]
            joint_vel = rob.data.default_joint_vel[env_ids]
            root = rob.data.default_root_state[env_ids].clone()
            root[:, :3] = self._centre_w[env_ids]
            root[:, 0] += self._slots[i, 0]
            root[:, 1] += self._slots[i, 1]
            rob.write_root_pose_to_sim(root[:, :7], env_ids)
            rob.write_root_velocity_to_sim(root[:, 7:], env_ids)
            rob.write_joint_state_to_sim(joint_pos, joint_vel, None, env_ids)
