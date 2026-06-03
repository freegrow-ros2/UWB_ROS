"""GrowSpace Crazyflie RL tasks (Isaac Lab).

IMPORTANT: importing the task modules pulls in Isaac Lab (and ``pxr``), which is
only available *after* ``SimulationApp`` has launched. So this package's
``__init__`` stays free of Isaac Lab imports — call :func:`register_tasks`
from a trainer once the app is up (see ``rl/train.py``).
"""
from __future__ import annotations


def register_tasks() -> None:
    """Register the GrowSpace-* gym environments. Call after the app launches."""
    import gymnasium as gym

    from .agents.rsl_rl_ppo_cfg import (
        GsCfFollowPPORunnerCfg,
        GsCfHoverPPORunnerCfg,
        GsCfSwarmPPORunnerCfg,
    )
    from .follow_env import GsCfFollowEnvCfg
    from .hover_env import GsCfHoverEnvCfg
    from .swarm_env import GsCfSwarmEnvCfg

    if "GrowSpace-CF-Hover-v0" in gym.registry:
        return

    gym.register(
        id="GrowSpace-CF-Hover-v0",
        entry_point="q1_isaac_sim.rl.hover_env:GsCfHoverEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": GsCfHoverEnvCfg,
            "rsl_rl_cfg_entry_point": GsCfHoverPPORunnerCfg,
        },
    )
    gym.register(
        id="GrowSpace-CF-Follow-v0",
        entry_point="q1_isaac_sim.rl.follow_env:GsCfFollowEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": GsCfFollowEnvCfg,
            "rsl_rl_cfg_entry_point": GsCfFollowPPORunnerCfg,
        },
    )
    gym.register(
        id="GrowSpace-CF-Swarm-v0",
        entry_point="q1_isaac_sim.rl.swarm_env:GsCfSwarmEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": GsCfSwarmEnvCfg,
            "rsl_rl_cfg_entry_point": GsCfSwarmPPORunnerCfg,
        },
    )
