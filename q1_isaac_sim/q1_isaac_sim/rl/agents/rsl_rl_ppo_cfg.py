"""rsl_rl PPO runner config for the Crazyflie hover task.

Mirrors Isaac Lab's upstream QuadcopterPPORunnerCfg (a known-good hover recipe)
with its own experiment name so checkpoints/logs land under
``logs/rsl_rl/gs_cf_hover``.
"""
from __future__ import annotations

from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import (
    RslRlOnPolicyRunnerCfg,
    RslRlPpoActorCriticCfg,
    RslRlPpoAlgorithmCfg,
)


def _ppo_policy():
    return RslRlPpoActorCriticCfg(
        init_noise_std=1.0,
        actor_obs_normalization=False,
        critic_obs_normalization=False,
        actor_hidden_dims=[64, 64],
        critic_hidden_dims=[64, 64],
        activation="elu",
    )


def _ppo_algorithm():
    return RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=0.0,
        num_learning_epochs=5,
        num_mini_batches=4,
        learning_rate=5.0e-4,
        schedule="adaptive",
        gamma=0.99,
        lam=0.95,
        desired_kl=0.01,
        max_grad_norm=1.0,
    )


@configclass
class GsCfHoverPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 24
    max_iterations = 300
    save_interval = 50
    experiment_name = "gs_cf_hover"
    policy = _ppo_policy()
    algorithm = _ppo_algorithm()


@configclass
class GsCfFollowPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 24
    max_iterations = 400  # moving target is a bit harder than static hover
    save_interval = 50
    experiment_name = "gs_cf_follow"
    policy = _ppo_policy()
    algorithm = _ppo_algorithm()


@configclass
class GsCfSwarmPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 24
    max_iterations = 500  # formation + collision avoidance is the hardest
    save_interval = 50
    experiment_name = "gs_cf_swarm"
    policy = _ppo_policy()
    algorithm = _ppo_algorithm()
