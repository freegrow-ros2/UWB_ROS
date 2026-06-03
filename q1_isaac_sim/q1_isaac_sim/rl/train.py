"""Compact rsl_rl trainer for the GrowSpace Crazyflie tasks.

Self-contained (no Hydra, no isaaclab_tasks coupling): launch the app, register
our gym env, build the env + PPO runner, and train. Modeled on Isaac Lab's
``scripts/reinforcement_learning/rsl_rl/train.py``.

Usage (always through the kit wrapper so pxr/omni resolve):
    scripts/run_isaac_with_ros2.sh -m q1_isaac_sim.rl.train \
        --headless --num_envs 1024 --max_iterations 300

Smoke test (fast, proves the pipeline):
    scripts/run_isaac_with_ros2.sh -m q1_isaac_sim.rl.train \
        --headless --num_envs 64 --max_iterations 5

Checkpoints/logs: logs/rsl_rl/gs_cf_hover/<timestamp>/ (relative to CWD, which
the kit wrapper sets to $ISAACLAB_DIR).
"""
from __future__ import annotations

import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="Train a GrowSpace CF policy (rsl_rl).")
parser.add_argument("--task", type=str, default="GrowSpace-CF-Hover-v0")
parser.add_argument("--num_envs", type=int, default=None,
                    help="Override the env count (cfg default otherwise).")
parser.add_argument("--max_iterations", type=int, default=None,
                    help="Override PPO iterations (cfg default otherwise).")
parser.add_argument("--seed", type=int, default=1)
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()

# Launch the simulator BEFORE importing anything that touches pxr/omni/isaaclab.
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

# --- post-launch imports ---
import os  # noqa: E402
import time  # noqa: E402
from datetime import datetime  # noqa: E402

import importlib.metadata as _metadata  # noqa: E402

import gymnasium as gym  # noqa: E402
import torch  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from isaaclab_rl.rsl_rl import (  # noqa: E402
    RslRlVecEnvWrapper,
    handle_deprecated_rsl_rl_cfg,
)

from q1_isaac_sim.rl import register_tasks  # noqa: E402

register_tasks()  # gym.register the GrowSpace-* envs (needs the app up)

torch.backends.cuda.matmul.allow_tf32 = True
torch.backends.cudnn.allow_tf32 = True


def main() -> None:
    # Pull the env + agent cfg classes the task registered (works for every
    # GrowSpace-* task, not just hover).
    spec_kwargs = gym.spec(args_cli.task).kwargs
    env_cfg = spec_kwargs["env_cfg_entry_point"]()
    agent_cfg = spec_kwargs["rsl_rl_cfg_entry_point"]()

    if args_cli.num_envs is not None:
        env_cfg.scene.num_envs = args_cli.num_envs
    env_cfg.seed = args_cli.seed
    if args_cli.device is not None:
        env_cfg.sim.device = args_cli.device
    agent_cfg.seed = args_cli.seed
    if args_cli.max_iterations is not None:
        agent_cfg.max_iterations = args_cli.max_iterations
    # rsl-rl >= 3.x uses a new actor/critic config schema; migrate our
    # (upstream-style) deprecated ActorCritic cfg to it.
    agent_cfg = handle_deprecated_rsl_rl_cfg(
        agent_cfg, _metadata.version("rsl-rl-lib"))

    log_root = os.path.abspath(os.path.join("logs", "rsl_rl", agent_cfg.experiment_name))
    log_dir = os.path.join(log_root, datetime.now().strftime("%Y-%m-%d_%H-%M-%S"))
    os.makedirs(log_dir, exist_ok=True)
    print(f"[train] task={args_cli.task} num_envs={env_cfg.scene.num_envs} "
          f"iters={agent_cfg.max_iterations} log_dir={log_dir}", flush=True)

    env = gym.make(args_cli.task, cfg=env_cfg, render_mode=None)
    env = RslRlVecEnvWrapper(env)

    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=log_dir,
                            device=agent_cfg.device)

    t0 = time.time()
    runner.learn(num_learning_iterations=agent_cfg.max_iterations,
                 init_at_random_ep_len=True)
    print(f"[train] training done in {time.time() - t0:.1f}s -> {log_dir}", flush=True)

    env.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
