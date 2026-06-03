"""Play a trained GrowSpace CF policy, export it to ONNX/JIT, and report how
well it hovers.

Loads the latest (or a given) checkpoint, exports the policy to
``<run>/exported/policy.{onnx,pt}`` (for the eventual crazyflie_driver_node
inference node), then runs it for a few hundred steps and prints the mean
distance-to-goal as a quantitative check that the policy actually hovers.

Usage (latest checkpoint of the latest gs_cf_hover run):
    scripts/run_isaac_with_ros2.sh -m q1_isaac_sim.rl.play --headless --num_envs 16
GUI + screenshot:
    scripts/run_isaac_with_ros2.sh -m q1_isaac_sim.rl.play --gui \
        --num_envs 16 --screenshot /tmp/hover.png
Specific checkpoint:
    scripts/run_isaac_with_ros2.sh -m q1_isaac_sim.rl.play --checkpoint /abs/model_299.pt
"""
from __future__ import annotations

import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="Play/export a GrowSpace CF policy.")
parser.add_argument("--task", type=str, default="GrowSpace-CF-Hover-v0")
parser.add_argument("--num_envs", type=int, default=16)
parser.add_argument("--checkpoint", type=str, default=None,
                    help="Absolute path to a model_*.pt. Default: latest of the "
                         "latest run under logs/rsl_rl/<experiment>/.")
parser.add_argument("--steps", type=int, default=500, help="Eval steps to run.")
parser.add_argument("--no_export", action="store_true", help="Skip ONNX/JIT export.")
parser.add_argument("--screenshot", type=str, default=None,
                    help="Capture viewport PNG after warmup (forces render).")
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()

# Launch BEFORE importing pxr/omni/isaaclab.
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

# --- post-launch imports ---
import glob  # noqa: E402
import importlib.metadata as _metadata  # noqa: E402
import os  # noqa: E402

import gymnasium as gym  # noqa: E402
import torch  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from isaaclab_rl.rsl_rl import (  # noqa: E402
    RslRlVecEnvWrapper,
    handle_deprecated_rsl_rl_cfg,
)

from q1_isaac_sim.rl import register_tasks  # noqa: E402

register_tasks()

from q1_isaac_sim.rl.agents.rsl_rl_ppo_cfg import GsCfHoverPPORunnerCfg  # noqa: E402
from q1_isaac_sim.rl.hover_env import GsCfHoverEnvCfg  # noqa: E402


def _latest_checkpoint(experiment: str) -> str:
    root = os.path.abspath(os.path.join("logs", "rsl_rl", experiment))
    runs = sorted(d for d in glob.glob(os.path.join(root, "*")) if os.path.isdir(d))
    if not runs:
        raise FileNotFoundError(f"No runs under {root}. Train first.")
    run = runs[-1]
    ckpts = glob.glob(os.path.join(run, "model_*.pt"))
    if not ckpts:
        raise FileNotFoundError(f"No model_*.pt in {run}.")
    # Highest iteration number wins.
    return max(ckpts, key=lambda p: int(os.path.basename(p)[6:-3]))


def main() -> None:
    # AppLauncher provides --headless; render when a window is shown or a
    # screenshot is requested.
    render = (not args_cli.headless) or bool(args_cli.screenshot)

    env_cfg = GsCfHoverEnvCfg()
    env_cfg.scene.num_envs = args_cli.num_envs
    agent_cfg = GsCfHoverPPORunnerCfg()
    agent_cfg = handle_deprecated_rsl_rl_cfg(
        agent_cfg, _metadata.version("rsl-rl-lib"))

    resume_path = args_cli.checkpoint or _latest_checkpoint(agent_cfg.experiment_name)
    resume_path = os.path.abspath(resume_path)
    print(f"[play] task={args_cli.task} checkpoint={resume_path}")

    env = gym.make(args_cli.task, cfg=env_cfg,
                   render_mode="rgb_array" if render else None)
    env = RslRlVecEnvWrapper(env)

    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None,
                            device=agent_cfg.device)
    runner.load(resume_path)
    policy = runner.get_inference_policy(device=env.unwrapped.device)

    if not args_cli.no_export:
        export_dir = os.path.join(os.path.dirname(resume_path), "exported")
        # rsl-rl >= 4.0 exposes runner-level exporters.
        runner.export_policy_to_jit(path=export_dir, filename="policy.pt")
        runner.export_policy_to_onnx(path=export_dir, filename="policy.onnx")
        print(f"[play] exported policy.onnx + policy.pt -> {export_dir}", flush=True)

    # Run the policy and measure hover accuracy (distance to goal).
    base = env.unwrapped
    obs = env.get_observations()
    dists = []
    shot_done = False
    for i in range(args_cli.steps):
        with torch.inference_mode():
            actions = policy(obs)
            obs, _, dones, _ = env.step(actions)
            policy.reset(dones)
        d = torch.linalg.norm(
            base._desired_pos_w - base._robot.data.root_pos_w, dim=1)
        dists.append(d.mean().item())

        if args_cli.screenshot and not shot_done and i == 120:
            try:
                from omni.kit.viewport.utility import (
                    capture_viewport_to_file, get_active_viewport)
                capture_viewport_to_file(
                    get_active_viewport(), os.path.abspath(args_cli.screenshot))
                for _ in range(60):
                    app_launcher.app.update()
                print(f"[play] screenshot -> {os.path.abspath(args_cli.screenshot)}")
            except Exception as exc:  # noqa: BLE001
                print(f"[play] screenshot failed: {exc!r}")
            shot_done = True

    # Report the steady-state accuracy (skip the first 100 settling steps).
    tail = dists[100:] if len(dists) > 100 else dists
    mean_d = sum(tail) / len(tail)
    print(f"[play] steps={args_cli.steps} mean_distance_to_goal(last "
          f"{len(tail)})={mean_d:.4f} m  min={min(dists):.4f} max={max(dists):.4f}",
          flush=True)

    env.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
