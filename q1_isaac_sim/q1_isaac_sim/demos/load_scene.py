"""Headless (or GUI) Isaac Sim demo: load the ported drone-room USD scene.

Loads ``usd/q1_uwb_drone_room.usda`` (the Phase 1 port of the Gazebo world),
steps physics for a fixed duration, and logs a trace. Confirms the authored
assets open and simulate inside Isaac Sim itself (the offline
``validate_usd_assets.py`` only checks structure with bare USD).

Usage:
    scripts/run_isaac_with_ros2.sh -m q1_isaac_sim.demos.load_scene [--gui]
"""
from __future__ import annotations

import argparse
import os
import time
from pathlib import Path

from q1_isaac_sim.ros2_env import assert_env


def _default_scene() -> str:
    """Resolve the installed scene first, then fall back to the source tree."""
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory("q1_isaac_sim")
        cand = os.path.join(share, "usd", "q1_uwb_drone_room.usda")
        if os.path.exists(cand):
            return cand
    except Exception:
        pass
    # demos/ -> q1_isaac_sim/ -> package root -> usd/
    pkg_root = Path(__file__).resolve().parents[2]
    return str(pkg_root / "usd" / "q1_uwb_drone_room.usda")


def _trace_path() -> Path:
    return Path(os.environ.get("Q1_ISAAC_TRACE", "/tmp/load_scene.trace"))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--scene", default=_default_scene(),
                        help="USD scene to open.")
    parser.add_argument("--duration", type=float, default=20.0,
                        help="Wall seconds to simulate before shutdown.")
    parser.add_argument("--rate-hz", type=float, default=60.0,
                        help="Physics step rate.")
    parser.add_argument("--gui", action="store_true",
                        help="Launch Isaac Sim with the viewport window visible.")
    parser.add_argument("--screenshot", default=None,
                        help="Capture the viewport to this PNG after warmup. "
                             "Forces rendering on even in headless mode.")
    parser.add_argument("--cam-eye", default="2.5,2.5,8.0",
                        help="Viewport camera eye 'x,y,z'. Default looks down "
                             "into the open-top room from above the 4m walls.")
    parser.add_argument("--cam-target", default="0,0,0.1",
                        help="Viewport camera look-at target 'x,y,z'.")
    args = parser.parse_args()

    def _vec3(s):
        return [float(v) for v in s.split(",")]

    assert_env()
    # A screenshot needs the RTX renderer running even without a window.
    render = args.gui or bool(args.screenshot)
    scene = os.path.abspath(args.scene)
    if not os.path.exists(scene):
        raise FileNotFoundError(
            f"Scene not found: {scene}. Generate it with "
            "scripts/build_usd_assets.py first.")

    trace = _trace_path()
    trace.write_text("")

    def log(msg: str) -> None:
        with trace.open("a") as f:
            f.write(msg + "\n")

    log(f"step:scene={scene}")
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": not args.gui})
    log("step:simulation_app_ready")

    import omni.usd
    from omni.isaac.core import SimulationContext

    omni.usd.get_context().open_stage(scene)
    log("step:stage_opened")

    sim = SimulationContext(stage_units_in_meters=1.0)
    sim.set_simulation_dt(physics_dt=1.0 / args.rate_hz, rendering_dt=1.0 / 30.0)

    stage = omni.usd.get_context().get_stage()
    n_prims = sum(1 for _ in stage.Traverse())
    log(f"step:stage_prims={n_prims}")
    check = stage.GetPrimAtPath("/World/swarm/cf1/visuals")
    log(f"step:cf1_visuals_valid={bool(check and check.IsValid())}")

    sim.reset()
    sim.play()
    log("step:simulation_playing")

    # Frame the viewport camera to look down into the room (so the swarm,
    # landing pads and corner anchors are all in shot), not the default pose.
    if render:
        try:
            from isaacsim.core.utils.viewports import set_camera_view
            set_camera_view(eye=_vec3(args.cam_eye), target=_vec3(args.cam_target))
            log(f"step:camera_framed eye={args.cam_eye} target={args.cam_target}")
        except Exception as exc:  # noqa: BLE001
            log(f"step:camera_frame_failed={exc!r}")

    period = 1.0 / args.rate_hz
    t0 = time.time()
    i = 0
    shot_done = False
    while time.time() - t0 < args.duration:
        sim.step(render=render)
        app.update()

        # Capture once after a short warmup so RTX has resolved the frame.
        if args.screenshot and not shot_done and i == 90:
            try:
                from omni.kit.viewport.utility import (
                    capture_viewport_to_file, get_active_viewport)
                vp = get_active_viewport()
                capture_viewport_to_file(vp, os.path.abspath(args.screenshot))
                # Pump updates so the async capture flushes to disk.
                for _ in range(60):
                    app.update()
                log(f"step:screenshot={os.path.abspath(args.screenshot)}")
            except Exception as exc:  # noqa: BLE001 - report, keep running
                log(f"step:screenshot_failed={exc!r}")
            shot_done = True

        target = t0 + (i + 1) * period
        delay = target - time.time()
        if delay > 0:
            time.sleep(delay)
        i += 1
        if i % 300 == 0:
            log(f"step:tick:{i} wall={time.time() - t0:.1f}s")

    log(f"step:loop_done iterations={i}")
    sim.stop()
    app.close()
    log("step:closed")


if __name__ == "__main__":
    main()
