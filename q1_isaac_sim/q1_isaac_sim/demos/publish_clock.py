"""Headless Isaac Sim demo: publish /clock for a fixed duration.

Verify externally (from a ROS2-sourced shell with matching ROS_DOMAIN_ID and
ROS_LOCALHOST_ONLY=1):
    ros2 topic list
    ros2 topic hz /clock
    ros2 topic echo /clock --once

Usage:
    scripts/run_isaac_with_ros2.sh -m q1_isaac_sim.demos.publish_clock [--duration 60]
"""
from __future__ import annotations

import argparse
import os
import time
from pathlib import Path

from q1_isaac_sim.ros2_env import assert_env, enable_bridge


def _trace_path() -> Path:
    return Path(os.environ.get("Q1_ISAAC_TRACE", "/tmp/publish_clock.trace"))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=30.0,
                        help="Wall seconds to publish before shutdown.")
    parser.add_argument("--rate-hz", type=float, default=60.0,
                        help="Wall-clock simulation step rate.")
    parser.add_argument("--gui", action="store_true",
                        help="Launch Isaac Sim with the viewport window visible.")
    args = parser.parse_args()

    assert_env()
    trace = _trace_path()
    trace.write_text("")

    def log(msg: str) -> None:
        with trace.open("a") as f:
            f.write(msg + "\n")

    log("step:imports")
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": not args.gui})
    log("step:simulation_app_ready")
    enable_bridge()
    log("step:bridge_enabled")

    import omni.graph.core as og
    import omni.timeline
    from omni.isaac.core import SimulationContext

    sim = SimulationContext(stage_units_in_meters=1.0)
    sim.set_simulation_dt(physics_dt=1.0 / args.rate_hz, rendering_dt=1.0 / 30.0)
    log("step:simulation_context_ready")

    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": "/World/ClockGraph", "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnTick", "omni.graph.action.OnPlaybackTick"),
                ("ReadTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ],
            keys.CONNECT: [
                ("OnTick.outputs:tick", "PublishClock.inputs:execIn"),
                ("ReadTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
            ],
            keys.SET_VALUES: [("PublishClock.inputs:topicName", "/clock")],
        },
    )
    log("step:clock_graph_created")

    sim.reset()
    sim.play()
    omni.timeline.get_timeline_interface().play()
    log("step:simulation_playing")

    period = 1.0 / args.rate_hz
    t0 = time.time()
    i = 0
    while time.time() - t0 < args.duration:
        sim.step(render=False)
        app.update()  # OmniGraph evaluation — see q1_isaac_sim/ros2_env.py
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
