"""Helpers for running Isaac Sim 4.5 publishers/subscribers alongside the host's
ROS2 Humble stack.

The environment must be prepared by ``scripts/run_isaac_with_ros2.sh`` before
Python starts (env vars are read by the C++ FastDDS layer at init time). Call
``assert_env()`` near the top of any demo to fail fast when the wrapper was
skipped.

Critical runtime invariant
--------------------------
``isaacsim.core.SimulationContext.step()`` only advances physics. ROS2
OmniGraph publisher nodes (PublishClock, PublishTransformTree, CameraHelper,
...) are evaluated by the *application* update tick, not the physics step.
Each iteration of a publishing loop must call BOTH:

    sim.step(render=...)
    app.update()

Skipping ``app.update()`` results in publisher endpoints that appear in
``ros2 topic list`` but never send data.
"""
from __future__ import annotations

import os

REQUIRED_VARS = (
    "RMW_IMPLEMENTATION",
    "FASTRTPS_DEFAULT_PROFILES_FILE",
    "ROS_LOCALHOST_ONLY",
    "PYTHONPATH",
)


def assert_env() -> None:
    missing = [v for v in REQUIRED_VARS if not os.environ.get(v)]
    if missing:
        raise RuntimeError(
            "Isaac Sim ROS2 env is not prepared. Missing: "
            + ", ".join(missing)
            + ". Launch via scripts/run_isaac_with_ros2.sh."
        )
    if os.environ["RMW_IMPLEMENTATION"] != "rmw_fastrtps_cpp":
        raise RuntimeError(
            f"RMW_IMPLEMENTATION={os.environ['RMW_IMPLEMENTATION']!r}; "
            "expected 'rmw_fastrtps_cpp' for Isaac Sim 4.5 on Humble."
        )
    if "/opt/ros/humble" not in os.environ["PYTHONPATH"]:
        raise RuntimeError(
            "PYTHONPATH does not include /opt/ros/humble — Isaac Sim will "
            "fall back to its bundled rclpy and be invisible to external "
            "ros2 CLI tools."
        )


def enable_bridge() -> None:
    """Enable isaacsim.ros2.bridge. Call after SimulationApp() and before any
    OmniGraph node referencing the bridge."""
    from omni.isaac.core.utils.extensions import enable_extension

    enable_extension("isaacsim.ros2.bridge")
