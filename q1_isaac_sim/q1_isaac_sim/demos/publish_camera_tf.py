"""Headless Isaac Sim demo: publish /clock, /tf, and a camera image+info.

Topics:
  - /clock                       rosgraph_msgs/Clock
  - /tf                          tf2_msgs/TFMessage (world -> Cube, Camera)
  - /isaac/camera/image_raw      sensor_msgs/Image  (320x240 rgb)
  - /isaac/camera/camera_info    sensor_msgs/CameraInfo

External verification:
    ros2 topic list
    ros2 topic hz /isaac/camera/image_raw
    ros2 topic hz /tf
    ros2 topic echo /isaac/camera/camera_info --once

Usage:
    scripts/run_isaac_with_ros2.sh -m q1_isaac_sim.demos.publish_camera_tf [--duration 30]
"""
from __future__ import annotations

import argparse
import os
import time
from pathlib import Path

from q1_isaac_sim.ros2_env import assert_env, enable_bridge


def _trace_path() -> Path:
    return Path(os.environ.get("Q1_ISAAC_TRACE", "/tmp/publish_camera_tf.trace"))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--width", type=int, default=320)
    parser.add_argument("--height", type=int, default=240)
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

    app = SimulationApp({"headless": not args.gui, "renderer": "RayTracedLighting"})
    log("step:simulation_app_ready")
    enable_bridge()
    log("step:bridge_enabled")

    import numpy as np
    import omni.graph.core as og
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from omni.isaac.core import SimulationContext
    from omni.isaac.core.objects import DynamicCuboid
    from omni.isaac.sensor import Camera
    from pxr import UsdGeom, UsdLux

    sim = SimulationContext(stage_units_in_meters=1.0)
    sim.set_simulation_dt(physics_dt=1.0 / 60.0, rendering_dt=1.0 / 30.0)
    log("step:simulation_context_ready")

    stage = omni.usd.get_context().get_stage()
    UsdGeom.Xform.Define(stage, "/World")
    light = UsdLux.DistantLight.Define(stage, "/World/SkyLight")
    light.CreateIntensityAttr(2000.0)

    DynamicCuboid(
        prim_path="/World/Cube",
        name="cube",
        position=np.array([2.0, 0.0, 0.5]),
        size=1.0,
        color=np.array([0.8, 0.2, 0.2]),
    )

    camera = Camera(
        prim_path="/World/Camera",
        position=np.array([0.0, 0.0, 1.5]),
        frequency=30,
        resolution=(args.width, args.height),
    )
    camera.initialize()
    log("step:scene_ready")

    render_product = rep.create.render_product(
        camera.prim_path, resolution=(args.width, args.height),
    )
    # CameraHelper accepts a token (string path), not a HydraTexture object.
    render_product_path = (
        render_product.path if hasattr(render_product, "path") else str(render_product)
    )
    log(f"step:render_product_path={render_product_path}")

    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": "/World/RosGraph", "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnTick", "omni.graph.action.OnPlaybackTick"),
                ("ReadTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("PubClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
                ("PubTf", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                ("CamRgb", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                ("CamInfo", "isaacsim.ros2.bridge.ROS2CameraHelper"),
            ],
            keys.CONNECT: [
                ("OnTick.outputs:tick", "PubClock.inputs:execIn"),
                ("ReadTime.outputs:simulationTime", "PubClock.inputs:timeStamp"),
                ("OnTick.outputs:tick", "PubTf.inputs:execIn"),
                ("ReadTime.outputs:simulationTime", "PubTf.inputs:timeStamp"),
                ("OnTick.outputs:tick", "CamRgb.inputs:execIn"),
                ("OnTick.outputs:tick", "CamInfo.inputs:execIn"),
            ],
            keys.SET_VALUES: [
                ("PubClock.inputs:topicName", "/clock"),
                ("PubTf.inputs:topicName", "/tf"),
                ("CamRgb.inputs:type", "rgb"),
                ("CamRgb.inputs:topicName", "/isaac/camera/image_raw"),
                ("CamRgb.inputs:frameId", "isaac_camera"),
                ("CamRgb.inputs:renderProductPath", render_product_path),
                ("CamInfo.inputs:type", "camera_info"),
                ("CamInfo.inputs:topicName", "/isaac/camera/camera_info"),
                ("CamInfo.inputs:frameId", "isaac_camera"),
                ("CamInfo.inputs:renderProductPath", render_product_path),
            ],
        },
    )
    log("step:graph_created")

    og.Controller.attribute("/World/RosGraph/PubTf.inputs:targetPrims").set(
        ["/World/Cube", "/World/Camera"]
    )
    log("step:tf_targets_set")

    sim.reset()
    sim.play()
    omni.timeline.get_timeline_interface().play()
    log("step:simulation_playing")

    t0 = time.time()
    last_report = t0
    steps = 0
    while time.time() - t0 < args.duration:
        sim.step(render=True)
        app.update()
        steps += 1
        if time.time() - last_report > 5.0:
            last_report = time.time()
            log(f"step:tick steps={steps} wall={time.time() - t0:.1f}s")

    log(f"step:loop_done steps={steps}")
    sim.stop()
    app.close()
    log("step:closed")


if __name__ == "__main__":
    main()
