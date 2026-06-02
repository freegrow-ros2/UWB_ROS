#!/usr/bin/env python3
"""Validate the Phase 1 USD assets without launching Isaac Sim.

Opens each generated ``.usda`` with bare ``pxr`` and asserts the structural
invariants we care about for the port: stage metadata (Z-up, meters), the
presence of the physics schemas, articulation joint wiring, and — for the room
scene — that the crazyflie references actually resolve to real geometry.

Run:
    PYTHONPATH=/tmp/usdlib python3 scripts/validate_usd_assets.py
    # or: scripts/run_isaac_with_ros2.sh scripts/validate_usd_assets.py
"""
from __future__ import annotations

import os
import sys

from pxr import Usd, UsdGeom, UsdPhysics

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
USD_DIR = os.path.join(PKG_DIR, "usd")

_failures: list[str] = []


def check(cond: bool, msg: str) -> None:
    status = "ok  " if cond else "FAIL"
    print(f"  [{status}] {msg}")
    if not cond:
        _failures.append(msg)


def open_stage(name: str) -> Usd.Stage:
    path = os.path.join(USD_DIR, name)
    stage = Usd.Stage.Open(path)
    assert stage, f"could not open {path}"
    return stage


def check_stage_meta(stage: Usd.Stage, label: str) -> None:
    check(UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.z, f"{label}: up-axis Z")
    check(abs(UsdGeom.GetStageMetersPerUnit(stage) - 1.0) < 1e-9,
          f"{label}: metersPerUnit 1.0")
    check(bool(stage.GetDefaultPrim()), f"{label}: has defaultPrim")


def has_api(prim, schema_name: str) -> bool:
    return schema_name in prim.GetAppliedSchemas()


def validate_crazyflie() -> None:
    print("crazyflie.usda")
    stage = open_stage("crazyflie.usda")
    check_stage_meta(stage, "crazyflie")
    root = stage.GetPrimAtPath("/crazyflie")
    check(has_api(root, "PhysicsRigidBodyAPI"), "crazyflie: rigid body")
    rb = UsdPhysics.RigidBodyAPI(root)
    kin = rb.GetKinematicEnabledAttr().Get()
    check(kin is True, "crazyflie: kinematic enabled")
    # 2 arms + pcb + 4 motors + 4 props = 11 visual gprims
    visuals = [p for p in stage.Traverse()
               if p.GetParent().GetPath() == "/crazyflie/visuals"]
    check(len(visuals) == 11, f"crazyflie: 11 visual prims (got {len(visuals)})")
    coll = stage.GetPrimAtPath("/crazyflie/collision")
    check(coll.IsValid() and has_api(coll, "PhysicsCollisionAPI"),
          "crazyflie: collision box present")


def validate_robot() -> None:
    print("q1_uwb_robot.usda")
    stage = open_stage("q1_uwb_robot.usda")
    check_stage_meta(stage, "robot")
    root = stage.GetPrimAtPath("/q1_uwb_robot")
    check(has_api(root, "PhysicsArticulationRootAPI"), "robot: articulation root")
    for link in ("base_link", "wheel_left_link", "wheel_right_link",
                 "caster_link", "uwb_link"):
        p = stage.GetPrimAtPath(f"/q1_uwb_robot/{link}")
        check(p.IsValid() and has_api(p, "PhysicsRigidBodyAPI"),
              f"robot: {link} rigid body")
    # Joints + body target resolution.
    for jname, jtype in (("wheel_left_joint", "PhysicsRevoluteJoint"),
                         ("wheel_right_joint", "PhysicsRevoluteJoint"),
                         ("caster_joint", "PhysicsFixedJoint"),
                         ("uwb_joint", "PhysicsFixedJoint")):
        jp = stage.GetPrimAtPath(f"/q1_uwb_robot/joints/{jname}")
        check(jp.IsValid() and jp.GetTypeName() == jtype,
              f"robot: {jname} is {jtype}")
        if jp.IsValid():
            j = UsdPhysics.Joint(jp)
            b0 = j.GetBody0Rel().GetTargets()
            b1 = j.GetBody1Rel().GetTargets()
            check(bool(b0) and stage.GetPrimAtPath(b0[0]).IsValid()
                  and bool(b1) and stage.GetPrimAtPath(b1[0]).IsValid(),
                  f"robot: {jname} body targets resolve")
    revs = [p for p in stage.Traverse()
            if p.GetTypeName() == "PhysicsRevoluteJoint"]
    check(len(revs) == 2, f"robot: 2 revolute wheel joints (got {len(revs)})")


def validate_room() -> None:
    print("q1_uwb_drone_room.usda")
    stage = open_stage("q1_uwb_drone_room.usda")
    check_stage_meta(stage, "room")
    for wall in ("north", "south", "east", "west"):
        p = stage.GetPrimAtPath(f"/World/env/wall_{wall}")
        check(p.IsValid() and has_api(p, "PhysicsCollisionAPI"),
              f"room: wall_{wall} collider")
    anchors = [p for p in stage.Traverse()
               if str(p.GetPath()).startswith("/World/anchors/anchor_")]
    check(len(anchors) == 4, f"room: 4 anchors (got {len(anchors)})")
    pads = [p for p in stage.Traverse()
            if str(p.GetPath()).startswith("/World/pads/pad_")]
    check(len(pads) == 5, f"room: 5 landing pads (got {len(pads)})")
    # Crazyflie references must compose in: each cfN should expose the visuals
    # scope from the referenced asset.
    for i in range(1, 5):
        cf = stage.GetPrimAtPath(f"/World/swarm/cf{i}")
        vis = stage.GetPrimAtPath(f"/World/swarm/cf{i}/visuals")
        check(cf.IsValid() and vis.IsValid(),
              f"room: cf{i} reference resolves (visuals present)")


def main() -> int:
    validate_crazyflie()
    validate_robot()
    validate_room()
    print()
    if _failures:
        print(f"VALIDATION FAILED: {len(_failures)} check(s)")
        return 1
    print("All USD asset checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
