#!/usr/bin/env python3
"""Phase 1 — Gazebo SDF → USD asset porting for the GrowSpace UWB Q1 stack.

Authors three ASCII USD (``.usda``) assets into ``q1_isaac_sim/usd/`` that mirror
the Gazebo Harmonic geometry one-for-one (center-origin coordinate frame, meters,
Z-up):

  crazyflie.usda          ← models/crazyflie/crazyflie.sdf
  q1_uwb_robot.usda       ← models/q1_uwb_robot/q1_uwb_robot.sdf
  q1_uwb_drone_room.usda  ← worlds/q1_uwb_drone_room.world (references crazyflie)

Why a builder (not hand-written USD or the Isaac SDF importer):
  * Reproducible + diffable — the source of truth is this script; the .usda
    outputs are regenerated, never hand-edited.
  * No simulator needed — authoring uses bare ``pxr`` (USD), so it runs under any
    interpreter that can import USD (the standalone ``usd-core`` wheel, or the
    Isaac Sim kit python). It does NOT require launching Isaac Sim.

Run (standalone usd-core, recommended for CI / regeneration):
    pip install --target=/tmp/usdlib usd-core
    PYTHONPATH=/tmp/usdlib python3 scripts/build_usd_assets.py

Or under the Isaac kit python:
    scripts/run_isaac_with_ros2.sh scripts/build_usd_assets.py

Coordinate frame: center-origin (anchor box centre = world (0,0)), per
worlds/q1_uwb_drone_room.world. Anchor box 6.44 x 6.29 m, drone room
7.04 x 6.89 m, ceiling 4.0 m.
"""
from __future__ import annotations

import os

from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

# ---------------------------------------------------------------------------
# Output location: <package>/usd/  (one level up from scripts/)
# ---------------------------------------------------------------------------
PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
USD_DIR = os.path.join(PKG_DIR, "usd")


# ---------------------------------------------------------------------------
# Stage + transform helpers
# ---------------------------------------------------------------------------
def new_stage(path: str, default_prim: str) -> Usd.Stage:
    stage = Usd.Stage.CreateNew(path)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(stage.DefinePrim(default_prim, "Xform"))
    return stage


def set_xform(prim, translate=None, rotate_xyz=None):
    """Apply translate then XYZ-euler rotate (degrees) ops to an Xformable prim."""
    xf = UsdGeom.Xformable(prim)
    if translate is not None:
        xf.AddTranslateOp().Set(Gf.Vec3d(*translate))
    if rotate_xyz is not None:
        xf.AddRotateXYZOp().Set(Gf.Vec3f(*rotate_xyz))
    return prim


# ---------------------------------------------------------------------------
# Material helper (UsdPreviewSurface — portable across USD/Isaac versions)
# ---------------------------------------------------------------------------
def make_material(stage, scope_path: str, name: str, rgb, opacity: float = 1.0):
    mat_path = f"{scope_path}/{name}"
    mat = UsdShade.Material.Define(stage, mat_path)
    shader = UsdShade.Shader.Define(stage, f"{mat_path}/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.6)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    if opacity < 1.0:
        shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(opacity)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def bind(prim, material):
    UsdShade.MaterialBindingAPI.Apply(prim.GetPrim()).Bind(material)


# ---------------------------------------------------------------------------
# Primitive gprim helpers (size args are FULL extents, like SDF <box><size>)
# ---------------------------------------------------------------------------
def add_box(stage, path, size_xyz, translate=None, rotate_xyz=None,
            material=None, color=None, collision=False, visible=True):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.CreateExtentAttr([(-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)])
    xf = UsdGeom.Xformable(cube)
    if translate is not None:
        xf.AddTranslateOp().Set(Gf.Vec3d(*translate))
    if rotate_xyz is not None:
        xf.AddRotateXYZOp().Set(Gf.Vec3f(*rotate_xyz))
    xf.AddScaleOp().Set(Gf.Vec3f(*size_xyz))  # unit cube -> box
    if color is not None:
        cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if material is not None:
        bind(cube, material)
    if collision:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    if not visible:
        UsdGeom.Imageable(cube).CreateVisibilityAttr(UsdGeom.Tokens.invisible)
    return cube


def add_cylinder(stage, path, radius, height, translate=None, rotate_xyz=None,
                 material=None, color=None, collision=False):
    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr(radius)
    cyl.CreateHeightAttr(height)
    cyl.CreateAxisAttr(UsdGeom.Tokens.z)
    cyl.CreateExtentAttr([(-radius, -radius, -height / 2.0),
                          (radius, radius, height / 2.0)])
    xf = UsdGeom.Xformable(cyl)
    if translate is not None:
        xf.AddTranslateOp().Set(Gf.Vec3d(*translate))
    if rotate_xyz is not None:
        xf.AddRotateXYZOp().Set(Gf.Vec3f(*rotate_xyz))
    if color is not None:
        cyl.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if material is not None:
        bind(cyl, material)
    if collision:
        UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
    return cyl


def add_sphere(stage, path, radius, translate=None, material=None,
               color=None, collision=False):
    sph = UsdGeom.Sphere.Define(stage, path)
    sph.CreateRadiusAttr(radius)
    sph.CreateExtentAttr([(-radius, -radius, -radius), (radius, radius, radius)])
    if translate is not None:
        UsdGeom.Xformable(sph).AddTranslateOp().Set(Gf.Vec3d(*translate))
    if color is not None:
        sph.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if material is not None:
        bind(sph, material)
    if collision:
        UsdPhysics.CollisionAPI.Apply(sph.GetPrim())
    return sph


def set_mass(prim, mass, diag_inertia=None):
    mapi = UsdPhysics.MassAPI.Apply(prim.GetPrim())
    mapi.CreateMassAttr(mass)
    if diag_inertia is not None:
        mapi.CreateDiagonalInertiaAttr(Gf.Vec3f(*diag_inertia))


# ===========================================================================
# 1) crazyflie.usda
# ===========================================================================
def build_crazyflie():
    path = os.path.join(USD_DIR, "crazyflie.usda")
    stage = new_stage(path, "/crazyflie")
    root = stage.GetPrimAtPath("/crazyflie")

    # Kinematic rigid body: the Python crazyflie_sim_node owns the 12-state
    # dynamics and teleports the pose each tick (matches Gazebo gravity=off +
    # set_pose). Kinematic => physics never fights the externally written pose.
    rb = UsdPhysics.RigidBodyAPI.Apply(root)
    rb.CreateKinematicEnabledAttr(True)
    set_mass(UsdGeom.Xformable(root), 0.027, (1e-5, 1e-5, 1e-5))

    mats = stage.DefinePrim("/crazyflie/Looks", "Scope")
    m_pcb = make_material(stage, "/crazyflie/Looks", "pcb", (0.15, 0.15, 0.15))
    m_arm = make_material(stage, "/crazyflie/Looks", "arm", (0.30, 0.30, 0.30))
    m_motor = make_material(stage, "/crazyflie/Looks", "motor", (0.40, 0.40, 0.40))
    m_prop = make_material(stage, "/crazyflie/Looks", "prop", (0.90, 0.90, 0.90), 0.4)

    geo = stage.DefinePrim("/crazyflie/visuals", "Scope")

    add_box(stage, "/crazyflie/visuals/pcb", (0.03, 0.03, 0.005),
            material=m_pcb, color=(0.15, 0.15, 0.15))
    add_box(stage, "/crazyflie/visuals/arm_x", (0.092, 0.006, 0.003),
            material=m_arm, color=(0.30, 0.30, 0.30))
    add_box(stage, "/crazyflie/visuals/arm_y", (0.006, 0.092, 0.003),
            material=m_arm, color=(0.30, 0.30, 0.30))

    corners = [(0.039, 0.039), (0.039, -0.039), (-0.039, 0.039), (-0.039, -0.039)]
    for i, (x, y) in enumerate(corners):
        add_cylinder(stage, f"/crazyflie/visuals/motor_{i}", 0.006, 0.008,
                     translate=(x, y, 0.005), material=m_motor,
                     color=(0.40, 0.40, 0.40))
        add_cylinder(stage, f"/crazyflie/visuals/prop_{i}", 0.023, 0.001,
                     translate=(x, y, 0.011), material=m_prop,
                     color=(0.90, 0.90, 0.90))

    # Single collision box (matches SDF <collision>), hidden from render.
    add_box(stage, "/crazyflie/collision", (0.092, 0.092, 0.03),
            collision=True, visible=False)

    stage.GetRootLayer().Save()
    return path


# ===========================================================================
# 2) q1_uwb_robot.usda  (diff-drive articulation)
# ===========================================================================
def build_robot():
    path = os.path.join(USD_DIR, "q1_uwb_robot.usda")
    stage = new_stage(path, "/q1_uwb_robot")
    root = stage.GetPrimAtPath("/q1_uwb_robot")  # == base_footprint frame
    UsdPhysics.ArticulationRootAPI.Apply(root)

    mats = stage.DefinePrim("/q1_uwb_robot/Looks", "Scope")
    m_base = make_material(stage, "/q1_uwb_robot/Looks", "base", (0.5, 0.5, 0.5))
    m_wheel = make_material(stage, "/q1_uwb_robot/Looks", "wheel", (0.2, 0.2, 0.2))
    m_caster = make_material(stage, "/q1_uwb_robot/Looks", "caster", (0.3, 0.3, 0.3))
    m_uwb = make_material(stage, "/q1_uwb_robot/Looks", "uwb", (0.0, 1.0, 0.0))

    # ---- base_link (rigid body at z=0.05) ----
    base = stage.DefinePrim("/q1_uwb_robot/base_link", "Xform")
    set_xform(base, translate=(0, 0, 0.05))
    UsdPhysics.RigidBodyAPI.Apply(base)
    set_mass(UsdGeom.Xformable(base), 5.0, (0.0292, 0.0417, 0.0567))
    add_box(stage, "/q1_uwb_robot/base_link/visual", (0.30, 0.26, 0.10),
            material=m_base, color=(0.5, 0.5, 0.5))
    add_box(stage, "/q1_uwb_robot/base_link/collision", (0.30, 0.26, 0.10),
            collision=True, visible=False)

    # ---- wheels (rigid body frame axis-aligned with base; spin about world Y).
    # Visual/collision cylinder is rotated -90deg about X so the disc faces Y,
    # keeping the wheel body frame clean for a Y-axis revolute joint. ----
    def make_wheel(side, y):
        link_path = f"/q1_uwb_robot/wheel_{side}_link"
        link = stage.DefinePrim(link_path, "Xform")
        set_xform(link, translate=(0, y, 0.05))
        UsdPhysics.RigidBodyAPI.Apply(link)
        set_mass(UsdGeom.Xformable(link), 0.5, (0.000325, 0.000325, 0.000625))
        add_cylinder(stage, f"{link_path}/visual", 0.05, 0.03, rotate_xyz=(-90, 0, 0),
                     material=m_wheel, color=(0.2, 0.2, 0.2))
        add_cylinder(stage, f"{link_path}/collision", 0.05, 0.03,
                     rotate_xyz=(-90, 0, 0), collision=True)
        return link

    make_wheel("left", 0.15)
    make_wheel("right", -0.15)

    # ---- caster (frictionless sphere, fixed — acts as a skid support) ----
    caster = stage.DefinePrim("/q1_uwb_robot/caster_link", "Xform")
    set_xform(caster, translate=(-0.12, 0, 0.025))
    UsdPhysics.RigidBodyAPI.Apply(caster)
    set_mass(UsdGeom.Xformable(caster), 0.2, (4e-5, 4e-5, 4e-5))
    add_sphere(stage, "/q1_uwb_robot/caster_link/visual", 0.025,
               material=m_caster, color=(0.3, 0.3, 0.3))
    add_sphere(stage, "/q1_uwb_robot/caster_link/collision", 0.025, collision=True)

    # ---- uwb tag link (green box at z=0.4, fixed) ----
    uwb = stage.DefinePrim("/q1_uwb_robot/uwb_link", "Xform")
    set_xform(uwb, translate=(0, 0, 0.4))
    UsdPhysics.RigidBodyAPI.Apply(uwb)
    set_mass(UsdGeom.Xformable(uwb), 0.01, (1e-6, 1e-6, 1e-6))
    add_box(stage, "/q1_uwb_robot/uwb_link/visual", (0.03, 0.03, 0.01),
            material=m_uwb, color=(0.0, 1.0, 0.0))

    # ---- joints ----
    joints = stage.DefinePrim("/q1_uwb_robot/joints", "Scope")

    def revolute(name, child_path, local_pos0):
        j = UsdPhysics.RevoluteJoint.Define(stage, f"/q1_uwb_robot/joints/{name}")
        j.CreateBody0Rel().SetTargets(["/q1_uwb_robot/base_link"])
        j.CreateBody1Rel().SetTargets([child_path])
        j.CreateAxisAttr("Y")
        j.CreateLocalPos0Attr(Gf.Vec3f(*local_pos0))   # in base_link frame
        j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))       # wheel centre
        return j

    revolute("wheel_left_joint", "/q1_uwb_robot/wheel_left_link", (0, 0.15, 0))
    revolute("wheel_right_joint", "/q1_uwb_robot/wheel_right_link", (0, -0.15, 0))

    def fixed(name, child_path, local_pos0):
        j = UsdPhysics.FixedJoint.Define(stage, f"/q1_uwb_robot/joints/{name}")
        j.CreateBody0Rel().SetTargets(["/q1_uwb_robot/base_link"])
        j.CreateBody1Rel().SetTargets([child_path])
        j.CreateLocalPos0Attr(Gf.Vec3f(*local_pos0))
        j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        return j

    # base_link is at z=0.05, so caster (z=0.025) is -0.025 below it; uwb +0.35.
    fixed("caster_joint", "/q1_uwb_robot/caster_link", (-0.12, 0, -0.025))
    fixed("uwb_joint", "/q1_uwb_robot/uwb_link", (0, 0, 0.35))

    stage.GetRootLayer().Save()
    return path


# ===========================================================================
# 3) q1_uwb_drone_room.usda  (scene, references crazyflie for the swarm)
# ===========================================================================
# Geometry constants (center-origin), copied from q1_uwb_drone_room.world.
ROOM_X, ROOM_Y = 7.04, 6.89          # drone room footprint
WALL_T, WALL_H = 0.15, 4.0           # wall thickness / ceiling height
WALL_HALF_X = ROOM_X / 2 + WALL_T / 2  # wall centre offset (= 3.595)
WALL_HALF_Y = ROOM_Y / 2 + WALL_T / 2  # = 3.445
ANCHORS = [  # (name, x, y, rgb)
    ("DC08_red", -3.22, -3.145, (1.0, 0.0, 0.0)),
    ("109F_green", 3.22, -3.145, (0.0, 1.0, 0.0)),
    ("4B24_yellow", -3.22, 3.145, (1.0, 1.0, 0.0)),
    ("568C_blue", 3.22, 3.145, (0.0, 0.0, 1.0)),
]
PADS = [  # (x, rgb), all at y=-2.0
    (-2.0, (0.9, 0.2, 0.2)), (-1.0, (0.2, 0.9, 0.2)), (0.0, (0.2, 0.2, 0.9)),
    (1.0, (0.9, 0.6, 0.0)), (2.0, (0.7, 0.0, 0.7)),
]


def build_room():
    path = os.path.join(USD_DIR, "q1_uwb_drone_room.usda")
    stage = new_stage(path, "/World")

    # ---- lighting ----
    sun = UsdLux.DistantLight.Define(stage, "/World/sun")
    sun.CreateIntensityAttr(2000.0)
    sun.CreateAngleAttr(0.53)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-55, 0, 25))
    dome = UsdLux.DomeLight.Define(stage, "/World/sky")
    dome.CreateIntensityAttr(400.0)

    env = stage.DefinePrim("/World/env", "Xform")
    mats = stage.DefinePrim("/World/Looks", "Scope")
    m_floor = make_material(stage, "/World/Looks", "floor", (0.88, 0.88, 0.83))
    m_wall = make_material(stage, "/World/Looks", "wall", (0.92, 0.92, 0.92))

    # ---- collision ground plane (large thin box at z=0) ----
    add_box(stage, "/World/env/ground", (100.0, 100.0, 0.02),
            translate=(0, 0, -0.01), color=(0.8, 0.8, 0.8), collision=True)

    # ---- visual floor ----
    add_box(stage, "/World/env/floor", (ROOM_X, ROOM_Y, 0.02),
            translate=(0, 0, 0.01), material=m_floor, color=(0.88, 0.88, 0.83))

    # ---- walls (4) ----
    walls = [
        ("north", (0, WALL_HALF_Y, WALL_H / 2), (ROOM_X, WALL_T, WALL_H)),
        ("south", (0, -WALL_HALF_Y, WALL_H / 2), (ROOM_X, WALL_T, WALL_H)),
        ("east", (WALL_HALF_X, 0, WALL_H / 2), (WALL_T, ROOM_Y, WALL_H)),
        ("west", (-WALL_HALF_X, 0, WALL_H / 2), (WALL_T, ROOM_Y, WALL_H)),
    ]
    for name, pos, size in walls:
        add_box(stage, f"/World/env/wall_{name}", size, translate=pos,
                material=m_wall, color=(0.92, 0.92, 0.92), collision=True)

    # ---- UWB anchors (visual spheres at box corners, z=0) ----
    anchors = stage.DefinePrim("/World/anchors", "Xform")
    for name, x, y, rgb in ANCHORS:
        mat = make_material(stage, "/World/Looks", f"anchor_{name}", rgb)
        # USD prim names cannot start with a digit, so prefix the anchor id.
        add_sphere(stage, f"/World/anchors/anchor_{name}", 0.08,
                   translate=(x, y, 0.0), material=mat, color=rgb)

    # ---- landing pads (row at y=-2.0) ----
    pads = stage.DefinePrim("/World/pads", "Xform")
    for i, (x, rgb) in enumerate(PADS):
        mat = make_material(stage, "/World/Looks", f"pad_{i}", rgb)
        add_cylinder(stage, f"/World/pads/pad_{i}", 0.12, 0.005,
                     translate=(x, -2.0, 0.025), material=mat, color=rgb)

    # ---- crazyflie swarm: reference the asset 4x at the first 4 pads ----
    swarm = stage.DefinePrim("/World/swarm", "Xform")
    for i in range(4):
        cf = stage.DefinePrim(f"/World/swarm/cf{i + 1}", "Xform")
        cf.GetReferences().AddReference("./crazyflie.usda")
        UsdGeom.Xformable(cf).AddTranslateOp().Set(
            Gf.Vec3d(PADS[i][0], -2.0, 0.05))

    stage.GetRootLayer().Save()
    return path


def main():
    os.makedirs(USD_DIR, exist_ok=True)
    # Overwrite cleanly each run (CreateNew errors if the file exists).
    for fn in ("crazyflie.usda", "q1_uwb_robot.usda", "q1_uwb_drone_room.usda"):
        fp = os.path.join(USD_DIR, fn)
        if os.path.exists(fp):
            os.remove(fp)
    print("crazyflie ->", build_crazyflie())
    print("robot     ->", build_robot())
    print("room      ->", build_room())


if __name__ == "__main__":
    main()
