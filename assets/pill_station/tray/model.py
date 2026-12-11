"""Pill tray that surrounds the bottle and catches one tablet per well.

The center hole clears the bottle. Eight wells sit on a ring outside the
bottle shoulder, so the hopper chute can drop a tablet into a well no matter
which way the wrist is rolled.
"""

from __future__ import annotations

import math

import cadquery as cq

from sdk import (
    ArticulatedObject,
    AssetContext,
    BaseMode,
    Box,
    Inertial,
    Origin,
    RigidBodyProperties,
    TestContext,
    TestReport,
    mesh_from_cadquery,
)

TRAY_W = 0.180
TRAY_T = 0.012
CENTER_HOLE_R = 0.036
WELL_R = 0.007
WELL_DEPTH = 0.007
WELL_RING_R = 0.066
WELL_COUNT = 8
ABS_DENSITY = 1040.0


def _tray_shape() -> cq.Workplane:
    plate = cq.Workplane("XY").box(TRAY_W, TRAY_W, TRAY_T).translate((0.0, 0.0, TRAY_T / 2.0))
    hole = (
        cq.Workplane("XY")
        .circle(CENTER_HOLE_R)
        .extrude(TRAY_T + 0.004)
        .translate((0.0, 0.0, -0.002))
    )
    tray = plate.cut(hole)
    for index in range(WELL_COUNT):
        angle = index * math.tau / WELL_COUNT
        well = (
            cq.Workplane("XY")
            .circle(WELL_R)
            .extrude(WELL_DEPTH + 0.002)
            .translate((WELL_RING_R * math.cos(angle), WELL_RING_R * math.sin(angle), TRAY_T - WELL_DEPTH))
        )
        tray = tray.cut(well)
    return tray


def build_object_model() -> ArticulatedObject:
    assets = AssetContext.from_script(__file__)
    model = ArticulatedObject(name="pill_tray", assets=assets, base_mode=BaseMode.FLOATING)
    model.meta["mode"] = "static"
    model.rotational_symmetry(4)
    model.physics_material(
        "abs",
        static_friction=0.50,
        dynamic_friction=0.35,
        restitution=0.05,
        density=ABS_DENSITY,
    )
    finish = model.material("tray_white", rgba=(0.92, 0.93, 0.94, 1.0), roughness=0.45)
    shape = _tray_shape()
    solid = shape.val()
    mass = float(solid.Volume()) * ABS_DENSITY
    center = solid.Center()
    tray = model.part(
        "tray",
        inertial=Inertial.from_geometry(
            Box((TRAY_W, TRAY_W, TRAY_T)),
            mass=mass,
            origin=Origin(xyz=(float(center.x), float(center.y), float(center.z))),
        ),
        rigid_body=RigidBodyProperties(physics_material="abs"),
    )
    tray.visual(mesh_from_cadquery(shape, "pill_tray", assets=assets), material=finish, name="tray_body")
    model.mount("tray", reason="sits on the pill station table around the bottle")
    model.interaction(
        "lift_tray",
        "pick",
        tray,
        point=(0.0, -(TRAY_W / 2.0 + 0.01), TRAY_T / 2.0),
        approach=(0.0, -1.0, 0.0),
        closing=(0.0, 0.0, 1.0),
        width=0.08,
    )
    return model


def run_tests() -> TestReport:
    ctx = TestContext(object_model)
    bounds = ctx.part_world_aabb("tray")
    ctx.check("tray rests on z=0", bounds is not None and abs(bounds[0][2]) < 1e-6)
    ctx.check(
        "a well holds one tablet and not two",
        WELL_R > 0.004 and WELL_R * 2.0 < 0.016,
    )
    ctx.check(
        "center hole clears the bottle body",
        CENTER_HOLE_R > 0.028,
    )
    ctx.check(
        "wells sit outside the bottle",
        WELL_RING_R - WELL_R > 0.028,
    )
    return ctx.report()


object_model = build_object_model()
