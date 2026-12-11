"""Open pill bottle the Franka presses the hopper mouth onto.

Neck diameter is 44 mm so it enters the hopper mouth. The body shoulder is
56 mm, which the mouth cannot pass, so the push stops seated on the shoulder.
Tablets rest on the floor of the vial.
"""

from __future__ import annotations

import math

import cadquery as cq

from sdk import (
    ArticulatedObject,
    ArticulationType,
    AssetContext,
    BaseMode,
    Cylinder,
    Inertial,
    Origin,
    RigidBodyProperties,
    Sphere,
    TestContext,
    TestReport,
    estimate_mass_from_density,
    mesh_from_cadquery,
)

NECK_R = 0.022
BODY_R = 0.028
NECK_H = 0.018
BODY_H = 0.090
WALL = 0.0025
FLOOR_T = 0.004
PILL_R = 0.004
PILL_COUNT = 6
PLASTIC_DENSITY = 950.0
TABLET_DENSITY = 1200.0


def _bottle_shape() -> cq.Workplane:
    """One revolved wall so the neck and the body are a single solid."""

    height = BODY_H + NECK_H
    inner_neck = NECK_R - WALL
    inner_body = BODY_R - WALL
    profile = (
        cq.Workplane("XZ")
        .moveTo(BODY_R, 0.0)
        .lineTo(BODY_R, BODY_H)
        .lineTo(NECK_R, BODY_H)
        .lineTo(NECK_R, height)
        .lineTo(inner_neck, height)
        .lineTo(inner_neck, BODY_H - 0.002)
        .lineTo(inner_body, BODY_H - 0.002)
        .lineTo(inner_body, FLOOR_T)
        .lineTo(0.001, FLOOR_T)
        .lineTo(0.001, 0.0)
        .close()
    )
    return profile.revolve(360.0)


def _pill_slots() -> list[tuple[float, float, float]]:
    slots: list[tuple[float, float, float]] = []
    z = FLOOR_T + PILL_R
    ring = 0.012
    for index in range(PILL_COUNT):
        angle = index * math.tau / PILL_COUNT
        slots.append((ring * math.cos(angle), ring * math.sin(angle), z))
    return slots


def build_object_model() -> ArticulatedObject:
    assets = AssetContext.from_script(__file__)
    model = ArticulatedObject(name="pill_bottle", assets=assets, base_mode=BaseMode.FLOATING)
    model.meta["mode"] = "articulated"
    model.rotational_symmetry(6)
    model.physics_material(
        "pet",
        static_friction=0.40,
        dynamic_friction=0.28,
        restitution=0.08,
        density=PLASTIC_DENSITY,
    )
    model.physics_material(
        "tablet",
        static_friction=0.50,
        dynamic_friction=0.35,
        restitution=0.04,
        density=TABLET_DENSITY,
    )
    plastic = model.material(
        "amber_vial",
        rgba=(0.72, 0.42, 0.12, 1.0),
        roughness=0.25,
        transmission=0.65,
        ior=1.50,
    )
    tablet_finish = model.material("tablet_white", rgba=(0.94, 0.94, 0.90, 1.0), roughness=0.40)

    shape = _bottle_shape()
    solid = shape.val()
    mass = float(solid.Volume()) * PLASTIC_DENSITY
    center = solid.Center()
    bottle = model.part(
        "vial",
        inertial=Inertial.from_geometry(
            Cylinder(BODY_R, BODY_H + NECK_H),
            mass=mass,
            origin=Origin(xyz=(float(center.x), float(center.y), float(center.z))),
        ),
        rigid_body=RigidBodyProperties(physics_material="pet"),
    )
    bottle.visual(
        mesh_from_cadquery(shape, "pill_bottle", assets=assets),
        material=plastic,
        name="vial_shell",
    )

    pill_shape = Sphere(PILL_R)
    pill_mass = estimate_mass_from_density(pill_shape, TABLET_DENSITY)
    for index, xyz in enumerate(_pill_slots(), start=1):
        pill = model.part(
            f"pill_{index:02d}",
            inertial=Inertial.from_geometry(pill_shape, mass=pill_mass),
            rigid_body=RigidBodyProperties(physics_material="tablet"),
        )
        pill.visual(pill_shape, material=tablet_finish, name="tablet")
        model.articulation(
            f"pill_{index:02d}_seat",
            ArticulationType.FLOATING,
            bottle,
            pill,
            origin=Origin(xyz=xyz),
        )

    model.mount("vial", reason="stands on the pill station table")
    model.interaction(
        "lift_bottle",
        "pick",
        bottle,
        point=(0.0, -(BODY_R + 0.01), BODY_H * 0.5),
        approach=(0.0, -1.0, 0.0),
        closing=(0.0, 0.0, 1.0),
        width=0.05,
    )
    return model


def run_tests() -> TestReport:
    ctx = TestContext(object_model)
    for index in range(1, PILL_COUNT + 1):
        ctx.allow_overlap(
            "vial",
            f"pill_{index:02d}",
            reason="tablet rests on the vial floor",
        )
        center = ctx.part_world_position(f"pill_{index:02d}")
        ctx.check(
            f"pill_{index:02d} is inside the vial",
            center is not None
            and math.hypot(center[0], center[1]) + PILL_R < BODY_R - WALL
            and center[2] > FLOOR_T
            and center[2] < BODY_H,
        )
    bounds = ctx.part_world_aabb("vial")
    ctx.check("vial rests on z=0", bounds is not None and abs(bounds[0][2]) < 1e-6)
    ctx.check("neck is narrower than the body", NECK_R < BODY_R)
    return ctx.report()


object_model = build_object_model()
