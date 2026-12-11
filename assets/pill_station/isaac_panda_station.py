"""Isaac Sim station: Franka Panda with the pill hopper bolted to the gripper.

Launch with Isaac Sim's Python, from the repository root:

    /path/to/isaac-sim/python.sh assets/pill_station/isaac_panda_station.py

The hopper asset frame is panda_hand. A fixed joint welds gripper_bracket to
the hand with identity. A 5 inch plate bolts to the flange and runs forward
beside the fingers. The mouth is at the end of that plate, turned 90 degrees
so it faces the gripper. The gripper stays in the scene. A bottle in the
fingers pours sideways into the mouth. feeder_roller is a velocity motor at
3 rad/s.
"""

from __future__ import annotations

import math
from pathlib import Path

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import omni.usd
from pxr import Gf, Usd, UsdGeom, UsdPhysics

REPO = Path(__file__).resolve().parents[2]
HOPPER_USD = REPO / "assets" / "pill_hopper" / "export" / "isaac" / "asset.usda"
BOTTLE_USD = REPO / "assets" / "pill_station" / "bottle" / "export" / "isaac" / "asset.usda"
TRAY_USD = REPO / "assets" / "pill_station" / "tray" / "export" / "isaac" / "asset.usda"

# Reach forward. Joint targets are radians. The bottle sits on the table in
# front of the base; pose the arm onto it in the viewport, then flip +Z down
# to pour.
READY_JOINTS = {
    "panda_joint1": 0.0,
    "panda_joint2": -0.45,
    "panda_joint3": 0.0,
    "panda_joint4": -2.1,
    "panda_joint5": 0.0,
    "panda_joint6": 1.7,
    "panda_joint7": 0.785,
}
BOTTLE_XYZ = (0.55, 0.0, 0.0)
TRAY_XYZ = (0.55, 0.22, 0.0)
MOTOR_RAD_S = 3.0


def _find(stage: Usd.Stage, name: str) -> Usd.Prim | None:
    for prim in stage.Traverse():
        if prim.GetName() == name:
            return prim
    return None


def _add_reference(usd_path: str, prim_path: str) -> None:
    try:
        import isaacsim.core.experimental.utils.stage as stage_utils
    except ImportError:
        import isaacsim.core.utils.stage as stage_utils
    try:
        stage_utils.add_reference_to_stage(usd_path=usd_path, path=prim_path)
    except TypeError:
        stage_utils.add_reference_to_stage(usd_path, prim_path)


def _reference_franka() -> None:
    from isaacsim.storage.native import get_assets_root_path

    root = get_assets_root_path()
    if not root:
        raise RuntimeError("Isaac Sim asset root was not found. Open Isaac Sim once so the assets path is set.")
    candidates = (
        f"{root}/Isaac/Robots_Multiphysics/FrankaRobotics/FrankaPanda/franka/franka.usda",
        f"{root}/Isaac/Robots/FrankaRobotics/FrankaPanda/franka.usd",
    )
    errors: list[str] = []
    for path in candidates:
        try:
            _add_reference(path, "/World/Arm")
            print(f"franka loaded from {path}")
            return
        except Exception as exc:
            errors.append(f"{path}: {exc}")
    raise RuntimeError("Could not load a Franka Panda asset. " + " | ".join(errors))


def _static_box(stage: Usd.Stage, path: str, size: Gf.Vec3d, translate: Gf.Vec3d) -> None:
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.AddTranslateOp().Set(translate)
    cube.AddScaleOp().Set(Gf.Vec3f(size[0], size[1], size[2]))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())


def _set_arm_pose(stage: Usd.Stage) -> None:
    for name, position in READY_JOINTS.items():
        prim = _find(stage, name)
        if prim is None:
            print(f"missing joint {name}")
            continue
        drive = UsdPhysics.DriveAPI.Get(prim, "angular") or UsdPhysics.DriveAPI.Apply(prim, "angular")
        drive.CreateTargetPositionAttr().Set(math.degrees(position))
        drive.CreateStiffnessAttr().Set(4000.0)
        drive.CreateDampingAttr().Set(400.0)


def _set_dispense_motor(stage: Usd.Stage, radians_per_second: float) -> None:
    prim = _find(stage, "feeder_roller")
    if prim is None or not prim.IsA(UsdPhysics.Joint):
        for candidate in stage.Traverse():
            if candidate.GetName() == "feeder_roller" and candidate.IsA(UsdPhysics.Joint):
                prim = candidate
                break
    if prim is None:
        print("feeder_roller joint was not found")
        return
    drive = UsdPhysics.DriveAPI.Get(prim, "angular") or UsdPhysics.DriveAPI.Apply(prim, "angular")
    drive.CreateTargetVelocityAttr().Set(math.degrees(radians_per_second))
    drive.CreateStiffnessAttr().Set(0.0)
    drive.CreateDampingAttr().Set(0.02)
    drive.CreateMaxForceAttr().Set(0.20)


def _weld_bracket(stage: Usd.Stage) -> None:
    hand = _find(stage, "panda_hand")
    bracket = _find(stage, "gripper_bracket")
    if hand is None or bracket is None:
        raise RuntimeError("panda_hand or gripper_bracket is missing")

    hopper = stage.GetPrimAtPath("/World/Hopper")
    world = UsdGeom.Xformable(hand).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    hopper_xf = UsdGeom.Xformable(hopper)
    hopper_xf.ClearXformOpOrder()
    hopper_xf.AddTransformOp().Set(world)

    joint = UsdPhysics.FixedJoint.Define(stage, "/World/HopperMount")
    joint.CreateBody0Rel().SetTargets([hand.GetPath()])
    joint.CreateBody1Rel().SetTargets([bracket.GetPath()])
    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
    joint.CreateLocalRot0Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
    joint.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    joint.CreateExcludeFromArticulationAttr().Set(True)

    # The adapter plate shares the flange face with the hand and link8.
    pairs = UsdPhysics.FilteredPairsAPI.Apply(bracket)
    rel = pairs.CreateFilteredPairsRel()
    for name in ("panda_hand", "panda_link8", "panda_leftfinger", "panda_rightfinger"):
        other = _find(stage, name)
        if other is not None:
            rel.AddTarget(other.GetPath())

    print("gripper_bracket welded to panda_hand; 5 in plate, mouth faces the gripper")


def build() -> None:
    for path in (HOPPER_USD, BOTTLE_USD, TRAY_USD):
        if not path.is_file():
            raise FileNotFoundError(path)

    _reference_franka()
    _add_reference(str(HOPPER_USD), "/World/Hopper")
    _add_reference(str(BOTTLE_USD), "/World/Bottle")
    _add_reference(str(TRAY_USD), "/World/Tray")

    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    _static_box(stage, "/World/Table", Gf.Vec3d(1.2, 0.8, 0.04), Gf.Vec3d(0.40, 0.0, -0.02))

    for path, xyz in (
        ("/World/Bottle", BOTTLE_XYZ),
        ("/World/Tray", TRAY_XYZ),
    ):
        prim = stage.GetPrimAtPath(path)
        xform = UsdGeom.Xformable(prim)
        xform.ClearXformOpOrder()
        xform.AddTranslateOp().Set(Gf.Vec3d(xyz[0], xyz[1], xyz[2]))

    _set_arm_pose(stage)
    _weld_bracket(stage)
    print(f"bottle at {BOTTLE_XYZ}, tray at {TRAY_XYZ}")


def main() -> None:
    build()
    import omni.timeline

    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    step = 0
    motor_on = False
    while simulation_app.is_running():
        simulation_app.update()
        step += 1
        if not motor_on and step == 180:
            _set_dispense_motor(omni.usd.get_context().get_stage(), MOTOR_RAD_S)
            motor_on = True
            print(f"dispense motor on at {MOTOR_RAD_S:.1f} rad/s")
    simulation_app.close()


if __name__ == "__main__":
    main()
