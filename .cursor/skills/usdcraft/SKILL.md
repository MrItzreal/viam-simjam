---
name: usdcraft
description: >-
  Authors simulation-ready Isaac Sim assets with the vendored NVIDIA USDCraft
  SDK and exports URDF, USDA, and USDZ. Use when the user asks for Isaac Sim,
  URDF, USD, USDCraft, a robot end effector, or the pill hopper dispenser.
---

# USDCraft for Isaac Sim assets

USDCraft lives at `third_party/USDCraft` (https://github.com/NVlabs/USDCraft, Apache-2.0). An asset is a `model.py` that builds an `ArticulatedObject`. Compile exports URDF and OpenUSD. Do not hand-edit exported URDF or USD; change `model.py` and compile again.

## Commands

Run from `third_party/USDCraft`. `uv` and Python 3.12 are required (`uv sync` once).

```bash
uv run usdcraft check /absolute/path/model.py
uv run usdcraft compile /absolute/path/model.py --output /absolute/path/export --no-render
```

`check` must pass before compile. `--no-render` skips preview images. A full `usdcraft generation` run needs `OPENAI_API_KEY` in `third_party/USDCraft/.env`; do not invent or write that key. PhysX action tests (`usdcraft eval`) need an NVIDIA GPU and Isaac Sim 6.2 / Isaac Lab 44, which this Mac does not provide. The exported USDA is still the Isaac asset.

Read `third_party/USDCraft/sdk/_docs/common/00_quickstart.md` before changing a model, then the geometry page the part needs. Units are metres, kilograms, and radians. A standalone asset uses `BaseMode.FLOATING`.

## Franka station

`assets/pill_station/isaac_panda_station.py` loads the Panda, welds `gripper_bracket` to `panda_hand`, and leaves the bottle and tray on the table. The gripper stays visible. Run it with Isaac Sim's Python:

```bash
/path/to/isaac-sim/python.sh assets/pill_station/isaac_panda_station.py
```

The hopper frame is `panda_hand`. `+Z` is the gripper axis. A flat adapter plate, 5 inches long, bolts to the flange and runs forward beside the fingers. The mouth is at the far end, turned 90 degrees so it faces the gripper (`-X`). A bottle in the fingers pours sideways into it. The flange foot is the ISO M6 pattern. The saddle bolts are 1/4-20. `feeder_roller` is the velocity motor; the script sets 3 rad/s after the stage starts. The tray's center hole clears the bottle and the wells catch tablets around it.

| Model | Isaac stage |
| --- | --- |
| Hopper | `assets/pill_hopper/export/isaac/asset.usda` |
| Bottle | `assets/pill_station/bottle/export/isaac/asset.usda` |
| Tray | `assets/pill_station/tray/export/isaac/asset.usda` |

## Pill hopper

`assets/pill_hopper/model.py` is the auto-dispensing end effector. Compiled files:

| File | Role |
| --- | --- |
| `assets/pill_hopper/export/model.urdf` | URDF |
| `assets/pill_hopper/export/isaac/asset.usda` | Isaac Sim / PhysX stage |
| `assets/pill_hopper/export/model.usdz` | Packed USD |

Mechanism, same idea as a paintball hopper or an FRC circular ball hopper, scaled to tablets:

- `gripper_bracket` is the root. Its frame is `panda_hand`. A flange foot carries 4× M6 clearance holes on a 50 mm circle (the Panda flange; the hand joint's −45° yaw puts those holes on the hand axes). A 1/4 in plate, 5 inches long, runs from that foot along `+Z` on the `+Y` side of the fingers. A 1/4-20 saddle at the far end holds the hopper.
- The mouth is a 100 mm opening at the end of the plate (z = 0.127 m), facing `−X` toward the gripper. The shell and the roller continue along `+X`.
- `hopper` is fixed to the bracket: wide flare, reservoir, shroud, and `+X` chute.
- `feeder_roller` is a urethane wheel. The joint axis is `−Y` because the shell was flipped so the inlet faces the gripper. Positive rotation still carries a pocket from that inlet to the `+X` chute.
- One dispense is `pi/2` radians (`dispense_one_pill`). Limits are `±4π`.
- Six 8 mm spherical tablets (`pill_01` … `pill_06`) are floating rigid bodies seated on an internal shelf. They are parented to the bracket so they collide with the shell and the roller.
- The funnel throat is 15 mm and the chute bore is 12 mm: one tablet fits, two side by side do not. The shroud keeps a tablet in its pocket until the exit window.

Tablets are spheres so PhysX singulates them. The shelf contact and the axle-in-cheek bearing are declared with `allow_overlap` in `run_tests`.

After editing the model, run `check`, then `compile` into `assets/pill_hopper/export`.
