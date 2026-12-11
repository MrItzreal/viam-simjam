# viam-simjam

Hackathon project for the [Viam](https://www.viam.com/) robotics environment. This repo is a simulation of a robot arm grabbing a pill.

The scene is a Franka Panda in Isaac Sim. A pill hopper is bolted to the gripper, a bottle sits in reach of the fingers, and a tray catches tablets.

## Contents

| Path | What it is |
| --- | --- |
| `assets/pill_station/isaac_panda_station.py` | Isaac Sim station: arm, hopper, bottle, and tray |
| `assets/pill_hopper/` | Gripper-mounted hopper that feeds one tablet at a time |
| `assets/pill_station/bottle/` | Pill bottle |
| `assets/pill_station/tray/` | Tray the tablets land in |
| `assets/pill_station/renders/` | Preview images |

Each part is a `model.py`. Compiled URDF and USD live in that part's `export/` folder.

## Run the station

Use Isaac Sim's Python from the repo root:

```bash
/path/to/isaac-sim/python.sh assets/pill_station/isaac_panda_station.py
```

Rebuilding the models needs [USDCraft](https://github.com/NVlabs/USDCraft), which is not committed here:

```bash
git clone https://github.com/NVlabs/USDCraft.git third_party/USDCraft
```
