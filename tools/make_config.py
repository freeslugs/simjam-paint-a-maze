#!/usr/bin/env python3
"""Write machine-configs/mujoco.json: the maze field, wall-block pool, rover, LIDAR and cameras.

    python3 tools/make_config.py [--pool N]

The field is GRID x GRID cells of CELL metres, centred on the world origin; the rover spawns in
the centre cell facing +y. Each wall block is a prop parked off the field until a maze places it.
"""
import argparse
import json
import os
from pathlib import Path

import sys
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parent.parent / "src"))
from models.maze import CELL_M as CELL, GRID, WALL_H_M as WALL_H  # noqa: E402
PARK_X = 10.0  # where unused blocks wait, off the field
# CC0 flagpole on a weighted 0.2 m disc (assets/README.md), 0.85 m tall, disc centre at the origin.
# ASSETS_REF=<branch> loads the assets from that branch instead of main, to try new ones before they merge.
ASSETS = f"https://raw.githubusercontent.com/freeslugs/simjam-paint-a-maze/{os.environ.get('ASSETS_REF', 'main')}/assets/"
FLAG_URL = ASSETS + "flag_goal_base.stl"
# Mars: CC0 ambientCG textures tinted rust (assets/README.md). Cameras show the images; the
# 3D SCENE viewer shows each part's colour, so the colours match the textures.
SAND_URL, ROCK_URL = ASSETS + "mars_sand.jpg", ASSETS + "mars_rock.jpg"
ROCK = [0.55, 0.24, 0.13]

p = argparse.ArgumentParser()
p.add_argument("--pool", type=int, default=GRID * GRID - 1)
p.add_argument("--gripper", action="store_true",
               help="put a Lite6 arm and gripper on the rover; the task becomes fetch the flag and bring it home")
p.add_argument("--debug-cams", action="store_true",
               help="add grip-cam (side) and grip-cam-top: close-ups of the test corridor's goal cell, to watch a grasp")
p.add_argument("--module", default="local", choices=["local", "registry"])
p.add_argument("--out", default=str(Path(__file__).resolve().parent.parent / "machine-configs" / "mujoco.json"))
args = p.parse_args()
if args.gripper:
    FLAG_URL = ASSETS + "flag_goal_grip.stl"  # same flag, pole thick enough for the gripper (tools/make_flag_grip.py)

half = GRID * CELL / 2
props = []
for i in range(args.pool):
    props.append({
        # Six rock shapes (tools/make_rocks.py; renamed when they change, since the sim caches meshes by URL): each fills its cell up to the LIDAR's height,
        # with a lumpy top. Origin 0.15 m above the base, where the module places walls.
        "name": f"block_{i:02d}", "type": "mesh", "mesh": ASSETS + f"boulder_{i % 6}.stl", "threshold": 0.1,
        "position": [PARK_X + (i % 9) * 0.8, (i // 9) * 0.8 - 3.5, WALL_H / 2],
        "mass": 500.0, "color": ROCK, "texture": ROCK_URL,
    })
# The goal marker: the flag standing in the middle of the goal cell.
# Parked off the field until a maze places them.
props += [
    {"name": "goal_flag", "type": "mesh", "mesh": FLAG_URL, "threshold": 0.1,
     "position": [PARK_X - 2, 1.5, 0.006], "mass": 0.3 if args.gripper else 3.0, "color": [0.9, 0.15, 0.15]},
]
# With the gripper the flag weighs 0.3 kg: the Lite6 lifts about 0.6 kg and holds the pole by friction.
# It stands just as well: mass spreads by volume, so the weighted disc keeps the centre of mass low.


def wall(name, x, y, sx, sy):
    return {"name": name, "api": "rdk:component:generic", "model": "viam-labs:mujoco-sim:obstacle",
            "frame": {"parent": "world", "translation": {"x": x * 1000, "y": y * 1000, "z": WALL_H * 500},
                      "geometry": {"type": "box", "x": sx * 1000, "y": sy * 1000, "z": WALL_H * 1000}},
            "attributes": {"world": "sim-world", "color": [0.4, 0.17, 0.09], "texture": ROCK_URL}}


t = 0.05
components = [
    {"name": "sim-world", "api": "rdk:component:generic", "model": "viam-labs:mujoco-sim:world",
     "attributes": {"props": props, "floor_texture": SAND_URL, "floor_texture_size": 1.5,
                    "lighting": {"skybox": [[0.85, 0.62, 0.45], [0.5, 0.27, 0.17]]}}},
    wall("wall-n", 0, half + t / 2, 2 * half + 2 * t, t),
    wall("wall-s", 0, -half - t / 2, 2 * half + 2 * t, t),
    wall("wall-e", half + t / 2, 0, t, 2 * half),
    wall("wall-w", -half - t / 2, 0, t, 2 * half),
    {"name": "rover", "api": "rdk:component:base", "model": "viam-labs:mujoco-sim:base",
     "frame": {"parent": "world"}, "attributes": {"world": "sim-world", "asset": "viam_rover"}},
    {"name": "lidar", "api": "rdk:component:camera", "model": "viam-labs:mujoco-sim:lidar",
     "frame": {"parent": "rover", "translation": {"x": 0, "y": 0, "z": 160}},
     "attributes": {"world": "sim-world", "range_max_m": 8}},
    {"name": "odometry", "api": "rdk:component:movement_sensor", "model": "viam-labs:mujoco-sim:movement_sensor",
     "frame": {"parent": "rover"}, "attributes": {"world": "sim-world", "base": "rover"}},
    {"name": "scene-cam", "api": "rdk:component:camera", "model": "viam-labs:mujoco-sim:camera",
     "frame": {"parent": "world", "translation": {"x": 0, "y": -2600, "z": 6200}},
     "attributes": {"world": "sim-world", "target": [0, 0, 0], "width": 1024, "height": 768}},
]
if args.gripper:
    # A Lite6 (with its own gripper) on the rover's top. The z and y are guesses to tune in the sim:
    # z is the rover's deck height above the floor, y how far ahead of its centre the arm's base sits.
    components += [
        {"name": "arm", "api": "rdk:component:arm", "model": "viam-labs:mujoco-sim:arm",
         "frame": {"parent": "rover", "translation": {"x": 0, "y": -40, "z": 120}},
         "attributes": {"world": "sim-world", "asset": "lite6"}},
        {"name": "gripper", "api": "rdk:component:gripper", "model": "viam-labs:mujoco-sim:gripper",
         "frame": {"parent": "arm", "translation": {"x": 0, "y": 0, "z": 81.1}},
         "attributes": {"world": "sim-world", "mount": "arm", "grip_force_n": 10}},
    ]
if args.debug_cams:
    # Close-ups of the test corridor's goal (cell 4,0; the flag at y = 2.0 m) to watch a grasp.
    components += [
        {"name": "grip-cam", "api": "rdk:component:camera", "model": "viam-labs:mujoco-sim:camera",
         "frame": {"parent": "world", "translation": {"x": 900, "y": 1750, "z": 500}},
         "attributes": {"world": "sim-world", "target": [0, 1.85, 0.3], "width": 800, "height": 600}},
        {"name": "grip-cam-top", "api": "rdk:component:camera", "model": "viam-labs:mujoco-sim:camera",
         "frame": {"parent": "world", "translation": {"x": 0, "y": 1600, "z": 1300}},
         "attributes": {"world": "sim-world", "target": [0, 1.9, 0.25], "width": 800, "height": 600}},
    ]
modules = [{"type": "registry", "name": "viam-labs_mujoco-sim", "module_id": "viam-labs:mujoco-sim", "version": "latest"}]
if args.module == "registry":
    modules.append({"type": "registry", "name": "hackathons_paint-a-maze", "module_id": "hackathons:paint-a-maze",
                    "version": "latest"})
else:
    modules.append({"type": "local", "name": "paint-a-maze",
                    "executable_path": str(Path(__file__).resolve().parent.parent / "run.sh")})
services = [{"name": "world-state", "api": "rdk:service:world_state_store", "model": "viam-labs:mujoco-sim:world_state",
             "attributes": {"world": "sim-world"}},
            {"name": "simjam-test", "api": "rdk:service:generic", "model": "hackathons:paint-a-maze:simjam-test",
             "attributes": {"world": "sim-world", "base": "rover", "lidar": "lidar", "odometry": "odometry"}}]
if args.gripper:
    attrs = services[-1]["attributes"]
    attrs.update({"arm": "arm", "gripper": "gripper", "motion": "builtin", "time_limit_s": 300})
    # The arm's moves are planned by the machine's default motion service, "builtin".
cfg = {"modules": modules, "components": components, "services": services}
Path(args.out).write_text(json.dumps(cfg, indent=2) + "\n")
print(f"wrote {args.out}: {len(props)} blocks, {len(components)} components")
