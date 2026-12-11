"""paint-a-maze: paint a maze, and a rover finds its way through it with its LIDAR.

The simjam-test service owns the maze. It places wall blocks in the MuJoCo world, drives the
rover through the maze, and serves the maze-painting page at http://localhost:<web_port>.

DoCommands (the three Sim Jam ones first):

    {"command": "reset"}   -> {"reset": true}        rover to the start, the saved maze's walls placed
    {"command": "run"}     -> {"passed", "summary", "metrics"}   solve the saved maze once
    {"command": "status"}  -> the last run's result

    {"command": "set_maze", "maze": {"grid": 9, "walls": [[c, r], ...], "goal": [c, r]}}
                           -> save the maze and place its walls (resets the rover)
    {"command": "get_maze"}             -> the saved maze
    {"command": "random_maze", "seed": optional int}   -> make, save and place a random maze
    {"command": "default_maze"}         -> back to the built-in maze
    {"command": "test_maze"}            -> the simplest maze: a straight corridor north to the goal
    {"command": "set_mode", "mode": "explore" | "known"}
                           -> explore: the rover sees with its LIDAR and knows only the goal (default)
                              known:   the rover is handed the maze and drives the A* route
    {"command": "state"}   -> everything the page draws: maze, mode, busy, rover telemetry, last result
    {"command": "stop"}    -> stop a run in progress
"""

import asyncio
import json
import math
import os
import time
from pathlib import Path
from typing import ClassVar, Mapping, Optional, Sequence, Tuple

from typing_extensions import Self
from viam.components.arm import Arm
from viam.components.base import Base
from viam.components.camera import Camera
from viam.components.generic import Generic as GenericComponent
from viam.components.gripper import Gripper
from viam.components.movement_sensor import MovementSensor
from viam.logging import getLogger
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.resource.types import Model, ModelFamily
from viam.services.generic import Generic
from viam.services.motion import Motion
from viam.utils import ValueTypes, struct_to_dict

from models import maze
from models.carry import (APPROACH_M, CARRY_HIGH, GRIP_SETTLE_S, LIFT_M, GRASP_TOOL, JAW_POLE, JAW_RETRIES, POLE_OFFSET_M, Carrier, CarryError,
                          pole_world_xy, rover_frame_xy)
from models.rover import Rover, Telemetry, segments, solve_explore, solve_known
from models.web import WebServer

LOGGER = getLogger(__name__)

CARRIER_MIN_RANGE_M = 0.2  # LIDAR returns closer than this are the arm, not a wall (a wall is 0.25 m away)
HOME_RADIUS_M = 0.45  # the flag counts as home within this of the start cell's centre


class SimJamTest(Generic, EasyResource):
    # The middle part is your module's name. scripts/rename.py sets it here, in meta.json and in the machine configs.
    MODEL: ClassVar[Model] = Model(ModelFamily("hackathons", "paint-a-maze"), "simjam-test")

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        resource = super().new(config, dependencies)
        resource.web = None
        resource.lock = asyncio.Lock()
        resource.busy = None
        resource.stop_requested = False
        resource.telemetry = Telemetry()
        resource.last_result = None
        resource.maze = None
        resource.mode = "explore"
        resource.has_flag = True
        resource.reconfigure(config, dependencies)
        return resource

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> Tuple[Sequence[str], Sequence[str]]:
        a = struct_to_dict(config.attributes)
        deps = [str(a.get(k, d)) for k, d in
                (("world", "sim-world"), ("base", "rover"), ("lidar", "lidar"), ("odometry", "odometry"))]
        if a.get("gripper"):  # optional: carry the flag home. Needs the arm and the motion service too.
            deps += [str(a["gripper"]), str(a.get("arm", "arm")), str(a.get("motion", "builtin"))]
        return deps, []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> None:
        a = struct_to_dict(config.attributes)
        self.world = dependencies[GenericComponent.get_resource_name(str(a.get("world", "sim-world")))]
        self.base = dependencies[Base.get_resource_name(str(a.get("base", "rover")))]
        self.lidar = dependencies[Camera.get_resource_name(str(a.get("lidar", "lidar")))]
        self.odometry = dependencies[MovementSensor.get_resource_name(str(a.get("odometry", "odometry")))]
        self.carrier = None
        if a.get("gripper"):
            self.carrier = Carrier(
                dependencies[Arm.get_resource_name(str(a.get("arm", "arm")))],
                dependencies[Gripper.get_resource_name(str(a["gripper"]))],
                dependencies[Motion.get_resource_name(str(a.get("motion", "builtin")))],
                frame=str(a.get("base", "rover")))
        self.block_prefix = str(a.get("block_prefix", "block_"))
        self.pool = int(a.get("block_pool", maze.GRID * maze.GRID - 1))
        self.time_limit_s = float(a.get("time_limit_s", 180))
        self.web_port = int(a.get("web_port", 8765))
        self.data_dir = Path(os.environ.get("VIAM_MODULE_DATA", Path.home() / ".paint-a-maze"))
        if self.maze is None:
            self.maze = self._load_saved("maze.json") or maze.DEFAULT_MAZE
            self.mode = (self._load_saved("mode.json") or {}).get("mode", "explore")
        if self.web is None:
            self.web = WebServer(self, self.web_port)
            asyncio.ensure_future(self.web.start())
        elif self.web.port != self.web_port:
            asyncio.ensure_future(self.web.restart(self.web_port))

    async def close(self):
        if self.web is not None:
            await self.web.stop()

    # ------------------------------------------------------------ saving

    def _load_saved(self, name: str) -> Optional[dict]:
        try:
            return json.loads((self.data_dir / name).read_text())
        except (OSError, ValueError):
            return None

    def _save(self, name: str, obj: dict):
        try:
            self.data_dir.mkdir(parents=True, exist_ok=True)
            (self.data_dir / name).write_text(json.dumps(obj))
        except OSError as e:
            LOGGER.warning(f"couldn't save {name}: {e}")

    # ------------------------------------------------------------ the scene

    def _block(self, i: int) -> str:
        return f"{self.block_prefix}{i:02d}"

    async def _place_walls(self):
        walls, goal = maze.parse_maze(self.maze)
        if len(walls) > self.pool:
            raise ValueError(f"the maze has {len(walls)} walls; the scene has {self.pool} blocks")
        z = maze.WALL_H_M / 2
        for i, cell in enumerate(sorted(walls)):
            x, y = maze.cell_center(cell)
            await self.world.do_command({"command": "set_prop_pose", "prop": self._block(i),
                                         "position": [x, y, z], "orientation_wxyz": [1, 0, 0, 0]})
        # The goal marker, if the scene has one (older configs don't): a pad, and the flag on its
        # weighted disc in the middle of the cell.
        gx, gy = maze.cell_center(goal)
        for prop, pos in (("goal_pad", [gx, gy, 0.0025]), ("goal_flag", [gx, gy, 0.006])):
            try:
                await self.world.do_command({"command": "set_prop_pose", "prop": prop, "position": pos,
                                             "orientation_wxyz": [1, 0, 0, 0]})
            except Exception as e:
                if "unknown prop" not in str(e):
                    raise
                if prop == "goal_flag":
                    self.has_flag = False

    async def _reset(self):
        # The world's reset sends the rover back to its spawn (the centre cell, facing north)
        # and every block back to its parking spot off the field; then the maze's walls go in.
        await self.world.do_command({"command": "reset"})
        await self._place_walls()
        self.telemetry = Telemetry(trail=[maze.START])
        if self.carrier is not None:
            try:
                await self.carrier.gripper.open()
                await self.carrier.stow()
            except Exception as e:
                LOGGER.warning(f"couldn't fold the arm after a reset: {e}")

    async def reset(self) -> dict:
        async with self.lock:
            self.busy = "reset"
            try:
                await self._reset()
            finally:
                self.busy = None
        self.last_result = None
        return {"reset": True}

    async def set_maze(self, m: dict) -> dict:
        walls, goal = maze.parse_maze(m)
        self.maze = maze.maze_dict(walls, goal)
        self._save("maze.json", self.maze)
        await self.reset()
        return {"maze": self.maze, "walls": len(walls)}

    # ------------------------------------------------------------ the test

    async def run_task(self) -> dict:
        await self._reset()
        walls, goal = maze.parse_maze(self.maze)
        optimal = maze.astar(walls, maze.START, goal)
        if optimal is None:
            return {"passed": False, "summary": "FAIL: this maze has no route from the start to the goal",
                    "metrics": {"mode": self.mode, "walls": len(walls)}}
        rover = Rover(self.base, self.lidar, self.odometry, self.telemetry)
        rover.goal = goal
        carrying = self.carrier is not None and self.has_flag
        if carrying:
            rover.min_range_m = CARRIER_MIN_RANGE_M  # the folded arm is in the LIDAR's view
        start = time.monotonic()
        if self.mode == "known":
            reached = await solve_known(rover, walls, goal)
        else:
            rover.ignore_xy = [(*maze.cell_center(goal), maze.FLAG_BASE_R_M + 0.05)]
            reached = await solve_explore(rover, goal, start + self.time_limit_s, lambda: self.stop_requested)
        t = self.telemetry
        brought_home = False
        flag_home_m = None
        if carrying and reached:
            try:
                brought_home = await self._fetch_flag(rover, walls, goal)
            except CarryError as e:
                t.message = str(e)
            flag_home_m = await self._flag_home_dist_m()
        elapsed = time.monotonic() - start
        best = (len(optimal) - 1) * (2 if carrying else 1)
        flag_tilt = await self._flag_tilt_deg()
        flag_ok = flag_tilt is None or flag_tilt < 15
        if reached and not flag_ok:
            t.message = f"knocked the flag over ({flag_tilt:.0f} degrees)"
        task_done = brought_home if carrying else bool(reached)
        passed = bool(task_done and flag_ok and t.wall_hits == 0 and elapsed <= self.time_limit_s)
        if passed and carrying:
            summary = (f"PASS: fetched the flag and brought it home in {elapsed:.1f} s, {t.cells_driven} cells "
                       f"driven (shortest round trip {best}), no wall hits [{self.mode}]")
        elif passed:
            summary = (f"PASS: reached the goal in {elapsed:.1f} s, {t.cells_driven} cells driven "
                       f"(shortest route {best}), no wall hits [{self.mode}]")
        else:
            why = t.message or ("hit a wall" if t.wall_hits else "didn't reach the goal")
            summary = f"FAIL: {why} after {elapsed:.1f} s, {t.cells_driven} cells driven [{self.mode}]"
        return {"passed": passed, "summary": summary,
                "metrics": {"mode": self.mode, "reached_goal": bool(reached), "solve_time_s": round(elapsed, 2),
                            "carry_flag": carrying, "flag_brought_home": brought_home,
                            "flag_home_dist_m": None if flag_home_m is None else round(flag_home_m, 2),
                            "cells_driven": t.cells_driven, "shortest_route_cells": best,
                            "route_efficiency": round(best / t.cells_driven, 3) if t.cells_driven else None,
                            "wall_hits": t.wall_hits, "lidar_scans": t.scans, "walls": len(walls),
                            "flag_tilt_deg": None if flag_tilt is None else round(flag_tilt, 1),
                            "time_limit_s": self.time_limit_s}}

    async def _flag_pose(self):
        r = await self.world.do_command({"command": "get_prop_pose", "prop": "goal_flag"})
        return r["pose"]

    async def _flag_home_dist_m(self) -> Optional[float]:
        """How far the flag stands from the middle of the start cell, in metres."""
        try:
            pose = await self._flag_pose()
        except Exception:
            return None
        sx, sy = maze.cell_center(maze.START)
        return math.hypot(pose["position"][0] - sx, pose["position"][1] - sy)

    async def _place_pole(self, rover: Rover, right: float, fwd: float, lift: float = 0.0):
        """Stand the flag upright with its pole at (right, forward) metres from the rover, the
        disc ahead of the pole (away from the rover)."""
        x, y, h = await rover.pose()
        hr = math.radians(h)
        fx, fy = math.cos(hr), math.sin(hr)            # rover forward
        rx, ry = math.sin(hr), -math.cos(hr)           # rover right
        px, py = x + right * rx + fwd * fx, y + right * ry + fwd * fy
        # The pole is at the prop's (-0.05, 0), off the heavy disc's centre. Turn the prop so the
        # disc sits to the rover's right of the pole, along the line between the jaws: held like
        # that, its weight can't swing the flag round the jaws.
        yaw = hr - math.pi / 2
        ox, oy = px - POLE_OFFSET_M[0] * rx, py - POLE_OFFSET_M[0] * ry
        await self.world.do_command({"command": "set_prop_pose", "prop": "goal_flag",
                                     "position": [ox, oy, 0.006 + lift],
                                     "orientation_wxyz": [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]})

    async def _stand_flag_up(self, over_deg: float = 5.0):
        """If the flag leans, stand it upright where it is (the plant)."""
        tilt = await self._flag_tilt_deg()
        if tilt is None or tilt < over_deg:
            return
        pose = await self._flag_pose()
        w, x, y, z = pose["orientation_wxyz"]
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        px, py = pose["position"][:2]
        await self.world.do_command({"command": "set_prop_pose", "prop": "goal_flag", "position": [px, py, 0.006],
                                     "orientation_wxyz": [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]})

    async def _plant(self, rover: Rover):
        """Lower the flag onto the floor, let go, back the jaws off and fold the arm, logging the
        flag's lean after each step."""
        c = self.carrier
        x, y, z = GRASP_TOOL
        async def lean(step):
            LOGGER.info(f"plant: {step}: flag leans {await self._flag_tilt_deg():.1f} deg")
        _, _, high = CARRY_HIGH[0]
        try:
            await c._move_tool(x, y, high, "out over the spot")  # out first, then straight down
        except Exception as e:
            LOGGER.warning(f"couldn't move out at carry height: {e}")
        await lean("out over the spot")
        await c._move_tool(x, y, z + LIFT_M, "lowering the flag")
        await lean("lowered to 6 cm")
        await c._move_tool(x, y, z + 0.005, "putting the flag down")
        await asyncio.sleep(0.5)
        await lean("on the floor")
        await c.gripper.open()
        await asyncio.sleep(0.3)
        await self._stand_flag_up(over_deg=2.0)  # settle it upright before the jaws pull away
        await asyncio.sleep(GRIP_SETTLE_S)
        await lean("jaws open")
        try:
            await c._move_tool(x, y - APPROACH_M, z, "backing off the pole")
        except Exception as e:
            LOGGER.warning(f"couldn't back off the pole: {e}")
        await asyncio.sleep(0.5)
        await lean("backed off")
        await c.stow()
        await asyncio.sleep(1.0)
        await lean("arm folded")

    async def _grip_flag(self, rover: Rover) -> bool:
        """Arm to the grasp pose, set the pole between its jaws, close. True if held."""
        await self.carrier.present()
        gx, gy, _ = GRASP_TOOL
        for ex, ey in JAW_RETRIES:
            await self._place_pole(rover, gx + JAW_POLE[0] + ex, gy + JAW_POLE[1] + ey)
            await asyncio.sleep(0.4)
            if await self.carrier.close():
                return True
            await self.carrier.gripper.open()
            await asyncio.sleep(0.4)
        return False

    async def grip_calibrate(self, dxs, dys) -> dict:
        """Debug: with the jaws open at GRASP_TOOL, place the pole at GRASP_TOOL + (dx, dy) for
        every pair and report where the jaws hold it."""
        rover = Rover(self.base, self.lidar, self.odometry, Telemetry(cell=self.telemetry.cell))
        await self.carrier.present()
        gx, gy, _ = GRASP_TOOL
        held = []
        for dy in dys:
            for dx in dxs:
                await self.carrier.gripper.open()
                await asyncio.sleep(0.4)
                await self._place_pole(rover, gx + dx, gy + dy)
                await asyncio.sleep(0.3)
                if await self.carrier.close():
                    held.append([round(dx, 4), round(dy, 4)])
        await self.carrier.gripper.open()
        return {"held": held, "pose": list(await rover.pose())}

    async def _fetch_flag(self, rover: Rover, walls, goal) -> bool:
        """The rover is in front of the flag: pick it up, back home along cells it knows are
        free, and plant the flag there. True if the flag ended up home, standing."""
        t = self.telemetry
        t.message = "picking up the flag"
        if not await self._grip_flag(rover):
            raise CarryError("the jaws didn't close on the pole")
        LOGGER.info(f"carry: gripped: flag leans {await self._flag_tilt_deg():.1f} deg")
        x, y, z = GRASP_TOOL
        await self.carrier._move_tool(x, y, z + LIFT_M, "lifting the flag")
        LOGGER.info(f"carry: lifted 6 cm: flag leans {await self._flag_tilt_deg():.1f} deg")
        await self.carrier.lift()
        LOGGER.info(f"carry: up high: flag leans {await self._flag_tilt_deg():.1f} deg")
        rover.carrying = True
        back = maze.return_path(goal, walls, None if self.mode == "known" else t.known_free)
        if back is None:
            raise CarryError("no known-free way back to the start")
        t.message = "carrying the flag home"
        t.path = back
        for heading_deg, n in segments(back):
            if not await rover.drive(heading_deg, n):
                return False
            LOGGER.info(f"carry: drove {n} cell(s): flag leans {await self._flag_tilt_deg():.1f} deg")
        # Face back the way it came, so the flag goes down on a cell known to be free.
        last_step = (back[-1][0] - back[-2][0], back[-1][1] - back[-2][1])
        came_from = next(h for h, s in maze.STEP.items() if s == (-last_step[0], -last_step[1]))
        await rover.face(came_from)
        t.message = "planting the flag"
        rover.carrying = False
        await self._plant(rover)
        t.message = ""
        return (await self._flag_home_dist_m() or 99.0) <= HOME_RADIUS_M

    async def _flag_tilt_deg(self) -> Optional[float]:
        """How far the flag leans from upright, in degrees; None if the scene has no flag."""
        if not self.has_flag:
            return None
        try:
            r = await self.world.do_command({"command": "get_prop_pose", "prop": "goal_flag"})
        except Exception:
            return None
        w, x, y, z = r["pose"]["orientation_wxyz"]
        up = max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))  # the flag's z-axis, world z component
        return math.degrees(math.acos(up))

    async def run(self) -> dict:
        start = time.monotonic()
        async with self.lock:
            self.busy = "run"
            self.stop_requested = False
            try:
                result = await self.run_task()
            except Exception as e:
                LOGGER.exception("run_task failed")
                result = {"passed": False, "summary": f"run_task raised {type(e).__name__}: {e}", "metrics": {}}
            finally:
                self.busy = None
                try:
                    await self.base.stop()
                except Exception:
                    pass
        result.setdefault("metrics", {})["run_time_s"] = round(time.monotonic() - start, 2)
        self.last_result = result
        return result

    async def status(self) -> dict:
        return self.last_result or {"passed": None, "summary": "no run yet", "metrics": {}}

    async def state(self) -> dict:
        return {"maze": self.maze, "start": list(maze.START), "grid": maze.GRID, "cell_m": maze.CELL_M,
                "mode": self.mode, "busy": self.busy, "rover": self.telemetry.as_dict(),
                "last_result": self.last_result}

    async def do_command(
        self,
        command: Mapping[str, ValueTypes],
        *,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "reset":
            return await self.reset()
        if cmd == "run":
            return await self.run()
        if cmd == "status":
            return await self.status()
        if cmd == "state":
            return await self.state()
        if cmd == "stop":
            self.stop_requested = True
            return {"stopping": self.busy == "run"}
        if cmd == "scan":  # debug: one LIDAR scan from where the rover is, as grid cells
            rover = Rover(self.base, self.lidar, self.odometry, Telemetry(cell=self.telemetry.cell))
            walls, free = await rover.scan()
            return {"pose": list(await rover.pose()), "walls": sorted(map(list, walls)), "free": sorted(map(list, free))}
        if self.busy:
            raise ValueError(f"busy ({self.busy}); try again when it finishes")
        if cmd == "grip_calibrate":  # debug: where do the jaws at GRASP_TOOL hold the pole?
            if self.carrier is None:
                raise ValueError("no arm configured")
            async with self.lock:
                return await self.grip_calibrate(command.get("dxs", [i * 0.006 - 0.03 for i in range(11)]),
                                                 command.get("dys", [i * 0.01 - 0.10 for i in range(10)]))
        if cmd == "set_maze":
            return await self.set_maze(dict(command["maze"]))
        if cmd == "get_maze":
            return self.maze
        if cmd == "random_maze":
            seed = command.get("seed")
            return await self.set_maze(maze.random_maze(seed=int(seed) if seed is not None else None))
        if cmd == "default_maze":
            return await self.set_maze(maze.DEFAULT_MAZE)
        if cmd == "test_maze":
            return await self.set_maze(maze.test_maze())
        if cmd == "set_mode":
            mode = str(command.get("mode"))
            if mode not in ("explore", "known"):
                raise ValueError("mode must be explore or known")
            self.mode = mode
            self._save("mode.json", {"mode": mode})
            return {"mode": mode}
        raise ValueError(f"Unknown command {cmd!r}. Use reset, run, status, state, stop, set_maze, get_maze, "
                         "random_maze, default_maze, test_maze or set_mode.")
