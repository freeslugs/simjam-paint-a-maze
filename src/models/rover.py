"""Driving the rover through the grid and seeing the maze with its LIDAR.

The base is mujoco-sim's `ideal` drive, so MoveStraight and Spin land exactly: the rover's pose
is tracked here as (cell, heading) rather than read back. A move that hits a wall stalls, and the
base raises an error naming "stalled"; that counts as a wall hit.
"""

import asyncio
import math
import struct
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Set, Tuple

from viam.components.base import Base
from viam.components.camera import Camera
from viam.components.movement_sensor import MovementSensor

from models import maze
from models.maze import CELL_M, Cell

SPEED_MM_S = 500
SPIN_DEG_S = 90
HEADING_TOL_DEG = 0.5


@dataclass
class Telemetry:
    """What the web page draws while a run is going."""
    cell: Cell = maze.START
    heading: int = 90
    known_walls: Set[Cell] = field(default_factory=set)
    known_free: Set[Cell] = field(default_factory=set)
    path: List[Cell] = field(default_factory=list)
    trail: List[Cell] = field(default_factory=list)
    scans: int = 0
    wall_hits: int = 0
    cells_driven: int = 0
    message: str = ""

    def as_dict(self) -> dict:
        return {"cell": list(self.cell), "heading": self.heading,
                "known_walls": sorted(map(list, self.known_walls)), "known_free": sorted(map(list, self.known_free)),
                "path": [list(c) for c in self.path], "trail": [list(c) for c in self.trail],
                "scans": self.scans, "wall_hits": self.wall_hits, "cells_driven": self.cells_driven,
                "message": self.message}


class Rover:
    def __init__(self, base: Base, lidar: Camera, odometry: MovementSensor, telemetry: Telemetry):
        self.base = base
        self.lidar = lidar
        self.odometry = odometry
        self.t = telemetry
        self.goal: Optional[Cell] = None
        self.carrying = False  # holding the flag: drive and turn gently
        self.ignore_xy: List[Tuple[float, float, float]] = []  # (x, y, radius): not walls (the goal flag)
        self.min_range_m = 0.0  # ignore LIDAR returns closer than this: the folded arm, if there is one

    # ------------------------------------------------------------ where it is

    async def pose(self) -> Tuple[float, float, float]:
        """(x m, y m, heading degrees counter-clockwise from east) in the world, from odometry.

        The rover spawns at the centre cell facing north; odometry counts from there, +y north,
        with its compass clockwise from the starting heading."""
        pos, _ = await self.odometry.get_position(extra={"return_relative_pos_m": True})
        compass = await self.odometry.get_compass_heading()
        sx, sy = maze.cell_center(maze.START)
        return sx + pos.longitude, sy + pos.latitude, (90.0 - compass) % 360

    # ------------------------------------------------------------ moving

    async def face(self, bearing: float):
        """Spin until the rover points along `bearing` (degrees ccw from east), within tolerance.
        Spins overshoot a degree or two, so measure and correct."""
        for _ in range(4):
            _, _, h = await self.pose()
            delta = (bearing - h + 180) % 360 - 180
            if abs(delta) <= HEADING_TOL_DEG:
                return
            fast = 25 if self.carrying else SPIN_DEG_S  # slow turns with the flag in the jaws
            await self.base.spin(delta, fast if abs(delta) > 5 else 20)  # positive is ccw

    async def drive(self, heading: int, cells: int, reverse: bool = False) -> bool:
        """Drive `cells` cells along a grid heading, aiming at the exact centre of the cell it
        ends in from wherever the rover really is. False if the rover hit something. With
        `reverse` it backs along the heading, nose the other way (carrying the flag)."""
        dc, dr = maze.STEP[heading]
        target = (self.t.cell[0] + dc * cells, self.t.cell[1] + dr * cells)
        tx, ty = maze.cell_center(target)
        x, y, _ = await self.pose()
        bearing = math.degrees(math.atan2(ty - y, tx - x))
        await self.face(bearing + 180 if reverse else bearing)
        self.t.heading = (heading + 180) % 360 if reverse else heading
        x, y, _ = await self.pose()
        dist = math.hypot(tx - x, ty - y)
        if reverse:
            dist = -dist
        elif target == self.goal:
            dist = max(0.0, dist - maze.STOP_SHORT_M)  # pull up in front of the flag, don't hit it
        try:
            speed = SPEED_MM_S // 2 if (self.carrying or dist < 0) else SPEED_MM_S
            await self.base.move_straight(int(dist * 1000), speed)
        except Exception as e:
            if "stall" not in str(e).lower():
                raise
            self.t.wall_hits += 1
            self.t.message = f"hit a wall driving {cells} cell(s) from {self.t.cell}"
            return False
        for _ in range(cells):
            self.t.cell = (self.t.cell[0] + dc, self.t.cell[1] + dr)
            self.t.trail.append(self.t.cell)
            self.t.cells_driven += 1
        return True

    # ------------------------------------------------------------ seeing

    async def scan(self) -> Tuple[Set[Cell], Set[Cell]]:
        """One LIDAR scan, as (wall cells, free cells) in the grid."""
        data, _ = await self.lidar.get_point_cloud()
        pts = _parse_pcd(data)
        self.t.scans += 1
        ox, oy, heading = await self.pose()
        # LIDAR frame: +y is the rover's forward. World angle = heading + (lidar angle - 90).
        rot = math.radians(heading - 90)
        c, s = math.cos(rot), math.sin(rot)
        walls, free = set(), set()
        for x, y, _z in pts:
            wx, wy = ox + c * x - s * y, oy + s * x + c * y
            rng = math.hypot(x, y)
            if rng < max(1e-6, self.min_range_m):
                continue
            ux, uy = (wx - ox) / rng, (wy - oy) / rng
            if any(math.hypot(wx - ix, wy - iy) < ir for ix, iy, ir in self.ignore_xy):
                continue  # the goal flag: not a wall, and the cells past it are unknown
            hit = _hit_cell(wx, wy, ox, oy)
            if hit is not None:
                walls.add(hit)
            d = 0.05
            while d < rng - 0.05:
                cell = _cell_interior(ox + ux * d, oy + uy * d)
                if cell is not None:
                    free.add(cell)
                d += 0.04
        free -= walls
        return walls, free


EDGE_M = 0.03  # a hit this close to a cell boundary is on a block face
INTERIOR_M = 0.06  # a ray must pass this far inside a cell to call it free


def _grid_coords(x: float, y: float) -> Tuple[float, float]:
    """Continuous (col, row): integers at cell centres."""
    mid = (maze.GRID - 1) / 2
    return x / CELL_M + mid, mid - y / CELL_M


def _hit_cell(x: float, y: float, ox: float, oy: float) -> Optional[Cell]:
    """The wall cell a LIDAR hit at (x, y) landed on, seen from (ox, oy). Blocks fill whole cells,
    so a hit lies on a cell boundary; the block is on the far side of it from the rover. A hit at a
    corner (near a boundary on both axes) is ambiguous and skipped."""
    gc, gr = _grid_coords(x, y)
    oc, orow = _grid_coords(ox, oy)
    edge = EDGE_M / CELL_M
    near_c = abs((gc - 0.5) - round(gc - 0.5)) < edge  # on a vertical boundary (between columns)
    near_r = abs((gr - 0.5) - round(gr - 0.5)) < edge
    if near_c and near_r:
        return None
    if near_c:
        cell = (int(round(gc - 0.5) + (1 if gc > oc else 0)), int(round(gr)))
    elif near_r:
        cell = (int(round(gc)), int(round(gr - 0.5) + (1 if gr > orow else 0)))
    else:
        return None  # not on a block face: the perimeter wall, outside the grid
    return cell if maze.in_grid(cell) else None


def _cell_interior(x: float, y: float) -> Optional[Cell]:
    """The cell (x, y) is in, if it is well inside it (not near an edge)."""
    gc, gr = _grid_coords(x, y)
    c, r = round(gc), round(gr)
    margin = 0.5 - INTERIOR_M / CELL_M
    if abs(gc - c) > margin or abs(gr - r) > margin:
        return None
    cell = (int(c), int(r))
    return cell if maze.in_grid(cell) else None


def _cell_at(x: float, y: float) -> Optional[Cell]:
    mid = (maze.GRID - 1) / 2
    c = round(x / CELL_M + mid)
    r = round(mid - y / CELL_M)
    cell = (int(c), int(r))
    return cell if maze.in_grid(cell) else None


def _parse_pcd(data: bytes) -> List[Tuple[float, float, float]]:
    header, sep, body = data.partition(b"DATA binary\n")
    if not sep:
        raise ValueError("expected a binary PCD from the LIDAR")
    n = 0
    for line in header.decode().splitlines():
        if line.startswith("POINTS"):
            n = int(line.split()[1])
    return [struct.unpack_from("<fff", body, 12 * i) for i in range(n)]


def segments(path: List[Cell]) -> List[Tuple[int, int]]:
    """A cell path as straight runs: [(heading, cells), ...]."""
    out: List[Tuple[int, int]] = []
    for a, b in zip(path, path[1:]):
        step = (b[0] - a[0], b[1] - a[1])
        heading = next(h for h, s in maze.STEP.items() if s == step)
        if out and out[-1][0] == heading:
            out[-1] = (heading, out[-1][1] + 1)
        else:
            out.append((heading, 1))
    return out


async def solve_known(rover: Rover, walls: Set[Cell], goal: Cell) -> bool:
    """Known-map mode: plan once on the drawn maze, then drive the route."""
    t = rover.t
    path = maze.astar(walls, t.cell, goal)
    if path is None:
        t.message = "no route to the goal"
        return False
    t.path = path
    t.known_walls = set(walls)
    for heading, n in segments(path):
        if not await rover.drive(heading, n):
            return False
    return t.cell == goal


async def solve_explore(rover: Rover, goal: Cell, deadline: float, should_stop: Callable[[], bool]) -> bool:
    """Exploration mode: the rover knows only where the goal is. It scans, plans through unknown
    cells as if they were open, drives only through cells it has seen are free, and re-plans."""
    t = rover.t
    while t.cell != goal:
        if time.monotonic() > deadline:
            t.message = "out of time"
            return False
        if should_stop():
            t.message = "stopped"
            return False
        walls, free = await rover.scan()
        walls.discard(goal)  # the goal is never a wall
        t.known_walls |= walls
        t.known_free |= free
        t.known_free -= t.known_walls
        path = maze.astar(t.known_walls, t.cell, goal)
        if path is None:
            t.message = "explored everything it could reach: no route to the goal"
            return False
        t.path = path
        # Drive the first straight run, but only as far as cells already seen to be free.
        heading, n = segments(path)[0]
        dc, dr = maze.STEP[heading]
        k = 0
        cell = t.cell
        while k < n:
            nxt = (cell[0] + dc, cell[1] + dr)
            if nxt not in t.known_free and nxt != goal:
                break
            cell = nxt
            k += 1
        if k == 0:
            k = 1  # the next cell is unknown but not seen as a wall: step in and look again
        if not await rover.drive(heading, k):
            # It hit something it didn't see; remember the cell as a wall and carry on.
            t.known_walls.add((t.cell[0] + dc, t.cell[1] + dr))
        await asyncio.sleep(0)
    return True
