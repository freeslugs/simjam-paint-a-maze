"""The maze: a square grid of cells, each free or wall, plus A* and a random maze generator.

Pure Python with no Viam imports, so it can be tested on its own (tests/test_maze.py).

Cells are (col, row). Row 0 is the top of the drawing, which is the world's +y (north) edge;
col 0 is the left, the world's -x (west) edge. The rover starts in the centre cell facing north.
"""

import heapq
import random
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

Cell = Tuple[int, int]

GRID = 9  # cells per side
CELL_M = 0.5  # cell edge, metres
WALL_H_M = 0.3
START: Cell = (GRID // 2, GRID // 2)

# Headings in degrees, counter-clockwise from east, and the step each one takes on the grid.
STEP = {0: (1, 0), 90: (0, -1), 180: (-1, 0), 270: (0, 1)}  # north is row - 1


# The goal flag stands on a 0.2 m disc in the middle of the goal cell. The rover stops this far
# (centre to centre) from it: half its length (0.15 m) + the disc's radius (0.1 m) + 5 cm.
FLAG_BASE_R_M = 0.1
STOP_SHORT_M = 0.3


def cell_center(cell: Cell) -> Tuple[float, float]:
    """World (x, y) in metres of a cell's centre."""
    c, r = cell
    mid = (GRID - 1) / 2
    return ((c - mid) * CELL_M, (mid - r) * CELL_M)


def in_grid(cell: Cell) -> bool:
    return 0 <= cell[0] < GRID and 0 <= cell[1] < GRID


def neighbors(cell: Cell) -> List[Tuple[int, Cell]]:
    """(heading, neighbor) for each of the four neighbors inside the grid."""
    out = []
    for h, (dc, dr) in STEP.items():
        n = (cell[0] + dc, cell[1] + dr)
        if in_grid(n):
            out.append((h, n))
    return out


def astar(walls: Set[Cell], start: Cell, goal: Cell, blocked_extra: Iterable[Cell] = ()) -> Optional[List[Cell]]:
    """Shortest 4-connected path from start to goal avoiding walls, as a list of cells
    including both ends; None if there is none."""
    blocked = set(walls) | set(blocked_extra)
    if goal in blocked or not in_grid(goal):
        return None
    h = lambda c: abs(c[0] - goal[0]) + abs(c[1] - goal[1])
    frontier = [(h(start), 0, start)]
    came: Dict[Cell, Optional[Cell]] = {start: None}
    cost = {start: 0}
    while frontier:
        _, g, cur = heapq.heappop(frontier)
        if cur == goal:
            path = [cur]
            while came[path[-1]] is not None:
                path.append(came[path[-1]])
            return path[::-1]
        if g > cost[cur]:
            continue
        for _, n in neighbors(cur):
            if n in blocked:
                continue
            if g + 1 < cost.get(n, 1 << 30):
                cost[n] = g + 1
                came[n] = cur
                heapq.heappush(frontier, (g + 1 + h(n), g + 1, n))
    return None


def random_maze(seed: Optional[int] = None, density: float = 0.42, min_path: int = 10) -> dict:
    """A random solvable maze: walls carved as a spanning tree from the start (a recursive
    backtracker on the cells at even offsets from the start), then a few extra openings so there
    is more than one way through, and the goal at a far free cell."""
    rng = random.Random(seed)
    for _ in range(200):
        walls = {(c, r) for c in range(GRID) for r in range(GRID)}
        # Rooms sit at even offsets from the start; the cells between them are walls until carved.
        rooms = [(c, r) for c in range(GRID) for r in range(GRID)
                 if (c - START[0]) % 2 == 0 and (r - START[1]) % 2 == 0]
        walls -= {START}
        stack, seen = [START], {START}
        while stack:
            cur = stack[-1]
            options = []
            for dc, dr in STEP.values():
                n = (cur[0] + 2 * dc, cur[1] + 2 * dr)
                if in_grid(n) and n not in seen:
                    options.append((n, (cur[0] + dc, cur[1] + dr)))
            if not options:
                stack.pop()
                continue
            n, between = rng.choice(options)
            walls -= {n, between}
            seen.add(n)
            stack.append(n)
        # Knock out some walls so the maze has loops (and so wall-following alone can fail).
        removable = [w for w in walls if any(n not in walls for _, n in neighbors(w))]
        rng.shuffle(removable)
        target = int(density * GRID * GRID)
        for w in removable:
            if len(walls) <= target:
                break
            walls.discard(w)
        # Goal: the free cell farthest from the start by path length.
        dist = _bfs_dist(walls, START)
        if not dist:
            continue
        goal, d = max(dist.items(), key=lambda kv: (kv[1], rng.random()))
        if d >= min_path:
            return {"grid": GRID, "walls": sorted([list(w) for w in walls]), "goal": list(goal)}
    raise RuntimeError("couldn't make a random maze")


def _bfs_dist(walls: Set[Cell], start: Cell) -> Dict[Cell, int]:
    dist = {start: 0}
    queue = [start]
    for cur in queue:
        for _, n in neighbors(cur):
            if n not in walls and n not in dist:
                dist[n] = dist[cur] + 1
                queue.append(n)
    return dist


def parse_maze(m: dict) -> Tuple[Set[Cell], Cell]:
    """Validate a maze dict ({"grid", "walls", "goal"}) into (walls, goal)."""
    grid = int(m.get("grid", GRID))
    if grid != GRID:
        raise ValueError(f"this field is {GRID}x{GRID}; got a {grid}x{grid} maze")
    walls: Set[Cell] = set()
    for w in m.get("walls", []):
        cell = (int(w[0]), int(w[1]))
        if not in_grid(cell):
            raise ValueError(f"wall {cell} is outside the {GRID}x{GRID} grid")
        walls.add(cell)
    walls.discard(START)
    g = m.get("goal")
    if g is None:
        raise ValueError("the maze needs a goal")
    goal = (int(g[0]), int(g[1]))
    if not in_grid(goal):
        raise ValueError(f"goal {goal} is outside the grid")
    walls.discard(goal)
    return walls, goal


def return_path(goal: Cell, walls: Set[Cell], known_free: Optional[Set[Cell]] = None) -> Optional[List[Cell]]:
    """The way from the goal back to the start. With `known_free` (an explorer's map), only cells
    the rover has already seen to be free are used, so a rover carrying the flag never drives
    into the unknown; without it, `walls` is the whole maze."""
    if known_free is None:
        return astar(walls, goal, START)
    ok = set(known_free) | {goal, START}
    unseen = [(c, r) for c in range(GRID) for r in range(GRID) if (c, r) not in ok]
    return astar(walls, goal, START, blocked_extra=unseen)


def maze_dict(walls: Iterable[Sequence[int]], goal: Sequence[int]) -> dict:
    return {"grid": GRID, "walls": sorted([list(map(int, w)) for w in walls]), "goal": list(map(int, goal))}


def test_maze() -> dict:
    """The simplest possible run: a straight corridor from the start north to the edge, walled on
    both sides, with the goal at the end. A few seconds; a smoke test before a real maze."""
    c, r = START
    walls = [(c - 1, row) for row in range(0, r + 1)] + [(c + 1, row) for row in range(0, r + 1)]
    return maze_dict(walls, (c, 0))


# The maze `run` uses until someone saves another one: a fixed seed, so every judge sees the same.
DEFAULT_MAZE = random_maze(seed=2026)
