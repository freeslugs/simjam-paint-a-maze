"""Run: venv/bin/python -m pytest tests  (or plain: venv/bin/python tests/test_maze.py)"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
from models import maze  # noqa: E402


def test_random_mazes_are_solvable():
    for seed in range(50):
        m = maze.random_maze(seed=seed)
        walls, goal = maze.parse_maze(m)
        path = maze.astar(walls, maze.START, goal)
        assert path is not None and path[0] == maze.START and path[-1] == goal
        assert len(path) - 1 >= 10


def test_astar_blocked():
    walls = {(maze.START[0] + dc, maze.START[1] + dr) for dc, dr in maze.STEP.values()}
    assert maze.astar(walls, maze.START, (0, 0)) is None


def test_cell_center():
    assert maze.cell_center(maze.START) == (0.0, 0.0)
    x, y = maze.cell_center((0, 0))
    assert x < 0 and y > 0  # top-left of the drawing is north-west


def test_return_path_uses_only_seen_cells():
    m = maze.random_maze(seed=3)
    walls, goal = maze.parse_maze(m)
    route = maze.astar(walls, maze.START, goal)
    seen = set(route)  # the explorer saw only the cells it drove through
    back = maze.return_path(goal, walls, seen)
    assert back[0] == goal and back[-1] == maze.START and set(back) <= seen
    assert maze.return_path(goal, walls, {goal, maze.START}) is None or \
        maze.return_path(goal, walls) is not None
    assert maze.return_path(goal, walls)[-1] == maze.START


def test_carry_geometry():
    from models import carry
    # Rover at the origin facing north: a point 0.3 m north is straight ahead, 0.1 m east is right.
    r, f = carry.rover_frame_xy(0.1, 0.3, 0, 0, 90)
    assert abs(r - 0.1) < 1e-9 and abs(f - 0.3) < 1e-9
    # Facing east, a point to the south is on the right.
    r, f = carry.rover_frame_xy(0, -0.2, 0, 0, 0)
    assert abs(r - 0.2) < 1e-9 and abs(f) < 1e-9
    # An upright, unrotated flag: the pole is 5 cm to its -x.
    x, y = carry.pole_world_xy((1.0, 2.0), (1, 0, 0, 0))
    assert abs(x - 0.95) < 1e-9 and abs(y - 2.0) < 1e-9


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
    m = maze.DEFAULT_MAZE
    w, g = maze.parse_maze(m)
    for r in range(maze.GRID):
        print("".join("S" if (c, r) == maze.START else "G" if (c, r) == g else "#" if (c, r) in w else "." for c in range(maze.GRID)))
