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


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
    m = maze.DEFAULT_MAZE
    w, g = maze.parse_maze(m)
    for r in range(maze.GRID):
        print("".join("S" if (c, r) == maze.START else "G" if (c, r) == g else "#" if (c, r) in w else "." for c in range(maze.GRID)))
