# Paint a Maze

Paint a maze in your browser, press **Run**, and watch a simulated Viam Rover find the goal with
its LIDAR. The rover starts knowing only where the goal is: it scans, builds a map of the cells
it has seen, plans with A*, drives, and re-plans as it discovers walls. A passing run reaches
the 🏁 goal cell within 180 s without touching a wall.

- Simulator: MuJoCo on a laptop (`viam-labs:mujoco-sim`)
- Module: `hackathons:paint-a-maze` ([registry](https://app.viam.com/module/hackathons/paint-a-maze))
- Team: Gilad and Rienzi
- Video: TODO

## What's in the scene

- A 9 x 9 grid of 0.5 m cells inside a perimeter wall: 4.5 m square.
- A Viam Rover (`rover`) in the centre cell, facing north, with a 2D LIDAR (`lidar`) and wheel
  odometry (`odometry`).
- 80 wall blocks. A maze moves blocks from their parking spot (off to the side, x = 10 m) onto
  its wall cells.
- A green pad and a flag on the goal cell.
- An overhead camera (`scene-cam`).

## Run it

You need a Viam account, and an Apple Silicon Mac or a Linux x86_64 computer.

1. Install viam-server. On a Mac:

   ```sh
   brew trust viamrobotics/brews
   brew install viam-server
   ```

   On Linux, follow the installer in the Viam app's setup steps for a new machine.
2. In the [Viam app](https://app.viam.com), create a machine. Follow its setup instructions to
   start viam-server on your computer, and wait until the machine shows **ONLINE**.
3. Open the **CONFIGURE** tab and switch to the **JSON** view. Replace everything with
   [`machine-configs/mujoco.json`](machine-configs/mujoco.json) from this repo, then click
   **Save**.
4. Open the **LOGS** tab and wait for the first start:
   - The MuJoCo module downloads (about 250 MB) and installs its Python packages. This takes
     2 to 5 minutes the first time.
   - The flag's mesh loads from this repo and is decomposed in about a second: look for
     `prop goal_flag: decomposed`.
   - Ready when you see `maze page: http://localhost:8765` and no new errors.

## Run the task

Send these to the `simjam-test` service. Open the **CONTROL** tab, find the `simjam-test` card,
and use its DoCommand box.

| Command | Returns |
| --- | --- |
| `{"command": "reset"}` | `{"reset": true}`: the rover is back at the centre, and the saved maze's walls and flag are placed |
| `{"command": "run"}` | `{"passed": true or false, "summary": "...", "metrics": {...}}` |
| `{"command": "status"}` | The last `run` result |

Watch the run on the **CONTROL** tab with the `scene-cam` camera, or in the **3D SCENE** tab. A
run of the built-in maze takes about a minute, and `run` answers when it ends.

### What `run` does

`run` resets the scene, then solves the saved maze once. The first maze is a built-in one; any
maze you save with the page or `set_maze` replaces it. There are two modes, set with
`{"command": "set_mode", "mode": "explore"}` or `"known"`. `explore` is the default.

- **explore:** the rover is told only where the goal is. At each stop it takes a LIDAR scan.
  Every hit marks the cell it landed in as a wall, and every cell a ray passed through the middle
  of as free. It plans an A* route to the goal through cells it hasn't seen (assuming they're
  open), drives only through cells it has seen are free, then scans and re-plans.
- **known:** the rover is handed the maze and drives the A* route.

The rover steers using its odometry. Before each straight leg it turns to face the exact centre
of the cell it is driving to.

### How `run` decides pass or fail

It **passes** only if all three of these hold:
- the rover reaches the goal cell,
- it never touches a wall (a move that bumps one stalls, and that counts as a hit),
- it finishes within `time_limit_s` (180 s by default).

`metrics` reports `solve_time_s`, `cells_driven`, `shortest_route_cells`, `route_efficiency`
(the shortest route divided by the cells it drove), `wall_hits` and `lidar_scans`.

**To see it fail:** paint a maze with no route to the goal, or set `"time_limit_s": 20` in the
service's attributes and run a long maze.

## Paint your own maze

The module serves a page at **http://localhost:8765**, on the computer running viam-server.

- **Paint** walls by clicking or dragging. **Erase** removes them. **Goal** moves the 🏁.
- **🎲 Random maze** makes a new solvable maze and places it in the sim.
- **🧪 Test mode** places the simplest maze: a straight corridor from the centre to the north edge,
  with the flag at the end. A run takes about 5 seconds, which makes it a quick check that
  everything works.
- **Send to robot** places your drawing in the sim. Nothing in the sim changes until you press
  it (or Run).
- **▶ RUN** solves the maze while the page shows the rover, the walls its LIDAR has found (red
  dots) and its planned route (orange dots). Press it again to stop.

Everything the page does is also a DoCommand on `simjam-test`:

| Command | Does |
| --- | --- |
| `{"command": "set_maze", "maze": {"grid": 9, "walls": [[col, row], ...], "goal": [col, row]}}` | Saves the maze and places it. Row 0 is the north edge, col 0 the west edge, and the rover starts at `[4, 4]`. |
| `{"command": "random_maze"}` | Makes, saves and places a random maze. Add `"seed": 7` for a repeatable one. |
| `{"command": "default_maze"}` | Goes back to the built-in maze. |
| `{"command": "test_maze"}` | The simplest maze: a straight corridor north to the goal. |
| `{"command": "get_maze"}` | Returns the saved maze. |
| `{"command": "state"}` | Returns the maze, mode, rover position, what the LIDAR has seen, and the last result. |
| `{"command": "stop"}` | Stops a run in progress. |

## Service attributes

All attributes are optional. The defaults match `machine-configs/mujoco.json`.

| Name | Default | What |
| --- | --- | --- |
| `world`, `base`, `lidar`, `odometry` | `sim-world`, `rover`, `lidar`, `odometry` | The scene's components |
| `time_limit_s` | `180` | A run slower than this fails |
| `web_port` | `8765` | The maze page's port, on localhost only |
| `block_pool` | `80` | How many wall blocks the scene has (`block_00` …) |

## What can go wrong

- **The page doesn't load.** It is served only on the computer running viam-server, at
  http://localhost:8765. Check the LOGS tab for `maze page:`. If another program uses port 8765,
  set `web_port`.
- **`busy (run)`.** A run is in progress: wait for it to finish, or send `stop`.
- **The CONTROL tab shows an error on the `lidar` card** ("a lidar only serves point clouds").
  This is expected: the LIDAR has no video feed. See its point cloud in the 3D SCENE tab.
- **Saving the machine config while a run is going** rebuilds the scene and ends the run. Leave
  the config alone while you test.
- **The first start is slow** while the MuJoCo module installs. Wait for `maze page:` in the logs.

## Assets

| Asset | Source | License |
| --- | --- | --- |
| `assets/flag_goal_base.stl`, the goal flag on its base | "Flag pole with generic flag" by [Innerscene](https://www.innerscene.com/tools/library/3d-parts/flag-pole-with-generic-flag-030eb8a0), scaled to 0.8 m and decimated | CC0 1.0 |
| Viam Rover, floor texture | Bundled with `viam-labs:mujoco-sim` | See that module |

The scene loads the flag from this repo's raw GitHub URL. Everything else is generated.

## Develop

| Do | Command, from this directory |
| --- | --- |
| Run the module from this folder on your machine, and restart it after code changes | `./setup.sh`, then `tools/push_local.sh <part id>` |
| Regenerate the machine configs | `python3 tools/make_config.py --module registry` |
| Test the maze generator and A* (no robot needed) | `venv/bin/python tests/test_maze.py` |
| Publish a version | `viam module build start --version 0.0.N --from-source --wait` |

Code map:

- `src/models/simjam_test.py`: the service (reset, run, status, maze commands)
- `src/models/rover.py`: driving, LIDAR scans, the explore and known solvers
- `src/models/maze.py`: the grid, A* and random mazes
- `src/models/web.py` and `src/web/index.html`: the maze page

See [TEAM.md](TEAM.md) for how the team splits the work.

## License

Apache-2.0. See [LICENSE](LICENSE).
