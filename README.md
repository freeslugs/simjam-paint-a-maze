# Paint Amaze

Paint a field of Martian rocks in your browser, press **Launch**, and watch a simulated Viam Rover
find the flag with its LIDAR. The rover starts knowing only where the flag is: it scans, builds a
map of the cells it has seen, plans with A*, drives, and re-plans as it discovers rocks. A passing
run reaches the flag within 180 s without touching a rock or knocking the flag over.

With the arm option on, the rover goes further: its Lite6 arm picks up the flag, carries it home
above the rocks, and plants it at the landing site. Here it is on a random field (played at 2x):

https://github.com/user-attachments/assets/4a0b537d-b4f8-42e9-94cf-6e2ae345096b

- Simulator: MuJoCo on a laptop (`viam-labs:mujoco-sim`)
- Module: `hackathons:paint-a-maze` ([registry](https://app.viam.com/module/hackathons/paint-a-maze))
- Team: Project Integer Overflow NaaN (Gilad and Rienzi)

## What's in the scene

A patch of Mars: rust sand, red rock and a dusty orange sky.

- A 9 x 9 grid of 0.5 m cells inside a perimeter wall: 4.5 m square.
- A Viam Rover (`rover`) in the centre cell (the landing site), facing north, with a 2D LIDAR
  (`lidar`) and wheel odometry (`odometry`).
- 80 rocks, six shapes of boulder. A maze moves rocks from their parking spot (off to the side,
  x = 10 m) onto its wall cells. Each fills its cell up to the LIDAR's height.
- A flag on a weighted base, standing in the middle of the goal cell.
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
   - The flag, rock meshes and Mars textures load from this repo. Look for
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

It **passes** only if all four of these hold:
- the rover reaches the goal cell (it pulls up just in front of the flag),
- it never touches a rock (a move that bumps one stalls, and that counts as a hit),
- the flag is still standing (leaning less than 15°),
- it finishes within `time_limit_s` (180 s by default).

`metrics` reports `solve_time_s`, `cells_driven`, `shortest_route_cells`, `route_efficiency`
(the shortest route divided by the cells it drove), `wall_hits`, `lidar_scans` and
`flag_tilt_deg`.

**To see it fail:** paint a maze with no route to the goal, or set `"time_limit_s": 20` in the
service's attributes and run a long maze.

## Mission control: paint your own terrain

The module serves a page at **http://localhost:8765**, on the computer running viam-server. It
follows the mission in three steps:

1. **Shape the terrain.** Drag on the map with **Rock** to paint rocks, **Clear** to remove them,
   and **Flag** to move the goal. **🎲 Random field** makes a new solvable maze. **🧪 Test
   corridor** is the simplest run: a straight corridor from the landing site north to the flag
   (about 5 seconds), a quick check that everything works. **Wipe** removes every rock. Edits stay
   on the page, marked with a dot, until you press **📡 Transmit terrain to the rover**.
2. **Choose navigation.** **🔦 Explore** maps rocks with the LIDAR as it drives; **🗺️ Known map**
   plans with the whole map up front.
3. **Launch the mission.** **🚀 Launch** transmits any edits and runs. Press **Abort mission** to
   stop. **Return rover to landing site** resets.

During a run the map follows the rover (it turns and drives with the real one). In explore mode,
ground the LIDAR hasn't seen stays dark, rocks it has found are outlined, and the planned route
and tire tracks are drawn. The telemetry panel shows the mission time, distance against the
shortest route, LIDAR scans, rock hits and heading. A banner reports success or the reason a run
failed.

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
| `block_pool` | `80` | How many rocks the scene has (`block_00` …) |
| `arm`, `gripper`, `motion` | unset | Optional: see [Fetch the flag](#fetch-the-flag-experimental) |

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

## Fetch the flag (experimental)

`python3 tools/make_config.py --gripper` writes a config
([`machine-configs/mujoco-gripper.json`](machine-configs/mujoco-gripper.json)) with a Lite6 arm and
gripper on the rover. There the task becomes: find the flag, pick it up, carry it home along cells
the rover has seen are free, and plant it at the landing site. A run passes only if the flag ends
up standing within 0.45 m of the landing site. The flag is light (0.3 kg) in this config, and its
pole is thicker so the jaws can hold it. Grasping is still being tuned; see [TEAM.md](TEAM.md).
The judged config above doesn't include the arm.

## Assets

| Asset | Source | License |
| --- | --- | --- |
| `assets/flag_goal_base.stl`, the goal flag on its base | "Flag pole with generic flag" by [Innerscene](https://www.innerscene.com/tools/library/3d-parts/flag-pole-with-generic-flag-030eb8a0), scaled to 0.8 m and decimated, on a disc we added | CC0 1.0 |
| `assets/mars_sand.jpg`, `assets/mars_rock.jpg` | ambientCG [Ground054](https://ambientcg.com/view?id=Ground054) and [Rock030](https://ambientcg.com/view?id=Rock030), shrunk and tinted rust | CC0 1.0 |
| `assets/boulder_*.stl`, the rocks | Generated by `tools/make_rocks.py` | CC0 1.0 |
| Viam Rover, Lite6 arm | Bundled with `viam-labs:mujoco-sim` | See that module |

The scene loads these from this repo's raw GitHub URLs. Details in [assets/README.md](assets/README.md).

## Develop

| Do | Command, from this directory |
| --- | --- |
| Run the module from this folder on your machine, and restart it after code changes | `./setup.sh`, then `tools/push_local.sh <part id>` |
| Regenerate the machine configs | `python3 tools/make_config.py --module registry` |
| Preview a change to the page against the running module, without a release | `python3 tools/preview_page.py`, then open http://localhost:8766 |
| Test the maze generator, A* and the carry geometry (no robot needed) | `venv/bin/python tests/test_maze.py` |
| Publish a version | `viam module build start --version 0.0.N --from-source --wait` |

Code map:

- `src/models/simjam_test.py`: the service (reset, run, status, maze commands)
- `src/models/rover.py`: driving, LIDAR scans, the explore and known solvers
- `src/models/carry.py`: picking the flag up and putting it down with the arm (experimental)
- `src/models/maze.py`: the grid, A* and random mazes
- `src/models/web.py` and `src/web/index.html`: the mission control page
- `tools/make_config.py`: writes the machine configs; `tools/make_rocks.py`: the rock meshes

See [TEAM.md](TEAM.md) for how the team splits the work.

## License

Apache-2.0. See [LICENSE](LICENSE).
