# Team notes: paint-a-maze

Paint a maze on a 9x9 grid in the browser; a simulated Viam Rover finds its way to the goal with
its LIDAR. `run` is the Sim Jam test: it passes if the rover reaches the goal without touching a
wall within 180 s.

## Who does what

| Who | Owns | Files |
|---|---|---|
| Rienzi | The maze page: painting, random, run button, live view of the rover, look and feel | `src/web/index.html` |
| Gilad | README (35 of 100 points: a stranger must run it from the README alone), testing nasty mazes, demo script, video, submission issue | `README.md` |
| Claude (with Gilad) | Module, scene, solvers, release | `src/models/*`, `tools/*`, `machine-configs/*` |

Work on branches and open PRs into `main`.

## How the pieces connect

```
page (localhost:8765)  --POST /api/cmd-->  simjam-test service (src/models/simjam_test.py)
                       <--GET /api/state--        |  places wall blocks: sim-world set_prop_pose
                                                   |  drives: rover base, sees: lidar, pose: odometry
                                                   v
                                            MuJoCo sim (viam-labs:mujoco-sim), in viam-server
```

The module serves the page itself, so the page needs no API keys. Everything the page can do is a
DoCommand on `simjam-test`, listed at the top of `src/models/simjam_test.py`.

### API for the page

- `GET /api/state` returns:
  - `maze`: `{grid, walls: [[col,row],...], goal: [col,row]}`
  - `start`: `[4,4]`, plus `grid` and `cell_m`
  - `mode`: `"explore"` or `"known"`
  - `busy`: `null`, `"run"` or `"reset"`
  - `rover`: `{cell, heading, known_walls, known_free, path, trail, scans, wall_hits, cells_driven, message}`
  - `last_result`: `{passed, summary, metrics}`
  - `error`
- `POST /api/cmd` with a JSON DoCommand, e.g.:
  - `{"command":"set_maze","maze":{...}}`
  - `{"command":"random_maze"}`
  - `{"command":"run"}`
  - `{"command":"reset"}`
  - `{"command":"stop"}`
  - `{"command":"set_mode","mode":"known"}`

  `run`, `reset`, `set_maze`, `random_maze` and `default_maze` return `{"started": ...}` at once; poll `/api/state` to follow them.
- Grid cells are `[col,row]`. Row 0 is the top of the page, which is north (+y) in the sim. A cell is 0.5 m.

## Don't overwrite each other

- **`simjam-gilad` is the judged machine.** It runs the published module (`machine-configs/mujoco.json`).
  Never point `push_local.sh` or `set_config.py` at its part ID, and don't run a second viam-server
  with its credentials.
- **Everyone else gets their own machine** (e.g. `simjam-rienzi`) in the same location, set up as
  below. It's a full copy of the scene and robot, running your local code.
- **Work on a branch** (e.g. `rienzi/gripper`) and open a pull request. Only `main` gets released,
  and only when the change passes `reset` and `run` on a dev machine.
- New module versions (`viam module build start`) are made from `main` only; `simjam-gilad`
  picks them up automatically.

## Run it on your own machine

1. Install viam-server (`brew trust viamrobotics/brews && brew install viam-server`) and the
   Viam CLI, then run `viam login`.
2. In the Viam app, hackathons org, location **Sim Jam**: create a machine, then copy its part ID
   (CONFIGURE tab, the part's `...` menu, or `viam machines part list --machine <id>`).
3. Start viam-server with the machine's credentials: from the app's setup instructions, save the
   `viam.json`, then `viam-server -config <path>/viam.json`.
4. From this repo: `./setup.sh`, then `tools/push_local.sh <part-id>`. This writes the scene
   config and points the machine at the code in this folder.
5. Open http://localhost:8765. Watch the sim in the Viam app: CONTROL tab, `scene-cam`, or the
   3D SCENE tab.

Changed the Python code? Run `tools/push_local.sh <part-id>` again to restart the module. Changed
only `src/web/index.html`? Just reload the browser tab.

## Tests

`venv/bin/python tests/test_maze.py` covers the maze generator and A*, with no robot needed.

## Gripper: what we found testing it (Dec 11)

Run it with `GRIPPER=1 DEBUG_CAMS=1 tools/push_local.sh <part-id>`, `test_maze`, then `run`. The
cameras `grip-cam` and `grip-cam-top` show the grasp up close.

- The flag weighs 0.3 kg in the gripper config (the Lite6 lifts about 0.6 kg).
- Swinging the arm out can twist the rover a few degrees on its wheels, so `grab` re-locates the
  pole (from odometry) before every reach.
- Still failing: the jaws end up about 2–3 cm to the left of the pole and a few cm short, so they
  close on air, and reaching deeper pushes the flag over. Odometry matches the sim's true pose
  (`rover` DoCommand `get_true_pose`), so the offset is between RDK's arm and gripper model and the
  sim's. Next: drive the tool to a known point over open ground and compare `grip-cam-top` with the
  plan, then correct `pole_right`/`pole_fwd` by the measured offset.
