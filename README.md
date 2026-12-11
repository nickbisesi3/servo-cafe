# Servo Cafe

A futuristic boba cafe run by two TIAGo++ robot waiters, simulated in MuJoCo. Guests sit down, their seats light up green, and an overhead camera reads the lights to take the order. Each waiter lifts a tray of drinks with both arms, balances it, watches the aisle ahead with its own head camera, carries the tray down the track without spilling, sets it on the table and hands one cup to each lit seat. When the guests finish, their seats turn amber and the waiter clears the cups and takes the tray to the dish return.

[![One full passing run on the cloud machine, sped up to 60 seconds](docs/servo-cafe-run.gif)](docs/servo-cafe-run.mp4)

*One full passing run on the cloud machine, sped up to 60 seconds. Click it for the video file.*

A passing run: every guest got exactly one upright, full cup on the coaster in front of their seat, nobody else got one, no boba left a cup, the tray stayed level, and the tray and every cup ended up at the dish return.

- Simulator: MuJoCo in the cloud (Viam simulated cloud). It also runs on a laptop.
- Module: [`hackathons:servo-cafe`](https://app.viam.com/module/hackathons/servo-cafe)
- Team: Servo Cafe Company
- Live dashboard: [servo-cafe_hackathons.viamapplications.com](https://servo-cafe_hackathons.viamapplications.com) (sign in with a Viam account and pick the machine; for the judged machine, [this link opens it directly](https://servo-cafe_hackathons.viamapplications.com/machine/9b03fd6e-7c0e-4e07-8dea-41db1f14008b/)). See [Dashboard](#dashboard).
- Video: shown above; the file is [docs/servo-cafe-run.mp4](docs/servo-cafe-run.mp4), one full run on the cloud machine sped up to 60 seconds, with captions showing what each waiter is doing
- The run that fails: [docs/servo-cafe-rush-fail.mp4](docs/servo-cafe-rush-fail.mp4), the same cafe with `"rush": true`. The waiters hurry, 16 boba spill, one arm jams, and the result is FAIL.

![The whole floor, seen by scene-cam](docs/scene.jpg)

![Overhead camera view of the cafe](docs/overhead.jpg)

![The Servo Cafe sign](docs/sign.jpg)

## The cafe

| Thing | Details |
| --- | --- |
| Track | H shaped. Waiter `a` works the west leg, waiter `b` the east leg. |
| Tables | Eight, four along the outside of each leg (`a1`-`a4`, `b1`-`b4`, north to south), three seats each (`north`, `far`, `south`), with walkways between them and a front door in the south wall. The far seat's drink goes on a small raised stand. |
| Kitchens | In the middle of the H. Trays are picked up at the pass (north, green) and brought back to the dish return (south, amber). |
| Seat lights | Off: empty. Green: a guest is waiting for a drink. Amber: finished, please clear. |
| Tray | Round, with a handle on each side. The waiter pinches both handles and lifts with its torso, so the tray stays level. |
| Drinks | Up to three open cups per tray, five loose boba in each. Tilt or jolt a cup and they fall out. |
| Cameras | `overhead-cam` (reads the seat lights), `head-cam-a` and `head-cam-b` (ride the waiters' heads; used to check the aisle is clear), `scene-cam` (watch this one), `aisle-cam-a`, `aisle-cam-b`. |
| Wet-floor cones | One per waiter, parked by the north wall. A test can stand one on the track to block the aisle. |
| Sign | A marquee over the front door, facing the street: "SERVO CAFE" in art deco letters. |
| Street | The cafe stands on a street corner: sidewalks, an avenue with a crosswalk, trees, street lamps, a parked cab, a hydrant, bistro tables, a chalkboard sign, awnings and brick neighbours. Scenery only; nothing out there collides. |

## Run it

For someone with a Viam account. A machine in the `hackathons` organization needs nothing else; a machine in any other organization also needs the scene file uploaded once, as described under step 5 (do that first).

1. Create a machine in the [Viam app](https://app.viam.com).
2. CONFIGURE tab, JSON view: paste [`machine-configs/mujoco.json`](machine-configs/mujoco.json). Save. This is the judged machine's config. (That machine also lists one leftover file package, `isaac-tiago-dual-urdf`, which nothing uses; it is left out here so the config works for any organization.) (Machine not in the `hackathons` org? Do the part below the steps first.)
3. On the machine's page choose **Simulate**, then **Start simulation**. Viam runs `viam-server` and MuJoCo in the cloud for you (billed by the minute after your org's credit).
4. Wait about two minutes. The machine turns **Online**, and LOGS shows `simjam-test` constructed with no errors. The first start downloads the two modules and the scene file.
5. CONTROL tab: open `scene-cam` to watch.

**Machine not in the `hackathons` org?** Do this before step 2. The scene file is a Viam file package in the `hackathons` org, and a machine in another org may not be allowed to download it. If it cannot, the scene never loads. Uploading your own copy always works. You need `git`, Python 3.10 or newer and the Viam CLI, logged in with `viam login`. Your org id is on your organization's settings page in the Viam app, or run `viam organizations list`.

```bash
git clone https://github.com/nickbisesi3/servo-cafe.git && cd servo-cafe
```

```bash
tar -czf servo-cafe-assets.tar.gz -C assets servo_cafe.xml
```

```bash
viam packages upload --path servo-cafe-assets.tar.gz --org-id <your org id> --name servo-cafe-assets --version 0.0.1 --type archive
```

```bash
./setup.sh && venv/bin/python scripts/build_config.py --org-id <your org id>
```

The last command rewrites `machine-configs/mujoco.json` to use your copy of the scene file. Paste that file in step 2.

### On a laptop instead

Needs `git`, `make`, Python 3.10 or newer, [uv](https://docs.astral.sh/uv/) (the simulator module runs with it) and `viam-server` on your PATH. macOS on Apple silicon and Linux work. No Viam account or API key is needed. Clone the two repositories side by side:

```bash
git clone https://github.com/nickbisesi3/servo-cafe.git
git clone https://github.com/viam-labs/viam-mujoco-sim.git && make -C viam-mujoco-sim run.sh
cd servo-cafe
```

Write the local config and start the server. Leave it running. The first start is slower while uv installs the simulator's dependencies.

```bash
./setup.sh && venv/bin/python scripts/build_config.py --local --mujoco-sim ../viam-mujoco-sim
```

```bash
viam-server -config machine-configs/local-dev.json
```

When the log shows `simjam-test` constructed and no errors after it, run the task from a second terminal in the same directory:

```bash
venv/bin/python scripts/run_demo.py --local 127.0.0.1:8790
```

## Run the task

Send these to the `simjam-test` service (CONFIGURE tab, the service's DoCommand box), or run [`scripts/run_demo.py`](scripts/run_demo.py) from a clone of this repository. It resets, runs once, prints each waiter's progress and then PASS or FAIL, and exits 0 or 1:

```bash
./setup.sh
export VIAM_ADDRESS=<machine address>     # CONNECT tab of the machine in the Viam app
export VIAM_API_KEY_ID=<api key id>
export VIAM_API_KEY=<api key>
venv/bin/python scripts/run_demo.py
```

Add `--seed 7` to repeat the same service, or `--rush` to watch it fail.

| Command | Returns |
| --- | --- |
| `{"command": "reset"}` | `{"reset": true}`. Stops any run, puts robots, trays, cups and boba back and turns every seat light off. |
| `{"command": "run"}` | `{"passed": true or false, "summary": "...", "metrics": {...}}` after one service: about four minutes of simulation time, which is five to seven minutes of waiting on the cloud machine (see [Times](#times)). |
| `{"command": "status"}` | The last `run` result. While a run is going: `{"passed": null, "summary": "running", "running": true, "phase": {"a": "serving the far seat", "b": "carrying the tray to table b2"}, "metrics": {}}`. Before any run: `{"passed": null, "summary": "no run yet", "metrics": {}}`. |

One `run`, for each waiter at the same time:

1. One to three guests sit at one of its four tables, picked at random. Their seats light up green.
2. The overhead camera reads every seat light. What it reads is the order: the waiter never sees the ground truth.
3. The kitchen puts that many cups of boba on the waiter's tray.
4. The waiter grips the tray's two handles, lifts it, drives to the table and sets it down. Before and while it drives, it looks down the track with its head camera. If something hides the track line, it stops and waits until the aisle is clear.
5. It hands a cup to the coaster in front of each lit seat, one arm at a time.
6. The guests drink for 3 seconds each (three guests: 9 seconds), then their lights turn amber.
7. The camera sees amber, the waiter puts the cups back on the tray and carries it to the dish return.

`run` takes optional fields, so a test can be repeated or aimed:

| Field | Example | Meaning |
| --- | --- | --- |
| `seed` | `7` | Same tables and guests every time. The seed used is in `metrics`. |
| `robots` | `["a"]` | Run only some waiters. |
| `tables` | `{"a": "a3"}` | Choose a waiter's table. |
| `tables` | `"all"` | The full house: a random one to three guests sit down at every one of the eight tables, and each waiter serves all four tables on its side, north to south, one tray at a time. Between tables the kitchen washes up and sets the tray out on the pass again. Every table is graded like a single run, and the time limit is four times as long. It takes about four times as long as a plain `run`; `metrics.tables` holds every table's result. |
| `guests` | `{"a": 2}` or `{"a": ["north", "far"]}` | How many guests, or which seats. |
| `rush` | `true` | Drive, spin and move cups at full speed. Expect spills and a FAIL. |
| `block_s` | `6` | Stand a wet-floor cone on the waiter's track, 3 m from the pass, on its way to the table. Only the far south tables (`a4`, `b4`) are far enough from the pass for this, so send it together with `"tables": {"a": "a4", "b": "b4"}`. At any other table nothing is blocked. The cone is taken away this many seconds after the waiter stops for it. The value is clamped to 0 to 30. The waiter has to see the cone and wait: `metrics.waited_for_aisle_s` is how long it stood still. |
| `debug` | `true` | Log each cup's height and tilt after every step of a hand-over. |

A run with a cone in each aisle:

```json
{"command": "run", "seed": 7, "block_s": 6, "tables": {"a": "a4", "b": "b4"}}
```

A full `run` result from the cloud machine (seed 0, a cone in each aisle) is in [`docs/sample-run.json`](docs/sample-run.json).

### How it decides pass or fail

Every check is measured from the physics, per waiter, and listed under `metrics.checks.<waiter>`, for example `metrics.checks.a.tray_stayed_level`:

| Check | Passes when |
| --- | --- |
| `order_read_correctly` | The table and seats the camera read match where guests really sat. |
| `every_guest_served` | Right after serving, each guest's coaster holds exactly one cup, upright, with all five boba inside. |
| `no_drink_at_an_empty_seat` | No cup stands on the coaster of an empty seat. |
| `no_boba_spilled` | At the end, every boba is still inside its cup. |
| `tray_stayed_level` | The tray never tilted more than 8 degrees while carried. |
| `table_cleared_to_dish_return` | The tray is at the dish return (within 6 cm of its spot) with every cup standing on it. |

The run also fails if the service takes longer than `time_limit_s` (420 simulation seconds by default). `metrics` also holds `seed`, `rush`, `service_time_s`, `sim_speed`, `run_time_s`, `guests_served`, `guests_total`, `tables_served`, `tables_total`, `boba_spilled`, `max_tray_tilt_deg`, `max_cup_tilt_deg` (the most a cup leaned while a gripper held it), `waiters.<waiter>.tray_balanced` (the tray's lean in degrees before and after the waiter balanced it, for each lift), `waited_for_aisle_s`, and `waiters`: for each waiter its `table`, `guests`, what the camera read (`seen_table`, `seen_guests`), `cups`, the per-seat `delivered` report, `dwell_s`, `max_tray_tilt_deg`, `waited_for_aisle_s`, `aisle_blocked_at_y` (only when a cone was placed), `error`, and a `final` report (`tray_off_target_m`, `tray_tilt_deg`, `cups_on_tray`, `boba_spilled`). If a run is stopped or cannot start, `metrics` holds only `run_time_s`.

### Times

All waits and time measurements in a run are in simulation seconds, read from the simulator: how long guests drink, `block_s`, the 45 second wait for a blocked aisle and `time_limit_s`. A run behaves the same however fast the simulator runs.

| Metric | Unit |
| --- | --- |
| `metrics.service_time_s` | Simulation seconds, from the order being read to the last waiter finishing. |
| `metrics.run_time_s` | Wall-clock seconds for the whole `run` command. |
| `metrics.sim_speed` | Simulation seconds per wall second. 1.0 is real time. |

### Other commands

`{"command": "look"}` returns what the overhead camera reads right now, and `{"command": "seat", "table": "a1", "seat": "north", "state": "waiting"}` (or `"done"`, `"empty"`) switches a seat light by hand. `{"command": "block", "robot": "a", "y": -1.0}` stands waiter a's cone on its track at that y (metres; the track runs from y = -4.9 to 4.9), and `{"command": "unblock"}` puts the cones away. `{"command": "see", "robot": "a"}` returns `clear_m`, how far ahead waiter a's head camera sees its track line unbroken, up to `want_m` (6 by default). It only means something while the waiter faces along its track, as it does when carrying a tray. At rest the waiter faces the kitchen. `{"command": "layout"}` returns the world x, y of every table, seat, tray pickup spot and dish return spot.

### Record a run

[`scripts/record_run.py`](scripts/record_run.py) resets, runs once and films `scene-cam` while it does. It captions each frame with a clock and what each waiter is doing, holds the PASS or FAIL line for the last three seconds, and writes `docs/servo-cafe-run.mp4`. It exits 0 or 1, like `run_demo.py`. It needs `ffmpeg` on your PATH (or `venv/bin/pip install imageio-ffmpeg`) and the same three environment variables, or `--local`.

```bash
venv/bin/python scripts/record_run.py
```

| Flag | Meaning |
| --- | --- |
| `--seed 7`, `--rush` | As for `run_demo.py`. |
| `--block-s 6` | Send `block_s` with the run. A cone only appears for a waiter sent to `a4` or `b4`. `--seed 0` sends both waiters there. |
| `--all-tables` | Record the full house: `"tables": "all"`. |
| `--camera aisle-cam-a` | Film another camera. The default is `scene-cam`. |
| `--target-seconds 60` | How long the video lasts. The film is sped up or slowed down to fit, and kept between 30 and 90 seconds. |
| `--out <file.mp4>` | Write the video somewhere else. |
| `--no-run --seconds 20` | Only film the camera: no reset, no run. |
| `--local 127.0.0.1:8790` | A `viam-server` on this computer, no API key. |

The script waits up to 30 minutes of wall time for the run. See the note on slow cloud simulations below.

## Dashboard

A live view of the café for whoever runs it: the overhead camera or a floor map with every seat light, both waiters (position, heading, speed, torso lift, head, arms, grippers, tray and cups, head camera), the service flow, the last result with each check, and an event log of everything that happened. Three buttons drive the `simjam-test` service: **Open café** (`reset`, then `run`), **Close café** (`reset`) and **Status** (`status` and `look`). It works with any machine running this repository's config.

There are two versions with the same screens.

**Python, on your laptop** ([`dashboard/servo_cafe_dashboard.py`](dashboard/servo_cafe_dashboard.py), one file, no other dependencies). Uses the same three environment variables as `run_demo.py`:

```bash
./setup.sh
export VIAM_ADDRESS=<machine address>     # CONNECT tab of the machine in the Viam app
export VIAM_API_KEY_ID=<api key id>
export VIAM_API_KEY=<api key>
venv/bin/python dashboard/servo_cafe_dashboard.py     # then open http://localhost:8080
```

`--port` changes the port. The event log is kept while the script runs (last 3,000 events) and downloads as CSV.

**Web, as a Viam application** ([`web/`](web), React and the TypeScript SDK). It is live at [servo-cafe_hackathons.viamapplications.com](https://servo-cafe_hackathons.viamapplications.com), where visitors sign in with their Viam account and pick a machine, so nobody handles API keys. It is its own module, `hackathons:servo-cafe-app` ([`web/meta.json`](web/meta.json)), separate from the `servo-cafe` module, whose build it does not touch. Test it locally through Viam's login proxy:

```bash
cd web
npm install
npm run dev                                         # http://localhost:5173
VIAM_MACHINE_ID=<machine id> npm run dev:viam       # in a second terminal, then open http://localhost:8012
```

Use Chrome or Edge (Firefox blocks WebRTC from `localhost`). To publish it, from `web/`: `viam module create --name servo-cafe-app --public-namespace hackathons` once, then `npm run package` and `viam module upload --upload module.tar.gz --platform any --version <next version>`. Every upload goes live at once and versions cannot be reused.

## What can go wrong

- **A failed check is a result, not a crash.** The summary lists, in brackets after each waiter, the names of the checks that did not pass. For example `FAIL: waiter a served 2/3 at table a4 (every guest served; no boba spilled); waiter b served 3/3 at table b2` means waiter a failed the checks `every_guest_served` and `no_boba_spilled` (so boba did spill), and waiter b passed everything. If a waiter hit an error, such as an arm that could not reach, the error text comes first inside the brackets.
- **`rush` fails on purpose.** It is there to show the test can fail.
- **A cloud run can take much longer than its simulation time.** The cloud simulator is limited by its processor: with 4 ms physics steps (`physics_dt` on `sim-world`) it runs at 0.6 to 0.75 of real time, so a run of about 4 simulated minutes takes 5 to 7 minutes of wall time, and longer with several camera streams open. A run that has been going for 7 minutes has not hung: `{"command": "status"}` shows what each waiter is doing. The result is the same, because the task counts simulation time. Close the camera streams you are not watching to speed it up. `metrics.sim_speed` shows how fast it ran.
- **Saving the machine config restarts the simulation.** Wait until the machine is **Online** again before sending `run`. You do not need `reset` first: `run` always resets the cafe before it starts.
- **`a run is already going`.** Send `reset` to stop it.
- **A cloud simulation stops after 60 idle minutes.** The config includes Viam's public `keep-sim-running` fragment to prevent that. If it stopped anyway, start it again from the machine's page.
- **Seat lights read wrong.** The overhead camera needs its default pose: the reading projects each seat into the image. If you move the camera, update `OVERHEAD` in [`src/servo_cafe/layout.py`](src/servo_cafe/layout.py) and rebuild the config.
- **`the aisle stayed blocked`.** Something stood on a waiter's track for more than 45 seconds. Send `unblock` (or `reset`) and run again.
- **`can't reach` errors after layout edits.** The arms only reach a small area in front of the robot. Tray slots, coasters and docking distance in `layout.py` were chosen to fit it.

## How it works

| File | What is in it |
| --- | --- |
| [`src/servo_cafe/layout.py`](src/servo_cafe/layout.py) | Every dimension and position, used by the scene, the config and the task. |
| [`scripts/build_scene.py`](scripts/build_scene.py) | Writes the MuJoCo scene, [`assets/servo_cafe.xml`](assets/servo_cafe.xml). |
| [`scripts/build_config.py`](scripts/build_config.py) | Writes the machine configs in [`machine-configs/`](machine-configs). |
| [`src/servo_cafe/kin.py`](src/servo_cafe/kin.py) | Forward and inverse kinematics for the arms, from the kinematics the arm components report. |
| [`src/servo_cafe/robot.py`](src/servo_cafe/robot.py) | One waiter: driving, looking ahead with its head camera, tray handling, cup handling. |
| [`src/servo_cafe/cafe.py`](src/servo_cafe/cafe.py) | Seat lights, the overhead camera's reading of them, the kitchen, the simulation clock. |
| [`src/models/simjam_test.py`](src/models/simjam_test.py) | The `simjam-test` service: `reset`, `run`, `status` and the checks. |
| [`scripts/run_demo.py`](scripts/run_demo.py), [`scripts/record_run.py`](scripts/record_run.py) | Run the task from a terminal, and record it as a video. |
| [`dashboard/`](dashboard), [`web/`](web) | The dashboard: the same live view as a Python script for your laptop, and as a web app Viam can host. |

Six ideas other Viam builders can reuse:

- **Two-arm carrying without a motion planner.** Both grippers hold a fixed pose and the torso lift does the lifting. Cups are handled the same way: the arm only slides level, with the gripper pointing forward, and the torso lowers and raises it.
- **Tray balancing from a tilt reading.** Loaded arms sag, so a lifted tray leans a degree or two. After every lift the waiter reads the tray's lean and trims it out: one hand up and the other down for a sideways lean, both grippers tipped for a lean forwards or back. It checks each trim and reverses one that made things worse, so it needs no calibration (`balance_tray` in `robot.py`). On the cloud machine the lean after lifting went from about 1 degree to between 0.2 and 0.7.
- **Smooth motion at any simulation speed.** Arm paths and torso lifts are eased (slow start, slow stop) and handed to the simulator whole with `move_through_joint_positions(..., extra={"waitAtEnd": False})`, so the simulator plays them on its own clock. Sending one target at a time from the module stutters when the simulation runs slower than real time.
- **Line-of-sight navigation check with one camera.** The waiter knows where its track line should appear in its head camera's image (from the head's kinematics and the camera's field of view). It samples the image along that line; where the glowing line is missing, something is standing on the track, and the distance to it falls out of the same projection. No depth, no model, about 60 lines in `robot.py` (`clear_ahead`).
- **Seat lights as free bodies.** Each light is a two-coloured puck that the task moves with the world's `set_prop_pose`: hidden inside the stool, green side up, or amber side up. A camera sees real pixels change, with no custom rendering.
- **Physics waits counted in simulation time.** `SimClock` in `cafe.py` reads simulation time from the world's `status` command. Every wait that is about physics (a gripper closing, a cup settling, guests drinking) is counted on it, so behaviour does not depend on how fast the simulator runs.

Pieces you can take as they are:

| Piece | Where | Use it for |
| --- | --- | --- |
| The cafe scene | File package `servo-cafe-assets` in the Viam registry, or [`assets/servo_cafe.xml`](assets/servo_cafe.xml) | A ready-made MuJoCo world for `viam-labs:mujoco-sim` with tables, trays, cups and loose boba to practise mobile manipulation in. Set a scene object's `mjcf` to it, as [`machine-configs/mujoco.json`](machine-configs/mujoco.json) does. |
| Run recorder | [`scripts/record_run.py`](scripts/record_run.py) | Films any camera on any machine while a `simjam-test` style service runs, captions the frames from `status`, and writes an MP4. Nothing in it is specific to this cafe. |
| `SimClock` | [`src/servo_cafe/cafe.py`](src/servo_cafe/cafe.py) | Sleep and time out in simulation seconds in any module that talks to a `mujoco-sim` world. |
| `clear_ahead` | [`src/servo_cafe/robot.py`](src/servo_cafe/robot.py) | Tell how far a marked floor line is clear, from one RGB camera on a robot whose head pose you know. |
| `balance_tray` | [`src/servo_cafe/robot.py`](src/servo_cafe/robot.py) | Level something held in two grippers from a tilt reading, with no calibration. |
| Scene helpers | [`scripts/build_scene.py`](scripts/build_scene.py) | Build furniture, signs and lettering for a MuJoCo scene from boxes and cylinders in Python, with every dimension in one place. |

`simjam-test` attributes (all optional): `world` (`sim-world`), `overhead_camera` (`overhead-cam`), `robots` (`["a", "b"]`), `seconds_per_guest` (3), `time_limit_s` (420). Both times are simulation seconds.

## Assets

- The cafe (track, walls, kitchens, tables, stools, trays, cups, boba, seat lights, cones, sign, the street outside) is generated by `scripts/build_scene.py`: boxes and cylinders inside, plus small meshes the script builds itself for the street (the cab, tree canopies, awnings, hydrant, outdoor tables and chairs). No files are downloaded. Apache-2.0, like the rest of this repository. It is in the repository as `assets/servo_cafe.xml` and in the Viam registry as the file package `servo-cafe-assets` (hackathons org).
- The TIAGo++ robot model ships with the [`viam-labs:mujoco-sim`](https://app.viam.com/module/viam-labs/mujoco-sim) module (PAL Robotics TIAGo++ from MuJoCo Menagerie, Apache-2.0).

## Develop

| Do | Command, from this directory |
| --- | --- |
| Set up | `./setup.sh` |
| Change the layout | Edit `src/servo_cafe/layout.py`, then `venv/bin/python scripts/build_scene.py && venv/bin/python scripts/build_config.py`. For the laptop config, run `build_config.py` again with `--local --mujoco-sim ../viam-mujoco-sim`. For cloud machines also publish the scene file and a module version (next two rows), because both are built from `layout.py`, then paste the new `machine-configs/mujoco.json` into the machine. |
| Publish the scene file | `viam packages upload` as shown above, with a new `--version`. Check the latest version in the registry and use the next one. |
| Publish a module version | `viam module build start --version <next version> --from-source --wait` |
| Hot reload onto one machine | `viam module reload --part-id <part id>` |
| Build locally | `./setup.sh && ./build.sh` |

## License

Apache-2.0. See [LICENSE](LICENSE).
