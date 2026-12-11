# Servo Cafe

A futuristic boba cafe run by two TIAGo++ robot waiters, simulated in MuJoCo. Guests sit down, their seats light up green, and an overhead camera reads the lights to take the order. Each waiter lifts a tray of drinks with both arms, watches the aisle ahead with its own head camera, carries the tray down the track without spilling, sets it on the table and hands one cup to each lit seat. When the guests finish, their seats turn amber and the waiter clears the cups and takes the tray to the dish return.

A passing run: every guest got exactly one upright, full cup on the coaster in front of their seat, nobody else got one, no boba left a cup, the tray stayed level, and the tray and every cup ended up at the dish return.

- Simulator: MuJoCo in the cloud (Viam simulated cloud). It also runs on a laptop.
- Module: [`hackathons:servo-cafe`](https://app.viam.com/module/hackathons/servo-cafe)
- Team: Servo Cafe
- Video: TODO add the recording link

![Overhead camera view of the cafe](docs/overhead.jpg)

## The cafe

| Thing | Details |
| --- | --- |
| Track | H shaped. Waiter `a` works the west leg, waiter `b` the east leg. |
| Tables | Eight, four along the outside of each leg (`a1`-`a4`, `b1`-`b4`, north to south), three seats each (`north`, `far`, `south`), with walkways between them and a front door in the south wall. The far seat's drink goes on a small raised stand. |
| Kitchens | In the middle of the H. Trays are picked up at the clean pass (north, green) and returned to the dish pit (south, amber). |
| Seat lights | Off: empty. Green: a guest is waiting for a drink. Amber: finished, please clear. |
| Tray | Round, with a handle on each side. The waiter pinches both handles and lifts with its torso, so the tray stays level. |
| Drinks | Up to three open cups per tray, five loose boba in each. Tilt or jolt a cup and they fall out. |
| Cameras | `overhead-cam` (reads the seat lights), `head-cam-a` and `head-cam-b` (ride the waiters' heads; used to check the aisle is clear), `scene-cam` (watch this one), `aisle-cam-a`, `aisle-cam-b`. |
| Wet-floor cones | One per waiter, parked by the north wall. A test can stand one on the track to block the aisle. |

## Run it

For someone with a Viam account and nothing else.

1. Create a machine in the [Viam app](https://app.viam.com).
2. CONFIGURE tab, JSON view: paste [`machine-configs/mujoco.json`](machine-configs/mujoco.json). Save.
3. On the machine's page choose **Simulate**, then **Start simulation**. Viam runs `viam-server` and MuJoCo in the cloud for you (billed by the minute after your org's credit).
4. Wait about two minutes. The machine turns **Online**, and LOGS shows `simjam-test` constructed with no errors. The first start downloads the two modules and the scene file.
5. CONTROL tab: open `scene-cam` to watch.

The scene file is a Viam file package in the `hackathons` org. In another org, upload it to yours and build the config for it:

```bash
tar -czf servo-cafe-assets.tar.gz -C assets servo_cafe.xml
```

```bash
viam packages upload --path servo-cafe-assets.tar.gz --org-id <your org id> --name servo-cafe-assets --version 0.0.1 --type archive
```

```bash
./setup.sh && venv/bin/python scripts/build_config.py --org-id <your org id>
```

### On a laptop instead

Needs `viam-server` and a checkout of [viam-labs/viam-mujoco-sim](https://github.com/viam-labs/viam-mujoco-sim) built with `make run.sh` (macOS on Apple silicon and Linux work).

```bash
./setup.sh && venv/bin/python scripts/build_config.py --local --mujoco-sim ../viam-mujoco-sim
```

```bash
viam-server -config machine-configs/local-dev.json
```

```bash
venv/bin/python scripts/run_demo.py --local 127.0.0.1:8790
```

## Run the task

Send these to the `simjam-test` service (CONFIGURE tab, the service's DoCommand box), or run [`scripts/run_demo.py`](scripts/run_demo.py), which resets, runs once and prints PASS or FAIL.

| Command | Returns |
| --- | --- |
| `{"command": "reset"}` | `{"reset": true}`. Stops any run, puts robots, trays, cups and boba back and turns every seat light off. |
| `{"command": "run"}` | `{"passed": true or false, "summary": "...", "metrics": {...}}` after one service, about four minutes. |
| `{"command": "status"}` | The last `run` result, or what each waiter is doing while a run is going. |

One `run`, for each waiter at the same time:

1. One to three guests sit at one of its four tables, picked at random. Their seats light up green.
2. The overhead camera reads every seat light. What it reads is the order: the waiter never sees the ground truth.
3. The kitchen puts that many cups of boba on the waiter's tray.
4. The waiter grips the tray's two handles, lifts it, drives to the table and sets it down. Before and while it drives, it looks down the track with its head camera. If something hides the track line, it stops and waits until the aisle is clear.
5. It hands a cup to the coaster in front of each lit seat, one arm at a time.
6. The guests drink for 5 seconds each (three guests: 15 seconds), then their lights turn amber.
7. The camera sees amber, the waiter puts the cups back on the tray and carries it to the dish return.

`run` takes optional fields, so a test can be repeated or aimed:

| Field | Example | Meaning |
| --- | --- | --- |
| `seed` | `7` | Same tables and guests every time. The seed used is in `metrics`. |
| `robots` | `["a"]` | Run only some waiters. |
| `tables` | `{"a": "a3"}` | Choose a waiter's table. |
| `guests` | `{"a": 2}` or `{"a": ["north", "far"]}` | How many guests, or which seats. |
| `rush` | `true` | Drive, spin and move cups at full speed. Expect spills and a FAIL. |
| `block_s` | `6` | Stand a wet-floor cone on each waiter's track on the way to its table (tables 3 m or more from the pass). It is taken away this many seconds after the waiter stops for it. The waiter has to see it and wait. |
| `debug` | `true` | Log each cup's height and tilt after every step of a hand-over. |

### How it decides pass or fail

Every check is measured from the physics, per waiter, and listed under `metrics.checks`:

| Check | Passes when |
| --- | --- |
| `order_read_correctly` | The table and seats the camera read match where guests really sat. |
| `every_guest_served` | Right after serving, each guest's coaster holds exactly one cup, upright, with all five boba inside. |
| `no_drink_at_an_empty_seat` | No cup stands on the coaster of an empty seat. |
| `no_boba_spilled` | At the end, every boba is still inside its cup. |
| `tray_stayed_level` | The tray never tilted more than 8 degrees while carried. |
| `table_cleared_to_dish_return` | The tray is on the dish return pad (within 6 cm) with every cup standing on it. |

The run also fails if it takes longer than `time_limit_s` (420 by default). `metrics` adds the service time, guests served, boba spilled, the most the trays tilted, the time spent waiting for a blocked aisle, and each waiter's details.

Other commands: `{"command": "look"}` returns what the overhead camera reads right now, and `{"command": "seat", "table": "a1", "seat": "north", "state": "waiting"}` (or `"done"`, `"empty"`) switches a seat light by hand. `{"command": "see", "robot": "a"}` returns how far ahead waiter a's head camera sees its track clear. `{"command": "block", "robot": "a", "y": -1.0}` stands a cone on its track at that y (metres), and `{"command": "unblock"}` puts the cones away.

## What can go wrong

- **A failed check is a result, not a crash.** The summary names the checks that failed, for example `FAIL: waiter a served 1/2 at table a3 (no boba spilled)`.
- **`rush` fails on purpose.** It is there to show the test can fail.
- **A run after a config save starts from a fresh world.** Saving the machine config restarts the simulation. Send `reset` before `run` if in doubt; `run` always resets first.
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
| [`src/servo_cafe/cafe.py`](src/servo_cafe/cafe.py) | Seat lights, the overhead camera's reading of them, the kitchen. |
| [`src/models/simjam_test.py`](src/models/simjam_test.py) | The `simjam-test` service: `reset`, `run`, `status` and the checks. |

Three ideas other Viam builders can reuse:

- **Two-arm carrying without a motion planner.** Both grippers hold a fixed pose and the torso lift does the lifting, so the tray cannot tilt. Cups are handled the same way: the arm only slides level, with the gripper pointing forward, and the torso lowers and raises it.
- **Line-of-sight navigation check with one camera.** The waiter knows where its track line should appear in its head camera's image (from the head's kinematics and the camera's field of view). It samples the image along that line; where the glowing line is missing, something is standing on the track, and the distance to it falls out of the same projection. No depth, no model, about 60 lines in `robot.py` (`clear_ahead`).
- **Seat lights as free bodies.** Each light is a two-coloured puck that the task moves with the world's `set_prop_pose`: hidden inside the stool, green side up, or amber side up. A camera sees real pixels change, with no custom rendering.

`simjam-test` attributes (all optional): `world` (`sim-world`), `overhead_camera` (`overhead-cam`), `robots` (`["a", "b"]`), `seconds_per_guest` (5), `time_limit_s` (420).

## Assets

- The cafe (track, walls, kitchens, tables, stools, trays, cups, boba, seat lights, cones) is generated from boxes and cylinders by `scripts/build_scene.py`. No meshes. Apache-2.0, like the rest of this repository. It is in the repository as `assets/servo_cafe.xml` and in the Viam registry as the file package `servo-cafe-assets` (hackathons org).
- The TIAGo++ robot model ships with the [`viam-labs:mujoco-sim`](https://app.viam.com/module/viam-labs/mujoco-sim) module (PAL Robotics TIAGo++ from MuJoCo Menagerie, Apache-2.0).

## Develop

| Do | Command, from this directory |
| --- | --- |
| Set up | `./setup.sh` |
| Change the layout | Edit `src/servo_cafe/layout.py`, then `venv/bin/python scripts/build_scene.py` and `venv/bin/python scripts/build_config.py` |
| Publish the scene file | `viam packages upload` as shown above, with a new `--version` |
| Publish a module version | `viam module build start --version <next version> --from-source --wait` |
| Hot reload onto one machine | `viam module reload --part-id <part id>` |
| Build locally | `./setup.sh && ./build.sh` |

## License

Apache-2.0. See [LICENSE](LICENSE).
