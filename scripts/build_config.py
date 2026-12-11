#!/usr/bin/env python3
"""Write the machine configs from src/servo_cafe/layout.py.

    python3 scripts/build_config.py            # machine-configs/mujoco.json (registry modules)
    python3 scripts/build_config.py --local    # machine-configs/local-dev.json (modules run from source)

--local takes the folders of a viam-mujoco-sim checkout (--mujoco-sim) and is for
developing the module against a viam-server on your own laptop.
"""

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

import math  # noqa: E402

import numpy as np  # noqa: E402

from servo_cafe import kin  # noqa: E402
from servo_cafe import layout as L  # noqa: E402

MODULE = "hackathons:servo-cafe"
ASSETS_PACKAGE = "servo-cafe-assets"
HACKATHONS_ORG = "6d6c7293-bc67-43e4-9c8b-31c76aac27d3"
WORLD = "sim-world"
HEAD_CAM_FORWARD = L.HEAD_CAM_FORWARD
KEEP_SIM_RUNNING = "7cd2adb4-38a7-431b-a511-70176b5d9ede"


def mm(v: float) -> float:
    return round(v * 1000, 1)


def robot(r: str) -> list:
    x, y, yaw = L.dock_pose(r, L.PICKUP_Y, False, advanced=False)
    base, body, torso = f"tiago-{r}-base", f"tiago-{r}", f"torso-{r}"

    def limb(name, asset, parent, speed=None):
        attrs = {"world": WORLD, "robot": body, "asset": asset}
        if speed:
            attrs["max_joint_deg_s"] = speed
        return {"name": name, "api": "rdk:component:arm", "model": "viam-labs:mujoco-sim:arm",
                "frame": {"parent": parent}, "attributes": attrs}

    def gripper(name, arm):
        return {"name": name, "api": "rdk:component:gripper", "model": "viam-labs:mujoco-sim:gripper",
                "frame": {"parent": arm}, "attributes": {"world": WORLD, "mount": arm, "asset": "tiago"}}

    return [
        {"name": base, "api": "rdk:component:base", "model": "viam-labs:mujoco-sim:base",
         "frame": {"parent": "world", "translation": {"x": mm(x), "y": mm(y), "z": 0},
                   "orientation": {"type": "ov_degrees", "value": {"x": 0, "y": 0, "z": 1, "th": yaw}}},
         "attributes": {"world": WORLD, "asset": "pal_tiago_base"}},
        {"name": body, "api": "rdk:component:generic", "model": "viam-labs:mujoco-sim:robot",
         "frame": {"parent": base}, "attributes": {"world": WORLD, "asset": "tiago"}},
        limb(torso, "tiago_torso", body),
        limb(f"left-arm-{r}", "tiago_arm_left", torso, 90),
        limb(f"right-arm-{r}", "tiago_arm_right", torso, 90),
        limb(f"head-{r}", "tiago_head", torso),
        gripper(f"left-gripper-{r}", f"left-arm-{r}"),
        gripper(f"right-gripper-{r}", f"right-arm-{r}"),
        # the waiter's own camera: rides its head, looking along the head's forward axis
        {"name": f"head-cam-{r}", "api": "rdk:component:camera", "model": "viam-labs:mujoco-sim:camera",
         "frame": {"parent": f"head-{r}", "translation": {"x": 0, "y": 0, "z": mm(HEAD_CAM_FORWARD)}},
         "attributes": {"world": WORLD, "width": L.HEAD_CAM.width, "height": L.HEAD_CAM.height,
                        "fov_deg": L.HEAD_CAM.fov_deg, "near_m": 0.02}},
    ]


def look_at(position, target):
    """The frame orientation of a camera at `position` looking at `target` with the image upright.
    Viam cameras look along +Z with +X to the right of the image and +Y down."""
    f = np.array(target, float) - np.array(position, float)
    f /= np.linalg.norm(f)
    up = np.array([0.0, 0.0, 1.0])
    down = -(up - up.dot(f) * f)
    down /= np.linalg.norm(down)
    x = np.cross(down, f)
    x0 = np.array(kin.ov_to_matrix(f[0], f[1], f[2], 0.0))[:3, 0]
    theta = math.degrees(math.atan2(np.cross(x0, x).dot(f), x0.dot(x)))
    return {"type": "ov_degrees", "value": {"x": round(float(f[0]), 5), "y": round(float(f[1]), 5),
                                            "z": round(float(f[2]), 5), "th": round(theta, 3)}}


def camera(name, position, target, width, height, fov=None, orientation=None):
    # The camera's pose lives in its frame (not a "target" attribute) so the picture it renders
    # and the point cloud Viam's 3D scene draws for it agree.
    frame = {"parent": "world", "translation": {"x": mm(position[0]), "y": mm(position[1]), "z": mm(position[2])}}
    attrs = {"world": WORLD, "width": width, "height": height}
    frame["orientation"] = orientation or look_at(position, target)
    if fov:
        attrs["fov_deg"] = fov
    return {"name": name, "api": "rdk:component:camera", "model": "viam-labs:mujoco-sim:camera",
            "frame": frame, "attributes": attrs}


def build(local: bool, mujoco_sim: str, with_module: bool = True, org_id: str = HACKATHONS_ORG) -> dict:
    scene_path = str(ROOT / "assets" / "servo_cafe.xml") if local else "${packages.archive." + ASSETS_PACKAGE + "}/servo_cafe.xml"
    if local:
        modules = [
            {"type": "local", "name": "mujoco-sim", "executable_path": str(Path(mujoco_sim) / "run.sh")},
            {"type": "local", "name": "servo-cafe", "executable_path": str(ROOT / "run-local.sh")},
        ]
    else:
        modules = [
            {"type": "registry", "name": "viam-labs_mujoco-sim", "module_id": "viam-labs:mujoco-sim", "version": "latest"},
            {"type": "registry", "name": "hackathons_servo-cafe", "module_id": MODULE, "version": "latest"},
        ]
    components = [
        {"name": WORLD, "api": "rdk:component:generic", "model": "viam-labs:mujoco-sim:world",
         # daytime: a blue sky (top, bottom; the horizon is halfway between). The sun and the sky's
         # fill light are in the scene file; the camera's own headlight is kept low so that the light
         # on the seats stays within what the overhead camera's seat reading allows (see build_scene.py)
         "attributes": {"lighting": {"headlight": 0.2, "skybox": [[0.20, 0.46, 0.92], [0.74, 0.87, 1.0]],
                                     "shadow_size": 1024, "antialias": 2},
                        # 6 ms physics steps (the default is 2 ms), not held back to real time: the cloud simulator is limited by
                        # its processor, so a third as many steps runs the cafe about three times as fast
                        "physics_dt": 0.006, "real_time": False}},
        {"name": "cafe", "api": "rdk:component:generic", "model": "viam-labs:mujoco-sim:scene",
         "frame": {"parent": "world"}, "attributes": {"world": WORLD, "mjcf": scene_path}},
    ]
    for r in L.ROBOTS:
        components += robot(r)
    cam = L.OVERHEAD
    components += [
        # looks straight down: image up is north (+Y), image right is east (+X)
        camera("overhead-cam", cam.position, None, cam.width, cam.height, cam.fov_deg,
               orientation={"type": "ov_degrees", "value": {"x": 0, "y": 0, "z": -1, "th": 180}}),
        camera("scene-cam", (-5.87, 0.0, 11.44), (0.0, 0.0, 0.4), 1280, 720, 47),   # high over the avenue side: every table, both kitchens and both tracks in view
        camera("aisle-cam-a", (-1.5, -5.6, 2.0), (-1.9, 0.6, 0.6), 1280, 720, 70),
        camera("aisle-cam-b", (1.5, -5.6, 2.0), (1.9, 0.6, 0.6), 1280, 720, 70),
    ]
    deps = {"world": WORLD, "overhead_camera": "overhead-cam", "robots": list(L.ROBOTS)}
    services = [
        {"name": "world-state", "api": "rdk:service:world_state_store", "model": "viam-labs:mujoco-sim:world_state",
         "attributes": {"world": WORLD}},
        {"name": "simjam-test", "api": "rdk:service:generic", "model": f"{MODULE}:simjam-test", "attributes": deps},
    ]
    if not with_module:
        modules = modules[:1]
        services = services[:1]
    config = {"modules": modules, "components": components, "services": services}
    if not local:
        config["packages"] = [{"name": ASSETS_PACKAGE, "package": f"{org_id}/{ASSETS_PACKAGE}",
                               "type": "archive", "version": "latest"}]
        # Viam's public "keep-sim-running" fragment: stops a cloud simulation from timing out as idle
        config["fragments"] = [{"id": KEEP_SIM_RUNNING}]
    else:
        config["network"] = {"bind_address": "127.0.0.1:8790"}
    return config


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--local", action="store_true")
    parser.add_argument("--mujoco-sim", default="../viam-mujoco-sim")
    parser.add_argument("--scene-only", action="store_true", help="leave out the servo-cafe module and its service")
    parser.add_argument("--out", help="write here instead of machine-configs/")
    parser.add_argument("--org-id", default=HACKATHONS_ORG, help="the org that holds the servo-cafe-assets file package")
    args = parser.parse_args()
    out = Path(args.out) if args.out else ROOT / "machine-configs" / ("local-dev.json" if args.local else "mujoco.json")
    config = build(args.local, str(Path(args.mujoco_sim).resolve()), not args.scene_only, args.org_id)
    out.write_text(json.dumps(config, indent=2) + "\n")
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
