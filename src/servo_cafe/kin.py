"""Forward and inverse kinematics for a Viam SVA kinematics file, in numpy.

The TIAGo arms carry open cups, so the cafe drives them along its own
straight, gripper-down paths instead of asking a sampling planner for one.
The kinematics come from each arm's GetKinematics at run time, so the maths
always matches the simulated robot.
"""

import json
import math
from typing import Optional, Sequence

import numpy as np


def rot_axis(axis: Sequence[float], angle: float) -> np.ndarray:
    """Rotation matrix for `angle` radians about `axis`."""
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    c, s, v = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return np.array([
        [x * x * v + c, x * y * v - z * s, x * z * v + y * s],
        [y * x * v + z * s, y * y * v + c, y * z * v - x * s],
        [z * x * v - y * s, z * y * v + x * s, z * z * v + c],
    ])


def ov_to_matrix(ox: float, oy: float, oz: float, theta_deg: float) -> np.ndarray:
    """A Viam orientation vector (the frame's +Z direction, and a roll about it) as a matrix."""
    n = math.sqrt(ox * ox + oy * oy + oz * oz) or 1.0
    ox, oy, oz = ox / n, oy / n, oz / n
    lat = math.acos(max(-1.0, min(1.0, oz)))
    lon = math.atan2(oy, ox) if 1 - abs(oz) > 1e-9 else 0.0
    return rot_axis((0, 0, 1), lon) @ rot_axis((0, 1, 0), lat) @ rot_axis((0, 0, 1), math.radians(theta_deg))


def _link_tf(link: dict) -> np.ndarray:
    t = np.eye(4)
    tr = link.get("translation", {})
    t[:3, 3] = [tr.get("x", 0.0), tr.get("y", 0.0), tr.get("z", 0.0)]
    o = link.get("orientation")
    if o:
        v = o["value"]
        if o["type"] != "ov_degrees":
            raise ValueError(f"unsupported orientation type {o['type']}")
        t[:3, :3] = ov_to_matrix(v["x"], v["y"], v["z"], v["th"])
    return t


class Chain:
    """One serial chain from an SVA file: metres and radians in, 4x4 poses (metres) out."""

    def __init__(self, sva: dict):
        links = {l["id"]: l for l in sva["links"]}
        joints = {j["id"]: j for j in sva["joints"]}
        children = {}
        for l in sva["links"]:
            children[l["parent"]] = ("link", l["id"])
        for j in sva["joints"]:
            children[j["parent"]] = ("joint", j["id"])
        self.steps = []  # ("fixed", 4x4) or ("revolute"/"prismatic", axis)
        self.lower, self.upper = [], []
        node = "world"
        while node in children:
            kind, name = children[node]
            if kind == "link":
                tf = _link_tf(links[name])
                tf[:3, 3] /= 1000.0
                self.steps.append(("fixed", tf))
            else:
                j = joints[name]
                axis = np.array([j["axis"]["x"], j["axis"]["y"], j["axis"]["z"]], float)
                self.steps.append((j["type"], axis))
                scale = 0.001 if j["type"] == "prismatic" else math.pi / 180
                self.lower.append(j["min"] * scale)
                self.upper.append(j["max"] * scale)
            node = name
        self.lower, self.upper = np.array(self.lower), np.array(self.upper)
        self.n = len(self.lower)

    @classmethod
    def from_json(cls, data) -> "Chain":
        return cls(json.loads(data) if isinstance(data, (bytes, str)) else data)

    def fk(self, q: Sequence[float]) -> np.ndarray:
        return self.fk_jac(q)[0]

    def fk_jac(self, q: Sequence[float], base: Optional[np.ndarray] = None):
        """The end pose (4x4, in `base`'s frame) and the 6xN geometric Jacobian."""
        t = np.eye(4) if base is None else base.copy()
        origins, axes, kinds = [], [], []
        i = 0
        for kind, val in self.steps:
            if kind == "fixed":
                t = t @ val
                continue
            axis = t[:3, :3] @ val
            origins.append(t[:3, 3].copy())
            axes.append(axis)
            kinds.append(kind)
            step = np.eye(4)
            if kind == "revolute":
                step[:3, :3] = rot_axis(val, q[i])
            else:
                step[:3, 3] = val * q[i]
            t = t @ step
            i += 1
        jac = np.zeros((6, self.n))
        end = t[:3, 3]
        for j in range(self.n):
            if kinds[j] == "revolute":
                jac[:3, j] = np.cross(axes[j], end - origins[j])
                jac[3:, j] = axes[j]
            else:
                jac[:3, j] = axes[j]
        return t, jac


def pose_error(current: np.ndarray, target: np.ndarray) -> np.ndarray:
    """6-vector: position error (m) and rotation error (rad, axis-angle) from current to target."""
    dp = target[:3, 3] - current[:3, 3]
    r = target[:3, :3] @ current[:3, :3].T
    angle = math.acos(max(-1.0, min(1.0, (np.trace(r) - 1) / 2)))
    if angle < 1e-9:
        dr = np.zeros(3)
    else:
        dr = angle / (2 * math.sin(angle)) * np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    return np.concatenate([dp, dr])


def solve_ik(
    chain: Chain,
    target: np.ndarray,
    seed: Sequence[float],
    base: Optional[np.ndarray] = None,
    iters: int = 200,
    pos_tol: float = 5e-4,
    rot_tol: float = 5e-3,
    margin: float = 0.03,
) -> Optional[np.ndarray]:
    """Damped least-squares IK from `seed`. `base` is the chain's frame in the target's frame.

    Returns joint values inside the limits (less `margin`), or None if it doesn't converge.
    """
    base = np.eye(4) if base is None else base
    lo, hi = chain.lower + margin, chain.upper - margin
    q = np.clip(np.array(seed, float), lo, hi)
    for _ in range(iters):
        cur, jac = chain.fk_jac(q, base)
        err = pose_error(cur, target)
        if np.linalg.norm(err[:3]) < pos_tol and np.linalg.norm(err[3:]) < rot_tol:
            return q
        lam = 0.02
        step = jac.T @ np.linalg.solve(jac @ jac.T + lam * lam * np.eye(6), err)
        norm = np.linalg.norm(step)
        if norm > 0.3:
            step *= 0.3 / norm
        q = np.clip(q + step, lo, hi)
    return None


def torso_frame(lift_m: float) -> np.ndarray:
    """TIAGo's torso end-effector frame (the arms' base) in the mobile base's frame, metres.

    From tiago_torso_kinematics.json: 62 mm behind the base's axis, 866.2 mm up plus
    the lift, turned a quarter turn about Z.
    """
    t = np.eye(4)
    t[:3, 3] = [0.0, -0.062, 0.8662 + lift_m]
    t[:3, :3] = rot_axis((0, 0, 1), math.pi / 2)
    return t


def pose(position: Sequence[float], z_axis: Sequence[float], x_axis: Sequence[float]) -> np.ndarray:
    """A 4x4 pose from a position, the frame's +Z direction and (roughly) its +X direction."""
    z = np.asarray(z_axis, float)
    z /= np.linalg.norm(z)
    x = np.asarray(x_axis, float)
    x = x - z * (x @ z)
    x /= np.linalg.norm(x)
    t = np.eye(4)
    t[:3, 0], t[:3, 1], t[:3, 2], t[:3, 3] = x, np.cross(z, x), z, position
    return t
