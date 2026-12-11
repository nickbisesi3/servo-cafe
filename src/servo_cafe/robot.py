"""One TIAGo++ waiter: its base, torso lift, two arms and two grippers.

The arms are driven along straight lines in the base's frame with the gripper
always pointing forward and level, so a held cup never tips. Each line is
solved point by point with the inverse kinematics in kin.py and streamed to
the arm as joint targets.
"""

import asyncio
import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from viam.components.arm import Arm, JointPositions
from viam.components.base import Base
from viam.components.gripper import Gripper

from . import kin
from . import layout as L

FORWARD = (0.0, 1.0, 0.0)   # the gripper's approach axis, in the base frame
RIGHT = (1.0, 0.0, 0.0)     # the fingers close along the base's X

# Arm heights are kept relative to the torso, and the torso lift does the up-and-down
# work: every arm move below is a level slide, which keeps the IK well inside the joint limits.
ZT_HANDLE = 0.705    # grasp point height above the floor, at zero lift, while holding the tray
ZT_WORK = 0.84       # and while handing out cups

# Joint values (radians) that seed the tray-holding pose. From these the arms can slide to
# every tray slot and coaster without flipping the elbow or wrist. They are also valid for
# the opposite arm's mirror image, but the two arms have different joint limits.
CARRY_SEED = {
    "left": (0.71, -0.62, 1.77, 2.19, -1.33, -1.2, -1.05),
    "right": (0.69, -0.22, 1.54, 2.17, -1.4, -1.28, -1.47),
}

LIFT_GRAB = L.SURFACE_Z + L.HANDLE_Z - ZT_HANDLE     # torso lift with the tray resting on a surface
LIFT_CARRY = 0.33    # the tray carried clear of everything
LIFT_HIGH = 0.345    # arms swing into the carrying pose up here, clear of the counter
HOVER_Z = L.SURFACE_Z + 0.22    # grasp point height that carries a cup over the tray's handles
LIFT_HOVER = HOVER_Z - ZT_WORK
PARK = (0.36, 0.54)  # where an idle gripper waits (x mirrored per arm): outside the handles, short of the coasters
STREAM_DT = 0.04


class MoveError(RuntimeError):
    pass


def wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


class Waiter:
    def __init__(self, name: str, base: Base, torso: Arm, arms: Dict[str, Arm], grippers: Dict[str, Gripper], logger):
        self.name = name
        self.base = base
        self.torso = torso
        self.arms = arms            # {"left": Arm, "right": Arm}
        self.grippers = grippers
        self.log = logger
        self.chains: Dict[str, kin.Chain] = {}
        self.q: Dict[str, np.ndarray] = {}      # last commanded joints, radians
        self.lift = 0.175

    # ---------------------------------------------------------------- setup
    async def prepare(self) -> None:
        """Read the arms' kinematics and where everything is now."""
        for side, arm in self.arms.items():
            if side not in self.chains:
                data = (await arm.get_kinematics())[1]
                self.chains[side] = kin.Chain.from_json(data)
            joints = await arm.get_joint_positions()
            self.q[side] = np.radians(np.array(joints.values, float))
        self.lift = (await self.torso.get_joint_positions()).values[0] / 1000.0

    # ----------------------------------------------------------------- base
    async def true_pose(self) -> Tuple[float, float, float]:
        """World x, y in metres and yaw in degrees, from the physics."""
        pose = (await self.base.do_command({"command": "get_true_pose"}))["pose"]
        return pose["x"] / 1000.0, pose["y"] / 1000.0, float(pose["theta"])

    async def face(self, yaw: float, speed: float) -> None:
        for _ in range(3):
            _, _, now = await self.true_pose()
            turn = wrap_deg(yaw - now)
            if abs(turn) < 0.25:
                return
            await self.base.spin(turn, max(speed if abs(turn) > 5 else 12.0, 5.0))
        self.log.warning(f"{self.name}: heading is {wrap_deg(yaw - (await self.true_pose())[2]):.2f} deg off")

    async def straight(self, distance_m: float, speed_mm_s: float) -> None:
        mm = int(round(distance_m * 1000))
        if mm:
            await self.base.move_straight(mm, speed_mm_s)

    async def drive_to(self, target: Tuple[float, float, float], speed_mm_s: float, spin_deg_s: float) -> None:
        """From anywhere on this robot's leg line to `target` (x, y, yaw), also on the leg line."""
        x, y, yaw = await self.true_pose()
        dy = target[1] - y
        if abs(dy) > 0.004:
            await self.face(0.0 if dy > 0 else 180.0, spin_deg_s)
            await self.straight(abs(dy), speed_mm_s)
            # close any remaining error along the leg
            _, y, heading = await self.true_pose()
            err = (target[1] - y) * (1 if abs(wrap_deg(heading)) < 90 else -1)
            if abs(err) > 0.003:
                await self.straight(err, 60)
        await self.face(target[2], spin_deg_s)

    async def advance(self, distance_m: float, speed_mm_s: float = 120) -> None:
        await self.straight(distance_m, speed_mm_s)

    # ---------------------------------------------------------------- torso
    async def set_lift(self, lift_m: float, tol_m: float = 0.004, timeout: float = 12.0) -> None:
        """Move the torso lift and wait for it. The lift is slow to close the last millimetres
        when the arms are loaded, so close enough counts."""
        lift_m = min(max(lift_m, 0.0), 0.35)
        await self.torso.do_command({"command": "set_joint_targets_radians", "values": [float(lift_m)]})
        deadline = asyncio.get_running_loop().time() + timeout
        last, still = None, 0
        while True:
            now = (await self.torso.get_joint_positions()).values[0] / 1000.0
            if abs(now - lift_m) < tol_m:
                break
            still = still + 1 if last is not None and abs(now - last) < 0.0003 else 0
            if still >= 8 and abs(now - lift_m) < 0.012:
                break       # resting on something a few millimetres early: a cup already on the table
            if asyncio.get_running_loop().time() > deadline:
                raise MoveError(f"{self.name} torso stopped at {now * 1000:.0f} mm, wanted {lift_m * 1000:.0f} mm")
            last = now
            await asyncio.sleep(0.05)
        self.lift = lift_m

    # ----------------------------------------------------------------- arms
    def grasp_point(self, side: str) -> np.ndarray:
        """Where the gripper's grasp point is commanded, in the base frame (m)."""
        return (kin.torso_frame(self.lift) @ self.chains[side].fk(self.q[side]))[:3, 3]

    def _solve(self, side: str, position: Sequence[float], seed: Sequence[float]) -> Optional[np.ndarray]:
        target = kin.pose(position, FORWARD, RIGHT)
        return kin.solve_ik(self.chains[side], target, seed, base=kin.torso_frame(self.lift))

    def plan_line(self, side: str, goal: Sequence[float], step: float) -> List[np.ndarray]:
        """Joint targets along a straight line from the current grasp point to `goal`."""
        start = self.grasp_point(side)
        goal = np.asarray(goal, float)
        n = max(2, int(math.ceil(np.linalg.norm(goal - start) / step)))
        q = self.q[side]
        path = []
        for i in range(1, n + 1):
            s = i / n
            s = s * s * (3 - 2 * s)          # ease in and out
            point = start + (goal - start) * s
            nxt = self._solve(side, point, q)
            if nxt is None:
                raise MoveError(f"{self.name} {side} arm can't reach {np.round(point, 3).tolist()} (lift {self.lift:.2f})")
            if np.abs(nxt - q).max() > 0.35:
                raise MoveError(f"{self.name} {side} arm would flip its elbow near {np.round(point, 3).tolist()}")
            path.append(nxt)
            q = nxt
        return path

    async def _stream(self, paths: Dict[str, List[np.ndarray]]) -> None:
        n = max(len(p) for p in paths.values())
        for i in range(n):
            sends = []
            for side, path in paths.items():
                q = path[min(i, len(path) - 1)]
                self.q[side] = q
                sends.append(self.arms[side].do_command(
                    {"command": "set_joint_targets_radians", "values": [float(v) for v in q]}))
            await asyncio.gather(*sends)
            await asyncio.sleep(STREAM_DT)
        await self._settle(list(paths))

    async def _settle(self, sides: Sequence[str], tol_deg: float = 0.6, timeout: float = 4.0) -> None:
        """Wait until the arms are where they were told to go."""
        deadline = asyncio.get_running_loop().time() + timeout
        while True:
            worst = 0.0
            for side in sides:
                now = np.array((await self.arms[side].get_joint_positions()).values, float)
                worst = max(worst, float(np.abs(now - np.degrees(self.q[side])).max()))
            if worst < tol_deg:
                return
            if asyncio.get_running_loop().time() > deadline:
                raise MoveError(f"{self.name} arm stopped {worst:.1f} deg short of its target (something is in the way)")
            await asyncio.sleep(0.05)

    async def line(self, moves: Dict[str, Sequence[float]], step: float = 0.012) -> None:
        """Move one or both grasp points in straight lines to base-frame positions (m)."""
        await self._stream({side: self.plan_line(side, goal, step) for side, goal in moves.items()})

    async def joints(self, targets: Dict[str, Sequence[float]]) -> None:
        """Move arms straight to joint values (radians)."""
        async def one(side, q):
            await self.arms[side].move_to_joint_positions(JointPositions(values=[math.degrees(v) for v in q]))
            self.q[side] = np.array(q, float)
        await asyncio.gather(*(one(s, q) for s, q in targets.items()))

    # ------------------------------------------------------------- grippers
    async def grip(self, sides: Sequence[str], close: bool, wait: float = 0.8) -> None:
        await asyncio.gather(*((self.grippers[s].grab() if close else self.grippers[s].open()) for s in sides))
        await asyncio.sleep(wait)

    async def holding(self, side: str) -> bool:
        return bool((await self.grippers[side].is_holding_something()).is_holding_something)

    # ------------------------------------------------------- tray handling
    @staticmethod
    def both(x: float, y: float) -> Dict[str, Tuple[float, float]]:
        return {"left": (-x, y), "right": (x, y)}

    async def level(self, spots: Dict[str, Tuple[float, float]], zt: float, step: float = 0.012) -> None:
        """Slide grasp points to base-frame (x, y) spots at height `zt` above the floor at zero lift."""
        await self.line({side: [xy[0], xy[1], zt + self.lift] for side, xy in spots.items()}, step)

    async def ready_arms(self) -> None:
        """From any pose: raise the torso, swing both arms forward to the tray-carrying pose, then
        come down so the grippers are level with the handles of a tray resting on a surface."""
        await self.set_lift(LIFT_HIGH)
        targets = {}
        for side, xy in self.both(L.HANDLE_X, L.GRIP_Y).items():
            q = kin.solve_ik(self.chains[side], kin.pose([xy[0], xy[1], ZT_HANDLE], FORWARD, RIGHT),
                             CARRY_SEED[side], base=kin.torso_frame(0.0))
            if q is None:
                raise MoveError(f"{self.name}: no {side} arm pose reaches the tray handle")
            targets[side] = q
        await self.joints(targets)
        await self.set_lift(LIFT_GRAB)

    async def pick_up_tray(self, slow: float) -> None:
        """From the leg line facing a resting tray, grippers level with its handles: take it and back out."""
        await self.grip(["left", "right"], close=False, wait=0.3)
        await self.advance(L.DOCK_ADVANCE)
        await self.grip(["left", "right"], close=True, wait=1.0)
        await self.set_lift(LIFT_CARRY)
        await self.advance(-L.DOCK_ADVANCE, slow)

    async def set_down_tray(self, slow: float) -> None:
        """From the leg line facing a surface with the tray carried: put it down and let go."""
        await self.advance(L.DOCK_ADVANCE, slow)
        await self.set_lift(LIFT_GRAB)
        await self.grip(["left", "right"], close=False, wait=0.8)

    async def release_and_ready(self) -> None:
        """After set_down_tray: back out of the handles, raise the arms to working height, park them
        clear of the tray and come back in to serve."""
        await self.advance(-L.DOCK_ADVANCE)
        await self.level(self.both(L.HANDLE_X, L.GRIP_Y), ZT_WORK)
        await self.level(self.both(*PARK), ZT_WORK)
        await self.set_lift(LIFT_HOVER)
        await self.advance(L.DOCK_ADVANCE)

    async def regrip_ready(self) -> None:
        """After serving: back out and bring the grippers down level with the tray handles again."""
        await self.set_lift(LIFT_HOVER)
        await self.advance(-L.DOCK_ADVANCE)
        await self.level(self.both(L.HANDLE_X, L.GRIP_Y), ZT_WORK)
        await self.set_lift(LIFT_GRAB)
        await self.level(self.both(L.HANDLE_X, L.GRIP_Y), ZT_HANDLE)

    # --------------------------------------------------------- cup handling
    async def move_cup(self, side: str, pick_xy: Tuple[float, float], pick_base_z: float,
                       place_xy: Tuple[float, float], place_base_z: float, step: float) -> bool:
        """Carry one cup between two spots (base frame; *_base_z is the height the cup stands on).

        The arm only slides level; the torso lowers it over the cup and lifts it out. Returns
        whether the gripper reported a firm hold after closing.
        """
        offset = 0.02   # the grasp point sits just past the cup's centre, so the pads wrap it
        sx = -1 if side == "left" else 1
        await self.set_lift(LIFT_HOVER)
        await self.grip([side], close=False, wait=0.0)
        await self.level({side: (pick_xy[0], pick_xy[1] + offset)}, ZT_WORK)
        await self.set_lift(max(0.0, pick_base_z + L.CUP_GRIP_Z - ZT_WORK))
        await self.grip([side], close=True, wait=0.9)
        held = await self.holding(side)
        await self.set_lift(LIFT_HOVER)
        await self.level({side: (place_xy[0], place_xy[1] + offset)}, ZT_WORK, step)
        await self.set_lift(max(0.0, place_base_z + L.CUP_GRIP_Z + 0.006 - ZT_WORK))
        await self.grip([side], close=False, wait=0.7)
        await self.set_lift(LIFT_HOVER)
        await self.level({side: (sx * PARK[0], PARK[1])}, ZT_WORK)
        return held

    async def stop(self) -> None:
        for part in [self.base, self.torso, *self.arms.values()]:
            try:
                await part.stop()
            except Exception:  # noqa: BLE001 - stopping is best effort
                pass
