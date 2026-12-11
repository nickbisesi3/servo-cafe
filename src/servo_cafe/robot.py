"""One TIAGo++ waiter: its base, torso lift, two arms and two grippers.

The arms are driven along straight lines in the base's frame with the gripper
always pointing forward and level, so a held cup never tips. Each line is
solved point by point with the inverse kinematics in kin.py and streamed to
the arm as joint targets.
"""

import asyncio
import io
import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from viam.components.arm import Arm, JointPositions
from viam.components.base import Base
from viam.components.camera import Camera
from viam.components.gripper import Gripper

from PIL import Image

from . import kin
from .cafe import WallClock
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
POINT_DT = 0.06         # simulation seconds given to each point of an arm path
ARM_TICK = 0.02         # the simulator's arm control period (robot_control_freq_hz, 50 by default)
LIFT_PEAK = 0.12        # fastest the torso lift is asked to go (m/s); it eases in and out

HEAD_TILT_DEG = -25.0   # head pitched down to watch the track ahead while driving
LOOK_MIN = 2.45         # the carried tray and its cups hide the floor closer than this (m ahead of the base)
LOOK_MAX = 6.5          # past this the track line is only a few pixels wide
STOP_WITHIN = 3.2       # stop for anything on the track closer than this


class MoveError(RuntimeError):
    pass


def wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


class Waiter:
    def __init__(self, name: str, base: Base, torso: Arm, arms: Dict[str, Arm], grippers: Dict[str, Gripper], logger,
                 head: Optional[Arm] = None, head_cam: Optional[Camera] = None, clock=None):
        self.name = name
        self.base = base
        self.torso = torso
        self.arms = arms            # {"left": Arm, "right": Arm}
        self.grippers = grippers
        self.log = logger
        self.chains: Dict[str, kin.Chain] = {}
        self.q: Dict[str, np.ndarray] = {}      # last commanded joints, radians
        self.lift = 0.175
        self.head = head
        self.clock = clock or WallClock()   # physics waits are counted in simulation time
        self.head_cam = head_cam
        self.head_chain: Optional[kin.Chain] = None
        self.q_head = np.zeros(2)
        self.waited_s = 0.0          # time spent stopped for a blocked aisle
        self.station = None          # the track pose drive_to last brought the waiter to
        self.hand_pitch = 0.0        # how far both grippers are tipped up to keep the tray level (rad)
        self.tray_up = None          # async callable: the carried tray's up vector in the world (its tilt sensor)
        self.balanced: List[dict] = []
        self.on_blocked = None       # optional callback(distance_m) when the aisle is seen blocked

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
        if self.head is not None and self.head_chain is None:
            self.head_chain = kin.Chain.from_json((await self.head.get_kinematics())[1])
        if self.head is not None:
            self.q_head = np.radians(np.array((await self.head.get_joint_positions()).values, float))
        self.waited_s = 0.0
        self.station = None
        self.hand_pitch = 0.0
        self.balanced = []

    # ----------------------------------------------------------------- eyes
    async def look_ahead(self) -> None:
        """Pitch the head down so its camera sees the track from a couple of metres out."""
        if self.head is None:
            return
        await self.head.move_to_joint_positions(JointPositions(values=[0.0, HEAD_TILT_DEG]))
        self.q_head = np.radians([0.0, HEAD_TILT_DEG])

    def _track_pixels(self, distances: Sequence[float]) -> List[Tuple[float, float, float]]:
        """Where points on the track line, `distances` metres straight ahead, land in the head
        camera's image: (u, v, pixels per metre). Viam cameras look along +Z with +Y down."""
        cam = L.HEAD_CAM
        focal = (cam.height / 2) / math.tan(math.radians(cam.fov_deg) / 2)
        pose = kin.torso_frame(self.lift) @ self.head_chain.fk(self.q_head)
        pose = pose @ kin.pose([0.0, 0.0, L.HEAD_CAM_FORWARD], (0, 0, 1), (1, 0, 0))
        inv = np.linalg.inv(pose)
        out = []
        for d in distances:
            p = inv @ np.array([0.0, d, 0.004, 1.0])
            if p[2] <= 0.1:
                out.append((-1.0, -1.0, 0.0))
                continue
            out.append((cam.width / 2 + focal * p[0] / p[2], cam.height / 2 + focal * p[1] / p[2], focal / p[2]))
        return out

    async def head_image(self) -> np.ndarray:
        images, _ = await self.head_cam.get_images()
        color = next((i for i in images if "depth" not in (i.name or "")), images[0])
        return np.asarray(Image.open(io.BytesIO(color.data)).convert("RGB"), dtype=float)

    async def clear_ahead(self, want_m: float) -> float:
        """How far ahead the track line can be seen unbroken, up to `want_m` (metres from the base).

        The track is a glowing green line with white stop marks. Anything standing on it hides
        it from the head camera, so the first stretch of missing line is where the aisle is blocked.
        Returns `want_m` when the way is clear (or the waiter has no camera).
        """
        if self.head_cam is None or self.head_chain is None or want_m <= LOOK_MIN:
            return want_m
        far = min(want_m, LOOK_MAX)
        distances = np.arange(LOOK_MIN, far + 1e-6, 0.05)
        img = await self.head_image()
        h, w, _ = img.shape
        missing = 0
        for d, (u, v, scale) in zip(distances, self._track_pixels(distances)):
            if not (0 <= v < h and 0 <= u < w):
                continue
            half = int(max(2, 0.035 * scale + 2))
            row = img[int(v), max(0, int(u) - half):int(u) + half + 1]
            r, g, b = row[:, 0], row[:, 1], row[:, 2]
            line = ((g > 140) & (g > 1.4 * r) & (g > 1.4 * b)) | ((r > 170) & (g > 170) & (b > 170))
            if line.sum() >= 2:
                missing = 0
                continue
            missing += 1
            if missing >= 3:
                return float(d - 0.10)
        return want_m

    async def wait_for_clear(self, want_m: float, timeout: float = 45.0) -> None:
        """Stand still until the head camera sees the aisle clear for `want_m` metres."""
        start = await self.clock.now()
        told = False
        while True:
            seen = await self.clear_ahead(want_m)
            if seen >= want_m - 1e-6:
                break
            if not told:
                self.log.info(f"{self.name}: aisle blocked {seen:.1f} m ahead, waiting")
                told = True
                if self.on_blocked:
                    self.on_blocked(seen)
            if await self.clock.now() - start > timeout:
                self.waited_s += await self.clock.now() - start
                raise MoveError(f"{self.name}: the aisle stayed blocked {seen:.1f} m ahead for {timeout:.0f} s")
            await asyncio.sleep(0.5)
        if told:
            self.waited_s += await self.clock.now() - start

    # ----------------------------------------------------------------- base
    async def true_pose(self) -> Tuple[float, float, float]:
        """World x, y in metres and yaw in degrees, from the physics."""
        pose = (await self.base.do_command({"command": "get_true_pose"}))["pose"]
        return pose["x"] / 1000.0, pose["y"] / 1000.0, float(pose["theta"])

    async def face(self, yaw: float, speed: float) -> None:
        for _ in range(6):
            _, _, now = await self.true_pose()
            turn = wrap_deg(yaw - now)
            if abs(turn) < 0.12:
                return
            await self.base.spin(turn, speed if abs(turn) > 5 else (12.0 if abs(turn) > 1.5 else 5.0))
        self.log.warning(f"{self.name}: heading is {wrap_deg(yaw - (await self.true_pose())[2]):.2f} deg off")

    async def straight(self, distance_m: float, speed_mm_s: float) -> None:
        mm = int(round(distance_m * 1000))
        if mm:
            await self.base.move_straight(mm, speed_mm_s)

    async def drive_to(self, target: Tuple[float, float, float], speed_mm_s: float, spin_deg_s: float) -> None:
        """From anywhere on this robot's leg line to `target` (x, y, yaw), also on the leg line.

        The waiter looks before it goes: it sets off only when its head camera sees the track
        clear, and keeps checking as it drives. If something is on the track it stops and waits.
        """
        self.station = None
        for _ in range(40):
            x, y, _ = await self.true_pose()
            dy = target[1] - y
            if abs(dy) <= 0.004:
                break
            _, _, heading = await self.true_pose()
            if abs(dy) < 0.15 and abs(abs(wrap_deg(heading)) - 90.0) > 45.0:
                # close the last few centimetres slowly, forwards or backwards, without turning round
                await self.straight(dy * (1 if abs(wrap_deg(heading)) < 90 else -1), 60)
                continue
            # aim at the target point itself, so any sideways drift is steered out on the way
            aim = math.degrees(math.atan2(-(target[0] - x), dy))
            await self.face(aim, spin_deg_s)
            await self.wait_for_clear(abs(dy) + 0.45)
            move = asyncio.ensure_future(self.straight(math.hypot(target[0] - x, dy), speed_mm_s))
            try:
                while not move.done():
                    await asyncio.sleep(0.7)
                    _, y, _ = await self.true_pose()
                    left = abs(target[1] - y)
                    seen = await self.clear_ahead(left + 0.45)
                    if seen < left + 0.45 and seen < STOP_WITHIN and not move.done():
                        self.log.info(f"{self.name}: something on the track {seen:.1f} m ahead, stopping")
                        await self.base.stop()
                        break
                await asyncio.wait_for(asyncio.shield(move), 15.0)
            except Exception as e:  # noqa: BLE001 - a stopped move may report an error; the loop re-plans
                self.log.warning(f"{self.name}: move ended early: {e}")
            finally:
                if not move.done():     # an error, a timeout or a cancelled run: don't leave the base driving
                    move.cancel()
                    await asyncio.gather(move, return_exceptions=True)
        else:
            _, y, _ = await self.true_pose()
            if abs(target[1] - y) > 0.02:
                raise MoveError(f"{self.name}: stopped {abs(target[1] - y):.2f} m short of y={target[1]:.2f}")
        await self.face(target[2], spin_deg_s)
        self.station = (float(target[0]), float(target[1]), float(target[2]))

    async def advance(self, distance_m: float, speed_mm_s: float = 120) -> None:
        """Roll forward from the track into a dock (or back out to the track with a negative distance).

        The distance is corrected with the base's measured position, so the waiter ends exactly on
        the dock, or exactly back on its track, even if it arrived a little off.
        """
        if self.station is not None:
            sx, sy, syaw = self.station
            fx, fy = -math.sin(math.radians(syaw)), math.cos(math.radians(syaw))
            goal = max(distance_m, 0.0)
            x, y, _ = await self.true_pose()
            distance_m = goal - ((x - sx) * fx + (y - sy) * fy)
        await self.straight(distance_m, speed_mm_s)

    # ---------------------------------------------------------------- torso
    async def set_lift(self, lift_m: float, tol_m: float = 0.004, timeout: float = 12.0) -> None:
        """Move the torso lift and wait for it. The lift is slow to close the last millimetres
        when the arms are loaded, so close enough counts."""
        lift_m = min(max(lift_m, 0.0), 0.35)
        # ease the lift in and out (smoothstep), played by the simulator on its own clock
        start = (await self.torso.get_joint_positions()).values[0] / 1000.0
        ticks = max(4, int(math.ceil(max(0.4, 1.5 * abs(lift_m - start) / LIFT_PEAK) / ARM_TICK)))
        profile = [start + (lift_m - start) * (3 * u * u - 2 * u ** 3) for u in (k / ticks for k in range(1, ticks + 1))]
        await self.torso.move_through_joint_positions(
            [JointPositions(values=[v * 1000.0]) for v in profile], extra={"waitAtEnd": False})
        deadline = await self.clock.now() + timeout
        last, still, polls = None, 0, 0
        while True:
            now = (await self.torso.get_joint_positions()).values[0] / 1000.0
            if abs(now - lift_m) < tol_m:
                break
            still = still + 1 if last is not None and abs(now - last) < 0.0003 else 0
            if still >= 8 and abs(now - lift_m) < 0.012:
                break       # resting on something a few millimetres early: a cup already on the table
            polls += 1
            if polls % 10 == 0 and await self.clock.now() > deadline:
                raise MoveError(f"{self.name} torso stopped at {now * 1000:.0f} mm, wanted {lift_m * 1000:.0f} mm")
            last = now
            await asyncio.sleep(0.05)
        self.lift = lift_m

    # ----------------------------------------------------------------- arms
    def grasp_point(self, side: str) -> np.ndarray:
        """Where the gripper's grasp point is commanded, in the base frame (m)."""
        return (kin.torso_frame(self.lift) @ self.chains[side].fk(self.q[side]))[:3, 3]

    def _solve(self, side: str, position: Sequence[float], seed: Sequence[float]) -> Optional[np.ndarray]:
        forward = (0.0, math.cos(self.hand_pitch), math.sin(self.hand_pitch))   # grippers tipped up by hand_pitch
        target = kin.pose(position, forward, RIGHT)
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
        """Play joint paths (one point per STREAM_DT) on one or both arms.

        Each path is handed to the simulator whole, as a trajectory it follows on its own clock,
        so the motion is smooth however fast the simulation runs and however late a message is.
        """
        n = max(len(p) for p in paths.values())
        if n == 0:
            return
        per = max(1, int(round(POINT_DT / ARM_TICK)))
        sends = []
        for side, path in paths.items():
            path = list(path) + [path[-1]] * (n - len(path))
            prev, points = self.q[side], []
            for q in path:
                for k in range(1, per + 1):
                    points.append(prev + (q - prev) * (k / per))
                prev = q
            self.q[side] = path[-1]
            sends.append(self.arms[side].move_through_joint_positions(
                [JointPositions(values=[math.degrees(v) for v in q]) for q in points], extra={"waitAtEnd": False}))
        await asyncio.gather(*sends)
        await self.clock.sleep(n * POINT_DT)
        await self._settle(list(paths))

    async def _settle(self, sides: Sequence[str], tol_deg: float = 0.6, timeout: float = 6.0) -> None:
        """Wait until the arms are where they were told to go and have stopped moving."""
        if len(sides) == 2:
            tol_deg = max(tol_deg, 2.0)     # two arms holding one tray pull on each other a little
        deadline = await self.clock.now() + timeout
        polls, last, still = 0, None, 0
        while True:
            worst = 0.0
            for side in sides:
                now = np.array((await self.arms[side].get_joint_positions()).values, float)
                worst = max(worst, float(np.abs(now - np.degrees(self.q[side])).max()))
            still = still + 1 if last is not None and abs(worst - last) < 0.03 else 0
            if worst < tol_deg and still >= 2:
                return
            last = worst
            polls += 1
            if polls % 8 == 0 and await self.clock.now() > deadline:
                if worst < tol_deg:
                    return
                raise MoveError(f"{self.name} arm stopped {worst:.1f} deg short of its target (something is in the way)")
            await self.clock.sleep(0.06)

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
        await self.clock.sleep(wait)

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
        await self.balance_tray()

    async def tray_tilt(self) -> Tuple[float, float]:
        """The carried tray's lean in degrees, seen from the waiter: (to its right, away from it)."""
        up = await self.tray_up()
        _, _, yaw = await self.true_pose()
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        clamp = lambda v: max(-1.0, min(1.0, v))  # noqa: E731
        return (math.degrees(math.asin(clamp(up[0] * c + up[1] * s))),
                math.degrees(math.asin(clamp(-up[0] * s + up[1] * c))))

    async def balance_tray(self) -> None:
        """Level the tray it has just lifted, before carrying it anywhere.

        Loaded arms sag, and not equally, so a lifted tray leans a degree or two. The waiter reads
        the lean and trims it out: one hand up and the other down for a sideways lean, both
        grippers tipped for a lean forwards or back. It checks each trim and reverses one that
        made things worse.
        """
        if self.tray_up is None:
            return
        await self.clock.sleep(0.6)
        roll, pitch = await self.tray_tilt()
        note = {"before_deg": round(math.hypot(roll, pitch), 2)}
        sign = {"roll": 1.0, "pitch": 1.0}

        async def trim(axis: str, amount: float) -> None:
            if axis == "pitch":
                self.hand_pitch += amount
                amount = 0.0
            points = {side: self.grasp_point(side) + np.array([0.0, 0.0, amount * (1 if side == "right" else -1)])
                      for side in ("left", "right")}
            await self.line(points, 0.003)
            await self.clock.sleep(0.5)

        try:
            for _ in range(3):
                if math.hypot(roll, pitch) < 0.25:
                    break
                for axis in ("roll", "pitch"):
                    lean = roll if axis == "roll" else pitch
                    if abs(lean) < 0.15:
                        continue
                    if axis == "roll":      # raise the low side's hand, lower the other
                        amount = sign[axis] * max(-0.005, min(0.005, 0.8 * L.HANDLE_X * math.tan(math.radians(lean))))
                    else:                   # tip both grippers back up
                        amount = sign[axis] * max(-0.035, min(0.035, 0.8 * math.radians(lean)))
                    await trim(axis, amount)
                    new_roll, new_pitch = await self.tray_tilt()
                    if abs(new_roll if axis == "roll" else new_pitch) > abs(lean) + 0.03:
                        sign[axis] = -sign[axis]            # wrong way: go back and the other way
                        await trim(axis, -2 * amount)
                        new_roll, new_pitch = await self.tray_tilt()
                    roll, pitch = new_roll, new_pitch
        except MoveError as e:
            self.log.warning(f"{self.name}: stopped balancing the tray: {e}")
        note["after_deg"] = round(math.hypot(roll, pitch), 2)
        self.balanced.append(note)
        self.log.info(f"{self.name}: balanced the tray from {note['before_deg']} to {note['after_deg']} deg")

    async def set_down_tray(self, slow: float) -> None:
        """From the leg line facing a surface with the tray carried: put it down and let go."""
        await self.advance(L.DOCK_ADVANCE, slow)
        await self.set_lift(LIFT_GRAB)
        await self.grip(["left", "right"], close=False, wait=0.8)

    async def release_and_ready(self) -> None:
        """After set_down_tray: back out of the handles, raise the arms to working height, park them
        clear of the tray and come back in to serve."""
        self.hand_pitch = 0.0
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
                       place_xy: Tuple[float, float], place_base_z: float, step: float, probe=None) -> bool:
        """Carry one cup between two spots (base frame; *_base_z is the height the cup stands on).

        The arm only slides level; the torso lowers it over the cup and lifts it out. Returns
        whether the gripper reported a firm hold after closing. `probe(stage)` is called after
        each stage, for logging.
        """
        async def mark(stage: str) -> None:
            if probe:
                await probe(stage)
        offset = 0.02   # the grasp point sits just past the cup's centre, so the pads wrap it
        sx = -1 if side == "left" else 1
        await self.set_lift(LIFT_HOVER)
        await self.grip([side], close=False, wait=0.0)
        await self.level({side: (pick_xy[0], pick_xy[1] + offset)}, ZT_WORK)
        await self.set_lift(pick_base_z + L.CUP_GRIP_Z - ZT_WORK + await self.sag(side))
        await mark("over the cup")
        await self.grip([side], close=True, wait=0.9)
        held = await self.holding(side)
        await mark("gripped")
        await self.set_lift(LIFT_HOVER)
        await mark("lifted")
        await self.level({side: (place_xy[0], place_xy[1] + offset)}, ZT_WORK, step)
        await mark("carried")
        # A stretched-out arm holding a cup hangs a few millimetres low. Measure that and stop the
        # torso early by the same amount, so the cup is set down and not pressed into the table.
        sag = await self.sag(side)
        await self.set_lift(place_base_z + L.CUP_GRIP_Z + 0.004 - ZT_WORK + sag)
        await mark(f"lowered (sag {sag * 1000:.1f} mm)")
        await self.grip([side], close=False, wait=0.9)
        await mark("released")
        await self.set_lift(LIFT_HOVER)
        await mark("gripper raised")
        await self.level({side: (sx * PARK[0], PARK[1])}, ZT_WORK)
        return held

    async def sag(self, side: str) -> float:
        """How far below its commanded height the grasp point really is (m), from the joint encoders."""
        now = np.radians(np.array((await self.arms[side].get_joint_positions()).values, float))
        base = kin.torso_frame(self.lift)
        return float((base @ self.chains[side].fk(self.q[side]))[2, 3] - (base @ self.chains[side].fk(now))[2, 3])

    async def stop(self) -> None:
        for part in [self.base, self.torso, *self.arms.values()]:
            try:
                await part.stop()
            except Exception:  # noqa: BLE001 - stopping is best effort
                pass
