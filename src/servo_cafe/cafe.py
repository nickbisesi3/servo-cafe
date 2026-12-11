"""The cafe itself: seat lights, the overhead camera's view of them, the kitchen
that loads trays, and the checks that decide whether a service passed."""

import asyncio
import io
import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from PIL import Image
from viam.components.camera import Camera
from viam.components.generic import Generic as GenericComponent

from . import layout as L

SCENE = "cafe"          # the scene component's name: its bodies are props named cafe/<body>

EMPTY, WAITING, DONE = "empty", "waiting", "done"
UPRIGHT = [1.0, 0.0, 0.0, 0.0]
FLIPPED = [0.0, 1.0, 0.0, 0.0]   # half a turn about X: the amber face up


def tilt_deg(q: Sequence[float]) -> float:
    """How far a body's +Z leans from vertical, from its wxyz quaternion."""
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def yaw_deg(q: Sequence[float]) -> float:
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def yaw_quat(deg: float) -> List[float]:
    h = math.radians(deg) / 2
    return [math.cos(h), 0.0, 0.0, math.sin(h)]


class WallClock:
    """Plain wall-clock time, for when there is no simulator to ask."""
    speed = 1.0

    async def now(self) -> float:
        return asyncio.get_running_loop().time()

    async def sleep(self, seconds: float) -> None:
        if seconds > 0:
            await asyncio.sleep(seconds)


class SimClock:
    """Simulation time, read from the world's `status`.

    A simulation rarely runs at exactly real time: in the cloud, with cameras streaming, it can
    run at a third of it. Every wait that is about physics (a gripper closing, a cup settling,
    how fast an arm is fed its path, how long guests drink) is counted on this clock, so the
    waiters behave the same at any speed. `speed` is the measured sim seconds per wall second.
    """

    def __init__(self, world: GenericComponent):
        self.world = world
        self.speed = 1.0
        self._sim: Optional[float] = None
        self._wall = 0.0
        self._wall_only = False

    async def now(self) -> float:
        loop = asyncio.get_running_loop()
        if self._wall_only:
            return loop.time()
        try:
            sim = float((await self.world.do_command({"command": "status"}))["sim_time"])
        except Exception:  # noqa: BLE001 - a world without sim time: fall back to the wall clock for good
            self._wall_only = True
            return loop.time()
        wall = loop.time()
        if self._sim is None or sim < self._sim:          # first reading, or the world was reset
            self._sim, self._wall = sim, wall
        elif wall - self._wall >= 0.3:
            self.speed = min(max((sim - self._sim) / (wall - self._wall), 0.05), 2.0)
            self._sim, self._wall = sim, wall
        return sim

    async def sleep(self, seconds: float) -> None:
        if seconds <= 0:
            return
        loop = asyncio.get_running_loop()
        if seconds < 0.25:                                 # short: stretch by the measured speed
            if loop.time() - self._wall > 1.0:
                await self.now()
            await asyncio.sleep(seconds / self.speed)
            return
        end = await self.now() + seconds
        give_up = loop.time() + seconds * 40 + 5           # a paused world must not hang a run for ever
        while loop.time() < give_up:
            left = end - await self.now()
            if left <= 0:
                return
            await asyncio.sleep(min(max(left / self.speed, 0.02), 0.3))


class Props:
    """The cafe's movable bodies, through the world's prop commands."""

    def __init__(self, world: GenericComponent):
        self.world = world

    async def get(self, body: str) -> Tuple[List[float], List[float]]:
        pose = (await self.world.do_command({"command": "get_prop_pose", "prop": f"{SCENE}/{body}"}))["pose"]
        return [float(v) for v in pose["position"]], [float(v) for v in pose["orientation_wxyz"]]

    async def set(self, body: str, position: Sequence[float], quat: Sequence[float] = UPRIGHT) -> None:
        await self.world.do_command({
            "command": "set_prop_pose", "prop": f"{SCENE}/{body}",
            "position": [float(v) for v in position], "orientation_wxyz": [float(v) for v in quat],
        })

    # ------------------------------------------------------------- seat lights
    async def set_seat(self, table: str, seat: str, state: str) -> None:
        x, y = L.seat_center(table, seat)
        if state == EMPTY:
            await self.set(L.puck_name(table, seat), [x, y, L.PUCK_T / 2 + 0.003])
        else:
            await self.set(L.puck_name(table, seat), [x, y, L.SEAT_Z + L.PUCK_T / 2 + 0.003],
                           UPRIGHT if state == WAITING else FLIPPED)

    async def seat_state(self, table: str, seat: str) -> str:
        """Ground truth, from where the seat's light is."""
        pos, quat = await self.get(L.puck_name(table, seat))
        if pos[2] < L.SEAT_Z / 2:
            return EMPTY
        return WAITING if tilt_deg(quat) < 90 else DONE

    # ------------------------------------------------------------------ cups
    async def load_cup(self, robot: str, cup: int, slot: int) -> None:
        """The kitchen puts a full cup in a slot of the robot's tray."""
        tray_pos, tray_quat = await self.get(L.tray_name(robot))
        x, y = L.slot_world((tray_pos[0], tray_pos[1]), yaw_deg(tray_quat), slot)
        z = tray_pos[2] + L.TRAY_T + 0.002
        await self.set(L.cup_name(robot, cup), [x, y, z])
        for k, (bx, by, bz) in enumerate(L.ball_offsets()):
            await self.set(L.ball_name(robot, cup, k), [x + bx, y + by, z + bz])

    async def up(self, body: str) -> Tuple[float, float, float]:
        """A body's own +Z axis in the world: straight up, (0, 0, 1), when it is level."""
        _, (w, x, y, z) = await self.get(body)
        return 2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)

    async def cup_report(self, robot: str, cup: int) -> Dict[str, object]:
        """Where a cup is, whether it stands, and how many boba are still in it."""
        pos, quat = await self.get(L.cup_name(robot, cup))
        inside = 0
        for k in range(L.BALLS_PER_CUP):
            ball, _ = await self.get(L.ball_name(robot, cup, k))
            radial = math.hypot(ball[0] - pos[0], ball[1] - pos[1])
            if radial < L.CUP_R and -0.005 < ball[2] - pos[2] < L.CUP_H + 0.01:
                inside += 1
        return {"position": pos, "tilt_deg": round(tilt_deg(quat), 1), "boba": inside,
                "upright": tilt_deg(quat) < 12.0}


class Overhead:
    """Reads every seat's light from the overhead camera: a pinhole projection of
    each seat into the image, then the colour of the patch found there."""

    def __init__(self, camera: Camera):
        self.camera = camera
        cam = L.OVERHEAD
        self.focal = (cam.height / 2) / math.tan(math.radians(cam.fov_deg) / 2)

    def pixel(self, x: float, y: float, z: float) -> Tuple[int, int]:
        cam = L.OVERHEAD
        depth = cam.position[2] - z
        # the camera looks straight down with north at the top of the image and east on the right
        u = cam.width / 2 + self.focal * (x - cam.position[0]) / depth
        v = cam.height / 2 - self.focal * (y - cam.position[1]) / depth
        return int(round(u)), int(round(v))

    async def image(self) -> np.ndarray:
        images, _ = await self.camera.get_images()
        color = next((i for i in images if "depth" not in (i.name or "")), images[0])
        return np.asarray(Image.open(io.BytesIO(color.data)).convert("RGB"), dtype=float)

    @staticmethod
    def classify(patch: np.ndarray) -> Tuple[str, int, int]:
        """A seat's state from the pixels around it: how many glow green, how many glow amber.

        A seat light is far brighter than anything else near a seat (a chair back can hide part
        of it from the camera, and its trim is a dim green), so only bright, clearly coloured
        pixels count.
        """
        r, g, b = patch[..., 0], patch[..., 1], patch[..., 2]
        green = int(((g > 190) & (g > 1.5 * r) & (g > 1.8 * b)).sum())
        amber = int(((r > 190) & (r > 1.5 * g) & (r > 1.8 * b)).sum())
        need = patch.shape[0] * patch.shape[1] // 4
        if max(green, amber) < need:
            return EMPTY, green, amber
        return (WAITING if green >= amber else DONE), green, amber

    async def seats(self) -> Dict[str, Dict[str, object]]:
        img = await self.image()
        h, w, _ = img.shape
        half = 8
        out = {}
        for table, seat in L.ALL_SEATS:
            x, y = L.seat_center(table, seat)
            u, v = self.pixel(x, y, L.SEAT_Z + L.PUCK_T)
            u, v = min(max(u, half), w - half - 1), min(max(v, half), h - half - 1)
            state, green, amber = self.classify(img[v - half:v + half + 1, u - half:u + half + 1])
            out[L.seat_name(table, seat)] = {"state": state, "green_px": green, "amber_px": amber, "pixel": [u, v]}
        return out

    async def tables(self) -> Dict[str, Dict[str, List[str]]]:
        """{table: {"waiting": [seats], "done": [seats]}} for every table with a light on."""
        seats = await self.seats()
        out: Dict[str, Dict[str, List[str]]] = {}
        for table, seat in L.ALL_SEATS:
            state = seats[L.seat_name(table, seat)]["state"]
            if state != EMPTY:
                out.setdefault(table, {WAITING: [], DONE: []})[state].append(seat)
        return out


def seat_slot(table: str, seat: str) -> int:
    """Which tray slot carries the drink for `seat`: 0 is on the robot's left, 1 on its right, 2 the far one."""
    if seat == "far":
        return 2
    on_right = (seat == "north") == (L.side_sign(L.table_robot(table)) < 0)
    return 1 if on_right else 0


def slot_side(slot: int) -> str:
    """The arm that handles a slot."""
    return "right" if slot == 1 else "left"
