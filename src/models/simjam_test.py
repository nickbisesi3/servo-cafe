"""The simjam-test service for Servo Cafe: reset the cafe, run one drinks service, report the result.

Judges and the Sim Jam check script send this service three DoCommands:

    {"command": "reset"}   -> {"reset": true}
    {"command": "run"}     -> {"passed": true, "summary": "<one line>", "metrics": {...}}
    {"command": "status"}  -> the last run's result (or the live phase while a run is going)

One run, for each TIAGo++ waiter:

1. Guests sit down at one of its four tables: one to three seats light up green.
2. The overhead camera reads the seat lights. That reading, not the ground truth,
   is the order.
3. The kitchen puts that many cups of boba on the waiter's tray.
4. The waiter lifts the tray with both arms, carries it down the track and sets it
   on the table, then hands a cup to the coaster in front of each lit seat.
5. The guests drink for 3 seconds each, then their seats turn amber. The camera
   sees that, and the waiter collects the cups and takes the tray to the dish return.

It passes when every guest got exactly one upright, full cup, no boba left a cup,
the tray stayed level, and everything ended up at the dish return in time.

Extra commands: look, see, seat, block, unblock, layout (see README).
"""

import asyncio
import functools
import math
import random
import time
from typing import ClassVar, Dict, List, Mapping, Optional, Sequence, Tuple

from typing_extensions import Self
from viam.components.arm import Arm
from viam.components.base import Base
from viam.components.camera import Camera
from viam.components.generic import Generic as GenericComponent
from viam.components.gripper import Gripper
from viam.logging import getLogger
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.resource.types import Model, ModelFamily
from viam.services.generic import Generic
from viam.utils import ValueTypes, struct_to_dict

from servo_cafe import layout as L
from servo_cafe.cafe import DONE, EMPTY, WAITING, Overhead, Props, SimClock, seat_slot, slot_side, tilt_deg, yaw_deg
from servo_cafe.robot import Waiter

LOGGER = getLogger(__name__)

SECONDS_PER_GUEST = 3.0
# drive speed (mm/s), spin speed (deg/s), cup path step (m): careful, and rushed
SPEEDS = {False: (230, 40, 0.008), True: (381, 90, 0.03)}
MAX_TRAY_TILT_DEG = 8.0
TRAY_RETURN_TOL_M = 0.06


def part_names(robot: str) -> Dict[str, str]:
    return {
        "base": f"tiago-{robot}-base", "torso": f"torso-{robot}",
        "left_arm": f"left-arm-{robot}", "right_arm": f"right-arm-{robot}",
        "left_gripper": f"left-gripper-{robot}", "right_gripper": f"right-gripper-{robot}",
        "head": f"head-{robot}", "head_cam": f"head-cam-{robot}",
    }


def read_config(config: ComponentConfig) -> Tuple[str, str, List[str]]:
    attrs = struct_to_dict(config.attributes)
    world = str(attrs.get("world", "sim-world"))
    camera = str(attrs.get("overhead_camera", "overhead-cam"))
    robots = [str(r) for r in (attrs.get("robots") or L.ROBOTS)]
    return world, camera, robots


class SimJamTest(Generic, EasyResource):
    # The middle part is the module's name; it matches meta.json and the machine configs.
    MODEL: ClassVar[Model] = Model(ModelFamily("hackathons", "servo-cafe"), "simjam-test")

    world: GenericComponent
    props: Props
    overhead: Overhead
    waiters: Dict[str, Waiter]
    last_result: Optional[dict] = None
    running: Optional[asyncio.Task] = None
    phase: Dict[str, str]
    dirty: bool = True

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        resource = super().new(config, dependencies)
        resource.reconfigure(config, dependencies)
        return resource

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> Tuple[Sequence[str], Sequence[str]]:
        world, camera, robots = read_config(config)
        for r in robots:
            if r not in L.ROBOTS:
                raise ValueError(f"robots must be from {list(L.ROBOTS)}, got {r!r}")
        deps = [world, camera]
        for r in robots:
            deps += list(part_names(r).values())
        return deps, []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> None:
        world, camera, robots = read_config(config)
        attrs = struct_to_dict(config.attributes)
        self.seconds_per_guest = float(attrs.get("seconds_per_guest", SECONDS_PER_GUEST))
        self.time_limit_s = float(attrs.get("time_limit_s", 420))
        self.world = dependencies[GenericComponent.get_resource_name(world)]
        self.props = Props(self.world)
        self.clock = SimClock(self.world)
        self.overhead = Overhead(dependencies[Camera.get_resource_name(camera)])
        self.waiters = {}
        for r in robots:
            n = part_names(r)
            self.waiters[r] = Waiter(
                r,
                dependencies[Base.get_resource_name(n["base"])],
                dependencies[Arm.get_resource_name(n["torso"])],
                {"left": dependencies[Arm.get_resource_name(n["left_arm"])],
                 "right": dependencies[Arm.get_resource_name(n["right_arm"])]},
                {"left": dependencies[Gripper.get_resource_name(n["left_gripper"])],
                 "right": dependencies[Gripper.get_resource_name(n["right_gripper"])]},
                LOGGER,
                head=dependencies[Arm.get_resource_name(n["head"])],
                head_cam=dependencies[Camera.get_resource_name(n["head_cam"])],
                clock=self.clock,
            )
        self.phase = {}
        self.dirty = True

    # ------------------------------------------------------------------ reset
    async def reset(self) -> dict:
        """Stop anything in flight and put the cafe back: robots at the pass, trays and cups in the
        kitchen, every seat empty."""
        if self.running and not self.running.done() and self.running is not asyncio.current_task():
            self.running.cancel()
            try:
                await self.running
            except (asyncio.CancelledError, Exception):  # noqa: BLE001
                pass
        for w in self.waiters.values():
            await w.stop()
        await self.world.do_command({"command": "reset"})
        await self.clock.sleep(1.0)
        for w in self.waiters.values():
            await w.grip(["left", "right"], close=False, wait=0.0)
        await self.clock.sleep(1.0)
        self.phase = {}
        self.dirty = False
        return {"reset": True}

    # -------------------------------------------------------------------- run
    def _note(self, robot: str, text: str) -> None:
        self.phase[robot] = text
        LOGGER.info(f"waiter {robot}: {text}")

    async def _watch_tray(self, robot: str, record: dict) -> None:
        """While a tray is carried: remember the most it tilted."""
        try:
            while True:
                _, quat = await self.props.get(L.tray_name(robot))
                record["max_tray_tilt_deg"] = max(record.get("max_tray_tilt_deg", 0.0), tilt_deg(quat))
                await asyncio.sleep(0.25)
        except asyncio.CancelledError:
            pass

    async def _carry(self, robot: str, target, record: dict, speed: float, spin: float) -> None:
        w = self.waiters[robot]
        watch = asyncio.create_task(self._watch_tray(robot, record))
        try:
            await w.drive_to(target, speed, spin)
            await w.set_down_tray(min(speed, 120))
        finally:
            watch.cancel()

    async def _base_xy(self, w: Waiter, world_xy: Tuple[float, float]) -> Tuple[float, float]:
        return L.world_to_base(await w.true_pose(), *world_xy)

    async def _kitchen_snapshot(self, robot: str) -> Dict[str, tuple]:
        """Where the kitchen keeps this waiter's tray, cups and boba at the start of a run."""
        names = [L.tray_name(robot)]
        for cup in range(L.CUPS_PER_ROBOT):
            names.append(L.cup_name(robot, cup))
            names += [L.ball_name(robot, cup, k) for k in range(L.BALLS_PER_CUP)]
        return {name: await self.props.get(name) for name in names}

    async def _restock(self, robot: str, home: Dict[str, tuple]) -> None:
        """Between tables the kitchen washes up: cups and boba back on the shelf, the tray back on
        the pass. The waiter has let go of the tray at the dish return and backed away from it."""
        tray = L.tray_name(robot)
        for name, (pos, quat) in home.items():
            if name != tray:
                await self.props.set(name, pos, quat)
        await self.props.set(tray, *home[tray])
        await self.clock.sleep(1.0)

    @staticmethod
    def _unserved(robot: str, truth: dict, order: Optional[dict], why: str) -> dict:
        return {"robot": robot, "table": truth["table"], "guests": sorted(truth["seats"]),
                "seen_table": order and order["table"], "seen_guests": sorted(order["seats"]) if order else [],
                "delivered": {}, "error": why, "max_tray_tilt_deg": 0.0, "final": {}}

    async def _full_service(self, robot: str, truths: List[dict], orders: List[Optional[dict]], rush: bool,
                            debug: bool = False) -> List[dict]:
        """The full house: set every table on this waiter's side, then clear every table.

        Setting: the kitchen loads a tray for one table, the waiter serves it and brings the empty
        tray back to the pass for the next. The cups stay with the guests, who start drinking.
        Clearing: the waiter takes the tray to each table in turn, collects the cups and carries
        them to the dish return, where the kitchen takes them off the tray for the next table.
        """
        w = self.waiters[robot]
        drive, spin, cup_step = SPEEDS[rush]
        recs = [{"robot": robot, "table": t["table"], "guests": sorted(t["seats"]),
                 "seen_table": o and o["table"], "seen_guests": sorted(o["seats"]) if o else [],
                 "delivered": {}, "error": None, "max_tray_tilt_deg": 0.0, "final": {}}
                for t, o in zip(truths, orders)]
        pass_dock = L.dock_pose(robot, L.PICKUP_Y, False, advanced=False)
        return_dock = L.dock_pose(robot, L.RETURN_Y, False, advanced=False)
        plans: List[tuple] = []
        finishing: List[asyncio.Task] = []
        next_cup, n, stage = 0, 0, "setting"

        async def guests_finish(truth: dict) -> None:
            await self.clock.sleep(self.seconds_per_guest * len(truth["seats"]))
            for s in truth["seats"]:
                await self.props.set_seat(truth["table"], s, DONE)

        async def take_tray(to, rec: dict) -> None:
            await w.ready_arms()
            await w.pick_up_tray(min(drive, 120))
            await self._carry(robot, to, rec, drive, spin)

        try:
            home = await self._kitchen_snapshot(robot)
            await w.prepare()
            w.tray_up = functools.partial(self.props.up, L.tray_name(robot))     # the tray's tilt sensor
            await w.look_ahead()

            for n, (truth, order, rec) in enumerate(zip(truths, orders, recs)):
                if not order:
                    raise RuntimeError(f"the overhead camera saw no waiting guests at table {truth['table']}")
                table, seats = order["table"], order["seats"]
                slots = sorted(seat_slot(table, s) for s in seats)
                seat_of = {seat_slot(table, s): s for s in seats}
                cup_of = {slot: next_cup + i for i, slot in enumerate(slots)}
                next_cup += len(slots)
                plans.append((table, slots, seat_of, cup_of))
                rec["cups"] = len(slots)

                self._note(robot, f"kitchen loads {len(slots)} cup(s) for table {table}")
                for slot in slots:
                    await self.props.load_cup(robot, cup_of[slot], slot)
                await self.clock.sleep(1.0)
                self._note(robot, f"carrying the tray to table {table}")
                await take_tray(L.dock_pose(robot, L.table_y(table), True, advanced=False), rec)
                await w.release_and_ready()
                for slot in slots:
                    seat = seat_of[slot]
                    self._note(robot, f"serving the {seat} seat at {table}")
                    cup_pos, _ = await self.props.get(L.cup_name(robot, cup_of[slot]))
                    held = await w.move_cup(
                        slot_side(slot),
                        await self._base_xy(w, (cup_pos[0], cup_pos[1])), L.SURFACE_Z + L.TRAY_T,
                        await self._base_xy(w, L.coaster_center(table, seat)), L.coaster_z(seat), cup_step,
                        probe=self._cup_probe(robot, cup_of[slot], seat, rec, debug))
                    if not held:
                        LOGGER.warning(f"waiter {robot}: no firm hold on the cup for the {seat} seat at {table}")
                await self.clock.sleep(1.5)     # let the drinks settle before judging them
                rec["delivered"] = await self._delivery_report(robot, truth, list(cup_of.values()))
                rec["served_at"] = await self.clock.now()
                finishing.append(asyncio.create_task(guests_finish(truth)))

                self._note(robot, "taking the empty tray back to the pass")
                await w.regrip_ready()
                await w.pick_up_tray(min(drive, 120))
                await self._carry(robot, pass_dock, rec, drive, spin)
                await w.advance(-L.DOCK_ADVANCE)

            stage = "clearing"
            for n, (truth, order, rec) in enumerate(zip(truths, orders, recs)):
                table, slots, seat_of, cup_of = plans[n]
                deadline = await self.clock.now() + self.seconds_per_guest * 3 + 30
                while True:     # the guests' lights turn amber when they have finished
                    seen = (await self.overhead.tables()).get(table, {})
                    if set(seen.get(DONE, [])) >= set(order["seats"]):
                        break
                    if await self.clock.now() > deadline:
                        raise RuntimeError(f"table {table} never signalled it was finished")
                    await self.clock.sleep(1.0)
                self._note(robot, f"taking the tray to clear table {table}")
                await take_tray(L.dock_pose(robot, L.table_y(table), True, advanced=False), rec)
                await w.release_and_ready()
                for slot in reversed(slots):
                    seat = seat_of[slot]
                    self._note(robot, f"clearing the {seat} seat at {table}")
                    cup_pos, _ = await self.props.get(L.cup_name(robot, cup_of[slot]))
                    tray_pos, tray_quat = await self.props.get(L.tray_name(robot))
                    slot_xy = L.slot_world((tray_pos[0], tray_pos[1]), yaw_deg(tray_quat), slot)
                    await w.move_cup(
                        slot_side(slot),
                        await self._base_xy(w, (cup_pos[0], cup_pos[1])), L.coaster_z(seat),
                        await self._base_xy(w, slot_xy), L.SURFACE_Z + L.TRAY_T, cup_step,
                        probe=self._cup_probe(robot, cup_of[slot], seat, rec, debug))
                for s in truth["seats"]:
                    await self.props.set_seat(truth["table"], s, EMPTY)
                self._note(robot, f"taking table {table}'s cups to the dish return")
                await w.regrip_ready()
                await w.pick_up_tray(min(drive, 120))
                await self._carry(robot, return_dock, rec, drive, spin)
                await w.advance(-L.DOCK_ADVANCE)
                rec["final"] = await self._final_report(robot, list(cup_of.values()))
                if n < len(recs) - 1:       # the kitchen takes the dirty cups off the tray
                    for cup in cup_of.values():
                        for name in [L.cup_name(robot, cup)] + [L.ball_name(robot, cup, k) for k in range(L.BALLS_PER_CUP)]:
                            await self.props.set(name, *home[name])
                    await self.clock.sleep(0.5)
            self._note(robot, "done")
        except asyncio.CancelledError:
            raise
        except Exception as e:  # noqa: BLE001 - a failed service is a result, not a crash
            LOGGER.exception(f"waiter {robot} failed while {stage} table {recs[n]['table']}")
            recs[n]["error"] = f"{type(e).__name__}: {e}"
            for rec in recs:
                if rec is not recs[n] and not rec["final"]:
                    rec["error"] = rec["error"] or f"the waiter stopped while {stage} table {recs[n]['table']}"
            self._note(robot, f"failed: {e}")
            await w.stop()
        finally:
            for task in finishing:
                if not task.done():
                    task.cancel()
        for rec in recs:
            rec["waited_for_aisle_s"] = round(w.waited_s, 1)
            rec["tray_balanced"] = list(w.balanced)
        return recs

    async def _serve(self, robot: str, truth: dict, order: Optional[dict], rush: bool, block_s: float = 0.0,
                     debug: bool = False) -> dict:
        """One waiter's whole service. Returns what it did and measured."""
        w = self.waiters[robot]
        rec: dict = {"robot": robot, "table": truth["table"], "guests": sorted(truth["seats"]),
                     "seen_table": order and order["table"], "seen_guests": sorted(order["seats"]) if order else [],
                     "delivered": {}, "error": None, "max_tray_tilt_deg": 0.0}
        drive, spin, cup_step = SPEEDS[rush]
        clearing: Optional[asyncio.Task] = None
        try:
            if not order:
                raise RuntimeError("the overhead camera saw no waiting guests on this side")
            table, seats = order["table"], order["seats"]
            slots = sorted(seat_slot(table, s) for s in seats)
            seat_of = {seat_slot(table, s): s for s in seats}
            cup_of = {slot: i for i, slot in enumerate(slots)}
            rec["cups"] = len(slots)

            self._note(robot, f"kitchen loads {len(slots)} cup(s) for table {table}")
            for slot in slots:
                await self.props.load_cup(robot, cup_of[slot], slot)
            await self.clock.sleep(1.0)

            self._note(robot, "picking up the tray")
            await w.prepare()
            w.tray_up = functools.partial(self.props.up, L.tray_name(robot))     # the tray's tilt sensor
            await w.look_ahead()
            await w.ready_arms()
            await w.pick_up_tray(min(drive, 120))
            seen_blocked = asyncio.Event()

            def blocked(seen: float) -> None:
                self._note(robot, f"aisle blocked {seen:.1f} m ahead: waiting")
                seen_blocked.set()
            w.on_blocked = blocked
            if block_s:
                blocked_at = self._block_spot(robot, table)
                if blocked_at is not None:
                    rec["aisle_blocked_at_y"] = round(blocked_at, 2)
                    await self.props.set(L.cone_name(robot), [L.leg_x(robot), blocked_at, 0.003])

                    async def clear_later():
                        # someone moves the cone `block_s` seconds after the waiter stops for it
                        try:
                            await asyncio.wait_for(seen_blocked.wait(), 240)
                            await self.clock.sleep(block_s)
                        except asyncio.TimeoutError:
                            pass        # the waiter never stopped for it: take it away anyway
                        finally:
                            await self._park_cone(robot)
                    clearing = asyncio.create_task(clear_later())

            self._note(robot, f"carrying the tray to table {table}")
            await self._carry(robot, L.dock_pose(robot, L.table_y(table), True, advanced=False), rec, drive, spin)
            await w.release_and_ready()

            for slot in slots:
                seat = seat_of[slot]
                self._note(robot, f"serving the {seat} seat")
                cup_pos, _ = await self.props.get(L.cup_name(robot, cup_of[slot]))
                held = await w.move_cup(
                    slot_side(slot),
                    await self._base_xy(w, (cup_pos[0], cup_pos[1])), L.SURFACE_Z + L.TRAY_T,
                    await self._base_xy(w, L.coaster_center(table, seat)), L.coaster_z(seat), cup_step,
                    probe=self._cup_probe(robot, cup_of[slot], seat, rec, debug))
                if not held:
                    LOGGER.warning(f"waiter {robot}: no firm hold on the cup for the {seat} seat")
            await self.clock.sleep(1.5)     # let the drinks settle before judging them
            rec["delivered"] = await self._delivery_report(robot, truth, len(slots))
            rec["served_at"] = await self.clock.now()

            # the guests drink: 3 s each, then their lights turn amber
            self._note(robot, f"guests at {truth['table']} are drinking")
            async def guests_finish():
                await self.clock.sleep(self.seconds_per_guest * len(truth["seats"]))
                for s in truth["seats"]:
                    await self.props.set_seat(truth["table"], s, DONE)
            finishing = asyncio.create_task(guests_finish())
            deadline = await self.clock.now() + self.seconds_per_guest * 3 + 20
            while True:
                seen = (await self.overhead.tables()).get(table, {})
                if set(seen.get(DONE, [])) >= set(seats):
                    break
                if await self.clock.now() > deadline:
                    raise RuntimeError(f"table {table} never signalled it was finished")
                await self.clock.sleep(1.0)
            await finishing
            rec["dwell_s"] = round(await self.clock.now() - rec["served_at"], 1)

            for slot in reversed(slots):
                seat = seat_of[slot]
                self._note(robot, f"clearing the {seat} seat")
                cup_pos, _ = await self.props.get(L.cup_name(robot, cup_of[slot]))
                tray_pos, tray_quat = await self.props.get(L.tray_name(robot))
                slot_xy = L.slot_world((tray_pos[0], tray_pos[1]), yaw_deg(tray_quat), slot)
                await w.move_cup(
                    slot_side(slot),
                    await self._base_xy(w, (cup_pos[0], cup_pos[1])), L.coaster_z(seat),
                    await self._base_xy(w, slot_xy), L.SURFACE_Z + L.TRAY_T, cup_step,
                    probe=self._cup_probe(robot, cup_of[slot], seat, rec, debug))
            for s in truth["seats"]:
                await self.props.set_seat(truth["table"], s, EMPTY)

            self._note(robot, "taking the tray to the dish return")
            await w.regrip_ready()
            await w.pick_up_tray(min(drive, 120))
            await self._carry(robot, L.dock_pose(robot, L.RETURN_Y, False, advanced=False), rec, drive, spin)
            await w.advance(-L.DOCK_ADVANCE)
            self._note(robot, "done")
        except asyncio.CancelledError:
            raise
        except Exception as e:  # noqa: BLE001 - a failed service is a result, not a crash
            LOGGER.exception(f"waiter {robot} failed")
            rec["error"] = f"{type(e).__name__}: {e}"
            self._note(robot, f"failed: {e}")
            await w.stop()
        finally:
            w.on_blocked = None
            if clearing is not None and not clearing.done():
                clearing.cancel()       # its own finally puts the cone away
        rec["waited_for_aisle_s"] = round(w.waited_s, 1)
        rec["tray_balanced"] = list(w.balanced)
        rec["final"] = await self._final_report(robot, rec.get("cups", 0))
        return rec

    def _cup_probe(self, robot: str, cup: int, seat: str, rec: dict, debug: bool):
        """Called after each stage of a hand-over: remembers the most the held cup leaned, and with
        "debug": true logs where the cup is and how it leans."""
        w = self.waiters[robot]

        async def probe(stage: str) -> None:
            pos, quat = await self.props.get(L.cup_name(robot, cup))
            if stage.split(" ")[0] in ("gripped", "lifted", "carried", "lowered"):
                rec["max_cup_tilt_deg"] = round(max(rec.get("max_cup_tilt_deg", 0.0), tilt_deg(quat)), 1)
            if debug:
                tray, _ = await self.props.get(L.tray_name(robot))
                cx, cy = await self._base_xy(w, (pos[0], pos[1]))
                tx, ty = await self._base_xy(w, (tray[0], tray[1]))
                LOGGER.info(f"waiter {robot} {seat} cup, {stage}: z {pos[2] * 1000:.0f} mm, tilt {tilt_deg(quat):.1f} deg, "
                            f"cup at ({cx:.3f}, {cy:.3f}), tray at ({tx:.3f}, {ty:.3f}) in the base frame")
        return probe

    def _block_spot(self, robot: str, table: str) -> Optional[float]:
        """Where on the leg to stand the cone so the waiter meets it on the way to `table`:
        far enough from the pass to be seen past the tray, and short of the table."""
        start, goal = L.PICKUP_Y, L.table_y(table)
        if abs(goal - start) < 3.6:
            return None
        return start + math.copysign(3.0, goal - start)

    async def _park_cone(self, robot: str) -> None:
        x, y = L.cone_park(robot)
        await self.props.set(L.cone_name(robot), [x, y, 0.003])

    async def _delivery_report(self, robot: str, truth: dict, cups) -> dict:
        """Right after serving: which seats have an upright, full cup on their coaster.
        `cups` is how many cups were loaded (cups 0..n-1), or the cup numbers themselves."""
        reports = [await self.props.cup_report(robot, i) for i in (range(cups) if isinstance(cups, int) else cups)]
        out = {}
        for seat in L.SEATS:
            cx, cy = L.coaster_center(truth["table"], seat)
            here = [r for r in reports
                    if math.hypot(r["position"][0] - cx, r["position"][1] - cy) < L.COASTER_R
                    and abs(r["position"][2] - L.coaster_z(seat)) < 0.02]
            out[seat] = {"cups": len(here),
                         "ok": len(here) == 1 and here[0]["upright"] and here[0]["boba"] == L.BALLS_PER_CUP}
            if here:
                out[seat].update(tilt_deg=here[0]["tilt_deg"], boba=here[0]["boba"])
        return out

    async def _final_report(self, robot: str, cups) -> dict:
        tray_pos, tray_quat = await self.props.get(L.tray_name(robot))
        rx, ry = L.tray_at_return(robot)
        reports = [await self.props.cup_report(robot, i) for i in (range(cups) if isinstance(cups, int) else cups)]
        on_tray = [r for r in reports
                   if math.hypot(r["position"][0] - tray_pos[0], r["position"][1] - tray_pos[1]) < L.TRAY_R
                   and r["upright"]]
        return {
            "tray_off_target_m": round(math.hypot(tray_pos[0] - rx, tray_pos[1] - ry), 3),
            "tray_tilt_deg": round(tilt_deg(tray_quat), 1),
            "cups_on_tray": len(on_tray),
            "boba_spilled": sum(L.BALLS_PER_CUP - r["boba"] for r in reports),
        }

    def _grade(self, rec: dict) -> Tuple[Dict[str, bool], List[str]]:
        truth_seats = set(rec["guests"])
        final = rec.get("final", {})
        delivered = rec.get("delivered", {})
        checks = {
            "order_read_correctly": rec["seen_table"] == rec["table"] and set(rec["seen_guests"]) == truth_seats,
            "every_guest_served": bool(delivered) and all(delivered[s]["ok"] for s in truth_seats),
            "no_drink_at_an_empty_seat": bool(delivered) and all(
                delivered[s]["cups"] == 0 for s in L.SEATS if s not in truth_seats),
            "no_boba_spilled": bool(final) and final["boba_spilled"] == 0,
            "tray_stayed_level": rec["max_tray_tilt_deg"] <= MAX_TRAY_TILT_DEG,
            "table_cleared_to_dish_return": bool(final) and rec.get("error") is None
            and final["tray_off_target_m"] <= TRAY_RETURN_TOL_M and final["cups_on_tray"] == rec.get("cups", -1),
        }
        problems = [name.replace("_", " ") for name, ok in checks.items() if not ok]
        if rec.get("error"):
            problems.insert(0, rec["error"])
        return checks, problems

    async def run_task(self, command: Mapping[str, ValueTypes]) -> dict:
        seed = int(command.get("seed", random.randrange(1_000_000)))
        rng = random.Random(seed)
        rush = bool(command.get("rush", False))
        block_s = min(max(float(command.get("block_s", 0) or 0), 0.0), 30.0)
        debug = bool(command.get("debug", False))
        robots = [str(r) for r in (command.get("robots") or self.waiters.keys())]
        # "tables": "all", or a list of table names: the full house (set every table, then clear every table)
        table_list = command.get("tables") if isinstance(command.get("tables"), (list, tuple)) else None
        all_tables = command.get("tables") == "all" or bool(command.get("all_tables", False)) or table_list is not None
        want_tables = {} if all_tables else dict(command.get("tables") or {})
        want_guests = command.get("guests") or {}
        await self.reset()      # every run starts from the same cafe, whatever happened before
        self.dirty = True

        # guests arrive: at one table on each waiter's side, or with "tables": "all" at every table
        jobs: Dict[str, List[dict]] = {}
        for r in robots:
            if r not in self.waiters:
                raise ValueError(f"no waiter {r!r}: this service is configured with {list(self.waiters)}")
            if all_tables:
                tables = [t for t in L.table_names(r) if table_list is None or t in table_list]
            else:
                tables = [str(want_tables.get(r) or rng.choice(L.table_names(r)))]
                if tables[0] not in L.table_names(r):
                    raise ValueError(f"waiter {r} serves tables {L.table_names(r)}, not {tables[0]!r}")
            jobs[r] = []
            for table in tables:
                g = want_guests if isinstance(want_guests, (int, float)) else (want_guests.get(table) or want_guests.get(r))
                if isinstance(g, (list, tuple)):
                    seats = [str(s) for s in g]
                else:
                    seats = rng.sample(L.SEATS, int(g) if g else rng.randint(1, len(L.SEATS)))
                for s in seats:
                    if s not in L.SEATS:
                        raise ValueError(f"seats are {list(L.SEATS)}, not {s!r}")
                jobs[r].append({"table": table, "seats": seats})
            while sum(len(j["seats"]) for j in jobs[r]) > L.CUPS_PER_ROBOT:     # the kitchen has this many cups a side
                max(jobs[r], key=lambda j: len(j["seats"]))["seats"].pop()
            for job in jobs[r]:
                self._note(r, f"{len(job['seats'])} guest(s) sit down at table {job['table']}")
                for s in job["seats"]:
                    await self.props.set_seat(job["table"], s, WAITING)
        await self.clock.sleep(1.5)

        # the overhead camera takes the orders
        seen = await self.overhead.tables()
        orders: Dict[str, Optional[dict]] = {}
        for r in robots:
            if all_tables:
                for job in jobs[r]:
                    waiting = seen.get(job["table"], {}).get(WAITING)
                    orders[job["table"]] = {"table": job["table"], "seats": waiting} if waiting else None
            else:
                mine = [(t, v[WAITING]) for t, v in seen.items() if L.table_robot(t) == r and v[WAITING]]
                orders[jobs[r][0]["table"]] = {"table": mine[0][0], "seats": mine[0][1]} if mine else None

        async def rounds(r: str) -> List[dict]:
            """One waiter's tables, one tray at a time, north to south."""
            home = await self._kitchen_snapshot(r) if len(jobs[r]) > 1 else None
            done: List[dict] = []
            for n, truth in enumerate(jobs[r]):
                rec = None
                if n:
                    try:    # the kitchen washes up and sets the tray out again; the waiter goes back to the pass
                        self._note(r, "back to the pass for the next tray")
                        await self._restock(r, home)
                        drive, spin = SPEEDS[rush][:2]
                        await self.waiters[r].drive_to(L.dock_pose(r, L.PICKUP_Y, False, advanced=False), drive, spin)
                    except Exception as e:  # noqa: BLE001 - a failed service is a result, not a crash
                        LOGGER.exception(f"waiter {r} failed on its way back to the pass")
                        await self.waiters[r].stop()
                        rec = self._unserved(r, truth, orders[truth["table"]], f"{type(e).__name__}: {e}")
                if rec is None:
                    rec = await self._serve(r, truth, orders[truth["table"]], rush, block_s, debug)
                done.append(rec)
                if rec["error"]:
                    done += [self._unserved(r, t, orders[t["table"]], "the waiter stopped before this table")
                             for t in jobs[r][n + 1:]]
                    break
            return done

        start, wall_start = await self.clock.now(), time.monotonic()
        if all_tables:
            services = [self._full_service(r, jobs[r], [orders[j["table"]] for j in jobs[r]], rush, debug)
                        for r in robots if jobs[r]]
        else:
            services = [rounds(r) for r in robots]
        recs = [rec for per_robot in await asyncio.gather(*services) for rec in per_robot]
        elapsed = await self.clock.now() - start        # simulation seconds
        sim_speed = elapsed / max(time.monotonic() - wall_start, 1e-6)
        time_limit = self.time_limit_s * max(len(j) for j in jobs.values()) * (2 if all_tables else 1)

        checks_all, lines, ok = {}, [], True
        for rec in recs:
            checks, problems = self._grade(rec)
            mine = checks_all.setdefault(rec["robot"], {})
            for name, good in checks.items():
                mine[name] = mine.get(name, True) and good
            served = sum(1 for s in rec["guests"] if rec.get("delivered", {}).get(s, {}).get("ok"))
            lines.append(f"waiter {rec['robot']} served {served}/{len(rec['guests'])} at table {rec['table']}"
                         + (f" ({'; '.join(problems)})" if problems else ""))
            ok = ok and not problems
        in_time = elapsed <= time_limit
        if not in_time:
            lines.append(f"took {elapsed:.0f} s, over the {time_limit:.0f} s limit")
        passed = ok and in_time
        metrics = {
            "seed": seed,
            "rush": rush,
            "tables_served": len([rec for rec in recs if not rec.get("error")]),
            "tables_total": len(recs),
            "service_time_s": round(elapsed, 1),
            "sim_speed": round(sim_speed, 2),
            "guests_served": sum(1 for rec in recs for s in rec["guests"] if rec.get("delivered", {}).get(s, {}).get("ok")),
            "guests_total": sum(len(rec["guests"]) for rec in recs),
            "boba_spilled": sum(rec.get("final", {}).get("boba_spilled", 0) for rec in recs),
            "max_tray_tilt_deg": round(max(rec["max_tray_tilt_deg"] for rec in recs), 1),
            "waited_for_aisle_s": round(sum(rec.get("waited_for_aisle_s", 0) for rec in recs), 1),
            "max_cup_tilt_deg": round(max(rec.get("max_cup_tilt_deg", 0.0) for rec in recs), 1),
            "checks": checks_all,
            "waiters": {rec["robot"]: {k: v for k, v in rec.items() if k not in ("robot", "served_at", "_clearing")} for rec in recs},
        }
        if all_tables:      # "waiters" holds each waiter's last table; this holds every table
            metrics["tables"] = {rec["table"]: {k: v for k, v in rec.items() if k not in ("served_at", "_clearing")} for rec in recs}
        return {"passed": passed, "summary": ("PASS: " if passed else "FAIL: ") + "; ".join(lines), "metrics": metrics}

    async def run(self, command: Mapping[str, ValueTypes]) -> dict:
        """Run the task once, time it, and keep the result for `status`."""
        if self.running and not self.running.done():
            raise RuntimeError("a run is already going: send reset to stop it")
        start = time.monotonic()
        self.running = asyncio.current_task()
        try:
            result = await self.run_task(command)
        except asyncio.CancelledError:
            result = {"passed": False, "summary": "FAIL: the run was stopped by a reset", "metrics": {}}
        except Exception as e:  # noqa: BLE001
            LOGGER.exception("run_task failed")
            result = {"passed": False, "summary": f"FAIL: run_task raised {type(e).__name__}: {e}", "metrics": {}}
        finally:
            self.running = None
        result.setdefault("metrics", {})["run_time_s"] = round(time.monotonic() - start, 2)
        self.last_result = result
        return result

    async def status(self) -> dict:
        """The result of the last run, or what each waiter is doing if one is going."""
        if self.running and not self.running.done():
            return {"passed": None, "summary": "running", "running": True, "phase": dict(self.phase), "metrics": {}}
        return self.last_result or {"passed": None, "summary": "no run yet", "metrics": {}}

    async def do_command(
        self,
        command: Mapping[str, ValueTypes],
        *,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "reset":
            return await self.reset()
        if cmd == "run":
            return await self.run(command)
        if cmd == "status":
            return await self.status()
        if cmd == "look":
            # what the overhead camera reads right now, seat by seat
            return {"tables": await self.overhead.tables(), "seats": await self.overhead.seats()}
        if cmd == "seat":
            # light a seat by hand: {"command": "seat", "table": "a1", "seat": "north", "state": "waiting"}
            state = str(command.get("state", WAITING))
            if state not in (EMPTY, WAITING, DONE):
                raise ValueError(f"state is one of {[EMPTY, WAITING, DONE]}")
            await self.props.set_seat(str(command["table"]), str(command["seat"]), state)
            self.dirty = True
            return {"table": command["table"], "seat": command["seat"], "state": state}
        if cmd == "block":
            # stand a wet-floor cone on a waiter's track: {"command": "block", "robot": "a", "y": -1.0}
            robot = str(command.get("robot", "a"))
            y = float(command.get("y", 0.0))
            await self.props.set(L.cone_name(robot), [L.leg_x(robot), y, 0.003])
            return {"blocked": robot, "y": y}
        if cmd == "unblock":
            for robot in self.waiters:
                await self._park_cone(robot)
            return {"unblocked": True}
        if cmd == "see":
            # what a waiter's head camera makes of the track ahead: {"command": "see", "robot": "a", "want_m": 6}
            w = self.waiters[str(command.get("robot", "a"))]
            if not (self.running and not self.running.done()):
                await w.prepare()       # mid-run this would wipe the waiter's station and arm targets
            want = float(command.get("want_m", 6.0))
            return {"clear_m": round(await w.clear_ahead(want), 2), "want_m": want}
        if cmd == "layout":
            return L.layout_summary()
        raise ValueError(f"Unknown command {cmd!r}. Use reset, run, status, look, see, seat, block, unblock or layout.")
