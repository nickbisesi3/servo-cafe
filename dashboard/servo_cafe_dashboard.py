#!/usr/bin/env python3
"""
Servo Cafe dashboard: one file, runs on your laptop, opens in the browser.

Shows the café live from the Viam machine (overhead camera, floor map with the
seat lights, both robot servers, service flow, last service result) and has
three buttons that talk to the `simjam-test` service:

    Open café   -> {"command": "reset"} then {"command": "run"}  (one full service, ~4 min)
    Close café  -> {"command": "reset"}  (stop, put guests, drinks and robots back)
    Status      -> {"command": "status"} + {"command": "look"}  (query right now)

Run it from the repository root (uses the module's own virtualenv, Python 3.10+):

    ./setup.sh                                            # once: creates venv/ with viam-sdk
    export VIAM_ADDRESS=<machine address>         # Viam app > machine > CONNECT, e.g. my-cafe-main.abc123.viam.cloud
    export VIAM_API_KEY_ID=<api key id>                   # Viam app > machine > CONNECT > API keys
    export VIAM_API_KEY=<api key>
    venv/bin/python dashboard/servo_cafe_dashboard.py     # then open http://localhost:8080

Or with any Python:  pip install viam-sdk  and  python dashboard/servo_cafe_dashboard.py
Options:  --address <machine address>  (instead of VIAM_ADDRESS)   --port 8080
The machine must run this repository's config (machine-configs/mujoco.json): the dashboard
uses its resource names (simjam-test, world-state, overhead-cam, head-cam-a/b, tiago-a/b-base, ...).
Never commit or paste your API key; pass it only through the environment.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import re
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Dict, List, Optional

try:
    from viam.components.arm import Arm
    from viam.components.base import Base
    from viam.components.camera import Camera
    from viam.components.gripper import Gripper
    from viam.robot.client import RobotClient
    from viam.services.generic import Generic
except ImportError:
    sys.exit("The Viam Python SDK is missing. Run:  pip install viam-sdk")

try:
    from viam.services.worldstatestore import WorldStateStore
except ImportError:  # older SDKs: robot positions and tray contents are skipped
    WorldStateStore = None  # type: ignore

SERVICE = "simjam-test"
WORLD_STATE = "world-state"
CAMERAS = ["overhead-cam", "scene-cam", "head-cam-a", "head-cam-b", "aisle-cam-a", "aisle-cam-b"]
ROBOTS = {
    r: {
        "base": f"tiago-{r}-base",
        "grippers": [f"left-gripper-{r}", f"right-gripper-{r}"],
        "torso": f"torso-{r}",
        "head": f"head-{r}",
        "arms": {"left": f"left-arm-{r}", "right": f"right-arm-{r}"},
        "tray": f"cafe/tray_{r}",
        "cups": [f"cafe/cup_{r}{n}" for n in (1, 2, 3)],
    }
    for r in ("a", "b")
}
TABLES = [f"{s}{i}" for s in "ab" for i in range(1, 5)]
SEATS = ["north", "far", "south"]
POLL_S = 1.5
EVENT_LIMIT = 3000
RUN_TIMEOUT_S = 600  # a service takes ~4 min; the module's own limit is 420 s

STAGES = [  # (match in the module's phase text, stage, label)
    ("failed", "failed", "Failed"),
    ("blocked", "blocked", "Waiting · aisle blocked"),
    ("sit down", "seating", "Guests sitting down"),
    ("kitchen loads", "kitchen", "Kitchen loading tray"),
    ("picking up", "pickup", "Picking up tray"),
    ("carrying", "delivering", "Carrying drinks"),
    ("serving", "serving", "Serving drinks"),
    ("drinking", "drinking", "Guests drinking"),
    ("clearing", "clearing", "Clearing table"),
    ("dish return", "returning", "Returning tray"),
]


def stage_of(phase: Optional[str]) -> tuple[str, str]:
    if not phase:
        return "idle", "Idle"
    if phase == "done":
        return "done", "Done"
    for key, stage, label in STAGES:
        if key in phase:
            return stage, label
    return "working", "Working"


def zone_of(x: float, y: float) -> str:
    """World position in mm -> a place name."""
    if abs(x) < 1900 and abs(y - 1600) < 500:
        return "At the clean pass"
    if abs(x) < 1900 and abs(y + 1600) < 500:
        return "At the dish return"
    best, dist = None, 1e9
    for t in TABLES:
        tx = -2440 if t[0] == "a" else 2440
        ty = [3900, 1300, -1300, -3900][int(t[1]) - 1]
        d = math.hypot(tx - x, ty - y)
        if d < dist:
            best, dist = t, d
    return f"At table {best.upper()}" if dist < 1500 else f"Aisle {'A' if x < 0 else 'B'}"


class Cafe:
    """Holds the machine connection and the latest snapshot of everything."""

    def __init__(self, address: str, key_id: str, key: str):
        self.address, self.key_id, self.key = address, key_id, key
        self.machine: Optional[RobotClient] = None
        self.loop: Optional[asyncio.AbstractEventLoop] = None
        self.state: Dict[str, Any] = {"connection": "starting", "seats": {}, "waiters": {}, "robots": {}}
        self.lock = threading.Lock()
        self.uuids: Dict[str, bytes] = {}
        self.table_of: Dict[str, str] = {}
        self.cups_of: Dict[str, int] = {}
        self.run_task: Optional[asyncio.Task] = None
        self.run_started: Optional[float] = None
        self.busy: Optional[str] = None
        self.last_result: Optional[dict] = None
        self.action_error: Optional[str] = None
        self.frames: Dict[str, tuple[float, bytes, str]] = {}
        self.events: List[dict] = []
        self.event_seq = 0
        self.prev: Dict[str, Any] = {}  # last seen values, to log only changes
        self.track: Dict[str, dict] = {r: {"last": None, "dist_m": 0.0} for r in ROBOTS}

    # ── event log ──
    def log(self, source: str, text: str, level: str = "info") -> None:
        self.event_seq += 1
        now = time.time()
        self.events.append({"id": self.event_seq, "t": now, "source": source, "level": level, "text": text,
                            "service_s": round(now - self.run_started, 1) if self.run_started else None})
        del self.events[:-EVENT_LIMIT]

    def changed(self, key: str, value: Any) -> tuple[bool, Any]:
        """(changed?, previous). The first value seen for a key is never a change."""
        first = key not in self.prev
        old = self.prev.get(key)
        self.prev[key] = value
        # a reading after "unknown" (None) is a first reading, not a change
        return (not first and old is not None and value is not None and old != value), old

    # ── connection ──
    async def connect(self) -> None:
        while True:
            try:
                self.set(connection="connecting")
                opts = RobotClient.Options.with_api_key(api_key=self.key, api_key_id=self.key_id)
                self.machine = await RobotClient.at_address(self.address, opts)
                self.set(connection="connected", error=None)
                self.log("machine", f"Connected to {self.address}")
                return
            except Exception as e:  # noqa: BLE001
                self.set(connection="failed", error=f"Connect failed: {e}")
                self.log("machine", f"Connect failed: {e}", "error")
                await asyncio.sleep(5)

    def set(self, **kw: Any) -> None:
        with self.lock:
            self.state.update(kw)

    def snapshot(self) -> Dict[str, Any]:
        with self.lock:
            s = dict(self.state)
        s["running"] = bool(self.run_task and not self.run_task.done()) or s.get("module_running", False)
        s["run_elapsed_s"] = round(time.time() - self.run_started) if s["running"] and self.run_started else None
        s["busy"] = self.busy
        s["last"] = self.last_result
        s["action_error"] = self.action_error
        s["now"] = time.time()
        return s

    # ── polling ──
    async def poll_forever(self) -> None:
        await self.connect()
        if WorldStateStore is not None:
            asyncio.create_task(self.find_uuids())
        while True:
            try:
                await self.poll()
            except Exception as e:  # noqa: BLE001
                self.set(error=str(e))
            await asyncio.sleep(POLL_S)

    async def poll(self) -> None:
        m = self.machine
        if m is None:
            return
        results = await asyncio.gather(self.poll_machine(m), self.poll_service(m), self.poll_robots(m),
                                       return_exceptions=True)
        errs = [str(r) for r in results if isinstance(r, Exception)]
        self.set(error="; ".join(errs) if errs else None, checked_at=time.time())

    async def poll_machine(self, m: RobotClient) -> None:
        st = await m.get_machine_status()
        resource_errors = [{"name": r.name.name, "error": r.error} for r in st.resources if r.error]
        for r in st.resources:
            ch, old = self.changed(f"err:{r.name.name}", r.error or "")  # "" = no error, still a reading
            if ch and r.error:
                self.log("machine", f"{r.name.name}: {r.error[:200]}", "error")
            elif ch and old:
                self.log("machine", f"{r.name.name} recovered")
        self.set(machine_state={0: "UNSPECIFIED", 1: "INITIALIZING", 2: "RUNNING"}.get(st.state, str(st.state)),
                 resource_errors=resource_errors, connection="connected")

    async def poll_service(self, m: RobotClient) -> None:
        svc = Generic.from_robot(m, SERVICE)
        status, look = await asyncio.gather(svc.do_command({"command": "status"}, timeout=10),
                                            svc.do_command({"command": "look"}, timeout=10))
        seats = {k: v.get("state", "empty") for k, v in (look.get("seats") or {}).items()}
        running = bool(status.get("running"))
        waiters = {}
        for r, phase in (status.get("phase") or {}).items():
            if r not in self.table_of:  # joined mid-run: the lit table on this robot's side
                lit = sorted({k.split("_")[0] for k, v in seats.items() if v != "empty" and k.startswith(r)})
                if len(lit) == 1:
                    self.table_of[r] = lit[0].upper()
            t = re.search(r"table (\w\d)", phase)
            if t:
                self.table_of[r] = t.group(1).upper()
            c = re.search(r"loads (\d) cup", phase)
            if c:
                self.cups_of[r] = int(c.group(1))
            stage, label = stage_of(phase)
            waiters[r] = {"phase": phase, "stage": stage, "label": label,
                          "table": self.table_of.get(r), "cups": self.cups_of.get(r)}
        if running and not self.run_started:
            self.run_started = time.time()  # a run someone else started
        ch, _ = self.changed("running", running)
        if ch and running:
            self.log("cafe", "Service started")
            for t in self.track.values():
                t["dist_m"] = 0.0
        for r, w in waiters.items():
            ch, _ = self.changed(f"phase:{r}", w["phase"])
            if ch or (running and f"phase-logged:{r}" not in self.prev):
                self.prev[f"phase-logged:{r}"] = True
                self.log(f"robot {r}", w["phase"], "error" if w["stage"] == "failed" else "info")
        words = {"waiting": "guest sat down (light green)", "done": "guest finished (light amber)", "empty": "seat empty"}
        for k, v in seats.items():
            ch, old = self.changed(f"seat:{k}", v)
            if ch:
                table, seat = k.split("_")
                self.log("tables", f"{table.upper()} {seat}: {words.get(v, v)}" + (" · cleared" if v == "empty" and old == "done" else ""))
        if not running and not (self.run_task and not self.run_task.done()):
            self.run_started = None
            if status.get("summary") != "no run yet":
                if self.last_result != status:
                    m = status.get("metrics") or {}
                    self.log("cafe", f"Service finished: {status.get('summary')}"
                             + (f" ({m.get('service_time_s')} s)" if m.get("service_time_s") else ""),
                             "info" if status.get("passed") else "warn")
                self.last_result = status
            self.prev.pop("phase-logged:a", None)
            self.prev.pop("phase-logged:b", None)
        self.set(seats=seats, waiters=waiters if running else {}, module_running=running, service_ok=True)

    async def find_uuids(self) -> None:
        """One scan of the world-state store for the trays' and cups' UUIDs."""
        while self.machine is None:
            await asyncio.sleep(1)
        want = {lbl for r in ROBOTS.values() for lbl in [r["tray"], *r["cups"]]}
        try:
            ws = WorldStateStore.from_robot(self.machine, WORLD_STATE)
            uuids = await ws.list_uuids()
            for i in range(0, len(uuids), 12):
                batch = uuids[i:i + 12]
                ts = await asyncio.gather(*(ws.get_transform(u) for u in batch), return_exceptions=True)
                for u, t in zip(batch, ts):
                    if not isinstance(t, Exception) and t.reference_frame in want:
                        self.uuids[t.reference_frame] = u
                if len(self.uuids) == len(want):
                    break
        except Exception as e:  # noqa: BLE001
            self.set(error=f"world-state: {e}")

    async def pose(self, m: RobotClient, label: str, full: bool = False):
        """World position of a café object in mm: (x, y), or with full=True {x, y, z, tilt_deg}."""
        u = self.uuids.get(label)
        if u is None or WorldStateStore is None:
            return None
        t = await WorldStateStore.from_robot(m, WORLD_STATE).get_transform(u)
        p = t.pose_in_observer_frame.pose
        if not full:
            return (p.x, p.y)
        return {"x": p.x, "y": p.y, "z": p.z, "tilt_deg": math.degrees(math.acos(max(-1.0, min(1.0, p.o_z))))}

    async def poll_robots(self, m: RobotClient) -> None:
        async def one(r: str, d: dict) -> dict:
            try:
                base = Base.from_robot(m, d["base"])
                moving = await base.is_moving()
                true_pose = None
                try:  # the robot's real position from the physics (mm, heading in degrees)
                    true_pose = (await base.do_command({"command": "get_true_pose"}, timeout=5)).get("pose")
                except Exception:  # noqa: BLE001
                    pass
                async def safe(coro):
                    try:
                        return await coro
                    except Exception:  # noqa: BLE001
                        return None

                grippers = {}
                for side, g in zip(("left", "right"), d["grippers"]):
                    h = await safe(Gripper.from_robot(m, g).is_holding_something())
                    meta = (getattr(h, "meta", None) or {}) if h is not None else {}
                    grippers[side] = {
                        "holding": bool(getattr(h, "is_holding_something", h)) if h is not None else None,
                        "firm": meta.get("firm_grasp"),
                        "jaw_mm": round(meta["jaw_m"] * 1000, 1) if "jaw_m" in meta else None,
                    }
                holds = [g["holding"] for g in grippers.values() if g["holding"] is not None]
                torso = await safe(Arm.from_robot(m, d["torso"]).get_joint_positions())
                head = await safe(Arm.from_robot(m, d["head"]).get_joint_positions())
                arms = {}
                for side, name in d["arms"].items():
                    arm = Arm.from_robot(m, name)
                    j, e, mv = await asyncio.gather(safe(arm.get_joint_positions()), safe(arm.get_end_position()),
                                                    safe(arm.is_moving()))
                    arms[side] = {
                        "joints_deg": [round(v, 1) for v in j.values] if j else None,
                        "hand_mm": {"x": round(e.x), "y": round(e.y), "z": round(e.z)} if e else None,
                        "moving": mv,
                    }
                tray_full = await safe(self.pose(m, d["tray"], full=True))
                tray = (tray_full["x"], tray_full["y"]) if tray_full else None
                cups = [await safe(self.pose(m, c, full=True)) for c in d["cups"]]
                on_tray = None
                if tray_full:
                    on_tray = sum(1 for c in cups if c and math.hypot(c["x"] - tray[0], c["y"] - tray[1]) < 250
                                  and c["z"] > tray_full["z"])
                pos = (true_pose["x"], true_pose["y"]) if true_pose else tray
                # speed and distance from successive positions
                tr, now = self.track[r], time.time()
                speed = None
                if pos and tr["last"]:
                    (lx, ly), lt = tr["last"]
                    step = math.hypot(pos[0] - lx, pos[1] - ly) / 1000.0
                    if now > lt:
                        speed = step / (now - lt)
                    if step > 0.005:
                        tr["dist_m"] += step
                if pos:
                    tr["last"] = (pos, now)
                zone = zone_of(*pos) if pos else None
                ch, old = self.changed(f"zone:{r}", zone)
                if ch and zone:
                    self.log(f"robot {r}", f"{old or '—'} → {zone}")
                for side, g in grippers.items():
                    ch, _ = self.changed(f"grip:{r}:{side}", g["holding"])
                    if ch and g["holding"] is not None:
                        self.log(f"robot {r}", f"{side} gripper {'grabbed an item' if g['holding'] else 'released'}")
                return {
                    "moving": moving, "holding": any(holds), "pos": pos, "zone": zone,
                    "heading": true_pose.get("theta") if true_pose else None,
                    "speed_mps": round(speed, 2) if speed is not None else None,
                    "distance_m": round(tr["dist_m"], 1),
                    "torso_lift_mm": round(torso.values[0]) if torso and torso.values else None,
                    "head_deg": [round(v, 1) for v in head.values] if head else None,
                    "arms": arms, "grippers": grippers,
                    "tray": {k: round(v, 1) for k, v in tray_full.items()} if tray_full else None,
                    "cups": [{"x": round(c["x"]), "y": round(c["y"]), "z": round(c["z"]), "tilt_deg": round(c["tilt_deg"], 1)}
                             if c else None for c in cups],
                    "cups_on_tray": on_tray,
                }
            except Exception as e:  # noqa: BLE001
                return {"error": str(e)}

        out = await asyncio.gather(*(one(r, d) for r, d in ROBOTS.items()))
        self.set(robots=dict(zip(ROBOTS, out)))

    # ── actions ──
    async def open_cafe(self) -> None:
        if self.busy or (self.run_task and not self.run_task.done()) or self.state.get("module_running"):
            raise RuntimeError("a service is already running")
        m = self.machine
        if m is None:
            raise RuntimeError("not connected")
        svc = Generic.from_robot(m, SERVICE)
        self.busy, self.action_error = "opening", None
        self.log("you", "Open café pressed: reset, then run one service")
        self.table_of.clear()
        self.cups_of.clear()
        try:
            await svc.do_command({"command": "reset"}, timeout=60)
        finally:
            self.busy = None
        self.run_started = time.time()
        self.last_result = None

        async def run() -> None:
            try:
                self.last_result = dict(await svc.do_command({"command": "run"}, timeout=RUN_TIMEOUT_S))
            except Exception as e:  # noqa: BLE001
                self.action_error = f"Service failed: {e}"
                self.log("cafe", f"Service failed: {e}", "error")
            finally:
                self.run_started = None

        self.run_task = asyncio.create_task(run())

    async def close_cafe(self) -> None:
        m = self.machine
        if m is None:
            raise RuntimeError("not connected")
        self.busy, self.action_error = "closing", None
        self.log("you", "Close café pressed: reset the café")
        try:
            await Generic.from_robot(m, SERVICE).do_command({"command": "reset"}, timeout=60)
            self.set(waiters={}, module_running=False)
            self.log("cafe", "Café reset: guests gone, drinks and robots back at the start")
        finally:
            self.busy = None
        await self.poll()

    async def camera_jpeg(self, name: str) -> tuple[bytes, str]:
        cached = self.frames.get(name)
        if cached and time.time() - cached[0] < 0.4:
            return cached[1], cached[2]
        if self.machine is None:
            raise RuntimeError("not connected")
        images, _ = await Camera.from_robot(self.machine, name).get_images(timeout=10)
        img = images[0]
        mime = str(getattr(img, "mime_type", "image/jpeg"))
        if not mime.startswith("image/"):
            mime = "image/jpeg"
        self.frames[name] = (time.time(), img.data, mime)
        return img.data, mime

    def call(self, coro, timeout: float = 90):
        """Run a coroutine on the Viam event loop from an HTTP thread."""
        assert self.loop is not None
        return asyncio.run_coroutine_threadsafe(coro, self.loop).result(timeout)


def make_handler(cafe: Cafe):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):  # quiet
            pass

        def send(self, code: int, body: bytes, ctype: str) -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def json(self, obj: Any, code: int = 200) -> None:
            self.send(code, json.dumps(obj, default=str).encode(), "application/json")

        def do_GET(self):
            if self.path == "/favicon.ico":
                return self.send(204, b"", "image/x-icon")
            if self.path in ("/", "/index.html"):
                return self.send(200, PAGE.encode(), "text/html; charset=utf-8")
            if self.path.startswith("/api/state"):
                return self.json(cafe.snapshot())
            if self.path.startswith("/api/events.csv"):
                rows = ["time,service_s,source,level,text"] + [
                    f'{time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(e["t"]))},{e["service_s"] if e["service_s"] is not None else ""},'
                    f'{e["source"]},{e["level"]},"{e["text"].replace(chr(34), chr(39))}"' for e in cafe.events]
                self.send_response(200)
                body = ("\n".join(rows) + "\n").encode()
                self.send_header("Content-Type", "text/csv")
                self.send_header("Content-Disposition", "attachment; filename=servo-cafe-events.csv")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                return self.wfile.write(body)
            m = re.match(r"^/api/events\?after=(\d+)", self.path)
            if m or self.path == "/api/events":
                after = int(m.group(1)) if m else 0
                return self.json([e for e in cafe.events if e["id"] > after])
            m = re.match(r"^/camera/([\w-]+)\.jpg", self.path)
            if m and m.group(1) in CAMERAS:
                try:
                    data, mime = cafe.call(cafe.camera_jpeg(m.group(1)), timeout=15)
                    return self.send(200, data, mime)
                except Exception as e:  # noqa: BLE001
                    return self.send(503, str(e).encode(), "text/plain")
            self.send(404, b"not found", "text/plain")

        def do_POST(self):
            async def status():
                cafe.log("you", "Status checked")
                await cafe.poll()

            def clear():
                cafe.events.clear()
                cafe.log("you", "Event log cleared")

            if self.path == "/api/events/clear":
                clear()
                return self.json({"ok": True})
            actions = {"/api/open": cafe.open_cafe, "/api/close": cafe.close_cafe, "/api/status": status}
            fn = actions.get(self.path)
            if not fn:
                return self.send(404, b"not found", "text/plain")
            try:
                cafe.call(fn())
                self.json({"ok": True})
            except Exception as e:  # noqa: BLE001
                cafe.action_error = str(e)
                self.json({"ok": False, "error": str(e)}, 409)

    return Handler


PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Servo Cafe · Service dashboard</title>
<style>
:root{--bg:#0f1115;--panel:#171a21;--panel2:#1e222b;--line:#2a2f3a;--text:#e7e9ee;--muted:#8b93a3;--accent:#4f8cff;
--ok:#3ccf91;--warn:#f5b041;--bad:#ff5d5d;--s-empty:#3a4050;--s-waiting:#3ccf91;--s-delivering:#4f8cff;--s-drinking:#a77bff;
--s-done:#f5b041;--s-clearing:#8b93a3;--seat-empty:#2c3240;font:14px Inter,system-ui,-apple-system,"Segoe UI",sans-serif;
color:var(--text);background:var(--bg);color-scheme:dark}
*{box-sizing:border-box}body{margin:0}h2{font-size:15px;margin:0;font-weight:600}h3{font-size:13px;margin:0 0 8px;color:var(--muted)}
button{font:inherit;color:var(--text);background:var(--panel2);border:1px solid var(--line);border-radius:8px;padding:6px 12px;cursor:pointer;white-space:nowrap}
button:hover:not(:disabled){border-color:var(--accent)}button:disabled{opacity:.45;cursor:not-allowed}
button.primary{background:var(--accent);border-color:var(--accent);color:#fff;font-weight:600}
button.danger{background:#3a2126;border-color:#7a3a40;color:#ffd5d5}button.link{background:none;border:0;color:var(--accent);padding:0}
.muted{color:var(--muted)}.err{color:var(--bad)}.small{font-size:12px}
.top{display:flex;align-items:center;gap:14px;flex-wrap:wrap;padding:12px 20px;border-bottom:1px solid var(--line);background:var(--panel);position:sticky;top:0;z-index:5}
.brand{font-weight:700;font-size:17px}.pill{display:inline-flex;align-items:center;gap:6px;padding:4px 10px;border-radius:999px;background:var(--panel2);border:1px solid var(--line);font-size:13px;white-space:nowrap}
.pill i{width:8px;height:8px;border-radius:50%;background:var(--muted)}.pill.ok i{background:var(--ok);box-shadow:0 0 8px var(--ok)}
.pill.busy i{background:var(--accent);box-shadow:0 0 8px var(--accent)}.pill.bad i{background:var(--bad)}.pill small{color:var(--muted)}
.controls{display:flex;gap:8px}.kpis{display:flex;gap:16px;margin-left:auto}.kpi{display:flex;flex-direction:column;line-height:1.1}
.kpi b{font-size:16px}.kpi span{font-size:11px;color:var(--muted);text-transform:uppercase;letter-spacing:.04em;white-space:nowrap}.kpi.warn b{color:var(--warn)}
.clock{color:var(--muted);text-align:right;font-variant-numeric:tabular-nums}.clock small{display:block;font-size:11px}
.grid{display:grid;gap:14px;padding:14px 20px;grid-template-columns:minmax(0,1fr) 360px;grid-template-areas:"floor side" "robots robots" "flow flow" "log log"}
.panel{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:14px;min-width:0}
.head{display:flex;align-items:center;gap:10px;margin-bottom:12px}
.tag{font-size:10px;font-weight:700;letter-spacing:.06em;padding:1px 5px;border-radius:4px;color:var(--ok);border:1px solid #2a6b52}
.floor{grid-area:floor}.fbody{height:62vh;min-height:420px;border-radius:8px;overflow:hidden;background:#0b0d10}
.seg{display:inline-flex;border:1px solid var(--line);border-radius:8px;overflow:hidden}.seg button{border:0;border-radius:0;background:transparent}
.seg button.on{background:var(--accent);color:#fff}.legend{margin-left:auto;display:flex;gap:10px;font-size:12px;color:var(--muted)}
.dot{display:inline-block;width:9px;height:9px;border-radius:50%;margin-right:3px;vertical-align:middle}
.seat-empty{background:var(--seat-empty);border:1px solid #4a5163}.seat-waiting{background:var(--s-waiting);box-shadow:0 0 6px var(--s-waiting)}
.seat-done{background:var(--s-done);box-shadow:0 0 6px var(--s-done)}
.cam{position:relative;width:100%;height:100%;display:grid;place-items:center;background:#0b0d10;border-radius:8px;overflow:hidden}
.cam img{width:100%;height:100%;object-fit:contain}.cam.compact{aspect-ratio:16/9;height:auto}
.cam span{position:absolute;left:8px;bottom:8px;font-size:11px;background:rgba(0,0,0,.6);padding:3px 7px;border-radius:6px;color:var(--muted)}
svg.map{width:100%;height:100%}.m-wall{fill:#12151b;stroke:var(--line);stroke-width:30}.m-k{fill:#1c2029;stroke:#343a47;stroke-width:20}
.m-ent{fill:none;stroke:var(--ok);stroke-width:24;stroke-dasharray:80 50}.m-l{fill:var(--muted);font-size:160px;text-anchor:middle;dominant-baseline:middle}
.m-t{cursor:pointer}.m-t rect{fill:color-mix(in srgb,var(--c) 22%,#161a21);stroke:var(--c);stroke-width:28}.m-t.sel rect{stroke-width:70}.m-t:hover rect{stroke-width:50}
.m-tid{fill:var(--text);font-size:260px;font-weight:700;text-anchor:middle}.m-ts{fill:var(--muted);font-size:125px;text-anchor:middle}
.m-seat{stroke:#0f1115;stroke-width:30}.m-r circle{fill:var(--accent);stroke:#fff;stroke-width:30}.m-r.stale circle{fill:#3a4050}
.m-r.moving circle{animation:p 1.2s infinite}@keyframes p{50%{stroke-width:90}}.m-rid{fill:#fff;font-size:300px;font-weight:700;text-anchor:middle}
.s-empty{--c:var(--s-empty)}.s-waiting{--c:var(--s-waiting)}.s-delivering{--c:var(--s-delivering)}.s-drinking{--c:var(--s-drinking)}.s-done{--c:var(--s-done)}.s-clearing{--c:var(--s-clearing)}
.side{grid-area:side;display:flex;flex-direction:column;gap:12px}.side .head{margin-bottom:0}
.banner{padding:10px 12px;border-radius:8px;font-weight:600;background:color-mix(in srgb,var(--c) 20%,transparent);border-left:4px solid var(--c)}
.facts{display:grid;grid-template-columns:auto 1fr;gap:6px 14px;margin:0}.facts dt{color:var(--muted)}.facts dd{margin:0}
.tlist{width:100%;border-collapse:collapse}.tlist td{padding:7px 4px;border-top:1px solid var(--line)}.tlist tr{cursor:pointer}.tlist td:last-child{color:var(--muted);text-align:right}
.seats{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}.chip{border-radius:8px;padding:8px;background:var(--panel2);border:1px solid var(--line)}
.chip b{display:block;text-transform:capitalize}.chip span{font-size:12px;color:var(--muted)}.chip.w{border-color:var(--s-waiting)}.chip.d{border-color:var(--s-done)}
.report{border-top:1px solid var(--line);padding-top:12px;display:flex;flex-direction:column;gap:8px}.report p{margin:0}
.res{font-size:11px;font-weight:700;padding:2px 7px;border-radius:4px;margin-left:6px}.res.pass{background:#173b2d;color:var(--ok)}.res.fail{background:#3d1d20;color:var(--bad)}
.checks{display:flex;flex-direction:column;gap:2px;font-size:12px}.checks .ok{color:var(--ok)}.checks .bad{color:var(--bad)}
.robots{grid-area:robots;display:grid;grid-template-columns:1fr 1fr;gap:14px}.rbody{display:grid;grid-template-columns:1fr 260px;gap:14px;align-items:start}
.stage{padding:8px 10px;border-radius:8px;background:var(--panel2);margin-bottom:10px;border-left:4px solid var(--muted)}.stage small{display:block;color:var(--muted);font-size:12px}
.flow{grid-area:flow}.fl{display:grid;grid-template-columns:repeat(4,minmax(0,1fr)) 300px;gap:14px;align-items:start}
.col{background:var(--panel2);border-radius:8px;padding:10px;min-height:120px;display:flex;flex-direction:column;gap:8px}
.col h3{display:flex;justify-content:space-between;margin:0}.ticket{background:var(--panel);border:1px solid var(--line);border-radius:8px;padding:8px 10px}
.ticket div{display:flex;justify-content:space-between}.ticket span{color:var(--muted);font-size:12px}
.alerts{display:flex;gap:10px;align-items:center;flex-wrap:wrap;padding:10px 20px;border-top:1px solid var(--line);background:var(--panel);position:sticky;bottom:0;min-height:46px}
.alert{padding:3px 10px;border-radius:999px;font-size:12px}.alert.warn{background:#3b301a;color:var(--warn)}.alert.error{background:#3d1d20;color:var(--bad)}
.cam canvas{position:absolute;inset:0;width:100%;height:100%;object-fit:contain}.cam.compact{cursor:zoom-in}
.cam em{position:absolute;right:8px;top:6px;font-style:normal;color:#fff;background:rgba(0,0,0,.55);border-radius:6px;padding:0 6px}
.lb{position:fixed;inset:0;background:rgba(5,7,10,.82);z-index:50;display:none;place-items:center;padding:4vh 4vw}.lb.on{display:grid}
.lbi{width:min(1400px,92vw);background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:12px;display:flex;flex-direction:column;gap:10px}
.lbi header{display:flex;align-items:center;gap:8px}.lbi header button{margin-left:auto}.lbi img{width:100%;max-height:80vh;object-fit:contain;border-radius:8px;background:#0b0d10}
.m-hd{stroke:#fff;stroke-width:60;stroke-linecap:round;opacity:.8}
.tele{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:10px;margin-top:10px}
.tele section{background:var(--panel2);border-radius:8px;padding:8px 10px}.tele h4{margin:0 0 6px;font-size:11px;color:var(--muted);text-transform:uppercase;letter-spacing:.05em}
.tele dl{display:grid;grid-template-columns:auto 1fr;gap:3px 10px;margin:0;font-size:12px}.tele dt{color:var(--muted)}.tele dd{margin:0;font-variant-numeric:tabular-nums;font-family:ui-monospace,Menlo,monospace}
.tele .wide{grid-column:1/-1}.yes{color:var(--ok)}.no{color:var(--muted)}
.log{grid-area:log}.logbar{display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin-left:auto}.logbar button{font-size:12px;padding:3px 9px}.logbar button.on{background:var(--accent);border-color:var(--accent);color:#fff}
.logbox{max-height:340px;overflow:auto;border-radius:8px;background:#0b0d10;font-family:ui-monospace,Menlo,monospace;font-size:12px}
.logbox table{width:100%;border-collapse:collapse}.logbox td{padding:4px 8px;border-top:1px solid #1b1f27;vertical-align:top;white-space:nowrap}.logbox td:last-child{white-space:normal;width:100%}
.logbox .src{color:var(--accent)}.logbox tr.warn td:last-child{color:var(--warn)}.logbox tr.error td:last-child{color:var(--bad)}.logbox .t{color:var(--muted)}
@media(max-width:1100px){.tele{grid-template-columns:1fr}.grid{grid-template-columns:1fr;grid-template-areas:"floor" "side" "robots" "flow" "log"}.robots,.rbody,.fl{grid-template-columns:1fr}}
</style></head><body>
<header class="top">
  <div class="brand">Servo Cafe</div>
  <div id="conn" class="pill"><i></i>Connecting…</div>
  <div id="cafe" class="pill"><i></i>Café —</div>
  <div class="controls">
    <button id="open" class="primary" title="Reset to the starting state, then run one full service">Open café</button>
    <button id="close" class="danger" title="Stop any service; put guests, drinks and robots back">Close café</button>
    <button id="status" title="Query café, robots and seats now">Status</button>
  </div>
  <div class="kpis" id="kpis"></div>
  <div class="clock" id="clock"></div>
</header>
<main class="grid">
  <section class="panel floor">
    <div class="head"><h2>Floor</h2>
      <div class="seg"><button id="vcam" class="on">Camera</button><button id="vmap">Map</button></div><span class="tag">LIVE</span>
      <span class="muted small">Kitchen pass → right · Aisle A on top</span>
      <div class="legend"><span><i class="dot seat-empty"></i>Empty seat</span><span><i class="dot seat-waiting"></i>Guest waiting</span><span><i class="dot seat-done"></i>Finished</span></div>
    </div>
    <div class="fbody" id="fbody"></div>
  </section>
  <aside class="panel side" id="side"></aside>
  <section class="robots" id="robots"></section>
  <section class="panel flow"><div class="head"><h2>Service flow</h2><span class="tag">LIVE</span></div><div class="fl" id="flow"></div></section>
  <section class="panel log"><div class="head"><h2>Event log</h2><span class="tag">LIVE</span><span class="muted small" id="logcount"></span>
    <div class="logbar" id="logfilters"></div>
    <div class="logbar" style="margin-left:0"><button id="logpause">Pause</button><a href="/api/events.csv"><button>Download CSV</button></a><button id="logclear">Clear</button></div></div>
    <div class="logbox" id="logbox"><table><tbody id="logrows"></tbody></table></div></section>
</main>
<section class="alerts" id="alerts"></section>
<div class="lb" id="lb"><div class="lbi"><header><b id="lbt"></b><button id="lbx">Close ✕</button></header><img id="lbimg" alt=""></div></div>
<script>
const $ = (id) => document.getElementById(id);
const esc = (s) => String(s ?? '').replace(/[&<>"]/g, (c) => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));
const TABLES = ['a1','a2','a3','a4','b1','b2','b3','b4'], SEATS = ['north','far','south'], ROWS = [3900,1300,-1300,-3900];
const TPOS = Object.fromEntries(TABLES.map((t) => [t, {x: t[0]==='a' ? -2440 : 2440, y: ROWS[+t[1]-1]}]));
const STATUS_LABEL = {empty:'Open', waiting:'Waiting for drinks', delivering:'Drinks on the way', drinking:'Drinking', done:'Finished · needs clearing', clearing:'Being cleared'};
const CHECKS = {order_read_correctly:'Order read correctly', every_guest_served:'Every guest served', no_drink_at_an_empty_seat:'No drink at empty seat',
  no_boba_spilled:'No boba spilled', tray_stayed_level:'Tray stayed level', table_cleared_to_dish_return:'Table cleared to dish return'};
let S = null, view = 'camera', selected = null;
const mmss = (s) => `${Math.floor(s/60)}:${String(Math.floor(s%60)).padStart(2,'0')}`;

function table(t) {
  const seats = Object.fromEntries(SEATS.map((s) => [s, (S.seats||{})[`${t}_${s}`] || 'empty']));
  const lit = Object.values(seats), guests = lit.filter((x) => x !== 'empty').length;
  const w = (S.waiters||{})[t[0]], mine = w && w.table === t.toUpperCase() ? w : null;
  let st = lit.includes('done') ? 'done' : guests ? 'waiting' : 'empty';
  if (mine && st === 'waiting' && ['kitchen','pickup','delivering','blocked','working'].includes(mine.stage)) st = 'delivering';
  if (mine && st === 'waiting' && ['serving','drinking'].includes(mine.stage)) st = 'drinking';
  if (mine && mine.stage === 'clearing') st = 'clearing';
  return {id: t, seats, guests, status: st, mine};
}

// cameras: refresh an <img> only after the previous frame loaded
// Overhead image: keep the café part (fractions of the width), then turn it 90° clockwise
// so north (kitchen pass) points right and aisle A is on top, matching the map.
const CROP = {x0: 0.234, x1: 0.766};
function cam(name, compact, label, rotate) {
  return `<div class="cam ${compact?'compact':''}" data-name="${name}" data-label="${esc(label||name)}">`
    + `<img data-cam="${name}" ${rotate?'data-rotate="1" style="position:absolute;width:2px;height:2px;opacity:0"':''} alt="${name}">`
    + (rotate ? '<canvas></canvas>' : '') + `<span><b style="color:var(--ok)">LIVE</b> ${esc(label||name)}</span>${compact?'<em>⤢</em>':''}</div>`;
}
function drawRotated(img) {
  const cv = img.parentElement.querySelector('canvas'), w = img.naturalWidth, h = img.naturalHeight;
  if (!cv || !w) return;
  const sx = CROP.x0*w, sw = (CROP.x1-CROP.x0)*w;
  cv.width = h; cv.height = Math.round(sw);
  const ctx = cv.getContext('2d'); ctx.save(); ctx.translate(h, 0); ctx.rotate(Math.PI/2);
  ctx.drawImage(img, sx, 0, sw, h, 0, 0, sw, h); ctx.restore();
}
let lbCam = null;
function startCams() {
  document.querySelectorAll('img[data-cam]').forEach((img) => {
    if (img.dataset.started) return;
    img.dataset.started = 1;
    const tick = () => { if (!document.body.contains(img)) return; img.src = `/camera/${img.dataset.cam}.jpg?t=${Date.now()}`; };
    img.onload = () => {
      if (img.dataset.rotate) drawRotated(img);
      if (lbCam === img.dataset.cam) $('lbimg').src = img.src;
      setTimeout(tick, lbCam === img.dataset.cam ? 300 : 700);
    };
    img.onerror = () => setTimeout(tick, 3000);
    tick();
  });
  document.querySelectorAll('.cam.compact').forEach((el) => el.onclick = () => {
    lbCam = el.dataset.name; $('lbt').textContent = el.dataset.label; $('lbimg').src = el.querySelector('img').src; $('lb').classList.add('on');
  });
}
const closeLb = () => { lbCam = null; $('lb').classList.remove('on'); };
$('lbx').onclick = closeLb; $('lb').onclick = (e) => { if (e.target.id === 'lb') closeLb(); };
document.addEventListener('keydown', (e) => { if (e.key === 'Escape') closeLb(); });

function renderFloor() {
  if (view === 'camera') { if (!$('fbody').querySelector('img[data-cam="overhead-cam"]')) { $('fbody').innerHTML = cam('overhead-cam', false, 'overhead-cam', true); startCams(); } return; }
  // Rotated 90° clockwise from the world: screen x = world y (north → right), screen y = world x (aisle A on top).
  const P = (x, y) => ({x: y, y: x});
  const r = (x,y,w,h,c,rx=60) => `<rect x="${y}" y="${x}" width="${h}" height="${w}" class="${c}" rx="${rx}"/>`;
  let g = `<svg class="map" viewBox="-5200 -3700 10400 7400" preserveAspectRatio="xMidYMid meet">` + `<rect x="-5100" y="-3600" width="10200" height="7200" class="m-wall" rx="80"/>`
    + r(-920,594,1840,3130,'m-k') + `<text x="2159" y="0" class="m-l">Kitchen · clean pass</text>`
    + r(-920,-3618,1840,3080,'m-k') + `<text x="-2078" y="0" class="m-l">Dish return</text>`
    + r(-650,-5076,1300,640,'m-ent',40) + `<text x="-4756" y="0" class="m-l" transform="rotate(-90 -4756 0)">Entrance</text>`
    + `<text x="-4300" y="-1650" class="m-l" style="font-size:150px;opacity:.6">AISLE A</text><text x="-4300" y="1750" class="m-l" style="font-size:150px;opacity:.6">AISLE B</text>`;
  for (const t of TABLES) {
    const v = table(t), w = TPOS[t], c = P(w.x, w.y), out = t[0]==='a' ? -1 : 1;
    const sp = {north: P(w.x, w.y+760), south: P(w.x, w.y-760), far: P(w.x+out*700, w.y)};
    g += `<g class="m-t s-${v.status} ${selected===t?'sel':''}" data-t="${t}"><rect x="${c.x-560}" y="${c.y-420}" width="1120" height="840" rx="100"/>`
      + `<text x="${c.x}" y="${c.y-90}" class="m-tid">${t.toUpperCase()}</text><text x="${c.x}" y="${c.y+140}" class="m-ts">${STATUS_LABEL[v.status].split(' · ')[0]}</text>`
      + (v.guests ? `<text x="${c.x}" y="${c.y+300}" class="m-ts">${v.guests} guest${v.guests>1?'s':''}</text>` : '')
      + SEATS.map((s) => `<circle cx="${sp[s].x}" cy="${sp[s].y}" r="150" class="m-seat" style="fill:var(--${v.seats[s]==='empty'?'seat-empty':v.seats[s]==='done'?'s-done':'s-waiting'})"/>`).join('') + `</g>`;
  }
  for (const [id, home] of [['a',{x:-1500,y:1600}],['b',{x:1500,y:1600}]]) {
    const rb = (S.robots||{})[id] || {}, w = rb.pos ? {x: rb.pos[0], y: rb.pos[1]} : home, p = P(w.x, w.y);
    const a = rb.heading != null ? (90 - rb.heading) * Math.PI / 180 : null;
    g += `<g class="m-r ${rb.pos?'':'stale'} ${rb.moving?'moving':''}">`
      + (a != null ? `<line x1="${p.x}" y1="${p.y}" x2="${p.x+Math.cos(a)*520}" y2="${p.y+Math.sin(a)*520}" class="m-hd"/>` : '')
      + `<circle cx="${p.x}" cy="${p.y}" r="300"/><text x="${p.x}" y="${p.y+110}" class="m-rid">${id.toUpperCase()}</text></g>`;
  }
  $('fbody').innerHTML = g + '</svg>';
  $('fbody').querySelectorAll('[data-t]').forEach((el) => el.onclick = () => { selected = el.dataset.t; render(); });
}

function renderSide() {
  if (!selected) {
    let h = `<div class="head"><h2>Tables</h2><span class="tag">LIVE</span></div><table class="tlist"><tbody>`;
    for (const t of TABLES) { const v = table(t);
      h += `<tr data-t="${t}"><td>${t.toUpperCase()}</td><td>${SEATS.map((s) => `<i class="dot seat-${v.seats[s]}"></i>`).join('')}</td><td>${STATUS_LABEL[v.status]}</td><td>${v.guests?v.guests+'p':''}</td></tr>`; }
    $('side').innerHTML = h + `</tbody></table>` + lastService();
    $('side').querySelectorAll('[data-t]').forEach((el) => el.onclick = () => { selected = el.dataset.t; render(); });
    return;
  }
  const v = table(selected), rb = (S.robots||{})[selected[0]] || {}, w = (S.waiters||{})[selected[0]];
  const rep = S.last?.metrics?.waiters?.[selected[0]];
  let h = `<div class="head"><button class="link" id="back">← All tables</button><h2>Table ${selected.toUpperCase()}</h2><span class="tag">LIVE</span></div>`
    + `<div class="banner s-${v.status}">${STATUS_LABEL[v.status]}</div><div class="seats">`
    + SEATS.map((s) => `<div class="chip ${v.seats[s]==='waiting'?'w':v.seats[s]==='done'?'d':''}"><b>${s}</b><span>${v.seats[s]==='waiting'?'Guest waiting':v.seats[s]==='done'?'Finished':'Empty'}</span></div>`).join('')
    + `</div><dl class="facts"><dt>Guests</dt><dd>${v.guests||'—'}</dd><dt>Server</dt><dd>Robot ${selected[0].toUpperCase()}${rb.zone?` <span class="muted">· ${rb.zone}</span>`:''}</dd>`
    + `<dt>Activity</dt><dd>${v.mine ? esc(v.mine.label) : w?.table ? 'Busy at '+w.table : '—'}</dd></dl>`;
  if (rep && rep.table && rep.table.toLowerCase() === selected) {
    h += `<div class="report"><h3>Last service at this table</h3><ul>` + Object.entries(rep.delivered||{}).map(([s,d]) =>
      `<li>${s}: ${(rep.guests||[]).includes(s) ? (d.ok ? '✓ served, full cup' : `✗ ${d.cups} cup(s)`) : d.cups ? '✗ cup at empty seat' : 'no guest'}</li>`).join('') + `</ul>`
      + (rep.error ? `<p class="err small">${esc(rep.error)}</p>` : '') + `</div>`;
  }
  $('side').innerHTML = h;
  $('back').onclick = () => { selected = null; render(); };
}

function lastService() {
  if (S.running) return `<div class="report"><h3>Service in progress</h3><p class="muted">Results appear here when it finishes.</p></div>`;
  const r = S.last;
  if (!r) return `<div class="report"><h3>Last service</h3><p class="muted">No service yet. Press <b>Open café</b>.</p></div>`;
  const m = r.metrics || {};
  let h = `<div class="report"><h3>Last service <span class="res ${r.passed?'pass':'fail'}">${r.passed?'PASS':'FAIL'}</span></h3><p class="small">${esc((r.summary||'').replace(/^(PASS|FAIL): /,''))}</p><dl class="facts">`
    + (m.service_time_s!=null ? `<dt>Service time</dt><dd>${mmss(m.service_time_s)}</dd>` : '')
    + (m.guests_total!=null ? `<dt>Guests served</dt><dd>${m.guests_served}/${m.guests_total}</dd>` : '')
    + (m.max_tray_tilt_deg!=null ? `<dt>Max tray tilt</dt><dd>${m.max_tray_tilt_deg}°</dd>` : '') + `</dl>`;
  for (const [rid, checks] of Object.entries(m.checks || {}))
    h += `<div class="checks"><b>Robot ${rid.toUpperCase()}</b>` + Object.entries(checks).map(([k,ok]) => `<span class="${ok?'ok':'bad'}">${ok?'✓':'✗'} ${CHECKS[k]||k}</span>`).join('') + `</div>`;
  return h + `</div>`;
}

function renderRobots() {
  if (!$('robots').children.length) {
    $('robots').innerHTML = ['a','b'].map((id) => `<div class="panel"><div class="head"><h2>Robot ${id.toUpperCase()}</h2><span class="tag">LIVE</span><span class="pill" id="rp-${id}" style="margin-left:auto"><i></i>—</span></div>`
      + `<div class="rbody"><div id="ri-${id}"></div>${cam('head-cam-'+id, true, `Robot ${id.toUpperCase()} · head cam`)}</div><div class="tele" id="rt-${id}"></div></div>`).join('');
    startCams();
  }
  for (const id of ['a','b']) {
    const rb = (S.robots||{})[id] || {}, w = (S.waiters||{})[id];
    $('rp-'+id).className = `pill ${rb.error||w?.stage==='failed'?'bad':rb.moving?'busy':'ok'}`;
    $('rp-'+id).innerHTML = `<i></i>${rb.error?'Error':rb.moving?'Moving':'Stopped'}`;
    $('ri-'+id).innerHTML = `<div class="stage"><b>${esc(w?.label||'Idle')}</b>${w?.table?` · table ${w.table}`:''}${w?.phase && w.phase !== w.label ?`<small>${esc(w.phase)}</small>`:''}</div>`
      + `<dl class="facts"><dt>Location</dt><dd>${rb.zone||'—'}${rb.pos?` <span class="muted">· (${m(rb.pos[0])}, ${m(rb.pos[1])}) m</span>`:''}</dd>`
      + `<dt>Tray</dt><dd>${rb.cups_on_tray==null?'—':rb.cups_on_tray+' of 3 cups'}</dd>`
      + `<dt>Gripper</dt><dd>${rb.holding==null?'—':rb.holding?'Holding item':'Empty'}</dd></dl>` + (rb.error?`<p class="err small">${esc(rb.error)}</p>`:'');
    $('rt-'+id).innerHTML = telemetry(rb);
  }
}

const m = (mm) => mm == null ? '—' : (mm / 1000).toFixed(2);
const n = (v, d = 0, u = '') => v == null ? '—' : `${(+v).toFixed(d)}${u}`;
const yn = (v, yes, no) => v == null ? '—' : v ? `<span class="yes">${yes}</span>` : `<span class="no">${no}</span>`;
function telemetry(rb) {
  const arm = (side) => { const a = rb.arms?.[side] || {}, g = rb.grippers?.[side] || {};
    return `<dt>${side} hand</dt><dd>${a.hand_mm ? `x ${a.hand_mm.x} · y ${a.hand_mm.y} · z ${a.hand_mm.z} mm` : '—'} ${a.moving ? '<span class="yes">moving</span>' : ''}</dd>`
      + `<dt>${side} joints</dt><dd>${a.joints_deg ? a.joints_deg.map((v) => v.toFixed(0)).join(' / ') + '°' : '—'}</dd>`
      + `<dt>${side} gripper</dt><dd>${yn(g.holding, 'holding', 'empty')}${g.jaw_mm != null ? ` · jaw ${g.jaw_mm} mm` : ''}${g.firm ? ' · firm grasp' : ''}</dd>`; };
  const t = rb.tray;
  return `<section><h4>Base</h4><dl><dt>Position</dt><dd>x ${m(rb.pos?.[0])} · y ${m(rb.pos?.[1])} m</dd>`
    + `<dt>Heading</dt><dd>${n(rb.heading, 1, '°')}</dd><dt>Speed</dt><dd>${n(rb.speed_mps, 2, ' m/s')}</dd>`
    + `<dt>Moving</dt><dd>${yn(rb.moving, 'yes', 'no')}</dd><dt>Distance</dt><dd>${n(rb.distance_m, 1, ' m')} <span class="muted">this service</span></dd></dl></section>`
    + `<section><h4>Body</h4><dl><dt>Torso lift</dt><dd>${n(rb.torso_lift_mm, 0, ' mm')}</dd>`
    + `<dt>Head</dt><dd>${rb.head_deg ? `pan ${n(rb.head_deg[0], 1, '°')} · tilt ${n(rb.head_deg[1], 1, '°')}` : '—'}</dd></dl></section>`
    + `<section class="wide"><h4>Arms &amp; grippers <span class="muted" style="text-transform:none">(hand position in the arm's own frame)</span></h4><dl>${arm('left')}${arm('right')}</dl></section>`
    + `<section class="wide"><h4>Tray &amp; drinks</h4><dl><dt>Tray</dt><dd>${t ? `x ${m(t.x)} · y ${m(t.y)} · height ${m(t.z)} m · tilt ${n(t.tilt_deg, 1, '°')}` : '—'}</dd>`
    + (rb.cups || []).map((c, i) => `<dt>Cup ${i + 1}</dt><dd>${c ? `x ${m(c.x)} · y ${m(c.y)} · height ${m(c.z)} m · tilt ${n(c.tilt_deg, 1, '°')}` : '—'}</dd>`).join('')
    + `</dl></section>`;
}

function renderFlow() {
  const cols = [['Kitchen',['seating','kitchen']],['Out for delivery',['pickup','delivering','blocked','working','serving']],['At table',['drinking']],['Bussing',['clearing','returning']]];
  if (!$('flow').querySelector('[data-cam]')) { $('flow').innerHTML = cols.map((c,i) => `<div class="col" id="col-${i}"></div>`).join('') + cam('scene-cam', true, 'Café · scene cam'); startCams(); }
  cols.forEach(([label, stages], i) => {
    const list = Object.entries(S.waiters||{}).filter(([,w]) => stages.includes(w.stage));
    $('col-'+i).innerHTML = `<h3>${label} <span>${list.length}</span></h3>` + list.map(([r,w]) =>
      `<div class="ticket"><div><b>${w.table||'—'}</b><span>Robot ${r.toUpperCase()}</span></div><span>${esc(w.label)}${w.cups?` · ${w.cups} cup${w.cups>1?'s':''}`:''}</span></div>`).join('');
  });
}

function renderTop() {
  const online = S.connection === 'connected';
  $('conn').className = `pill ${online?'ok':'bad'}`;
  $('conn').innerHTML = `<i></i>${online?'Machine online':'Machine '+esc(S.connection)}${S.machine_state?` <small>· ${S.machine_state}</small>`:''}`;
  const label = S.busy==='opening' ? 'Opening…' : S.busy==='closing' ? 'Closing…' : S.running ? `Open · ${S.run_elapsed_s!=null?mmss(S.run_elapsed_s):''}` : 'Closed';
  $('cafe').className = `pill ${S.running?'busy':''}`; $('cafe').innerHTML = `<i></i>Café ${label}`;
  const ready = online && S.service_ok;
  $('open').disabled = !ready || S.running || !!S.busy;
  $('close').disabled = !ready || S.busy === 'closing' || S.busy === 'opening';
  $('status').disabled = !ready;
  const views = TABLES.map(table), m = S.last?.metrics || {};
  const k = (l,v,w) => `<div class="kpi ${w?'warn':''}"><b>${v}</b><span>${l}</span></div>`;
  const alerts = buildAlerts();
  $('kpis').innerHTML = k('Guests seated', views.reduce((a,v) => a+v.guests, 0)) + k('Tables occupied', `${views.filter((v) => v.guests).length}/8`)
    + k('Last service', m.guests_total ? `${m.guests_served}/${m.guests_total} served` : '—') + k('Boba spilled', m.boba_spilled ?? '—', m.boba_spilled)
    + k('Alerts', alerts.length, alerts.length);
  $('clock').innerHTML = new Date().toLocaleTimeString() + (S.checked_at ? `<small>checked ${new Date(S.checked_at*1000).toLocaleTimeString()}</small>` : '');
  $('alerts').innerHTML = `<b>Alerts</b>` + (alerts.length ? alerts.map((a) => `<span class="alert ${a[0]}">${esc(a[1])}</span>`).join('') : `<span class="muted">All clear</span>`);
}

function buildAlerts() {
  const a = [];
  if (S.connection !== 'connected') a.push(['error', `Machine ${S.connection}`]);
  for (const r of S.resource_errors || []) a.push(['error', `${r.name}: ${r.error}`]);
  for (const [id, rb] of Object.entries(S.robots || {})) if (rb.error) a.push(['error', `Robot ${id.toUpperCase()} not responding`]);
  for (const [id, w] of Object.entries(S.waiters || {})) if (w.stage === 'failed') a.push(['error', `Robot ${id.toUpperCase()} ${w.phase}`]);
  if (S.action_error) a.push(['error', S.action_error]);
  if (S.error) a.push(['error', S.error]);
  if (S.last && S.last.passed === false) a.push(['warn', S.last.summary]);
  return a;
}

function render() { if (!S) return; renderTop(); renderFloor(); renderSide(); renderRobots(); renderFlow(); }

async function refresh() {
  try { S = await (await fetch('/api/state')).json(); render(); }
  catch (e) { $('conn').className = 'pill bad'; $('conn').innerHTML = '<i></i>Dashboard server stopped'; }
}
async function act(path, confirmText) {
  if (confirmText && !confirm(confirmText)) return;
  const r = await fetch(path, {method: 'POST'}); const j = await r.json(); if (!j.ok) alert(j.error); refresh();
}
$('open').onclick = () => act('/api/open');
$('close').onclick = () => act('/api/close', S && S.running ? 'A service is in progress. Close the café and stop it now?' : null);
$('status').onclick = () => { $('status').textContent = 'Checking…'; act('/api/status').then(() => $('status').textContent = 'Status'); };
$('vcam').onclick = () => { view = 'camera'; $('vcam').className = 'on'; $('vmap').className = ''; $('fbody').innerHTML = ''; render(); };
$('vmap').onclick = () => { view = 'map'; $('vmap').className = 'on'; $('vcam').className = ''; render(); };
// ── event log ──
let events = [], lastEvent = 0, logFilter = 'all', logPaused = false;
const FILTERS = [['all','All'],['cafe','Café'],['robot a','Robot A'],['robot b','Robot B'],['tables','Tables'],['machine','Machine'],['you','You'],['problems','Problems']];
$('logfilters').innerHTML = FILTERS.map(([k,l]) => `<button data-f="${k}" class="${k==='all'?'on':''}">${l}</button>`).join('');
$('logfilters').querySelectorAll('button').forEach((b) => b.onclick = () => { logFilter = b.dataset.f;
  $('logfilters').querySelectorAll('button').forEach((x) => x.className = x === b ? 'on' : ''); renderLog(); });
$('logpause').onclick = () => { logPaused = !logPaused; $('logpause').textContent = logPaused ? 'Resume' : 'Pause'; if (!logPaused) renderLog(); };
$('logclear').onclick = async () => { if (!confirm('Clear the event log?')) return; await fetch('/api/events/clear', {method:'POST'}); events = []; lastEvent = 0; pollEvents(); };
function renderLog() {
  if (logPaused) return;
  const list = events.filter((e) => logFilter === 'all' || (logFilter === 'problems' ? e.level !== 'info' : e.source === logFilter));
  $('logcount').textContent = `${list.length} of ${events.length} events`;
  $('logrows').innerHTML = list.slice(-500).reverse().map((e) => `<tr class="${e.level}"><td class="t">${new Date(e.t*1000).toLocaleTimeString()}</td>`
    + `<td class="t">${e.service_s != null ? '+' + mmss(e.service_s) : ''}</td><td class="src">${esc(e.source)}</td><td>${esc(e.text)}</td></tr>`).join('');
}
async function pollEvents() {
  try {
    const fresh = await (await fetch(`/api/events?after=${lastEvent}`)).json();
    if (fresh.length) { events.push(...fresh); events = events.slice(-3000); lastEvent = fresh[fresh.length - 1].id; renderLog(); }
    else if (!events.length) renderLog();
  } catch (e) {}
}
pollEvents(); setInterval(pollEvents, 1500);
refresh(); setInterval(refresh, 1500);
</script></body></html>
"""


def main() -> None:
    ap = argparse.ArgumentParser(description="Servo Cafe dashboard")
    ap.add_argument("--address", default=os.environ.get("VIAM_ADDRESS"),
                    help="machine address from the Viam app's CONNECT tab (or set VIAM_ADDRESS)")
    ap.add_argument("--port", type=int, default=int(os.environ.get("PORT", "8080")))
    args = ap.parse_args()
    if not args.address:
        sys.exit("Set VIAM_ADDRESS or pass --address (Viam app > your machine > CONNECT).")
    key_id, key = os.environ.get("VIAM_API_KEY_ID"), os.environ.get("VIAM_API_KEY")
    if not key_id or not key:
        sys.exit("Set VIAM_API_KEY_ID and VIAM_API_KEY (Viam app > your machine > CONNECT > API keys).")

    cafe = Cafe(args.address, key_id, key)
    loop = asyncio.new_event_loop()
    cafe.loop = loop

    server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(cafe))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"Servo Cafe dashboard: http://localhost:{args.port}   (machine: {args.address})  Ctrl+C to stop")

    try:
        loop.run_until_complete(cafe.poll_forever())
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        if cafe.machine:
            loop.run_until_complete(cafe.machine.close())


if __name__ == "__main__":
    main()
