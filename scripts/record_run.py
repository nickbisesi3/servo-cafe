#!/usr/bin/env python3
"""Record one cafe run from a Viam camera as a short captioned MP4.

    export VIAM_ADDRESS=<machine address>        # CONNECT tab of the machine in the Viam app
    export VIAM_API_KEY_ID=<api key id>
    export VIAM_API_KEY=<api key>
    python3 scripts/record_run.py                # reset, run, film scene-cam -> docs/servo-cafe-run.mp4
    python3 scripts/record_run.py --seed 7       # the same service every time
    python3 scripts/record_run.py --block-s 6    # with a wet-floor cone in each aisle for 6 s
    python3 scripts/record_run.py --local 127.0.0.1:8790   # a viam-server on this computer, no API key
    python3 scripts/record_run.py --no-run --seconds 20    # only film: no reset, no run

The run takes about four minutes. The film is sped up (or slowed down) to last
--target-seconds, kept between 30 and 90 s. Each frame carries what the waiters are doing
and the last three seconds hold the PASS or FAIL line.

Needs `pip install viam-sdk pillow` and an ffmpeg: either `ffmpeg` on the PATH or
`pip install imageio-ffmpeg`. Exits 0 on PASS and 1 on FAIL (0 with --no-run).
"""

import argparse
import asyncio
import bisect
import io
import os
import shutil
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from PIL import Image, ImageDraw, ImageFont
from viam.components.camera import Camera
from viam.robot.client import RobotClient
from viam.rpc.dial import DialOptions
from viam.services.generic import Generic

REPO = Path(__file__).resolve().parent.parent
MIN_VIDEO_S, MAX_VIDEO_S = 30.0, 90.0
FONTS = (
    "/System/Library/Fonts/Helvetica.ttc",
    "/System/Library/Fonts/Supplemental/Arial.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    "/usr/share/fonts/dejavu/DejaVuSans.ttf",
    "C:/Windows/Fonts/arial.ttf",
)


@dataclass
class Frame:
    t: float                 # seconds since the recording started
    data: bytes              # the encoded image as the camera sent it (JPEG)
    phase: Dict[str, str]    # what each waiter was doing, e.g. {"a": "serving the far seat"}


async def connect(args) -> RobotClient:
    if args.local:
        opts = RobotClient.Options(dial_options=DialOptions(insecure=True, disable_webrtc=True))
        return await RobotClient.at_address(args.local, opts)
    try:
        address, key_id, key = (os.environ[k] for k in ("VIAM_ADDRESS", "VIAM_API_KEY_ID", "VIAM_API_KEY"))
    except KeyError as missing:
        sys.exit(f"Set {missing.args[0]} (see the top of this file), or use --local <host:port>.")
    return await RobotClient.at_address(address, RobotClient.Options.with_api_key(api_key=key, api_key_id=key_id))


# ---------------------------------------------------------------- the encoder

def find_ffmpeg() -> Tuple[str, str]:
    """The ffmpeg to use and its H.264 encoder: the one on the PATH, else imageio-ffmpeg's."""
    exe = shutil.which("ffmpeg")
    if not exe:
        try:
            import imageio_ffmpeg
            exe = imageio_ffmpeg.get_ffmpeg_exe()
        except Exception:  # noqa: BLE001  (not installed, or no binary for this platform)
            sys.exit("No ffmpeg found. Install ffmpeg (`brew install ffmpeg`, `apt install ffmpeg`) "
                     "or the pip package that ships one (`pip install imageio-ffmpeg`).")
    listed = subprocess.run([exe, "-hide_banner", "-encoders"], capture_output=True, text=True).stdout
    for codec in ("libx264", "h264_videotoolbox"):
        if f" {codec} " in listed:
            return exe, codec
    sys.exit(f"{exe} has no H.264 encoder (libx264). `pip install imageio-ffmpeg` ships an ffmpeg that has one.")


# ---------------------------------------------------------------- captions

_fonts: Dict[int, ImageFont.ImageFont] = {}


def font(size: int) -> ImageFont.ImageFont:
    if size not in _fonts:
        for path in FONTS:
            try:
                _fonts[size] = ImageFont.truetype(path, size)
                break
            except OSError:
                continue
        else:
            try:
                _fonts[size] = ImageFont.load_default(size=size)
            except TypeError:  # Pillow before 10.1: a small fixed font
                _fonts[size] = ImageFont.load_default()
    return _fonts[size]


def clip(draw: ImageDraw.ImageDraw, text: str, f, width: float) -> str:
    if draw.textlength(text, font=f) <= width:
        return text
    while len(text) > 1 and draw.textlength(text + "...", font=f) > width:
        text = text[:-1]
    return text.rstrip() + "..."


def wrap(draw: ImageDraw.ImageDraw, text: str, f, width: float) -> List[str]:
    lines: List[str] = []
    for word in text.split():
        if lines and draw.textlength(f"{lines[-1]} {word}", font=f) <= width:
            lines[-1] = f"{lines[-1]} {word}"
        else:
            lines.append(word)
    return [clip(draw, line, f, width) for line in lines]


def clock(t: float, speed: float) -> str:
    text = f"{int(t) // 60}:{int(t) % 60:02d}"
    return text if abs(speed - 1) < 0.05 else f"{text}   {speed:.1f}x speed"


def phase_lines(draw: ImageDraw.ImageDraw, phase: Dict[str, str], f, width: float) -> List[str]:
    parts = [f"{robot}: {text}" for robot, text in sorted(phase.items())]
    one = " | ".join(parts)
    if draw.textlength(one, font=f) <= width:
        return [one] if one else []
    return [clip(draw, part, f, width) for part in parts]


def burn(img: Image.Image, lines: List[str], bar: Optional[Tuple[int, int, int]] = None) -> None:
    """Write `lines` in a dark box in the bottom-left corner of `img`."""
    if not lines:
        return
    draw = ImageDraw.Draw(img, "RGBA")
    f = font(max(14, round(img.height / 34)))
    left, top, right, bottom = draw.textbbox((0, 0), "Ag", font=f)
    line_h = round((bottom - top) * 1.45)
    pad, margin = round(line_h * 0.45), round(img.height / 40)
    width = max(draw.textlength(line, font=f) for line in lines)
    x0, y1 = margin, img.height - margin
    y0 = y1 - 2 * pad - line_h * len(lines)
    draw.rectangle([x0, y0, x0 + width + 2 * pad, y1], fill=(0, 0, 0, 175))
    if bar:
        draw.rectangle([x0, y0, x0 + max(4, pad // 2), y1], fill=bar + (255,))
    for i, line in enumerate(lines):
        draw.text((x0 + pad + (pad // 2 if bar else 0), y0 + pad + i * line_h), line, font=f, fill=(255, 255, 255, 255))


def caption_width(img: Image.Image) -> float:
    line_h = round(img.height / 34 * 1.45)
    return img.width - 2 * round(img.height / 40) - 3 * round(line_h * 0.45)


# ---------------------------------------------------------------- frames -> mp4

def encode(frames: List[Frame], out: Path, ffmpeg: str, codec: str, *, video_s: float, fps: int = 30,
           tail_s: float = 3.0, summary: Optional[str] = None, max_width: int = 1280) -> Tuple[int, float, float]:
    """Write `frames` to `out` as an H.264 MP4 lasting `video_s`. Returns (frames written, seconds, speed).

    The frames keep their own timing: each output frame shows the newest camera frame at that
    moment of the (sped-up) run, so frames are repeated or dropped as the speed needs. With a
    `summary` the last `tail_s` seconds hold the final frame with the summary on it.
    """
    video_s = min(MAX_VIDEO_S, max(MIN_VIDEO_S, video_s))
    tail_s = min(tail_s, video_s / 2) if summary else 0.0
    n_body, n_tail = round((video_s - tail_s) * fps), round(tail_s * fps)
    times = [fr.t for fr in frames]
    span = max(times[-1] - times[0], 1e-6)
    speed = span / (n_body / fps)

    first = Image.open(io.BytesIO(frames[0].data))
    w, h = first.size
    if w > max_width:
        w, h = max_width, round(h * max_width / w)
    w, h = w - w % 2, h - h % 2   # yuv420p needs even sides

    def picture(fr: Frame) -> Image.Image:
        img = Image.open(io.BytesIO(fr.data)).convert("RGB")
        return img if img.size == (w, h) else img.resize((w, h), Image.LANCZOS)

    quality = ["-preset", "medium", "-crf", "21"] if codec == "libx264" else ["-b:v", "5M"]
    out.parent.mkdir(parents=True, exist_ok=True)
    proc = subprocess.Popen(
        [ffmpeg, "-y", "-hide_banner", "-loglevel", "error",
         "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(fps), "-i", "-",
         "-an", "-c:v", codec, *quality, "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)],
        stdin=subprocess.PIPE)
    written = 0
    try:
        last, raw = -1, b""
        for i in range(n_body):
            at = times[0] + (i + 0.5) / n_body * span
            idx = max(0, bisect.bisect_right(times, at) - 1)
            if idx != last:   # the same camera frame again: reuse the picture
                img = picture(frames[idx])
                draw = ImageDraw.Draw(img)
                f = font(max(14, round(h / 34)))
                burn(img, [clock(frames[idx].t, speed)] + phase_lines(draw, frames[idx].phase, f, caption_width(img)))
                last, raw = idx, img.tobytes()
            proc.stdin.write(raw)
            written += 1
        if n_tail:
            img = picture(frames[-1])
            draw = ImageDraw.Draw(img)
            f = font(max(14, round(h / 34)))
            bar = (70, 200, 110) if summary.startswith("PASS") else (235, 80, 70) if summary.startswith("FAIL") else None
            burn(img, wrap(draw, summary, f, caption_width(img)), bar)
            raw = img.tobytes()
            for _ in range(n_tail):
                proc.stdin.write(raw)
                written += 1
        proc.stdin.close()
    except BrokenPipeError:
        pass
    if proc.wait() != 0:
        sys.exit(f"ffmpeg failed (exit {proc.returncode}) writing {out}")
    return written, written / fps, speed


# ---------------------------------------------------------------- camera -> frames

async def grab(camera: Camera) -> bytes:
    images, _ = await camera.get_images(timeout=10)
    for image in images:
        if "depth" not in image.name.lower() and "dep" not in str(image.mime_type).lower():
            return image.data
    raise RuntimeError(f"no colour image among {[image.name for image in images]}")


async def film(camera: Camera, frames: List[Frame], live: dict, started: float, fps: float) -> None:
    """Add camera frames to `frames`, at most `fps` a second, until cancelled."""
    period, failures, told = 1.0 / fps, 0, 0
    while True:
        tick = time.monotonic()
        try:
            data = await grab(camera)
            frames.append(Frame(time.monotonic() - started, data, dict(live["phase"])))
            failures = 0
        except asyncio.CancelledError:
            raise
        except Exception as e:  # noqa: BLE001  (a dropped frame must not end the recording)
            failures += 1
            if (failures == 1 and told < 3) or failures == 20:
                told += 1
                print(f"    camera: {type(e).__name__}: {e}" + (" (still failing)" if failures > 1 else ""))
            await asyncio.sleep(0.25)
        await asyncio.sleep(max(0.0, period - (time.monotonic() - tick)))


async def watch(test: Generic, live: dict) -> None:
    """Keep `live` up to date with the waiters' phases, about once a second, until cancelled."""
    while True:
        try:
            status = await test.do_command({"command": "status"}, timeout=5)
            if status.get("running"):
                phase = {str(r): str(text) for r, text in (status.get("phase") or {}).items()}
                if phase != live["phase"] and phase:
                    print("   ", ", ".join(f"waiter {r}: {text}" for r, text in sorted(phase.items())))
                live.update(phase=phase, seen_running=True)
            elif live["seen_running"] and not live["finished"]:
                live.update(finished=True, summary=str(status.get("summary", "")))
        except asyncio.CancelledError:
            raise
        except Exception:  # noqa: BLE001  (status is only for the captions)
            pass
        await asyncio.sleep(1.0)


async def record(args) -> Tuple[List[Frame], Optional[str], Optional[bool]]:
    """Film the run (or just the camera with --no-run). Returns (frames, summary, passed)."""
    machine = await connect(args)
    frames: List[Frame] = []
    live = {"phase": {}, "seen_running": False, "finished": False, "summary": None}
    summary: Optional[str] = None
    passed: Optional[bool] = None
    tasks: List[asyncio.Task] = []
    try:
        test = Generic.from_robot(machine, args.service)
        try:
            camera = Camera.from_robot(machine, args.camera)
            await grab(camera)   # fail now, not four minutes into a run
        except Exception as e:  # noqa: BLE001
            cameras = sorted(n.name for n in machine.resource_names if n.subtype == "camera")
            sys.exit(f"No picture from camera {args.camera!r} ({type(e).__name__}: {e}). Cameras here: {cameras}")

        if args.no_run:
            print(f"filming {args.camera} for {args.seconds:g} s (no reset, no run) ...")
            started = time.monotonic()
            tasks = [asyncio.create_task(film(camera, frames, live, started, args.fps_capture)),
                     asyncio.create_task(watch(test, live))]
            try:
                while time.monotonic() - started < args.seconds and not live["finished"]:
                    await asyncio.sleep(0.1)
            except asyncio.CancelledError:
                print("stopped: writing what was filmed")
            if live["finished"]:   # a run someone else started ended while we filmed
                summary = live["summary"]
        else:
            print("reset ...", await test.do_command({"command": "reset"}))
            command = {"command": "run", "rush": args.rush}
            if args.seed is not None:
                command["seed"] = args.seed
            if args.block_s is not None:
                command["block_s"] = args.block_s
            if args.all_tables:
                command["tables"] = "all"
            print(f"run ... (about four minutes; filming {args.camera})")
            started = time.monotonic()
            run = asyncio.create_task(test.do_command(command, timeout=1800))
            tasks = [asyncio.create_task(film(camera, frames, live, started, args.fps_capture)),
                     asyncio.create_task(watch(test, live))]
            try:
                await asyncio.wait([run])
                result = run.result()
                summary, passed = str(result["summary"]), bool(result["passed"])
                await asyncio.sleep(1.0)   # the cafe as the run left it
            except asyncio.CancelledError:
                run.cancel()
                summary, passed = "FAIL: the recording was stopped before the run finished", False
                print("stopped: writing what was filmed")
            except Exception as e:  # noqa: BLE001  (keep the film even if the run call broke)
                summary, passed = f"FAIL: the run command raised {type(e).__name__}: {e}", False
        took = time.monotonic() - started
        print(f"filmed {len(frames)} frames in {took:.1f} s ({len(frames) / max(took, 1e-6):.2f} frames a second)")
        return frames, summary, passed
    finally:
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        await machine.close()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--local", metavar="HOST:PORT", help="a local viam-server instead of a cloud machine")
    parser.add_argument("--seed", type=int, help="pick the same tables and guests every time")
    parser.add_argument("--rush", action="store_true", help="drive and move at full speed (the run should fail)")
    parser.add_argument("--block-s", type=float, metavar="S", help="stand a cone in each aisle, taken away after S seconds")
    parser.add_argument("--all-tables", action="store_true", help="guests at every table; each waiter serves all four of its tables")
    parser.add_argument("--service", default="simjam-test")
    parser.add_argument("--camera", default="scene-cam", help="the camera to film (default scene-cam)")
    parser.add_argument("--fps-capture", type=float, default=4.0, metavar="FPS", help="most camera frames a second (default 4)")
    parser.add_argument("--target-seconds", type=float, default=60.0, metavar="S",
                        help="how long the video lasts (default 60; kept between 30 and 90)")
    parser.add_argument("--fps-out", type=int, default=30, choices=(24, 25, 30), help="frame rate of the video (default 30)")
    parser.add_argument("--max-width", type=int, default=1280, metavar="PX", help="shrink wider pictures to this (default 1280)")
    parser.add_argument("--out", type=Path, default=REPO / "docs" / "servo-cafe-run.mp4",
                        help="the MP4 to write (default docs/servo-cafe-run.mp4)")
    parser.add_argument("--no-run", action="store_true", help="only film the camera: send no reset and no run")
    parser.add_argument("--seconds", type=float, default=30.0, metavar="N", help="how long to film with --no-run (default 30)")
    args = parser.parse_args()
    if args.fps_capture <= 0:
        parser.error("--fps-capture must be more than 0")

    ffmpeg, codec = find_ffmpeg()   # before the run: do not film four minutes and then fail to save
    frames, summary, passed = asyncio.run(record(args))
    if not frames:
        sys.exit("No frames were filmed, so there is no video to write.")
    count, seconds, speed = encode(frames, args.out, ffmpeg, codec, video_s=args.target_seconds, fps=args.fps_out,
                                   summary=summary, max_width=args.max_width)
    if summary:
        print()
        print(summary)
    print(f"wrote {args.out}: {seconds:.1f} s, {count} frames at {args.fps_out} fps "
          f"({len(frames)} camera frames, {speed:.2f}x speed, {args.out.stat().st_size / 1e6:.1f} MB, {codec} from {ffmpeg})")
    if args.no_run:
        return 0
    print("PASS" if passed else "FAIL")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
