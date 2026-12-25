"""Attach a measured kitchen telemetry strip below the 30 Hz external view."""

import argparse
from fractions import Fraction
from functools import lru_cache
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import av
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from audit import HZ, audit, load, tilt


WIDTH, HEIGHT, STRIP, FPS = 1280, 720, 104, 30
INK, TEXT, MUTED = "#0e1d2c", "#f4f9ff", "#b0c5d7"
TEAL, RULE, AMBER = "#62e0d3", "#344b60", "#ffc17a"
# Reference time controls the command label only. Physics measurements and
# playback time always follow the actual simulation timestamps in scene.jsonl.
PHASES = (
    (0., "门把手定位"), (6., "拉动门把手"), (11., "左手开门"),
    (20.2, "右手开门"), (29., "上篮把手定位"), (39.5, "拉动上篮"),
    (52.7, "右手夹盘"), (61.7, "提盘调平"), (65.2, "关门回篮"),
    (79.7, "收臂抬升"), (83.7, "底盘转向"), (89.7, "接近台面"),
    (96.7, "餐盘定位"), (99.7, "下放餐盘"), (101.7, "松爪撤手"),
    (103.7, "静置检查"),
)


def records(path):
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            yield json.loads(line)


class Telemetry:
    def __init__(self, directory):
        data = load(directory / "trace.jsonl")
        self.report = json.loads((directory / "audit.json").read_text(encoding="utf-8"))
        checked = audit(data)
        if any(self.report[key] != checked[key] for key in ("frames", "hz", "success", "metrics")):
            raise ValueError("audit.json does not match trace.jsonl. Run audit.py on this capture.")

        samples = list(records(directory / "scene.jsonl"))
        self.t = np.asarray([s["t"] for s in samples])
        if (not samples or not np.isfinite(self.t).all()
                or any(s["frame"] != i for i, s in enumerate(samples))
                or not np.allclose(np.diff(self.t), 1 / FPS, atol=1e-6, rtol=0)):
            raise ValueError("Expected contiguous, timestamped 30 Hz camera samples")

        # The annotator may need warm-up renders. Find the corresponding 60 Hz
        # physics samples by time, then cross-check their measured joint states.
        idx = np.rint((self.t - data["t"][0]) * HZ).astype(int)
        if (idx.min() < 0 or idx.max() >= len(data["t"])
                or not np.allclose(self.t, data["t"][idx], atol=1e-6, rtol=0)
                or not np.allclose([s["q"] for s in samples], data["q"][idx], atol=1e-6, rtol=0)):
            raise ValueError("Camera samples do not match the measured physics states")
        self.door = tilt(data["door"])[idx]
        self.rack = 1000 * (data["rack"][0, 0] - data["rack"][idx, 0])
        self.height = 1000 * data["plate"][idx, 2]
        self.angle = tilt(data["plate"])[idx]
        # One simultaneous sample for both fingers and the worktop. Combining
        # successive readings could incorrectly suggest bilateral contact.
        self.contact = data["contact"][idx].astype(bool)

        events = [(e["t"], e["ref"]) for e in records(directory / "events.jsonl")]
        if not events or not np.isfinite(events).all():
            raise ValueError("Missing or invalid controller timestamps")
        ts, ref = np.asarray(events).T
        if np.any(np.diff(ts) < 0) or ts[0] > self.t[-1] or ts[-1] < self.t[0]:
            raise ValueError("Controller events are unordered or outside the video")
        # ROS timestamps are quantized to integer nanoseconds.
        j = np.searchsorted(ts, self.t + 1e-9, side="right") - 1
        u = np.where(j >= 0, ref[j], -1.)
        self.labels = np.array(["等待指令"] + [name for _, name in PHASES])[
            np.searchsorted([t for t, _ in PHASES], u, side="right")]
        self.first = int(np.searchsorted(self.t, ts[0] - .85 - 1e-9))

    def panel(self, i):
        image = background(*self.contact[i]).copy()
        draw = ImageDraw.Draw(image)
        elapsed = self.t[i] - self.t[self.first]
        text(draw, 23, 66, self.labels[i], 25, chinese=True, limit=156)
        text(draw, 275, 68, f"{elapsed:.1f} s", 18, MUTED, right=True, limit=92)
        for x, value, unit in ((316, self.door[i], "°"), (461, self.rack[i], " mm"),
                               (638, self.height[i], " mm"), (816, self.angle[i], "°")):
            text(draw, x, 67, f"{round(float(value), 1) + 0.:.1f}{unit}", 24,
                 limit=144 if unit == " mm" else 113)
        progress = (i - self.first + 1) / (len(self.t) - self.first)
        draw.rectangle((0, STRIP - 4, max(0, round(progress * WIDTH) - 1), STRIP - 1), fill=TEAL)
        return image


@lru_cache(None)
def font(size, chinese):
    if chinese:
        return ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc", size, index=2)
    return ImageFont.truetype("DejaVuSans.ttf", size)


def text(draw, x, y, label, size, color=TEXT, *, chinese=False, right=False, limit=None):
    face = font(size, chinese)
    while limit and face.getlength(label) > limit and size > 14:
        size -= 1
        face = font(size, chinese)
    if limit and face.getlength(label) > limit:
        raise ValueError(f"Value too wide for the telemetry strip: {label}")
    draw.text((x, y), label, fill=color, font=face, anchor="rm" if right else "lm")


@lru_cache(8)
def background(left, right, table):
    panel = Image.new("RGB", (WIDTH, STRIP), INK)
    draw = ImageDraw.Draw(panel)
    for x in (294, 439, 616, 794, 938):
        draw.line((x, 18, x, 83), fill=RULE)
    text(draw, 23, 28, "FR3 DUO  /  OCS2 WBC", 16, TEAL, limit=176)
    text(draw, 275, 28, "指令阶段", 16, MUTED, chinese=True, right=True)
    for x, label in ((316, "机门开角"), (461, "上篮拉出距离"), (638, "盘心高度"),
                     (816, "盘面倾角"), (960, "右爪与盘接触"), (1145, "盘与台面接触")):
        text(draw, x, 28, label, 17, MUTED, chinese=True)
    for x, name, touching, color in ((960, "左指", left, TEAL), (1043, "右指", right, TEAL),
                                    (1145, "接触" if table else "未接触", table, AMBER)):
        draw.ellipse((x, 60, x + 13, 73), fill=color if touching else INK,
                     outline=color if touching else MUTED, width=2)
        text(draw, x + 22, 66, name, 20, color if touching else MUTED, chinese=True)
    return panel


def join(frame, strip, index):
    if (frame.width, frame.height, frame.format.name) != (WIDTH, HEIGHT, "yuv420p"):
        raise ValueError("Expected a 1280 × 720 YUV420P recording from kitchen_camera.py")
    panel = av.VideoFrame.from_image(strip).reformat(format="yuv420p", dst_colorspace="ITU709")
    result = av.VideoFrame(WIDTH, HEIGHT + STRIP, "yuv420p")
    for src, extra, dest in zip(frame.planes, panel.planes, result.planes):
        view = np.frombuffer(dest, np.uint8).reshape(dest.height, dest.line_size)
        for plane, top in ((src, 0), (extra, src.height)):
            pixels = np.frombuffer(plane, np.uint8).reshape(plane.height, plane.line_size)
            view[top:top + plane.height, :plane.width] = pixels[:, :plane.width]
    result.pts, result.time_base = index, Fraction(1, FPS)
    return result


def render(directory, output):
    if output.exists():
        raise FileExistsError(output)
    data = Telemetry(directory)
    count = len(data.t)
    with TemporaryDirectory(dir=output.parent) as tmp:
        movie = Path(tmp) / "kitchen.mp4"
        with av.open(str(directory / "scene.mp4")) as video, av.open(
                str(movie), "w", options={"movflags": "+faststart"}) as dst:
            stream = video.streams.video[0]
            if stream.average_rate != FPS or stream.frames not in (0, count):
                raise ValueError("scene.mp4 rate or frame count does not match scene.jsonl")
            codec = dst.add_stream("libx264", rate=FPS)
            codec.width, codec.height, codec.pix_fmt = WIDTH, HEIGHT + STRIP, "yuv420p"
            codec.options = {"crf": "17", "preset": "veryfast", "threads": "5"}
            context = codec.codec_context
            context.colorspace = context.color_primaries = context.color_trc = 1
            decoded = 0
            for i, frame in enumerate(video.decode(stream)):
                if not i:
                    origin = frame.time
                if i >= count or abs((frame.time - origin) - i / FPS) > 1e-4:
                    raise ValueError(f"Discontinuous video at frame {i}")
                if i >= data.first:
                    dst.mux(codec.encode(join(frame, data.panel(i), i - data.first)))
                decoded += 1
            if decoded != count:
                raise ValueError(f"Decoded {decoded} frames for {count} telemetry samples")
            dst.mux(codec.encode())
        movie.rename(output)
    print(f"{output}   {(count - data.first) / FPS:.2f} s   audit.success={data.report['success']}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    render(**vars(parser.parse_args()))
