"""Trim an Isaac Sim overview to the motion sequence and add measured joint data."""

import argparse
from bisect import bisect_right
from functools import lru_cache
import json
from pathlib import Path

import av
import numpy as np
from PIL import Image, ImageDraw, ImageFont


WIDTH, HEIGHT, SCALE = 420, 720, 2
INK, TEXT, MUTED, RULE = "#101b28", "#f4f8fc", "#b0c1d1", "#314457"
LEFT, RIGHT = "#63e6d4", "#ffbb78"


@lru_cache(maxsize=64)
def font(size, bold):
    suffix = "Bold" if bold else "Regular"
    try:
        return ImageFont.truetype(f"Lato-{suffix}.ttf", size * SCALE)
    except OSError:
        return ImageFont.truetype("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf", size * SCALE)


def angle(value):
    """Display a signed angle with a stable zero."""
    return "0.0°" if abs(value) < 0.05 else f"{value:+.1f}°".replace("-", "−")


class Telemetry:
    def __init__(self, samples, sequence):
        if not sequence.get("passed") or sequence.get("controller") != "ocs2_wbc_controller/Ocs2WbcController":
            raise ValueError("Require a validated WBC sequence")
        self.start = sequence["start_s"]
        self.end = sequence["end_s"]
        self.steps = sequence["steps"]
        self.onsets = [s["start_s"] for s in self.steps]
        if not self.steps or self.onsets != sorted(self.onsets) or self.start >= self.end:
            raise ValueError("Expected an ordered sequence with at least one step")
        for step in self.steps:
            if not step["label"] or step["start_s"] >= step["end_s"]:
                raise ValueError(f"Invalid motion step {step}")

        self.t = np.asarray([s["t"] for s in samples], dtype=float)
        self.q = np.asarray([s["q"] for s in samples], dtype=float)
        if (not samples or self.q.shape != (len(samples), 20)
                or not np.isfinite(self.q).all() or not np.isfinite(self.t).all()
                or np.any(np.diff(self.t) <= 0)
                or any(s["frame"] != i for i, s in enumerate(samples))):
            raise ValueError("Expected one sequential, timestamped, finite 20-position sample per video frame")
        if self.start < self.t[0] or self.end > self.t[-1]:
            raise ValueError("Video telemetry does not cover the requested motion sequence")

        # ROS stamps use integer nanoseconds. Allow for their conversion to
        # float so a frame exactly on a trim boundary is retained.
        self.first = int(np.searchsorted(self.t, self.start - 0.5 - 1e-9))
        self.stop = int(np.searchsorted(self.t, self.end + 0.35 + 1e-9, side="right"))
        self.clip = slice(self.first, self.stop)
        # Use the final measurement at or before the first action as reference.
        initial = self.q[np.searchsorted(self.t, self.start + 1e-9, side="right") - 1]
        self.base = 1000 * np.linalg.norm(self.q[:, :2] - initial[:2], axis=1)
        self.lift = 1000 * self.q[:, 3]
        self.delta = np.degrees(self.q[:, 4:18] - initial[4:18])
        self.bar_range = max(5.0, np.max(np.abs(self.delta[self.clip])))
        self.times = self.t[self.clip] - self.t[self.first]
        self.history = []
        for values, x in ((self.base, 28), (self.lift, 224)):
            data = values[self.clip]
            span = max(float(np.ptp(data)), 10.0)
            self.history.append(list(zip(x + self.times * 168 / self.times[-1],
                                         309 - (data - data.min()) * 44 / span)))

    def panel(self, i):
        image = Image.new("RGB", (WIDTH * SCALE, HEIGHT * SCALE), INK)
        d = ImageDraw.Draw(image)

        def text(x, y, s, size, color=TEXT, align="l", bold=True, limit=0):
            face = font(size, bold)
            while limit and face.getlength(s) > limit * SCALE and size > 13:
                size -= 1
                face = font(size, bold)
            if limit and face.getlength(s) > limit * SCALE:
                raise ValueError(f"Shorten the step label: {s}")
            d.text((x * SCALE, y * SCALE), s, fill=color, font=face, anchor=align + "m")

        def line(x, y, end, color=RULE, thickness=1):
            d.line((x * SCALE, y * SCALE, end * SCALE, y * SCALE), fill=color,
                   width=round(thickness * SCALE))

        # Sequence timing comes from the supplied markers. All positions come
        # from the aligned measured q vector, never from requested setpoints.
        t = self.t[i]
        index = max(0, bisect_right(self.onsets, t) - 1)
        step = self.steps[index]
        text(28, 37, "Mobile FR3 Duo", 33)
        text(29, 74, "FaSim OCS2 WBC", 18, LEFT)
        text(392, 74, f"{self.times[i - self.first]:.2f} s", 18, MUTED, "r")
        line(28, 99, 392)
        text(28, 125, f"STEP  {index + 1:02d}  /  {len(self.steps):02d}", 14, MUTED)
        text(28, 155, step["label"], 25, limit=364)
        stride = 370 / len(self.steps)
        for j, item in enumerate(self.steps):
            x = 28 + j * stride
            width = stride - 6
            fraction = np.clip((t - item["start_s"]) / (item["end_s"] - item["start_s"]), 0, 1)
            line(x, 185, x + width, RULE, 4)
            if fraction:
                line(x, 185, x + width * fraction, LEFT, 4)

        # Each sparkline spans the entire trimmed clip. The right end of the
        # trace tracks the current timestamp on a fixed scale.
        for j, (title, value) in enumerate((("Base displacement", self.base[i]),
                                            ("Lift position", self.lift[i]))):
            x = 28 + j * 196
            text(x, 217, title, 17, MUTED, limit=168)
            number = f"{value:.1f}"
            text(x, 247, number, 28)
            units_x = x + font(28, True).getlength(number) / SCALE + 6
            text(units_x, 251, "mm", 15, MUTED)
            line(x, 311, x + 168)
            points = [(round(a * SCALE), round(b * SCALE))
                      for a, b in self.history[j][:i - self.first + 1]]
            if len(points) > 1:
                d.polygon([(points[0][0], 311 * SCALE), *points, (points[-1][0], 311 * SCALE)],
                          fill="#183a44")
                d.line(points, fill=LEFT, width=2 * SCALE, joint="curve")
            a, b = points[-1]
            r = 3 * SCALE
            d.ellipse((a - r, b - r, a + r, b + r), fill=LEFT)
        line(28, 334, 392)
        text(28, 362, "Joint change from start", 21, limit=364)
        for x, title, color, align in [(28, "LEFT ARM", LEFT, "l"), (392, "RIGHT ARM", RIGHT, "r")]:
            text(x, 395, title, 14, color, align)
        for row in range(7):
            y = 425 + row * 30
            text(210, y, f"J{row + 1}", 16, MUTED, "m")
            for x, column, side, color, align in [(28, 139, 0, LEFT, "l"), (392, 281, 7, RIGHT, "r")]:
                value = self.delta[i, row + side]
                text(x, y, angle(value), 18, TEXT, align, limit=68)
                line(column - 38, y, column + 38, RULE, 5)
                if abs(value) >= 0.05:
                    line(column, y, column + value * 38 / self.bar_range, color, 6)
                d.line([(column * SCALE, (y - 5) * SCALE), (column * SCALE, (y + 5) * SCALE)],
                       fill=MUTED, width=SCALE)
        line(28, 632, 392)
        text(28, 660, "Gripper angle", 19)
        for x, side, color, q in [(28, "L", LEFT, self.q[i, 18]), (224, "R", RIGHT, self.q[i, 19])]:
            text(x, 692, side, 17, color)
            text(x + 24, 691, f"{round(float(np.degrees(q)), 1) + 0.0:.1f}°", 22)
        return image.resize((WIDTH, HEIGHT), Image.Resampling.LANCZOS)


def paint(frame, panel):
    """Replace the reserved rightmost strip directly in the decoded YUV planes."""
    if frame.width != 1280 or frame.height != HEIGHT or frame.format.name != "yuv420p":
        raise ValueError("Expected 1280×720 yuv420p footage from DemoCamera")
    strip = av.VideoFrame.from_image(panel).reformat(format="yuv420p", dst_colorspace="ITU709")
    frame.make_writable()
    for dst, src in zip(frame.planes, strip.planes):
        a = np.frombuffer(dst, np.uint8).reshape(dst.height, dst.line_size)
        b = np.frombuffer(src, np.uint8).reshape(src.height, src.line_size)
        a[:, dst.width - src.width:dst.width] = b[:, :src.width]


def render(video, telemetry, sequence, output):
    samples = [json.loads(line) for line in telemetry.read_text().splitlines() if line.strip()]
    data = Telemetry(samples, json.loads(sequence.read_text()))
    if output.exists():
        raise FileExistsError(output)
    with av.open(str(video)) as source:
        stream = source.streams.video[0]
        if not np.allclose(np.diff(data.t), 1/float(stream.average_rate), atol=1e-6, rtol=0):
            raise ValueError("Camera timestamps do not match the frame rate")
        if stream.frames and stream.frames != len(samples):
            raise ValueError(f"Found {stream.frames} video frames and {len(samples)} telemetry samples")
        with av.open(str(output), "w", options={"movflags": "+faststart"}) as target:
            out = target.add_stream("libx264", rate=stream.average_rate)
            out.width, out.height, out.pix_fmt = 1280, HEIGHT, "yuv420p"
            out.options = {"crf": "16", "preset": "fast"}
            out.codec_context.colorspace = 1
            out.codec_context.color_primaries = 1
            out.codec_context.color_trc = 1
            count = 0
            for i, frame in enumerate(source.decode(stream)):
                if i < data.first:
                    continue
                if i >= data.stop:
                    break
                paint(frame, data.panel(i))
                frame.pts, frame.time_base = count, 1 / stream.average_rate
                frame.pict_type = 0
                target.mux(out.encode(frame))
                count += 1
            if count != data.stop - data.first:
                raise ValueError(f"Incomplete input. Decoded only {count} selected frames")
            target.mux(out.encode())
        print(f"Wrote {output} ({count} frames, {count / float(stream.average_rate):.2f} s)")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("video", "telemetry", "sequence", "output"):
        parser.add_argument(name, type=Path)
    render(**vars(parser.parse_args()))
