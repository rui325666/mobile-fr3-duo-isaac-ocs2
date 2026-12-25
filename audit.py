"""Validate FR3 LeRobot v3 data locally. A second dataset for comparison is optional."""
import argparse
import io
import json
from pathlib import Path

import av
import numpy as np
import pyarrow.parquet as parquet
from PIL import Image

import fr3_schema as schema


def check(condition, message):
    if not condition:
        raise ValueError(message)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def compare_features(features, expected, source):
    check(set(features) == set(expected), f"{source} field mismatch: {set(features) ^ set(expected)}")
    for name, field in features.items():
        for attr in ("names", "dtype", "shape"):
            got, want = field[attr], expected[name][attr]
            if attr == "shape":
                got, want = list(got), list(want)
            check(got == want, f"{name}.{attr} differs from {source}")


def validate_features(features, reference=None):
    tactile = schema.TACTILE_TIME in features
    expected = schema.recording_features(tactile)
    for key in ("timestamp", "frame_index", "episode_index", "index", "task_index"):
        expected[key] = dict(dtype="float32" if key == "timestamp" else "int64", shape=[1], names=None)
    compare_features(features, expected, "fr3_schema.py")
    if reference is not None:
        other = read_json(reference / "meta/info.json")["features"]
        if not tactile:
            for key in (*schema.TACTILE_FEATURES, schema.TACTILE_TIME):
                other.pop(key, None)
        compare_features(features, other, str(reference))
    return tactile


def audit(root, contact=False, reference=None):
    info = read_json(root / "meta/info.json")
    check(info["codebase_version"] == "v3.0" and info["total_episodes"] > 0, "Expected nonempty LeRobot v3.0 dataset")
    tactile = validate_features(info["features"], reference)
    check(not contact or tactile, "--contact requires a tactile recording")
    n = 0
    fps = info["fps"]
    check(fps > 0, "Invalid frame rate")
    for i in range(info["total_episodes"]):
        stamps = np.asarray(read_json(root / f"meta/capture_{i:06d}.json")["stamp_ns"])
        check(stamps.ndim == 1 and stamps.size and stamps.dtype.kind in "iu", f"Invalid episode {i} timestamps")
        error = stamps - stamps[0] - np.arange(stamps.size) * 1e9 / fps
        check(np.max(abs(error)) < 2, f"Irregular episode {i} timestamps")
        n += stamps.size
    check(n == info["total_frames"], "Capture and metadata frame counts differ")
    print("dataset", root, "frames", n, "fps", fps, "schema validated", "reference", reference)

    peak = np.zeros(4)
    delta = np.zeros(4, dtype=int)
    neutral = {}
    rows = 0
    for file in sorted(root.glob("data/*/*.parquet")):
        for batch in parquet.ParquetFile(file).iter_batches(batch_size=64):
            rows += batch.num_rows
            for key, dim, starts in [("action", 20, (3, 10)), ("observation.state", 53, (18, 25))]:
                values = np.asarray(batch.column(key).to_pylist())
                check(values.shape == (batch.num_rows, dim) and np.isfinite(values).all(), f"Invalid {key}")
                for start in starts:
                    norm = np.linalg.norm(values[:, start:start + 4], axis=1)
                    check(np.allclose(norm, 1., atol=1e-4), f"Invalid quaternion in {key}")
            forces = values[:, -4:]
            check(np.all(forces >= 0), "Negative fingertip contact magnitude")
            peak = np.maximum(peak, forces.max(axis=0))
            if not tactile:
                continue
            for j, key in enumerate(schema.TACTILE_FEATURES):
                for f, item in zip(forces[:, j], batch.column(key).to_pylist(), strict=True):
                    with Image.open(io.BytesIO(item["bytes"])) as image:
                        pixels = np.asarray(image.convert("RGB"), dtype=np.int16)
                    check(pixels.shape == (120, 160, 3), f"Invalid tactile dimensions in {key}")
                    if f < .01:
                        neutral.setdefault(key, pixels)
                    if f > .1 and key in neutral:
                        delta[j] = max(delta[j], int(np.abs(pixels - neutral[key]).max()))
    check(rows == n, f"Expected {n} Parquet rows, found {rows}")
    print("peak touch N", peak.round(4), "optical change from no load (max pixel delta)", delta)
    if contact:
        check(np.min(peak) > .1 and np.min(delta) > 0, "Missing free-to-contact signal at one or more pads")
    for key in schema.RGB_FEATURES.values():
        count = 0
        for path in sorted((root / "videos" / key).glob("*/*.mp4")):
            with av.open(str(path)) as video:
                for frame in video.decode(video=0):
                    check((frame.height, frame.width) == (256, 256), f"Invalid RGB dimensions in {path}")
                    count += 1
        check(count == n, f"Expected {n} frames in {key}, decoded {count}")
        print(key, count, "decoded")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("--contact", action="store_true", help="require all pads to go from free to contact")
    parser.add_argument("--reference", type=Path, help="also compare fields against another dataset root")
    args = parser.parse_args()
    audit(args.dataset.resolve(), args.contact, args.reference)
