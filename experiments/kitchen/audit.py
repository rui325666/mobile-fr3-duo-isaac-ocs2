"""Offline closed-start dishwasher audit, aligned to the 2026-12-19 metrics.

Run python audit.py trace.jsonl -o audit.json. Exit 0 means complete, 1
incomplete, 2 invalid telemetry. Only measured data is used. The first sample
is the baseline. Event times use the input clock and refer to the beginning
of a qualifying continuous run. Quaternions are xyzw in world coordinates.
"""

import argparse
import json
from pathlib import Path

import numpy as np


HZ = 60
SHAPES = dict(t=(), q=(20,), tcp=(2, 7), pads=(4, 3), force=(4,),
              door=(7,), rack=(7,), plate=(7,), contact=(3,))
REVIEW_ANGLE = 14.121239491683525  # Dec 20 screenshot, trial 20 frame 3283


def load(path):
    columns = {k: [] for k in SHAPES}
    with path.open(encoding="utf-8") as f:
        for line_no, line in enumerate(f, 1):
            try:
                row = json.loads(line)
                for k, shape in SHAPES.items():
                    value = np.asarray(row[k], dtype=float)
                    if value.shape != shape or not np.isfinite(value).all():
                        raise ValueError(f"expected finite {k} of shape {shape}")
                    columns[k].append(value)
            except (KeyError, TypeError, ValueError) as e:
                raise ValueError(f"line {line_no}: {e}") from e
    data = {k: np.asarray(v) for k, v in columns.items()}
    t = data["t"]
    if len(t) < 2 or not np.allclose(np.diff(t), 1 / HZ, atol=.0001, rtol=0):
        raise ValueError("Expected an uninterrupted 60 Hz trace with a baseline and at least one step")
    if data["force"].min() < 0 or not np.isin(data["contact"], [0, 1]).all():
        raise ValueError("Expected nonnegative contact forces and three binary plate contacts")
    for k in ("tcp", "door", "rack", "plate"):
        norm = np.linalg.norm(data[k][..., 3:], axis=-1)
        if np.max(np.abs(norm - 1)) >= .002:
            raise ValueError(f"Invalid quaternion in {k}")
    return data


def runs(mask):
    """Half-open true intervals [a, b), including runs at the trace edges."""
    return np.flatnonzero(np.diff(np.r_[False, mask, False])).reshape(-1, 2)


def longest(mask):
    return max((int(b - a) for a, b in runs(mask)), default=0)


def first(mask, count=1, start=1):
    if start is not None:
        for a, b in runs(mask[start:]):
            if b - a >= count:
                return int(start + a)
    return None


def after(index, count):
    return None if index is None else index + count


def tilt(pose):
    return np.degrees(np.arccos(np.clip(1 - 2 * (pose[:, 3]**2 + pose[:, 4]**2), -1, 1)))


def rounded(x):
    return None if x is None else round(float(x), 4)


def audit(data):
    t = data["t"]
    door = tilt(data["door"])
    rack_x = data["rack"][:, 0]
    rack = (rack_x[0] - rack_x) * 1000
    xyz = data["plate"][:, :3]
    inc = tilt(data["plate"])
    lift = (xyz[:, 2] - xyz[0, 2]) * 1000
    contact = data["contact"].astype(bool)
    touch = contact[:, :2].any(axis=1)
    both = contact[:, :2].all(axis=1)
    table = contact[:, 2]
    # The official Robotiq log contains tip link origins, not the original
    # GelSight pad bodies. Use measured link midpoints, with no pose correction.
    gap = np.linalg.norm(data["pads"][:, 2:].mean(axis=1) - xyz, axis=1) * 1000
    start_ok = bool(door[0] < 3)
    open_mask = door >= 77
    out_mask = rack > 240
    raised_mask = both & (lift > 120) & (door > 65)
    pickup = raised_mask & (inc < 15)
    closed = door < 4
    home = np.abs(rack) < 25
    opened = first(open_mask, 60)
    pulled = first(out_mask, 6, after(opened, 60))
    raised = first(raised_mask, 6, after(pulled, 6))
    lifted = first(pickup, 6, after(pulled, 6))
    joint = first(closed & home, 60, after(lifted, 6))
    events = dict(open=opened, rack_out=pulled, right_contact=first(touch),
                  plate_both=first(both), raised=raised, lift_clear=lifted,
                  closing=first(door < 67, 6, after(opened, 60)),
                  rack_returned=first(home, 6, after(pulled, 6)),
                  door_closed=first(closed, 60, after(opened, 60)),
                  closed_after_pickup=joint, counter_contact=first(table))

    # Require loaded counter contact before release. Sleeping plates may stop
    # reporting impulses, so later support is assessed by pose stability.
    attempted = first(table & touch, 1, after(lifted, 6))
    support = max_gap = lost_ticks = None
    if lifted is not None:
        carried = slice(lifted, after(attempted, 1))
        max_gap = gap[carried].max()
        lost_ticks = longest(~touch[carried])
        if attempted is not None and max_gap < 100 and lost_ticks <= 5:
            support = attempted
    release = first(~touch, 6, after(support, 1))
    ordered = support is not None and joint is not None and joint + 60 <= support
    radius = 1000 * np.linalg.norm(xyz[:, :2] - [1.27, 1.99], axis=1)
    height_error = 1000 * np.abs(xyz[:, 2] - .802)
    target = (radius < 120) & (height_error < 6) & (inc < 1)
    stable = np.zeros(len(t), dtype=bool)
    if release is not None:
        for a, b in runs(target & ~touch):
            for end in range(max(a, release) + 119, b):
                delta = xyz[end-119:end+1] - xyz[end]
                stable[end] = np.max(np.sum(delta**2, axis=1)) < .001**2
    full = stable & closed & home & ordered & start_ok
    placed_end = first(stable)
    full_end = first(full)
    displaced = first(~target, 1, after(placed_end, 1))
    events.update(counter_with_touch=attempted, support=support, release=release,
                  place=after(placed_end, -119), full=after(full_end, -119), place_lost=displaced)
    checks = dict(closed_start=start_ok, open=opened is not None, rack=pulled is not None,
                  lift=lifted is not None, close=events["door_closed"] is not None,
                  ordered=joint is not None, carried_to_counter=support is not None,
                  closed_before_support=ordered, released_after_support=release is not None,
                  place=bool(stable[-1]), full=bool(full[-1]), place_ever=placed_end is not None,
                  full_ever=full_end is not None, displaced_after_place=displaced is not None)

    # Also report the later, less restrictive screenshot review independently.
    review_mask = door <= REVIEW_ANGLE + 1e-7
    reached = first(review_mask, 1, after(opened, 60))
    held = False
    if lifted is not None and reached is not None and reached >= lifted + 6:
        interval = slice(lifted, reached + 1)
        held = bool(touch[reached] and gap[interval].max() < 100 and longest(~touch[interval]) <= 5)
    counter = events["counter_contact"]
    clear = first(~touch, 1, counter)
    stayed = bool(clear is not None and not touch[clear:].any() and xyz[clear:, 2].min() > .79)
    review = dict(door_limit_deg=REVIEW_ANGLE, reached=reached is not None,
                  closed_end=bool(review_mask[-1]), held_at_close=held, released_on_counter=stayed,
                  ordered_full=bool(start_ok and held and stayed and reached < counter))
    events.update(review_closed=reached, review_released=clear)

    metrics = dict(door_start_deg=door[0], door_peak_deg=door.max(), door_final_deg=door[-1],
                   rack_peak_mm=rack.max(), rack_final_mm=rack[-1], plate_peak_mm=lift.max(),
                   plate_final_mm=lift[-1], plate_min_tilt_deg=inc.min(), plate_final_tilt_deg=inc[-1],
                   plate_peak_with_both_mm=lift[both].max() if both.any() else None,
                   plate_both_s=both[1:].sum()/HZ, longest_open_s=longest(open_mask[1:])/HZ,
                   longest_rack_out_s=longest(out_mask[1:])/HZ, longest_level_lift_s=longest(pickup[1:])/HZ,
                   longest_plate_both_s=longest(both[1:])/HZ, target_radius_mm=radius[-1],
                   target_height_error_mm=height_error[-1], transport_gap_max_mm=max_gap,
                   final_2s_drift_mm=1000*np.linalg.norm(xyz[-120:]-xyz[-1], axis=1).max() if len(t)>=120 else None)
    metrics = {k: rounded(v) for k, v in metrics.items()}
    metrics.update(plate_final_xyz_m=xyz[-1].round(7).tolist(), longest_transport_loss_ticks=lost_ticks,
                   fingertip_peak_N=data["force"].max(axis=0).round(4).tolist(),
                   closest_right_tcp_mm=rounded(1000*np.linalg.norm(data["tcp"][:, 1, :3]-xyz, axis=1).min()))
    thresholds = dict(door_ge77_any=bool(open_mask.any()), rack_gt240_any=bool(out_mask.any()),
                      level_lift_ticks=int(pickup.sum()), end_closed_returned=bool(closed[-1] and home[-1]))
    reasons = [
        (start_ok, "起点门角不小于 3°，无法按闭门起始任务验收"),
        (opened is not None, "门角未连续 1 秒达到 77°"),
        (pulled is not None, "开门后上篮未连续 0.1 秒拉出超过 240 mm"),
        (raised is not None, "拉篮后未连续 0.1 秒以右手双指接触并抬盘超过 120 mm，同时保持门角大于 65°"),
        (lifted is not None, "双指抬盘期间未连续 0.1 秒保持盘面倾角小于 15°"),
        (joint is not None, "抬盘后门角小于 4° 且上篮回位误差小于 25 mm 未持续 1 秒"),
        (attempted is not None, "未检测到右手仍接触盘子时盘子已受目标台面支撑"),
        (support is not None, "抬盘至落台期间右指中点距盘心达到 100 mm 或连续 6 帧失去右指接触"),
        (ordered, "首次带载落台早于门和上篮稳定归位"),
        (release is not None, "台面支撑后未连续 0.1 秒松开右指"),
        (checks["place"], "结束前 2 秒未满足松爪、目标位置、高度、倾角和漂移要求"),
        (thresholds["end_closed_returned"], "末帧门或上篮未保持归位"),
    ]
    failure = next((msg for passed, msg in reasons if not passed), None)
    return dict(success=checks["full"], first_failure=failure, frames=len(t), hz=HZ,
                first_s={k: None if i is None else rounded(t[i]) for k, i in events.items()},
                checks=checks, metrics=metrics, raw_thresholds=thresholds, review_20261220=review,
                gap_measurement="Midpoint of right fingertip rigid-body origins to plate center")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("-o", "--output", type=Path)
    args = parser.parse_args()
    try:
        report = audit(load(args.trace))
        text = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
        if args.output:
            args.output.write_text(text + "\n", encoding="utf-8")
        print(text)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    return 0 if report["success"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
