"""External views for the dishwasher, plate transfer and countertop in kitchen.usda."""

import json
import math
import os
from pathlib import Path

from demo_camera import CAMERA, DemoCamera as _Recorder


# Eye and target are world metres. Lens lengths use the recorder's 36 mm gate.
# These are separate camera cuts. Interpolating the eye between them would
# cross the arm, the open door, or the wall cabinet above the counter.
VIEWS = {
    "wide":     ((.38, -1.48, 1.57), (1.17, .575, .68), 21.0),
    "handle":   ((1.26, -.24, .93), (1.818, .655, .570), 27.0),
    "open":     ((.64, -1.34, 1.28), (1.49, .565, .45), 26.0),
    "rack":     ((1.71, 1.51, 1.15), (1.82, .59, .49), 26.0),
    "pick":     ((1.51, .62, .70), (1.84, .465, .516), 22.0),
    "close":    ((1.70, 1.65, 1.54), (1.53, .565, .53), 20.6),
    "drive":    ((1.88, -.54, 2.22), (.92, .86, .68), 20.8),
    "place":    ((1.055, 1.68, 1.36), (1.30, 1.98, .867), 24.0),
    "finish":   ((1.91, .47, 2.38), (1.17, 1.48, .78), 20.0),
}


class DemoCamera(_Recorder):
    """One 30 Hz RGB render product. Call aim(t, q, plate) before rendering."""

    def __init__(self, stage, path):
        from pxr import Gf, Usd, UsdGeom

        super().__init__(stage, path)
        self._stage, self._gf, self._usd = stage, Gf, Usd
        self._events = Path(os.environ.get("TRIAL") or self.path.parent) / "events.jsonl"
        self._ref = None
        self._view = None
        self._last_time = None
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            camera = UsdGeom.Camera.Get(stage, CAMERA)
            self._matrix = camera.GetOrderedXformOps()[0]
            self._lens = camera.GetFocalLengthAttr()
            camera.GetClippingRangeAttr().Set(Gf.Vec2f(.014, 30.0))
        self._set_view("wide", 0.0)

    def _route_time(self, t):
        # The controller writes one line per reference. Use its own progress
        # even if startup takes longer, or the trajectory is slowed down.
        try:
            with self._events.open("rb") as f:
                f.seek(max(0, f.seek(0, os.SEEK_END) - 4096))
                for line in reversed(f.readlines()):
                    if line.startswith(b"{") and line.endswith(b"\n"):
                        self._ref = float(json.loads(line)["ref"])
                        break
        except (FileNotFoundError, ValueError, KeyError):
            pass
        if self._ref is not None:
            return self._ref
        return 0.0 if "TRIAL" in os.environ else max(0.0, t - 4.0)

    def _set_view(self, name, t, offset=(0., 0., 0.)):
        gf = self._gf
        eye, center, lens = VIEWS[name]
        target = gf.Vec3d(*center) + gf.Vec3d(*map(float, offset))
        cut = self._view != name
        if not cut:
            dt = max(0., t - self._last_time)
            target = self._target + (target - self._target) * (1. - math.exp(-dt / .13))
        self._last_time = t
        if not cut and (target - self._target).GetLength() < .00005:
            return
        if cut:
            print(f"Kitchen camera {t:.3f}s  {name}", flush=True)
        self._view, self._target = name, target
        transform = gf.Matrix4d().SetLookAt(gf.Vec3d(*eye), target, gf.Vec3d.ZAxis())
        with self._usd.EditContext(self._stage, self._stage.GetSessionLayer()):
            self._matrix.Set(transform.GetInverse())
            if cut:
                self._lens.Set(lens)

    def aim(self, t, q, plate):
        """Choose the framing from the route clock, measured base and actual dish."""
        u = self._route_time(t)
        x, y, z = plate[:3]
        if u < 3.35:
            shot = "wide"
        elif u < 14.2:
            shot = "handle"
        elif u < 31.0:
            shot = "open"
        elif u < 53.6 or (u < 62.35 and x > 1.98):
            # A rack which failed to extend should remain visible.
            shot = "rack"
        elif u < 62.35 and x > 1.735 and z > .32:
            # Look through the gap between the idle left hand and the rim.
            # Follow the lift, but keep the rack in shot for depth perception.
            return self._set_view("pick", t, (
                max(-.055, min(.055, x - 1.84)),
                max(-.05, min(.05, y - .47)),
                max(-.06, min(.123, .82 * (z - .443))),
            ))
        elif u < 79.5:
            shot = "close"
        elif u < 96.8 or y < 1.70:
            # Only pan the optical axis. The stationary eye keeps chassis
            # movement legible against the stove, worktop and floor.
            return self._set_view("drive", t, (
                .60 * (q[0] - .63), .65 * (q[1] - .575), 0.,
            ))
        elif u < 109.0:
            return self._set_view("place", t, (
                max(-.085, min(.085, .6 * (x - 1.29))),
                max(-.070, min(.070, .6 * (y - 1.98))),
                max(-.04, min(.05, .6 * (z - .865))),
            ))
        else:
            shot = "finish"
        self._set_view(shot, t)
