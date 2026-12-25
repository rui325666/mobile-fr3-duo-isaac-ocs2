"""Optional external camera for a silent, real-time-scale Isaac Sim demo MP4."""

import math
import os
from pathlib import Path
import shutil
import subprocess

import numpy as np


WIDTH, HEIGHT = 1280, 720
CAMERA = "/World/FR3DemoCamera"


class DemoCamera:
    """Create before reset, initialize afterwards, then write once per RGB tick.

    The view leaves room at right for telemetry. FR3_DEMO_SHIFT=0 centers
    the robot. No changes to lights, materials, visibility or physics are made.
    """

    def __init__(self, stage, path):
        from pxr import Gf, Usd, UsdGeom

        self.path = Path(path).expanduser().resolve()
        if self.path.exists():
            raise FileExistsError(self.path)
        self.ffmpeg = shutil.which(os.getenv("FR3_FFMPEG") or "ffmpeg")
        if not self.ffmpeg:
            raise RuntimeError("Set FR3_FFMPEG to an ffmpeg executable with libx264.")
        self.frames = 0
        self.product = self.annotator = self.encoder = None
        if stage.GetPrimAtPath(CAMERA):
            raise RuntimeError(f"Camera path already exists: {CAMERA}")

        # Front three-quarter view. All four corner rays intersect the grey
        # floor before its rim, keeping the horizon and sensor targets out.
        yaw = math.radians(-32)
        right = Gf.Vec3d(-math.sin(yaw), math.cos(yaw), 0)
        shift = float(os.getenv("FR3_DEMO_SHIFT", "0.575"))
        aim = Gf.Vec3d(0.33, 0, 0.805) + right * (0.14 + shift)
        eye = aim + Gf.Vec3d(math.cos(yaw), math.sin(yaw), 0) * 2.815 + Gf.Vec3d(0, 0, 1.625)
        view = Gf.Matrix4d().SetLookAt(eye, aim, Gf.Vec3d(0, 0, 1))
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            camera = UsdGeom.Camera.Define(stage, CAMERA)
            camera.MakeMatrixXform().Set(view.GetInverse())
            camera.CreateProjectionAttr(UsdGeom.Tokens.perspective)
            camera.CreateHorizontalApertureAttr(36.0)
            camera.CreateVerticalApertureAttr(36.0 * HEIGHT / WIDTH)
            camera.CreateFocalLengthAttr(34.0)
            camera.CreateClippingRangeAttr(Gf.Vec2f(0.1, 30.0))

    def initialize(self):
        import omni.replicator.core as rep

        if self.product is not None:
            raise RuntimeError("Demo camera already initialized")
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.product = rep.create.render_product(CAMERA, (WIDTH, HEIGHT), name="FR3Overview")
        self.annotator = rep.AnnotatorRegistry.get_annotator("rgb", device="cpu")
        self.annotator.attach([self.product])

    def _open_encoder(self):
        # Keep Kit's bundled libraries out of the external ffmpeg process.
        # A separate session lets the camera flush the MP4 on launcher Ctrl+C.
        env = os.environ.copy()
        env.pop("LD_LIBRARY_PATH", None)
        env.pop("LD_PRELOAD", None)
        return subprocess.Popen(
            [self.ffmpeg, "-hide_banner", "-loglevel", "error", "-n",
             "-f", "rawvideo", "-pix_fmt", "rgb24", "-s:v", f"{WIDTH}x{HEIGHT}",
             "-framerate", "30", "-i", "pipe:0", "-an",
             "-vf", "scale=out_color_matrix=bt709:out_range=tv",
             "-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709",
             "-c:v", "libx264", "-threads", "3", "-preset", "veryfast", "-crf", "16",
             "-pix_fmt", "yuv420p", "-movflags", "+faststart", "-f", "mp4", str(self.path)],
            stdin=subprocess.PIPE, env=env, start_new_session=True,
        )

    def write(self):
        """Consume the last render synchronously. Return False only during warm-up."""
        if self.annotator is None:
            raise RuntimeError("Initialize the demo camera before recording")
        frame = self.annotator.get_data()
        if frame is None or not frame.size:
            if self.frames:
                raise RuntimeError(f"Demo RGB missing after {self.frames} frames")
            return False
        if frame.dtype != np.uint8 or frame.shape not in ((HEIGHT, WIDTH, 3), (HEIGHT, WIDTH, 4)):
            raise RuntimeError(f"Invalid demo RGB {frame.shape} {frame.dtype}")
        if self.encoder is None:
            self.encoder = self._open_encoder()
        self.encoder.stdin.write(np.ascontiguousarray(frame[..., :3]))
        self.frames += 1
        return True

    def close(self):
        """Finalize the silent stream and release this camera's render product."""
        try:
            if self.encoder is not None:
                encoder, self.encoder = self.encoder, None
                try:
                    encoder.stdin.close()
                finally:
                    status = encoder.wait()
                if status:
                    raise RuntimeError(f"ffmpeg failed with status {status}: {self.path}")
                print(f"Demo MP4: {self.path}, {self.frames} frames at 30 fps", flush=True)
        finally:
            if self.product is not None:
                if self.annotator is not None:
                    self.annotator.detach([self.product.path])
                    self.annotator = None
                self.product.destroy()
                self.product = None
