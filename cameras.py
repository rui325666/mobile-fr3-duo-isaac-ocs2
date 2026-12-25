"""Capture the head ZED left eye and both wrist D405s on Isaac Sim 5.1."""

import json
from layout import ASSET

import numpy as np


PROFILE = ASSET / "sensors/franka_vision_and_manipulation_kit.json"
CHANNELS = {
    "head": "head_zed_left_rgb",
    "left": "left_wrist_d405_rgb",
    "right": "right_wrist_d405_rgb",
}
SIZE = 256


class Cameras:
    """Create before reset, initialize afterwards and read after each render."""

    def __init__(self, stage, root):
        from pxr import Gf, Usd, UsdGeom

        devices = {d["logical_name"]: d for d in json.loads(PROFILE.read_text())["devices"]}
        robot = stage.GetPrimAtPath(root)
        if not robot:
            raise ValueError(f"Missing robot reference at {root}")
        frames = {}
        for prim in Usd.PrimRange(robot):
            if prim.IsA(UsdGeom.Xform):
                frames.setdefault(prim.GetName(), []).append(prim.GetPath())
        self.paths = {}
        self.products = {}
        self.annotators = {}
        for channel, name in CHANNELS.items():
            device = devices[name]
            optical = device["frame_name_suffix"]
            matches = frames.get(optical, [])
            if len(matches) != 1:
                raise RuntimeError(f"Expected one {optical} under {root}, found {len(matches)}")
            path = matches[0].AppendChild("RGB")
            cam = UsdGeom.Camera.Define(stage, path)
            # ROS optical has +Z forward and +Y down. USD has -Z forward, +Y up.
            cam.MakeMatrixXform().Set(Gf.Matrix4d().SetRotate(Gf.Quatd(0, 1, 0, 0)))
            # Preserve the official synthetic horizontal FOV with square pixels.
            # This extends the vertical field instead of stretching the source.
            calibration = device["simulation_calibration"]
            width = calibration["resolution_hw"][1]
            fx = calibration["focal_length_px"][0]
            aperture = 20.955
            cam.CreateHorizontalApertureAttr(aperture)
            cam.CreateVerticalApertureAttr(aperture)
            cam.CreateFocalLengthAttr(aperture * fx / width)
            cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 20.0))
            self.paths[channel] = str(path)

    def initialize(self):
        import omni.replicator.core as rep

        if self.products:
            raise RuntimeError("RGB capture is already initialized")
        for key, path in self.paths.items():
            product = rep.create.render_product(path, (SIZE, SIZE), name=f"fr3_{key}")
            self.products[key] = product
            annotator = rep.AnnotatorRegistry.get_annotator("rgb", device="cpu")
            annotator.attach([product])
            self.annotators[key] = annotator

    def read(self):
        """Return independent, contiguous RGB frames, or None during warm-up."""
        if len(self.annotators) != len(CHANNELS):
            return None
        images = {}
        for key, annotator in self.annotators.items():
            frame = annotator.get_data()
            if frame is None or not np.size(frame):
                return None
            if frame.dtype != np.uint8 or frame.shape not in ((SIZE, SIZE, 4), (SIZE, SIZE, 3)):
                raise RuntimeError(f"Unexpected {key} RGB data: {frame.shape}, {frame.dtype}")
            images[key] = frame[..., :3].copy()
        return images

    def close(self):
        for key, annotator in self.annotators.items():
            annotator.detach([self.products[key].path])
        self.annotators.clear()
        for product in self.products.values():
            product.destroy()
        self.products.clear()
