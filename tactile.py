"""Optional four-pad GelSight approximation for the unmodified rigid Robotiq.

Each pad uses a depth image from the corresponding fingertip and a measured
PhysX tip force. The gel deformation and optical model come from TacEx Taxim.
No collision or rigid body is added. The pressure/penetration relation is a
simulation estimate, not a hardware calibration or a FEM gel simulation.
"""

import importlib.util
import os
from pathlib import Path
import sys

import numpy as np


SIZE = (160, 120)
SIDES = ("left", "right")
KEYS = [f"gelsight_{a}_{f}" for a in SIDES for f in SIDES]
PAD_Z = 0.0285  # 24 mm minimum camera distance + 4.5 mm GelSight Mini height
NEAR, FAR = 0.024, 0.034
DEPS = Path(__file__).resolve().parent / ".deps"


def _taxim():
    """Load only TacEx's standalone optical backend, without a second Kit app."""
    import torch

    tacex = Path(os.getenv("TACEX_ROOT") or DEPS / "TacEx").expanduser()
    backend = tacex / "source/tacex/tacex/simulation_approaches/gpu_taxim/sim"
    profiles = tacex / "source/tacex_assets/tacex_assets/data/Sensors/GelSight_Mini/calibs"
    calib = profiles / "taxim/640x480"
    if not calib.is_dir():  # Some local TacEx trees omit the taxim subdirectory.
        calib = profiles / "640x480"
    for path in [backend / "__init__.py", backend / "taxim_torch.py",
                 *(calib / name for name in ("params.json", "dataPack.npz", "gelmap.npy",
                                               "polycalib.npz", "shadowTable.npz"))]:
        if not path.is_file():
            raise FileNotFoundError(f"Missing {path}. Run ./scripts/install_tactile.sh or set TACEX_ROOT.")
    scatter = DEPS / "torch-scatter"
    # Expose the isolated extension for its import only. Keep Isaac's PyTorch.
    if scatter.is_dir():
        sys.path.insert(0, str(scatter))
        try:
            import torch_scatter  # noqa: F401
        finally:
            sys.path.remove(str(scatter))
    elif importlib.util.find_spec("torch_scatter") is None:
        raise ImportError("torch_scatter is missing. Run ./scripts/install_tactile.sh.")
    spec = importlib.util.spec_from_file_location("fr3_taxim", backend / "__init__.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    return mod.TaximTorch(calib_folder=calib, device=device)


def _install(stage, body, finger):
    """Fit a virtual optical sensor to the actual collision mesh's inner face."""
    from pxr import Gf, UsdGeom, UsdPhysics

    part = finger + "_finger_tip"
    visual = body.GetChild(part)
    mesh = body.GetChild(part + "_1").GetChild(part + "_1")
    if not visual or not mesh or not mesh.HasAPI(UsdPhysics.CollisionAPI):
        raise RuntimeError(f"Missing original Robotiq pad at {body.GetPath()}")
    mat, reset = UsdGeom.XformCache().ComputeRelativeTransform(mesh, body)
    if reset:
        raise RuntimeError("Unexpected detached finger mesh")
    points = np.asarray(UsdGeom.Mesh(mesh).GetPointsAttr().Get())
    points = points @ np.asarray(mat)[:3, :3] + np.asarray(mat)[3, :3]
    sign = -1 if finger == "left" else 1
    distances = sign * points[:, 0]
    face = points[distances >= distances.max() - 0.0001]
    center = (face.min(axis=0) + face.max(axis=0)) / 2
    if not np.allclose(np.ptp(face[:, 1:], axis=0), [0.022, 0.038], atol=0.001):
        raise RuntimeError(f"Unexpected pad dimensions on {body.GetPath()}")
    # Camera +X follows the long axis of the finger, -Z looks at the object.
    pos = center - [sign * PAD_Z, 0, 0]
    matrix = Gf.Matrix4d(0, 0, 1, 0, 0, sign, 0, 0, -sign, 0, 0, 0, *pos, 1)
    path = body.GetPath().AppendChild("GelSightCamera")
    camera = UsdGeom.Camera.Define(stage, path)
    camera.MakeMatrixXform().Set(matrix)
    camera.CreateClippingRangeAttr(Gf.Vec2f(NEAR, FAR))
    # GelSight Mini's cropped 25.25 mm wide field, 4:3 square-pixel render.
    camera.CreateFocalLengthAttr(10.5)
    camera.CreateHorizontalApertureAttr(0.02525 * 0.85 * 10 / 0.028)
    camera.CreateVerticalApertureAttr(0.02525 * 0.85 * 7.5 / 0.028)
    return str(path), UsdGeom.Imageable(visual).GetVisibilityAttr()


class Tactile:
    def __init__(self, stage, root):
        from pxr import Usd
        from forces import _tips

        self.stage = stage
        self.bodies = _tips(stage, root)
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            self.paths, self.visibility = zip(*[
                _install(stage, body, finger)
                for body, finger in zip(self.bodies, SIDES * 2)
            ])
        self.products = []
        self.annotators = []
        self.contacts = None
        self.taxim = None

    def initialize(self):
        from isaacsim.core.api import World
        import omni.replicator.core as rep

        self.world = World.instance()
        self.taxim = _taxim()
        for name, path in zip(KEYS, self.paths):
            product = rep.create.render_product(path, SIZE, name=name)
            self.products.append(product)
            annotator = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane", device="cpu")
            annotator.attach([product])
            self.annotators.append(annotator)

    def _forces(self):
        from isaacsim.core.api.sensors.rigid_contact_view import RigidContactView

        if self.contacts is None:
            paths = [str(body.GetPath()) for body in self.bodies]
            self.contacts = RigidContactView(
                prim_paths_expr=paths, filter_paths_expr=[[] for _ in paths],
                name="fr3_tactile", prepare_contact_sensors=False, disable_stablization=False)
            self.contacts.initialize()
            names = list(map(str, self.contacts._physics_view.sensor_paths))
            self.indices = [names.index(path) for path in paths]
        values = self.contacts.get_net_contact_forces(dt=self.world.get_physics_dt())
        return np.linalg.norm(np.asarray(values)[self.indices], axis=1)

    def _depth(self):
        from pxr import Usd, UsdGeom

        # Same two-render pass as TacEx new_scenario_tactile_demo. The sensor
        # sits inside each finger, so hide only its visual shell for this pass.
        before = self.world.current_time_step_index
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            saved = [(attr, attr.Get()) for attr in self.visibility]
            try:
                for attr, _ in saved:
                    attr.Set(UsdGeom.Tokens.invisible)
                self.world.render()
                self.world.render()
                frames = [anno.get_data() for anno in self.annotators]
            finally:
                for attr, value in saved:
                    attr.Set(value)
                self.world.render()
        if self.world.current_time_step_index != before:
            raise RuntimeError("Physics advanced during the tactile pass")
        if any(f is None or np.size(f) == 0 for f in frames):
            return None
        depth = np.stack([np.asarray(f, dtype=np.float32).squeeze() for f in frames])
        if depth.shape != (4, SIZE[1], SIZE[0]) or np.isnan(depth).any():
            raise RuntimeError(f"Invalid tactile depth buffer {depth.shape}")
        return depth

    def read(self, finger_forces=None):
        """Call after RGB capture. Forces in N follow LL, LR, RL, RR order."""
        import torch

        if len(self.annotators) != 4:
            return None
        forces = np.asarray(self._forces() if finger_forces is None else finger_forces, dtype=np.float32)
        if forces.shape != (4,) or not np.isfinite(forces).all() or (forces < 0).any():
            raise ValueError("Expected four finite fingertip force magnitudes")
        depth = self._depth()
        if depth is None:
            return None
        # Rigid collision leaves no physical gel penetration. Estimate a
        # virtual deflection from the measured load (10 N/mm, max 2 mm).
        # Only surfaces seen by the local optical camera may indent the gel.
        compression = np.minimum(2.0, forces * 0.1)[:, None, None]
        gap = np.where((depth >= NEAR) & (depth <= FAR), (depth - PAD_Z) * 1000, np.inf)
        # Compensate for sub-mm visual/collision mismatch at the contact plane.
        nearest = np.clip(gap.min(axis=(1, 2), keepdims=True), -1.0, 1.0)
        height = np.minimum(0, np.maximum(0, gap - nearest) - compression)
        self.depth_m = depth
        self.height_mm = height
        hm = torch.as_tensor(height, device=self.taxim.device, dtype=torch.float32)
        pixels = self.taxim.render_direct(hm, with_shadow=False, press_depth=-hm.amin((1, 2)),
                                         orig_hm_fmt=False)
        if not torch.isfinite(pixels).all():
            raise RuntimeError("Invalid Taxim RGB")
        rgb = pixels.movedim(1, 3).clamp(0, 1).mul(255).round().byte().contiguous().cpu().numpy()
        return dict(zip(KEYS, rgb))

    def close(self):
        for annotator, product in zip(self.annotators, self.products):
            annotator.detach([product.path])
        for product in self.products:
            product.destroy()
        self.annotators.clear()
        self.products.clear()
        self.contacts = self.taxim = None
