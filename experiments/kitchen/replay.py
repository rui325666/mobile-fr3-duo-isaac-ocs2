"""Render measured poses from a kitchen trial without advancing physics.
Run via ./run kitchen. PREVIEW=1 selects a sparse camera check.
"""

import json
import os
from pathlib import Path
import sys

import numpy as np


ROBOT = "/World/Robot"
DISHWASHER = "/World/Kitchen/Dishwasher054_01/Dishwasher054_"
OBJECTS = {
    "door": DISHWASHER + "Door001",
    "rack": DISHWASHER + "Container001",
    "plate": "/World/TaskAssets/Plate01/Kitchen_Disk001_01",
}


def recording(trial, preview):
    names = json.loads((trial / "link_names.json").read_text())
    if not names or len(set(names)) != len(names):
        raise ValueError("Missing or ambiguous robot link names")
    with (trial / "trace.jsonl").open() as stream:
        # sim_trial increments tick before recording. links[0] belongs to
        # tick 2 (trace line 2), never to the first 60 Hz sample.
        samples = [json.loads(line) for tick, line in enumerate(stream, 1) if tick % 2 == 0]
    if not samples:
        raise ValueError("No 30 Hz samples in the trace")
    links = np.fromfile(trial / "links.f32", dtype="<f4")
    count, remainder = divmod(links.size, 7 * len(names))
    if not count or (not preview and (count != len(samples) or remainder)):
        raise ValueError(f"Unfinished trial: {count} robot frames, {len(samples)} trace frames")
    n = min(count, len(samples))
    samples = samples[:n]
    links = links[:n * len(names) * 7].reshape(n, len(names), 7)
    times = np.array([s["t"] for s in samples])
    if not np.allclose(times, np.arange(1, n + 1)/30, rtol=0, atol=1e-7):
        raise ValueError("Expected consecutive even simulation ticks beginning at 2/60 s")
    props = np.array([[s[k] for k in OBJECTS] for s in samples], dtype=float)
    for a in (links, props):
        if not np.isfinite(a).all() or np.max(np.abs(np.linalg.norm(a[:, :, 3:], axis=2) - 1)) > .002:
            raise ValueError("Invalid xyz/xyzw poses in recording")
    fingers = [names.index(f"{arm}_robotiq_85_{side}_finger_tip_link")
               for arm in ("left", "right") for side in ("left", "right")]
    if not np.allclose(links[:, fingers, :3], [s["pads"] for s in samples], atol=1e-6, rtol=0):
        raise ValueError("Robot link stream is not aligned with the recorded fingertip positions")
    with (trial / "events.jsonl").open() as stream:
        events = [json.loads(line) for line in stream]
    commands = np.array([(e["t"], e["ref"]) for e in events])
    if not events or not np.isfinite(commands).all() or (np.diff(commands[:, 0]) < 0).any():
        raise ValueError("No valid route clock in events.jsonl")
    # Match the most recent reference actually issued by this timestamp.
    # ROS stamps use integer nanoseconds, whereas the trace uses tick/60.
    index = np.searchsorted(commands[:, 0], times + 1.e-9, side="right")
    refs = np.r_[0., commands[:, 1]][index]
    return names, samples, links, props, refs


def select_frames(refs, preview):
    if not preview:
        return range(len(refs))
    # Sample the distinct shots as well as the first and last actual pose.
    markers = [2., 5.5, 8., 12., 18., 25., 35., 45., 51., 55., 58., 61.,
               66., 75., 85., 93., 100., 103.]
    selected = {0, len(refs) - 1}
    for u in markers:
        if refs.min() <= u <= refs.max():
            selected.add(int(np.argmin(abs(refs - u))))
    if len(selected) < 10:
        selected.update(np.linspace(0, len(refs) - 1, 10, dtype=int).tolist())
    return sorted(selected)


def bind(stage, names):
    """Make each rigid body's USD transform absolute, preserving authored scale."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    robot = [p for p in Usd.PrimRange(stage.GetPrimAtPath(ROBOT)) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    by_name = {p.GetName(): p for p in robot}
    if len(by_name) != len(robot) or set(names) != set(by_name):
        raise ValueError(f"Articulation and scene links differ: {set(names) ^ set(by_name)}")
    bodies = [by_name[name] for name in names] + [stage.GetPrimAtPath(path) for path in OBJECTS.values()]
    cache = UsdGeom.XformCache()
    # Cache all matrices before detaching nested links from their ancestors.
    # The door and rack both have a 0.95 scale along the local Y axis.
    matrices = [cache.GetLocalToWorldTransform(body) for body in bodies]
    result = []
    for body, matrix in zip(bodies, matrices):
        scale = Gf.Matrix4d().SetScale(Gf.Transform(matrix).GetScale())
        xform = UsdGeom.Xformable(body)
        op = xform.MakeMatrixXform()
        xform.SetResetXformStack(True)
        result.append((op, scale))
    return result


def apply_poses(bindings, robot_poses, object_poses):
    from pxr import Gf, Sdf

    with Sdf.ChangeBlock():
        for (op, scale), pose in zip(bindings, np.vstack((robot_poses, object_poses))):
            x, y, z, qx, qy, qz, qw = map(float, pose)
            rot = Gf.Quatd(qw, qx, qy, qz).GetNormalized()
            matrix = Gf.Matrix4d().SetRotate(rot).SetTranslateOnly(Gf.Vec3d(x, y, z))
            op.Set(scale * matrix)


def render(app, asset, data, indices, output):
    import omni.timeline
    import omni.replicator.core as rep
    from isaacsim.core.api import World
    from isaacsim.core.utils.stage import open_stage
    from kitchen_camera import DemoCamera

    names, samples, links, props, refs = data
    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    if not open_stage(str(asset / "worlds/sensor_test_world.usda")):
        raise RuntimeError("Failed to open the official Franka sensor world")
    world = World(physics_dt=1/240, rendering_dt=1/30, stage_units_in_meters=1.,
                  physics_prim_path="/World/physicsScene")
    stage = world.stage
    stage.SetEditTarget(stage.GetSessionLayer())
    # Same scene composition as sim_trial.tune, without its dynamics edits.
    stage.GetPrimAtPath("/World").GetReferences().AddReference(os.environ["KITCHEN"], "/World")
    for name in ("Environment", "Targets", "SafetyGround"):
        p = stage.GetPrimAtPath("/World/" + name)
        if p:
            p.SetActive(False)
    bindings = bind(stage, names)
    video = DemoCamera(stage, output)
    try:
        video.initialize()
        timeline.stop()
        with output.with_suffix(".jsonl").open("x", encoding="utf-8") as telemetry:
            for frame, i in enumerate(indices):
                if not app.is_running() or timeline.is_playing():
                    raise RuntimeError("Replay requires an active app with the timeline stopped")
                sample = samples[i]
                apply_poses(bindings, links[i], props[i])
                video._route_time = lambda t, ref=float(refs[i]): ref
                previous = video._view
                video.aim(sample["t"], sample["q"], sample["plate"])
                # Warm the render product before encoding, then flush camera cuts.
                rep.orchestrator.step(rt_subframes=(6 if not frame else 2 if previous!=video._view else 1), pause_timeline=True, delta_time=0.0)
                if not video.write():
                    raise RuntimeError("Missing RGB data after camera warm-up")
                row = dict(frame=video.frames - 1, t=sample["t"], q=sample["q"], twist=sample["twist"])
                telemetry.write(json.dumps(row, allow_nan=False) + "\n")
                if len(indices) <= 20 or frame % 150 == 0:
                    print(f"Frame {frame+1}/{len(indices)}  t={sample['t']:.3f}  "
                          f"ref={refs[i]:.3f}  {video._view}", flush=True)
    finally:
        video.close()


def main():
    trial = Path(os.environ["TRIAL"]).resolve()
    preview = os.environ.get("PREVIEW") == "1"
    output = trial / ("preview.mp4" if preview else "scene.mp4")
    for path in (output, output.with_suffix(".jsonl")):
        if path.exists():
            raise FileExistsError(path)
    data = recording(trial, preview)
    indices = select_frames(data[-1], preview)
    repo = Path(__file__).resolve().parents[2]
    sys.path.insert(0, str(repo.resolve()))
    from layout import ASSET
    from isaacsim import SimulationApp

    # The 5.1 zero-delay experience waits for Hydra before returning a frame.
    kit = Path(os.environ["EXP_PATH"]) / "isaacsim.exp.base.zero_delay.kit"
    app = SimulationApp({"headless": True, "multi_gpu": False, "anti_aliasing": 0,
                         "sync_loads": True, "disable_viewport_updates": True},
                        experience=str(kit))
    try:
        render(app, ASSET, data, indices, output)
    except BaseException:
        import traceback
        traceback.print_exc()
        os._exit(1)
    app.close()


if __name__ == "__main__":
    main()
