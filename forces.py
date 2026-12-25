"""Live Isaac Sim 5.1 observations in fr3_schema.STATE_NAMES[-16:] order.

Each wrist reports its incoming joint7 wrench in the child joint frame. This
includes gravity, inertia and actuator loads, without taring. Each finger reports
the magnitude of the net PhysX contact force on its Robotiq tip against all
objects, following the manual telemetry convention. These are rigid fingertips,
not the box-filtered GelSight sensors in the automatic warehouse task.
"""

from math import isfinite

import numpy as np


SIDES = ("left", "right")
WRISTS = tuple(f"{side}_fr3v2_1_link7" for side in SIDES)
TIPS = tuple(f"{side}_robotiq_85_{finger}_finger_tip_link" for side in SIDES for finger in SIDES)
STATE_NAMES = (
    *(f"{side}_ft.{part}.{axis}" for side in SIDES for part in ("force", "torque") for axis in "xyz"),
    *(f"{side}_gripper.{finger}_finger_force" for side in SIDES for finger in SIDES),
)


def _tips(stage, root):
    """Resolve real rigid bodies through joint targets, even below nested frames."""
    from pxr import UsdPhysics

    bodies = []
    for name in TIPS:
        joint_path = f"{root}/Physics/{name.removesuffix('_link')}_joint"
        joint = stage.GetPrimAtPath(joint_path)
        paths = joint.GetRelationship("physics:body1").GetTargets() if joint else []
        if len(paths) != 1 or paths[0].name != name or not str(paths[0]).startswith(root + "/"):
            raise RuntimeError(f"Expected a unique {name} body target on {joint_path}")
        body = stage.GetPrimAtPath(paths[0])
        if not body or not body.HasAPI(UsdPhysics.RigidBodyAPI):
            raise RuntimeError(f"Missing rigid fingertip {paths[0]}")
        bodies.append(body)
    return bodies


def prepare(stage, root):
    """Enable contact reporting before world.reset(), preserving source USD files."""
    import carb
    from pxr import PhysxSchema, Usd, UsdPhysics

    bodies = _tips(stage, root)
    for body in bodies:
        if not any(p.HasAPI(UsdPhysics.CollisionAPI) and
                   UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get()
                   for p in Usd.PrimRange(body, Usd.TraverseInstanceProxies())):
            raise RuntimeError(f"No active collision geometry below {body.GetPath()}")
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for body in bodies:
            PhysxSchema.PhysxContactReportAPI.Apply(body).CreateThresholdAttr().Set(0.0)
    carb.settings.get_settings().set_bool("/physics/disableContactProcessing", False)


def _indices(available, required):
    if any(available.count(item) != 1 for item in required):
        raise RuntimeError(f"Missing or ambiguous PhysX links: expected {required}, found {available}")
    return [available.index(item) for item in required]


def _finite(values, shape, label):
    if hasattr(values, "detach"):
        values = values.detach().cpu().numpy()
    elif hasattr(values, "numpy"):
        values = values.numpy()
    a = np.asarray(values, dtype=float)
    if a.shape != shape or not np.isfinite(a).all():
        raise RuntimeError(f"Expected finite {label} with shape {shape}, got {a.shape}")
    return a


class ForceReader:
    """Bind after reset. Reconstruct this reader after a hard reset."""

    def __init__(self, stage, root, robot):
        from isaacsim.core.api.sensors.rigid_contact_view import RigidContactView

        self.physics = robot._articulation_view._physics_view
        if not callable(getattr(self.physics, "get_link_incoming_joint_force", None)):
            raise RuntimeError("Initialize the SingleArticulation before binding force telemetry")
        names = tuple(self.physics.shared_metatype.link_names)
        self.link_count = len(names)
        self.wrist_indices = _indices(names, WRISTS)
        paths = tuple(str(body.GetPath()) for body in _tips(stage, root))
        self.contacts = RigidContactView(
            prim_paths_expr=list(paths),
            filter_paths_expr=[[] for _ in paths],
            name="fr3_tip_contacts",
            prepare_contact_sensors=False,
            disable_stablization=False,  # Spelling used by Isaac Sim 5.1
        )
        self.contacts.initialize()
        registered = tuple(map(str, self.contacts._physics_view.sensor_paths))
        self.tip_indices = _indices(registered, paths)

    def read(self, dt):
        """After each completed physics step, return [left F/T, right F/T, LL, LR, RL, RR]."""
        if not isfinite(dt) or dt <= 0:
            raise ValueError("dt must be the positive physics step in seconds")
        reactions = _finite(self.physics.get_link_incoming_joint_force(),
                            (1, self.link_count, 6), "incoming joint reactions")
        forces = _finite(self.contacts.get_net_contact_forces(dt=float(dt)),
                         (4, 3), "tip contact vectors")
        return np.concatenate((reactions[0, self.wrist_indices].reshape(-1),
                               np.linalg.norm(forces[self.tip_indices], axis=1)))
