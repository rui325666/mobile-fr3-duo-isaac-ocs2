"""Data contract shared by the FR3 recorder and its offline validator."""

import math

import numpy as np


SIDES = ("left", "right")
TACTILE_SENSOR_KEYS = tuple(f"{hand}_{finger}" for hand in SIDES for finger in SIDES)
RGB_FEATURES = {"head": "observation.images.head_camera",
                **{s: f"observation.images.{s}_wrist_camera" for s in SIDES}}
TACTILE_FEATURES = tuple("observation.images.gelsight_" + k for k in TACTILE_SENSOR_KEYS)
TACTILE_TIME = "observation.tactile_sim_time_s"


def _poses(name):
    return tuple(f"{s}.{name}.{suffix}" for s in SIDES
                 for suffix in ("pos.x", "pos.y", "pos.z", "quat.x", "quat.y", "quat.z", "quat.w"))


STATE_NAMES = (
    *(f"{s}.joint{n}.pos" for s in SIDES for n in range(1, 8)),
    "spine.position",
    *_poses("ee"),
    "left.gripper.position", "right.gripper.position",
    "base.relative.x", "base.relative.y", "base.relative.yaw",
    "base.velocity.vx", "base.velocity.vy", "base.velocity.wz",
    *(f"{s}_ft.{quantity}.{axis}" for s in SIDES for quantity in ("force", "torque") for axis in "xyz"),
    *(f"{hand}_gripper.{finger}_finger_force" for hand in SIDES for finger in SIDES),
)
ACTION_NAMES = (
    *_poses("ee_target"),
    "left.gripper.target", "right.gripper.target",
    "base.cmd_vel.vx", "base.cmd_vel.vy", "base.cmd_vel.wz",
    "spine.position_target",
)
_POSE_UNITS = ("m", "m", "m", "unitless", "unitless", "unitless", "unitless")
_TWIST_UNITS = ("m/s", "m/s", "rad/s")
STATE_UNITS = (("rad",) * 14 + ("m",) + _POSE_UNITS * 2 + ("rad", "rad", "m", "m", "rad")
               + _TWIST_UNITS + ("N", "N", "N", "N*m", "N*m", "N*m") * 2 + ("N",) * 4)
ACTION_UNITS = _POSE_UNITS * 2 + ("rad", "rad") + _TWIST_UNITS + ("m",)


def recording_features(tactile=True):
    """Return fresh dictionaries. LeRobot adds bookkeeping fields at creation."""
    result = {}
    for name, columns in (("action", ACTION_NAMES), ("observation.state", STATE_NAMES)):
        result[name] = dict(dtype="float32", names=list(columns), shape=(len(columns),))
    for key in RGB_FEATURES.values():
        result[key] = dict(dtype="video", names=["height", "width", "channels"], shape=[256, 256, 3])
    if tactile:
        for key in TACTILE_FEATURES:
            result[key] = dict(dtype="image", names=["height", "width", "channels"], shape=[120, 160, 3])
        result[TACTILE_TIME] = dict(dtype="float32", names=["sim_time_s"], shape=(1,))
    return result


def _numbers(x, n):
    a = np.asarray(x)
    if (a.shape != (n,) or a.dtype.kind not in "fiu" or
            any(isinstance(v, (bool, np.bool_)) for v in x) or not np.isfinite(a).all()
            or np.any(np.abs(a.astype(float)) > np.finfo(np.float32).max)):
        raise ValueError(f"Expected {n} finite numbers representable as float32")
    return a


def _pose(x):
    pose = _numbers(x, 7)
    if abs(np.linalg.norm(pose[3:]) - 1.) > 1e-3:
        raise ValueError("TCP must use a unit xyzw quaternion")
    return pose


def continuous_pose_quaternion(pose, previous_pose):
    """Avoid discontinuous quaternion signs independently for each pose stream."""
    p = _pose(pose).astype(float, copy=True)
    if previous_pose is not None and np.dot(p[3:], _pose(previous_pose)[3:]) < 0:
        p[3:] *= -1.
    return p


def relative_base_pose(position_xy_yaw, episode_start_xy_yaw):
    """Express planar position in the episode's initial base frame."""
    start = _numbers(episode_start_xy_yaw, 3).astype(float)
    dx, dy, angle = _numbers(position_xy_yaw, 3) - start
    c, s = math.cos(start[2]), math.sin(start[2])
    return np.array([c * dx + s * dy, -s * dx + c * dy, (angle + math.pi) % math.tau - math.pi])


def pack_state(*, left_joints, right_joints, spine_position, left_tcp_pose, right_tcp_pose,
               left_gripper_position, right_gripper_position, base_relative_pose, base_velocity,
               left_wrench, right_wrench, pad_forces):
    return np.concatenate((
        _numbers(left_joints, 7), _numbers(right_joints, 7), _numbers([spine_position], 1),
        _pose(left_tcp_pose), _pose(right_tcp_pose),
        _numbers([left_gripper_position, right_gripper_position], 2),
        _numbers(base_relative_pose, 3), _numbers(base_velocity, 3),
        _numbers(left_wrench, 6), _numbers(right_wrench, 6), _numbers(pad_forces, 4),
    )).astype(np.float32)


def pack_action(*, left_tcp_target, right_tcp_target, left_gripper_target, right_gripper_target,
                base_velocity_command, spine_target):
    return np.concatenate((
        _pose(left_tcp_target), _pose(right_tcp_target),
        _numbers([left_gripper_target, right_gripper_target], 2),
        _numbers(base_velocity_command, 3), _numbers([spine_target], 1),
    )).astype(np.float32)
