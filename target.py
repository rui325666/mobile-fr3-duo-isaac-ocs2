"""Send simulation targets and measure tracking from time-matched Isaac data."""
import argparse
import json
import math
import time

import numpy as np
import pinocchio as pin
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from ocs2_msgs.msg import MpcObservation
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, Int32

from layout import HERE, NAMES, PLAN, SIDES


WORLD = "fr3_world"
MPC = "/fr3_mobile_mpc_observation"
DEMO_STEP = (0.05, 0., 0.04)


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--enable", action="store_true", help="enter OCS2 and verify live observations")
    mode.add_argument("--hold", action="store_true", help="switch OCS2 to HOLD")
    mode.add_argument("--demo", action="store_true", help="move both TCPs +5 cm in X and +4 cm in Z, move grippers")
    for side in SIDES:
        p.add_argument("--" + side, type=float, nargs=3, metavar=("DX", "DY", "DZ"),
                       help=f"{side} TCP displacement in fr3_world, meters (automatically enables OCS2)")
    p.add_argument("--grip", type=float, nargs=2, metavar=("LEFT", "RIGHT"),
                   help="absolute gripper angles, 0 (open) to 0.8 rad")
    p.add_argument("--seconds", type=float, default=4., help="simulated time to measure after a move")
    p.add_argument("--timeout", type=float, default=60., help="wall time limit per waiting phase")
    args = p.parse_args(argv)
    manual = any((args.left, args.right, args.grip))
    if sum((args.enable, args.hold, args.demo, manual)) != 1:
        p.error("choose --enable, --hold, --demo, or a combination of --left / --right / --grip")
    if args.grip and not all(0. <= q <= .8 for q in args.grip):
        p.error("each gripper angle must be in [0, 0.8] rad")
    if not all(math.isfinite(x) for x in (args.left or []) + (args.right or [])):
        p.error("TCP displacements must be finite")
    if not all(math.isfinite(v) and v > 0 for v in (args.seconds, args.timeout)):
        p.error("--seconds and --timeout must be finite and positive")
    if args.demo:
        args.left = args.right = DEMO_STEP
    return args


def positions(msg):
    if len(msg.name) != len(NAMES) or set(msg.name) != set(NAMES) or len(msg.position) != len(NAMES):
        raise ValueError("Expected exactly the 20 named FR3 simulation positions")
    by_name = dict(zip(msg.name, msg.position))
    values = np.array([by_name[key] for key in NAMES])
    if not np.isfinite(values).all():
        raise ValueError("Non-finite FR3 simulation positions")
    return values


class Kinematics:
    def __init__(self):
        self.model = pin.buildModelFromUrdf(str(HERE / "model/fr3_mobile.urdf"))
        self.frames = [self.model.getFrameId(side + "_tcp") for side in SIDES]
        if list(self.model.names)[1:] != PLAN or max(self.frames) >= self.model.nframes:
            raise ValueError("The 18-DoF URDF or the TCP frames do not match the simulation")
        self.data = self.model.createData()

    def poses(self, q):
        pin.framesForwardKinematics(self.model, self.data, q[:18])
        return np.array([pin.SE3ToXYZQUAT(self.data.oMf[i]) for i in self.frames])


def targets(stamp, poses):
    path = Path()
    path.header.frame_id = WORLD
    path.header.stamp = stamp
    for xyz_xyzw in poses:
        msg = PoseStamped(header=path.header)
        xyz = msg.pose.position
        quat = msg.pose.orientation
        xyz.x, xyz.y, xyz.z, quat.x, quat.y, quat.z, quat.w = map(float, xyz_xyzw)
        path.poses.append(msg)
    return path


class Client:
    def __init__(self, node, timeout):
        self.node = node
        self.timeout = timeout
        self.fsm = node.create_publisher(Int32, "/fsm_command", 1)
        self.dual = node.create_publisher(Path, "/dual_target/stamped", 1)
        self.grip = node.create_publisher(Float64MultiArray, "/grippers/commands", 1)
        self.pending = {}
        self.t = None
        self.mpc_count = 0
        self.last_mpc_time = None
        self.last_mpc_tick = None
        node.create_subscription(JointState, "/isaac/joint_states", lambda m: self.sample(0, m),
                                 qos_profile_sensor_data)
        node.create_subscription(JointState, "/isaac/applied_command", lambda m: self.sample(1, m),
                                 qos_profile_sensor_data)
        node.create_subscription(MpcObservation, MPC, self.observation, qos_profile_sensor_data)

    def sample(self, index, msg):
        stamp = msg.header.stamp
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        pair = self.pending.setdefault(ns, {})
        pair[index] = positions(msg)
        if len(pair) == 2:
            if self.t is not None and ns * 1e-9 < self.t:
                raise RuntimeError("Isaac simulation time restarted during the request")
            self.t, self.stamp = ns * 1e-9, stamp
            self.q, self.cmd = pair[0], pair[1]
            del self.pending[ns]
        if len(self.pending) > 64:
            del self.pending[min(self.pending)]

    def observation(self, msg):
        if (not math.isfinite(msg.time) or len(msg.state.value) != len(PLAN)
                or not np.isfinite(msg.state.value).all()):
            raise RuntimeError("Invalid 18-dimensional OCS2 observation")
        if self.last_mpc_time is None or msg.time > self.last_mpc_time:
            self.mpc_count += 1
            self.last_mpc_time = msg.time
            self.last_mpc_tick = self.t

    def wait(self, condition, label):
        deadline = time.monotonic() + self.timeout
        while not condition():
            if not rclpy.ok() or time.monotonic() > deadline:
                raise RuntimeError("Timed out waiting for " + label)
            rclpy.spin_once(self.node, timeout_sec=.1)

    def ready(self, *publishers):
        self.wait(lambda: self.t is not None and all(p.get_subscription_count() for p in publishers),
                  "matching Isaac joint state and applied command plus controller subscribers")
        start = self.t
        self.wait(lambda: self.t > start, "advancing simulation time")

    def switch(self, hold):
        self.ready(self.fsm)
        start, count = self.t, self.mpc_count
        self.fsm.publish(Int32(data=2 if hold else 3))
        if hold:
            # The controller exposes no FSM status topic. Only OCS2 publishes
            # MPC observations, so check for silence while Isaac keeps stepping.
            self.wait(lambda: self.t - max(start, self.last_mpc_tick or start) >= .5, "MPC to stop")
            print("HOLD requested. No new MPC observations for 0.5 simulation seconds.")
        else:
            self.wait(lambda: self.mpc_count >= count + 3 and self.t > start, "advancing " + MPC)
            print(f"OCS2 active. MPC observation time {self.last_mpc_time:.3f} s.")


def report(fk, q0, q1, cmd, goals, grip):
    initial, measured, applied = map(fk.poses, (q0, q1, cmd))
    delta = q1 - q0
    data = {
        "frame": WORLD, "joint_order": NAMES,
        "initial": q0.tolist(), "measured": q1.tolist(), "applied_command": cmd.tolist(),
        "base_delta_xy_m_yaw_rad": delta[:3].tolist(),
        "base_distance_m": float(np.linalg.norm(delta[:2])),
        "spine_delta_m": float(delta[3]),
        "gripper_target_rad": grip, "gripper_measured_rad": q1[18:].tolist(),
        "gripper_delta_rad": delta[18:].tolist(),
    }
    for i, side in enumerate(SIDES):
        joints = delta[4 + 7*i:11 + 7*i]
        data[side] = {
            "joint_delta_rad": joints.tolist(), "max_abs_joint_delta_rad": float(max(abs(joints))),
            "initial_xyz_xyzw": initial[i].tolist(), "measured_xyz_xyzw": measured[i].tolist(),
            "applied_xyz_xyzw": applied[i].tolist(),
        }
        if goals is not None:
            dot = float(measured[i, 3:] @ goals[i, 3:])
            data[side].update(
                target_xyz_xyzw=goals[i].tolist(),
                tracking_error_m=float(np.linalg.norm(measured[i, :3] - goals[i, :3])),
                orientation_error_rad=2 * math.acos(min(1., abs(dot))),
            )
    return data


def execute(c, args):
    if args.enable or args.hold:
        c.switch(args.hold)
        return
    fk = Kinematics()
    move_tcp = bool(args.left or args.right)
    if move_tcp:
        c.switch(False)
    c.ready(*([c.dual] if move_tcp else []), *([c.grip] if args.grip or args.demo else []))
    start, q0, count = c.t, c.q.copy(), c.mpc_count
    goals = None
    if move_tcp:
        goals = fk.poses(q0)
        goals[:, :3] += [args.left or [0.] * 3, args.right or [0.] * 3]
        c.dual.publish(targets(c.stamp, goals))
    grip = args.grip
    if args.demo:
        grip = [.3 if q < .15 else 0. for q in q0[18:]]
    if grip:
        c.grip.publish(Float64MultiArray(data=grip))
    c.wait(lambda: c.t - start >= args.seconds, "the measurement interval in simulation time")
    result = report(fk, q0, c.q, c.cmd, goals, grip)
    result.update(start_s=start, end_s=c.t, mpc_observations=c.mpc_count - count)
    path = HERE / ".run" / ("demo.json" if args.demo else "target.json")
    path.parent.mkdir(exist_ok=True)
    payload = json.dumps(result, indent=2, allow_nan=False)
    path.write_text(payload + "\n")
    print(payload)
    print(f"Saved {path}")
    if move_tcp and (not result["mpc_observations"] or c.t - c.last_mpc_tick > .5):
        raise RuntimeError("MPC observations stopped during motion")


def main():
    args = parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node("fr3_sim_target")
    try:
        execute(Client(node, args.timeout), args)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
