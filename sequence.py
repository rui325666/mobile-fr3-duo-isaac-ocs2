"""Exercise the WBC with world-frame Cartesian references in Isaac Sim."""
import argparse
import json
import math
from pathlib import Path

from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64MultiArray

from layout import HERE, NAMES
from target import Client, Kinematics, targets

# Displacements from the initial measured poses in metres. Keep all three
# orientations fixed. The two gripper targets use a separate ROS interface.
#    description             left TCP           right TCP          body               grippers
STEPS = [
    ("Lift and spread",      [.18, .11, .17],   [.18, -.11, .17],  [.11, 0., .10],    [.18, .18]),
    ("Reach to the left",    [.31, .14, .24],   [.25, .08, .09],   [.21, .07, .15],   [.58, .35]),
    ("Shift to the right",   [.17, -.06, .04],  [.23, -.13, .19],  [.12, -.06, .07],  [.30, .58]),
    ("Return and open",      [0., 0., 0.],      [0., 0., 0.],      [0., 0., 0.],      [0., 0.]),
]
MOVE, SETTLE = 2.3, 2.1
TOLERANCE_M = .03


def fields(msg):
    return {key: getattr(msg, key) for key in msg.get_fields_and_field_types()}


def poses(fk, q):
    return np.vstack((fk.poses(q), fk.body_pose(q)))


def run(node):
    c = Client(node, 45., wbc=True)
    velocities = []

    def velocity(msg):
        values = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not all(map(math.isfinite, values)):
            raise RuntimeError("Invalid /cmd_vel")
        velocities.append(values)

    node.create_subscription(Twist, '/cmd_vel', velocity, qos_profile_sensor_data)
    fk = Kinematics()
    c.switch(False, tracking=True)
    c.ready(c.dual, c.grip)
    t0 = c.t
    c.wait(lambda: c.t - t0 >= .55, "pre-roll")
    initial = c.q.copy()
    origin = poses(fk, initial)
    start = c.t
    hand = initial[18:]
    results = []
    velocities.clear()
    for label, left, right, body, grip in STEPS:
        goal = origin.copy()
        goal[:, :3] += [left, right, body]
        onset, count = c.t, c.mpc_count
        # Each path starts the plugin trajectory generator. Send one path
        # per waypoint, then interpolate the independent gripper angles.
        c.dual.publish(targets(c.stamp, goal, "world"))
        while True:
            u = min(1., (c.t - onset) / MOVE)
            alpha = u*u*(3. - 2.*u)
            c.grip.publish(Float64MultiArray(data=(hand + alpha * (grip - hand)).tolist()))
            if u == 1.:
                break
            sent = c.t
            c.wait(lambda: c.t - sent >= .049, "advancing simulation for gripper interpolation")
        hand = np.array(grip)
        c.wait(lambda: c.t - onset >= MOVE + SETTLE, "settling")
        if (c.fsm_state != 3 or c.mode.base_state != 1 or c.mode.body_state != 2
                or c.mode.left_arm_state != 1 or c.mode.right_arm_state != 1
                or c.mode.bimanual_state != 0 or c.mpc_count <= count or c.t - c.last_mpc_tick > .5):
            raise RuntimeError("Lost WBC body or arm tracking, mobile base, or MPC observations")
        measured = poses(fk, c.q)
        distances = np.linalg.norm(measured[:, :3] - goal[:, :3], axis=1)
        dot = np.sum(measured[:, 3:] * goal[:, 3:], axis=1)
        angles = 2 * np.arccos(np.minimum(1., np.abs(dot)))
        delta = c.q - initial
        results.append(dict(label=label, start_s=onset, end_s=c.t, mode=fields(c.mode),
                            fsm_state=c.fsm_state, mpc_observations=c.mpc_count-count,
                            base_displacement_m=float(np.linalg.norm(delta[:2])),
                            lift_delta_m=float(delta[3]), measured_q=c.q.tolist(), gripper_target_rad=grip,
                            target_xyz_xyzw=goal.tolist(), measured_xyz_xyzw=measured.tolist(),
                            endpoint_error_m=distances.tolist(), orientation_error_rad=angles.tolist()))
        print(label, "endpoint error [left, right, body] in mm", (1000*distances).round(2))
    q = np.array([item['measured_q'] for item in results])
    peak = float(max((math.hypot(x, y) for x, y, _ in velocities), default=0.))
    passed = (peak > .01 and max(s['base_displacement_m'] for s in results) > .14
              and max(s['lift_delta_m'] for s in results) > .10
              and all(np.max(abs(q[:, i:i+7] - initial[i:i+7])) > .1 for i in (4, 11))
              and all(max(s['endpoint_error_m']) < TOLERANCE_M and max(s['orientation_error_rad']) < .1
                      and max(abs(np.array(s['measured_q'][18:]) - s['gripper_target_rad'])) < .03
                      for s in results))
    end = c.t
    c.wait(lambda: c.t >= end + .45, "post-roll")
    return dict(controller="ocs2_wbc_controller/Ocs2WbcController", frame="world",
                preset="HM_DUAL_BODY_TRACKING", capability=fields(c.capability),
                pose_order=["left_tcp", "right_tcp", "franka_spine_mounting_point"],
                joint_order=NAMES, initial_q=initial.tolist(), start_s=start, end_s=end,
                cmd_vel_messages=len(velocities), peak_requested_speed_m_s=peak,
                steps=results, tolerance_m=TOLERANCE_M, passed=bool(passed))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--wbc', action='store_true', required=True)
    p.add_argument('--output', type=Path, default=HERE/'.run/sequence.json')
    args = p.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node("fr3_wbc_sequence")
    try:
        data = run(node)
        args.output.write_text(json.dumps(data, allow_nan=False, indent=2) + "\n")
        print("Saved", args.output)
        if not data['passed']:
            raise RuntimeError("WBC sequence exceeded the limits or motion was incomplete")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
