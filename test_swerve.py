"""Run from the project root with python3 -m unittest test_swerve."""

from math import atan2, cos, hypot, pi, sin, tau
from random import Random
import unittest

if __package__:
    from .swerve import MAX_SPEED, MAX_STEER_RATE, MAX_YAW_RATE, body_command, drive, projected_goal
else:
    from swerve import MAX_SPEED, MAX_STEER_RATE, MAX_YAW_RATE, body_command, drive, projected_goal

ZERO = (0.0, 0.0, 0.0)


class TestTmrDrive(unittest.TestCase):
    def test_forward_and_reverse(self):
        for direction in (1, -1):
            angles, rates = drive(ZERO, (0.002 * direction, 0, 0), [0, 0], 0.005)
            self.assertEqual(angles, [0, 0])
            self.assertEqual(rates, [2 * direction, 2 * direction])

    def test_lateral(self):
        # At a right angle the wheels steer before applying traction.
        for direction in (1, -1):
            a, v = drive(ZERO, (0, direction, 0), [0, 0], 0.005)
            for angle, rate in zip(a, v):
                self.assertAlmostEqual(angle, direction * MAX_STEER_RATE * 0.005)
                self.assertAlmostEqual(rate, 0)
            a, v = drive(ZERO, (0, direction, 0), [pi / 2, -pi / 2], 0.005)
            self.assertAlmostEqual(v[0], direction * 7)
            self.assertAlmostEqual(v[1], -direction * 7)

    def test_pose_rotation_and_wrap(self):
        # Robot points toward world +Y, so +Y forward requires no steering.
        a, v = drive((1, 2, pi / 2), (1, 3, pi / 2), [tau, 0], 0.005)
        self.assertAlmostEqual(a[0], tau)
        self.assertAlmostEqual(a[1], 0)
        for rate in v:
            self.assertAlmostEqual(rate, 7)

        # Tangential speeds for pure rotation should cancel in translation.
        tangent = atan2(0.3, 0.2)
        for sign in (-1, 1):
            yaw = sign * (pi - 0.002)
            a, v = drive((0, 0, yaw), (0, 0, -yaw), [tangent] * 2, 0.005)
            self.assertAlmostEqual(v[0], sign * 0.2 * hypot(0.2, 0.3) / 0.05)
            self.assertAlmostEqual(v[1], -v[0])

    def test_no_motion_and_pivot(self):
        self.assertEqual(drive(ZERO, ZERO, [5, -7], 0.01), ([5, -7], [0, 0]))
        self.assertEqual(drive(ZERO, (1e-6, 0, 0), [5, -7], 0.01), ([5, -7], [0, 0]))
        # Rotate about the front module, which should hold its angle.
        a, v = drive(ZERO, (-0.001, -0.0015, 0.005), [-1, 0], 0.01)
        self.assertEqual((a[0], v[0]), (-1, 0))
        self.assertLess(v[1], 0)

    def test_wbc_velocity_reference(self):
        for yaw in (0., pi/2, -pi, 3*tau+.7):
            q = [0.3, -0.4, yaw]
            twist = [.14, -.15, .31]
            goal = projected_goal(q, twist)
            for actual, expected in zip(body_command(q, goal), twist):
                self.assertAlmostEqual(actual, expected)
            self.assertEqual(projected_goal(q, ZERO), q)

    def test_slow_physics_step(self):
        # An update slower than the nominal look-ahead must not overshoot.
        self.assertAlmostEqual(body_command(ZERO, (0.002, 0, 0), 0.04)[0], 0.05)

    def test_mixed_commands(self):
        rng = Random(10)
        for _ in range(100):
            x, y, yaw = (rng.uniform(-2, 2) for _ in range(3))
            # Include saturated twists with targets far from the measured pose.
            dx, dy, da = (rng.uniform(-1, 1) for _ in range(3))
            q, goal = (x, y, yaw), (x + dx, y + dy, yaw + da)
            dt = rng.uniform(0.002, 0.012)
            a = [rng.uniform(-10, 10) for _ in range(2)]
            for _ in range(2 + int(pi / (2 * dt * MAX_STEER_RATE))):
                new, v = drive(q, goal, a, dt)
                for old, angle, rate in zip(a, new, v):
                    self.assertLessEqual(abs(angle - old), dt * MAX_STEER_RATE + 1e-12)
                    self.assertLess(abs(rate), 20.0)  # USD joint velocity limit
                a = new
            # Reconstruct the world twist from both aligned wheel vectors.
            u, w = [(0.05 * r * cos(s), 0.05 * r * sin(s)) for r, s in zip(v, a)]
            vx, vy = (u[0] + w[0]) / 2, (u[1] + w[1]) / 2
            k = max(hypot(dx, dy) / MAX_SPEED, abs(da) / MAX_YAW_RATE, 0.020)
            for value, expected in zip(body_command(q, goal), [vx, vy, da / k]):
                self.assertAlmostEqual(value, expected)
            self.assertAlmostEqual(cos(yaw) * vx - sin(yaw) * vy, dx / k)
            self.assertAlmostEqual(sin(yaw) * vx + cos(yaw) * vy, dy / k)
            self.assertAlmostEqual((u[0] - w[0]) / 0.4, da / k)
            self.assertAlmostEqual((u[1] - w[1]) / 0.6, da / k)

    def test_reject_invalid_data(self):
        for dt in (0, -1, float("inf")):
            with self.assertRaises(ValueError):
                drive(ZERO, ZERO, [0, 0], dt)
        with self.assertRaises(ValueError):
            drive(ZERO, [float("nan"), 0, 0], [0, 0], 0.01)
        with self.assertRaises(ValueError):
            drive(ZERO, ZERO, [0, float("inf")], 0.01)


if __name__ == "__main__":
    unittest.main()
