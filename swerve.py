"""Planar OCS2 position references to the two driven TMR v0.2 wheel modules."""

from math import atan2, cos, hypot, isfinite, pi, remainder, sin, tau

# physics.usda: base_link -> argo_drive_front_fixed_joint and, with the
# rocker level, base_link -> rocker_arm_joint -> argo_drive_rear_fixed_joint.
MODULES = ((0.30, -0.20), (-0.30, 0.20))
RADIUS = 0.05  # m
MAX_SPEED = 0.35  # m/s
MAX_YAW_RATE = 0.4  # rad/s
MAX_STEER_RATE = 4.0  # rad/s
LOOKAHEAD = 0.020  # seconds, matched to the controller's future_time_offset


def body_command(q, goal, dt=LOOKAHEAD):
    """Convert world [x, y, yaw] at base_link to commanded body [vx, vy, wz]."""
    x, y, yaw = map(float, q)
    gx, gy, gyaw = map(float, goal)
    if dt <= 0 or not all(map(isfinite, (x, y, yaw, gx, gy, gyaw, dt))):
        raise ValueError("TMR drive requires finite measurements and a positive step")

    dx, dy = gx - x, gy - y
    da = remainder(gyaw - yaw, tau)
    # One scale for the whole twist preserves its curvature under saturation.
    horizon = max(LOOKAHEAD, dt, hypot(dx, dy) / MAX_SPEED, abs(da) / MAX_YAW_RATE)
    c, s = cos(yaw), sin(yaw)
    return [(c * dx + s * dy) / horizon, (-s * dx + c * dy) / horizon, da / horizon]


def drive(q, goal, steering, dt):
    """Return angle targets for joints 0/2 and speed targets for 1/3, in SI.

    q and goal are world [x, y, yaw] at base_link. steering contains measured
    front/rear steering angles in radians. dt is the physics period in seconds.
    Only the two powered modules are commanded. The other wheels are casters.
    """
    vx, vy, omega = body_command(q, goal, dt)
    front, rear = map(float, steering)
    if not (isfinite(front) and isfinite(rear)):
        raise ValueError("TMR drive requires finite steering angles")

    angles, rates = [], []
    max_step = MAX_STEER_RATE * dt
    for (mx, my), measured in zip(MODULES, (front, rear)):
        ux, uy = vx - omega * my, vy + omega * mx
        if hypot(ux, uy) < 1e-3:  # hold steering near rest or at a pivot
            angles.append(measured)
            rates.append(0.0)
            continue
        # Continuous +Z steering, +Y rolling. Reverse the wheel when that
        # needs less steering. Preserve the steering joint's revolution count.
        error = remainder(atan2(uy, ux) - measured, pi)
        angles.append(measured + max(-max_step, min(max_step, error)))
        # Project the command onto the *measured* wheel direction. Reduce
        # traction while reorienting so sideways steps don't launch forward.
        along = ux * cos(measured) + uy * sin(measured)
        rates.append(along * cos(error) ** 2 / RADIUS)
    return angles, rates


def projected_goal(q, twist):
    """Predict one lookahead from the body twist (inverse of body_command before limits)."""
    x, y, yaw = q
    vx, vy, omega = twist
    c, s = cos(yaw), sin(yaw)
    return [x + LOOKAHEAD * (c*vx - s*vy), y + LOOKAHEAD * (s*vx + c*vy),
            yaw + LOOKAHEAD * omega]
