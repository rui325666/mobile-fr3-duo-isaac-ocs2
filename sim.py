"""Isaac Sim 5.1 / PhysX bridge for the official Franka v0.1.0 USD."""
import argparse
import json
import math
import os
import signal
import time

from layout import ARMS, ASSET, HOME, HZ, NAMES, PLAN, SIDES, SPINE
from swerve import body_command, drive, projected_goal

parser = argparse.ArgumentParser()
parser.add_argument('--headless', action='store_true')
parser.add_argument('--no-rgb', action='store_true')
parser.add_argument('--tactile', action='store_true', help='Depth + contact-based TacEx approximation on four fingertips')
parser.add_argument('--contact-fixture', action='store_true', help='Place two fixed test blocks between the open jaws')
parser.add_argument('--wbc', action='store_true')
parser.add_argument('--video', help='New MP4 output path')
parser.add_argument('--steps', type=int, default=0)
args = parser.parse_args()
from isaacsim import SimulationApp

app = SimulationApp({'headless': args.headless, 'width': 960, 'height': 540,
                     'multi_gpu': False, 'anti_aliasing': 0, 'sync_loads': True,
                     'disable_viewport_updates': args.headless})
import numpy as np
import rclpy
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState, Image
from rosgraph_msgs.msg import Clock
from builtin_interfaces.msg import Time
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import open_stage
from isaacsim.core.utils.types import ArticulationAction
from pxr import UsdPhysics, PhysxSchema, Usd, Gf, UsdGeom

ROOT = '/World/Robot'
BODY = ROOT + '/Geometry/base/base_link'
TMR = [f'tmrv0_2_joint_{i}' for i in range(4)]
GRIP = [[f'{side}_robotiq_85_{finger}_{link}_joint'
         for link in ['knuckle', 'inner_knuckle', 'finger_tip'] for finger in SIDES]
        for side in SIDES]
SIGNS = [1., -1., 1., -1., -1., 1.]
DT = 1. / HZ


def tune(stage):
    # Session overrides only. The release archive has velocity-only arm drives.
    stage.SetEditTarget(stage.GetSessionLayer())
    stage.GetPrimAtPath(ROOT).GetAttribute('xformOp:translate').Set(Gf.Vec3d(0., 0., .002))
    # Isaac Sim 5.1 requires independent world xforms for nested rigid bodies.
    cache = UsdGeom.XformCache()
    matrices = [(UsdGeom.Xformable(p), cache.GetLocalToWorldTransform(p))
                for p in Usd.PrimRange(stage.GetPrimAtPath(BODY))
                if p.HasAPI(UsdPhysics.RigidBodyAPI) and str(p.GetPath()) != BODY]
    for xform, matrix in matrices:
        xform.MakeMatrixXform().Set(matrix)
        xform.SetResetXformStack(True)
    # Tiny inertias for massless intermediate fixed frames. Avoid the default
    # sphere inertia applied by 5.1 to each camera and mounting frame.
    for xf, _ in matrices:
        prim = xf.GetPrim()
        if not prim.HasAPI(UsdPhysics.MassAPI):
            mass = UsdPhysics.MassAPI.Apply(prim)
            mass.CreateMassAttr(.001)
            mass.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-6))
    art_api = PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath(BODY))
    art_api.CreateEnabledSelfCollisionsAttr(False)
    art_api.CreateSolverPositionIterationCountAttr(32)
    art_api.CreateSolverVelocityIterationCountAttr(4)
    for name in [SPINE] + ARMS + TMR + GRIP[0] + GRIP[1]:
        joint = stage.GetPrimAtPath(ROOT + '/Physics/' + name)
        if not joint:
            raise ValueError('Missing joint: ' + name)
        linear = name == SPINE
        api = UsdPhysics.DriveAPI.Apply(joint, 'linear' if linear else 'angular')
        if linear:
            kp, kd = 900000., 11000.
            api.CreateMaxForceAttr(3000.)
        elif name in ARMS:
            kp, kd = (300., 10.) if int(name[-1]) < 5 else (65., 2.)
        elif name in TMR:
            kp, kd = (25., .8) if name in TMR[::2] else (0., .3)
            PhysxSchema.PhysxJointAPI.Apply(joint).CreateJointFrictionAttr(0.)
        else:
            kp, kd = 2., .08
        api.CreateStiffnessAttr(kp)
        api.CreateDampingAttr(kd)
        if name in NAMES:
            q = HOME[NAMES.index(name)]
            api.CreateTargetPositionAttr(q if linear else math.degrees(q))


def install_contact_fixture(stage, robot):
    """Mount narrow stationary calibration blocks using measured gripper frames."""
    view = robot._articulation_view._physics_view
    links = list(view.shared_metatype.link_names)
    tf = view.get_link_transforms()[0]
    for side in SIDES:
        x, y, z, qx, qy, qz, qw = map(float, tf[links.index(side+'_robotiq_85_base_link')])
        orientation = Gf.Quatd(qw, qx, qy, qz).GetNormalized()
        center = Gf.Vec3d(x,y,z) + orientation.Transform(Gf.Vec3d(0.,0.,.141))
        block = UsdGeom.Cube.Define(stage, '/World/contact_' + side)
        block.CreateSizeAttr(1.)
        block.AddTranslateOp().Set(center)
        block.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(orientation)
        block.AddScaleOp().Set(Gf.Vec3f(.044, .014, .021))
        block.CreateDisplayColorAttr([(0.1, 0.45, 0.85)])
        UsdPhysics.CollisionAPI.Apply(block.GetPrim())


def main():
    print('FR3 loading', ASSET, flush=True)
    if not open_stage(str(ASSET / 'worlds/sensor_test_world.usda')):
        raise RuntimeError('Could not open the official world')
    world = World(physics_dt=DT, rendering_dt=DT, stage_units_in_meters=1.,
                  physics_prim_path='/World/physicsScene')
    stage = world.stage
    tune(stage)
    import forces
    forces.prepare(stage, ROOT)
    robot = world.scene.add(SingleArticulation(BODY, name='fr3', reset_xform_properties=False))
    from cameras import Cameras
    cameras = None if args.no_rgb else Cameras(stage, ROOT)
    video = telemetry = None
    if args.video:
        from demo_camera import DemoCamera
        video = DemoCamera(stage, args.video)
        telemetry = video.path.with_suffix('.jsonl').open('x', encoding='utf-8')
    gels = None
    if args.tactile:
        from tactile import Tactile, KEYS
        gels = Tactile(stage, ROOT)
    world.reset()
    print('FR3 joints', robot.dof_names, flush=True)
    reader = forces.ForceReader(stage, ROOT, robot)
    idx = {n: i for i, n in enumerate(robot.dof_names)}
    def indices(names):
        return np.array([idx[n] for n in names], dtype=np.int32)
    limb = indices([SPINE] + ARMS)
    hands = indices(GRIP[0] + GRIP[1])
    steer = indices(TMR[::2])
    roll = indices(TMR[1::2])
    targets = np.r_[limb, hands, steer]
    q0 = np.zeros(len(idx), dtype=np.float32)
    q0[limb] = HOME[3:18]
    robot.set_joint_positions(q0)
    robot.set_joint_velocities(np.zeros_like(q0))
    def apply(pos, vel):
        robot.apply_action(ArticulationAction(joint_positions=np.asarray(pos,dtype=np.float32), joint_indices=targets))
        robot.apply_action(ArticulationAction(joint_velocities=np.asarray(vel,dtype=np.float32), joint_indices=roll))
    apply(q0[targets], [0., 0.])
    for _ in range(60):
        world.step(render=False)
    if args.contact_fixture:
        install_contact_fixture(stage, robot)
    if gels:
        gels.initialize()
    if cameras:
        cameras.initialize()
    if video:
        video.initialize()
    if cameras or video:
        for _ in range(8):
            world.render()
    if not args.headless:
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=np.array([2.6, 2.1, 1.8]), target=np.array([.3, 0., .8]))

    rclpy.init(args=[])
    node = rclpy.create_node('fr3_isaac')
    pub = node.create_publisher
    state_pub = pub(JointState, '/isaac/joint_states', 64)
    joint_pub = pub(JointState, '/joint_states', 10)
    applied_pub = pub(JointState, '/isaac/applied_command', 64)
    force_pub = pub(JointState, '/isaac/forces', 32)
    clock_pub = pub(Clock, '/clock', 5)
    images = {k: pub(Image, '/rgb_' + k, 32) for k in cameras.paths} if cameras else {}
    if gels:
        images.update({k:pub(Image, '/' + k, 32) for k in KEYS})
    primary = np.r_[limb, hands[[0, 6]]]
    current_goal = np.array(HOME, dtype=float)
    tick, last, last_twist = 0, -100, -100
    mobile_twist = np.zeros(3)
    controlled = PLAN[3:] if args.wbc else PLAN
    if args.wbc:
        from tf2_msgs.msg import TFMessage
        from geometry_msgs.msg import TransformStamped, Twist
        tf_pub = pub(TFMessage, '/tf', 10)
        def on_twist(msg):
            nonlocal last_twist
            data = [msg.linear.x, msg.linear.y, msg.angular.z]
            if np.isfinite(data).all():
                mobile_twist[:] = data
                last_twist = tick
        node.create_subscription(Twist, '/cmd_vel', on_twist, 1)

    def on_command(msg):
        nonlocal last
        if len(msg.name) != len(controlled) or set(msg.name) != set(controlled) or len(msg.position) != len(controlled):
            return
        order = dict(zip(msg.name, msg.position))
        values = np.array([order[name] for name in controlled])
        if not np.isfinite(values).all():
            return
        current_goal[18-len(controlled):18] = values
        last = tick
    def on_grip(msg):
        if len(msg.data) == 2 and all(0 <= x <= .8 for x in msg.data):
            current_goal[18:] = msg.data
    node.create_subscription(Float64MultiArray, '/grippers/commands', on_grip, 1)
    node.create_subscription(JointState, '/isaac/joint_command', on_command, 1)
    stop = False
    def shutdown(*_):
        nonlocal stop
        stop = True
    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)

    yaw = 0.
    def measure():
        nonlocal yaw
        p, (w, x, y, z) = robot.get_world_pose()
        a = math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
        yaw += math.remainder(a-yaw, math.tau)
        j = robot.get_joint_positions()
        q = np.r_[p[:2], yaw, j[primary]]
        v = np.r_[robot.get_world_velocity()[[0,1,5]], robot.get_joint_velocities()[primary]]
        if not np.isfinite(q).all() or not np.isfinite(v).all() or abs(p[2]) > .25:
            raise RuntimeError(f'PhysX state invalid: {q}, {p}')
        return q, v, j[steer]
    q, v, azimuths = measure()
    print('FR3 ready', q, flush=True)
    stamp = None
    def send(channel, positions, velocities):
        msg = JointState(name=NAMES, position=positions.tolist(), velocity=velocities.tolist())
        msg.header.stamp = stamp
        channel.publish(msg)
        if channel is state_pub:
            joint_pub.publish(msg)

    was_active = False
    while app.is_running() and not stop and (not args.steps or tick < args.steps):
        start = time.monotonic()
        if not world.is_playing():
            world.render()
            if world.is_stopped():
                break
            continue
        rclpy.spin_once(node, timeout_sec=0.)
        rclpy.spin_once(node, timeout_sec=0.)
        active = tick - last < HZ // 4
        if was_active != active:
            print('FR3 link', 'connected' if active else 'timeout, holding', tick, flush=True)
            if not active:
                current_goal[:] = q
            was_active = active
        goal = current_goal.copy()
        if args.wbc:
            # The WBC publishes the twist in the moving base frame. Convert
            # it to the same short planar reference used by our wheel limiter.
            fresh = active and tick - last_twist < HZ // 4
            goal[:3] = projected_goal(q[:3], mobile_twist if fresh else (0., 0., 0.))
        elif not active:
            goal[:3] = q[:3]
        goal[3] = np.clip(goal[3], 0., .85)
        goal[18:] = np.clip(goal[18:], 0., .8)
        az, rates = drive(q[:3], goal[:3], azimuths, DT)
        twist = body_command(q[:3], goal[:3])
        references = np.r_[goal[3:18], np.outer(goal[18:], SIGNS).ravel(), az]
        apply(references, rates)
        # VR_record1 pairs observation k with the drive targets for k -> k+1.
        # Read them back after both calls to apply_action, before integration.
        if active and stamp is not None:
            actual = robot.get_applied_action().joint_positions[primary]
            if not np.isfinite(actual).all():
                raise RuntimeError('Invalid PhysX position target readback')
            send(applied_pub, np.r_[goal[:3], actual], np.r_[twist, np.zeros(17)])
        world.step(render=False)
        tick += 1
        q, v, azimuths = measure()
        stamp = Time(sec=tick // HZ, nanosec=round((tick % HZ)*1e9/HZ))
        send(state_pub, q, v)
        if args.wbc:
            tf = TransformStamped(child_frame_id='base_link')
            tf.header.frame_id, tf.header.stamp = 'world', stamp
            tf.transform.translation.x, tf.transform.translation.y = map(float, q[:2])
            tf.transform.rotation.z = math.sin(q[2]/2)
            tf.transform.rotation.w = math.cos(q[2]/2)
            tf_pub.publish(TFMessage(transforms=[tf]))
        clock_pub.publish(Clock(clock=stamp))
        if tick % 2 == 0:
            effort = reader.read(DT)
            ft = JointState(name=list(forces.STATE_NAMES), effort=effort.tolist())
            ft.header.stamp = stamp
            force_pub.publish(ft)
            if cameras or video or not args.headless:
                world.render()
            if video and video.write():
                telemetry.write(json.dumps(dict(frame=video.frames-1, t=tick / HZ, q=q.tolist(),
                                                twist=list(twist)), allow_nan=False) + '\n')
            frames = cameras.read() if cameras else None
            if gels:
                touches = gels.read(effort[-4:])
                if touches:
                    frames = {**(frames or {}), **touches}
            if frames:
                for key, frame in frames.items():
                    h, width, _ = frame.shape
                    msg = Image(height=h, width=width, step=width*3, encoding='rgb8', data=frame.tobytes())
                    msg.header.stamp = stamp
                    msg.header.frame_id = key + '_optical'
                    images[key].publish(msg)
            if args.contact_fixture and tick % 20 == 0:
                print('FR3 contact', tick, q[18:].round(3), effort[-4:].round(3),
                      'depth_mm', -gels.height_mm.min(axis=(1,2)) if gels else None, flush=True)
            if tick % (HZ*5) == 0 or tick == 10:
                print('FR3 step', tick, 'link', active, 'base/lift', q[:4].round(5),
                      'hands', q[18:].round(3), 'RGB std', [round(float(im.std()), 2)
                      for im in (frames or {}).values()], 'wrist', effort[[0,6]].round(3), flush=True)
        time.sleep(max(0., DT - (time.monotonic()-start)))
    if video:
        telemetry.close()
        video.close()
    if gels:
        gels.close()
    if cameras:
        cameras.close()
    node.destroy_node()
    rclpy.try_shutdown()
    world.stop()


if __name__ == '__main__':
    try:
        main()
    except BaseException:
        import traceback
        traceback.print_exc()
        os._exit(1)
    app.close()
