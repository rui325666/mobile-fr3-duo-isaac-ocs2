#!/usr/bin/env python3
"""Local LeRobot recording of Isaac + OCS2 with 53 state and 20 action fields.

Run with ./run record after installing the project recording dependencies.
Only complete sets sharing the same simulation timestamp enter the dataset.
"""

import argparse
import json
import math
import os
from pathlib import Path
import select
import subprocess
import sys
import time

import numpy as np
from PIL import Image as PILImage
import pinocchio as pin
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState

import fr3_schema as schema
from layout import NAMES, HZ

URDF = Path(__file__).resolve().parent / "model" / "fr3_mobile.urdf"

STATE = "/isaac/joint_states"
COMMAND = "/isaac/applied_command"
FORCES = "/isaac/forces"
RGB = {f"/rgb_{name}": key for name, key in schema.RGB_FEATURES.items()}
GELS = dict(zip(("/gelsight_" + k for k in schema.TACTILE_SENSOR_KEYS),
                schema.TACTILE_FEATURES, strict=True))
JOINTS = tuple(NAMES)
NS = 1_000_000_000


def sensor_metadata(tactile):
    return {
        "physics_hz": HZ,
        "observation_timing": "Measured state and images at completed physics tick k",
        "action_timing": "Drive references submitted for the next physics step (k to k+1)",
        "drive_target_source": "PhysX position target readback before integration, asynchronous ROS 2 control",
        "base_command_source": "limited body twist submitted to the steering and rolling modules",
        "rgb_source": ["ZED left", "left D405", "right D405"],
        "wrist_source": "PhysX joint7 child-frame reactions, including gravity and inertia",
        "pad_source": "PhysX rigid fingertip net contact force magnitude, all objects",
        "tactile_source": ("TacEx TaximTorch, virtual rigid-pad depth and measured force, "
                           "10 N/mm up to 2 mm, uncalibrated") if tactile else None,
    }


def features(tactile):
    return schema.recording_features(tactile)


def image_array(msg, tactile):
    h, w = msg.height, msg.width
    if (msg.encoding != "rgb8" or not h or not w or msg.step < 3 * w
            or len(msg.data) != h * msg.step):
        raise ValueError("Expected a complete rgb8 image with valid height, width and step")
    pixels = np.frombuffer(msg.data, np.uint8).reshape(h, msg.step)[:, :3 * w].reshape(h, w, 3)
    if tactile:
        if (h, w) != (120, 160):
            raise ValueError(f"GelSight requires 120×160 RGB, got {h}×{w}")
    elif (h, w) != (256, 256):
        if h != w or h < 256:
            raise ValueError(f"Expected square RGB images ≥256 pixels, got {h}×{w}")
        pixels = np.asarray(PILImage.fromarray(pixels).resize((256, 256), PILImage.Resampling.BOX))
    return np.ascontiguousarray(pixels)


def joint_sample(msg):
    lookup = {name: i for i, name in enumerate(msg.name)}
    missing = set(JOINTS) - lookup.keys()
    if missing or len(lookup) != len(msg.name) or len(msg.position) != len(msg.name):
        raise ValueError(f"Missing, duplicate or incomplete joints: {sorted(missing)}")
    q = np.array([msg.position[lookup[name]] for name in JOINTS])
    if len(msg.velocity) == len(msg.name):
        twist = np.array([msg.velocity[lookup[name]] for name in JOINTS[:3]])
    elif len(msg.velocity) == 3 and tuple(msg.name[:3]) == JOINTS[:3]:
        twist = np.asarray(msg.velocity)
    else:
        raise ValueError("Missing or ambiguous base velocity")
    if not np.isfinite(q).all() or not np.isfinite(twist).all():
        raise ValueError("Joint position or base velocity is not finite")
    return q, twist


class Telemetry:
    """Per-episode reference frame and independent quaternion histories for state/action."""

    def __init__(self):
        self.model = pin.buildModelFromUrdf(str(URDF))
        if self.model.nq != 18 or tuple(self.model.names)[1:] != JOINTS[:18]:
            raise ValueError("Planning URDF does not match the 18 OCS2 coordinates")
        self.data = self.model.createData()
        self.base, *self.tcp = [self.model.getFrameId(n) for n in ("base_link", "left_tcp", "right_tcp")]
        if max(self.base, *self.tcp) >= self.model.nframes:
            raise ValueError("Missing base_link or TCP frame in planning URDF")
        self.origin = None
        self.previous = {}

    def poses(self, q, source):
        pin.framesForwardKinematics(self.model, self.data, q[:18])
        local = self.data.oMf[self.base].inverse()
        result = []
        for frame in self.tcp:
            key = (source, frame)
            pose = pin.SE3ToXYZQUAT(local * self.data.oMf[frame])
            self.previous[key] = schema.continuous_pose_quaternion(pose, self.previous.get(key))
            result.append(self.previous[key])
        return result

    def pack(self, messages):
        q, (vx, vy, wz) = joint_sample(messages[STATE])
        cmd, twist = joint_sample(messages[COMMAND])
        forces = messages[FORCES]
        if len(forces.effort) != 16 or (forces.name and tuple(forces.name) != schema.STATE_NAMES[-16:]):
            raise ValueError("Expected both wrist wrenches and four pad forces in FR3 schema order")
        if self.origin is None:
            self.origin = q[:3].copy()
        c, s = math.cos(q[2]), math.sin(q[2])
        left, right = self.poses(q, STATE)
        state = schema.pack_state(
            left_joints=q[4:11], right_joints=q[11:18], spine_position=q[3],
            left_tcp_pose=left, right_tcp_pose=right,
            left_gripper_position=q[18], right_gripper_position=q[19],
            base_relative_pose=schema.relative_base_pose(q[:3], self.origin),
            base_velocity=[c * vx + s * vy, -s * vx + c * vy, wz],
            left_wrench=forces.effort[:6], right_wrench=forces.effort[6:12],
            pad_forces=forces.effort[12:],
        )
        left, right = self.poses(cmd, COMMAND)
        action = schema.pack_action(
            left_tcp_target=left, right_tcp_target=right,
            left_gripper_target=cmd[18], right_gripper_target=cmd[19],
            base_velocity_command=twist, spine_target=cmd[3],
        )
        return state, action


class Episode:
    """Match integer ROS times with bounded pending memory. Never hold a stale sample."""

    def __init__(self, fps, tactile, task):
        self.fps, self.task, self.tactile = fps, task, tactile
        self.images = RGB | GELS if tactile else RGB
        self.topics = (STATE, COMMAND, FORCES, *self.images)
        self.telemetry = Telemetry()
        self.stamps = []
        self.pending = {}
        self.last_seen = {}
        self.last_frame = time.monotonic()

    def receive(self, topic, msg):
        stamp = msg.header.stamp
        ns = stamp.sec * NS + stamp.nanosec
        if ns < 0 or stamp.nanosec >= NS:
            raise ValueError(f"Invalid stamp on {topic}")
        if ns < self.last_seen.get(topic, ns):
            raise ValueError(f"Simulation timestamp went backwards on {topic}")
        self.last_seen[topic] = ns
        offset = 0
        if self.stamps:
            # LeRobot videos are constant-rate. Select one real sample per frame interval.
            offset = (ns - self.stamps[0]) * self.fps - len(self.stamps) * NS
            if offset < -NS // 4:
                return
        row = self.pending.setdefault(ns, {})
        row[topic] = msg
        if len(self.pending) > 64:
            self.pending.pop(min(self.pending))
        if len(row) != len(self.topics):
            return
        if offset > NS // 2:
            expected = self.stamps[0] + round(len(self.stamps) * NS / self.fps)
            previous = next((r for t, r in self.pending.items() if abs(t - expected) <= 1), {})
            missing = ", ".join(topic for topic in self.topics if topic not in previous)
            raise ValueError(f"Missing synchronized frame {len(self.stamps)} at {self.fps} Hz "
                             f"near {expected} ns. Missing topics: {missing}")
        self.pending = {t: sample for t, sample in self.pending.items() if t > ns}
        state, action = self.telemetry.pack(row)
        frame = {"observation.state": state, "action": action, "task": self.task}
        for channel, key in self.images.items():
            frame[key] = image_array(row[channel], channel in GELS)
        if self.tactile:
            frame[schema.TACTILE_TIME] = np.array([ns / NS], np.float32)
        self.stamps.append(ns)
        self.last_frame = time.monotonic()
        return frame

    def check_timeout(self, timeout):
        if time.monotonic() - self.last_frame >= timeout:
            seen = ", ".join(f"{t}={self.last_seen.get(t, 'missing')}" for t in self.topics)
            raise TimeoutError(f"No synchronized frame for {timeout:g}s. Last stamps (ns): {seen}")

    def save(self, dataset):
        index = dataset.meta.total_episodes
        dataset.save_episode()
        audit = {
            "stamp_ns": self.stamps, "topics": self.topics,
            "initial_base_xy_yaw": self.telemetry.origin.tolist(),
            "coordinate_frame": "base_link", "quaternion_order": "xyzw",
            "base_velocity_frame": "base_link", "base_relative_pose_frame": "episode start",
            "state_tcp_source": f"URDF FK of {STATE}", "action_tcp_source": f"URDF FK of {COMMAND}",
            "force_source": FORCES, "pad_force_order": schema.TACTILE_SENSOR_KEYS,
            **sensor_metadata(self.tactile),
            "state_units": dict(zip(schema.STATE_NAMES, schema.STATE_UNITS, strict=True)),
            "action_units": dict(zip(schema.ACTION_NAMES, schema.ACTION_UNITS, strict=True)),
        }
        path = dataset.root / "meta" / f"capture_{index:06d}.json"
        path.write_text(json.dumps(audit, indent=2) + "\n", encoding="utf-8")
        print(f"Saved episode {index}, {len(self.stamps)} frames in {dataset.root}", flush=True)


def new_dataset(args):
    from lerobot.datasets.lerobot_dataset import CODEBASE_VERSION, LeRobotDataset

    if CODEBASE_VERSION != "v3.0":
        raise RuntimeError("Expected LeRobot v3.0 format. Run scripts/install_lerobot.sh.")

    root = args.output_dir.expanduser().resolve()
    version = 1
    while (root / f"v{version}").exists():
        version += 1
    return LeRobotDataset.create(
        repo_id=f"local/fr3_mobile_v{version}", root=root / f"v{version}", fps=args.fps,
        robot_type="mobile_fr3_duo_isaac", features=features(args.tactile),
        use_videos=True, image_writer_processes=0, image_writer_threads=6, video_backend="pyav",
    )


def capture(node, args, dataset):
    episode = Episode(args.fps, args.tactile, args.task)

    def process(topic, msg):
        frame = episode.receive(topic, msg)
        if frame is not None:
            dataset.add_frame(frame)
            # LeRobot 0.3.4 has an unbounded PNG writer queue. Apply backpressure
            # if the disk is slow instead of accumulating a full episode in RAM.
            if dataset.image_writer.queue.qsize() > 96:
                dataset.image_writer.wait_until_done()
            if len(episode.stamps) == 1 or len(episode.stamps) % args.fps == 0:
                print(f"{len(episode.stamps)} synchronized frames", flush=True)

    subscriptions = []
    try:
        for topic in episode.topics:
            image = topic in episode.images
            # Match the bridge's reliable writers. Dropping one fragment of a
            # camera frame would otherwise invalidate the whole episode.
            qos = QoSProfile(depth=32 if image else 64, reliability=ReliabilityPolicy.RELIABLE)
            subscriptions.append(node.create_subscription(
                Image if image else JointState, topic, lambda msg, t=topic: process(t, msg), qos))
        print("Waiting for matching simulation timestamps…", flush=True)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            episode.check_timeout(args.timeout)
            if args.frames and len(episode.stamps) >= args.frames:
                return episode
            if not args.frames and select.select([sys.stdin], [], [], 0)[0]:
                line = sys.stdin.readline()
                key = line.strip().lower() if line else "q"
                if key == "3" and episode.stamps:
                    return episode
                if key in ("1", "q"):
                    dataset.clear_episode_buffer()
                    return key
        raise KeyboardInterrupt
    finally:
        for sub in subscriptions:
            node.destroy_subscription(sub)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path("dataset"))
    parser.add_argument("--task", default="Control the Mobile FR3 Duo with both arms and the mobile base.")
    rate = HZ // 2
    parser.add_argument("--fps", type=int, default=rate,
                        choices=[i for i in range(1, rate + 1) if rate % i == 0])
    parser.add_argument("--frames", type=int, help="Save exactly N synchronized frames, then exit")
    parser.add_argument("--timeout", type=float, default=30, help="No-frame timeout in wall seconds")
    parser.add_argument("--tactile", action="store_true", help="Require four synchronized GelSight RGB streams")
    args = parser.parse_args()
    if (args.fps <= 0 or (args.frames is not None and args.frames <= 0)
            or not math.isfinite(args.timeout) or args.timeout <= 0 or not args.task.strip()):
        parser.error("Provide a task and positive fps, frames and timeout")

    os.environ["HF_HUB_OFFLINE"] = "1"
    os.environ["HF_DATASETS_OFFLINE"] = "1"
    dataset = new_dataset(args)
    print(f"Recording locally to {dataset.root}", flush=True)
    rclpy.init(args=[])
    node = rclpy.create_node("fr3_mobile_recorder")
    viewer = None
    try:
        while rclpy.ok():
            if not args.frames:
                key = input("1 清空本段  2 开始  3 保存  4 回看已保存的最后一段  q 退出（按回车确认）\n").strip().lower()
                if key == "q":
                    break
                if key == "1":
                    dataset.clear_episode_buffer()
                if key == "4" and dataset.meta.total_episodes and (viewer is None or viewer.poll() is not None):
                    viewer = subprocess.Popen([
                        sys.executable, "-m", "lerobot.scripts.visualize_dataset",
                        "--repo-id", dataset.repo_id, "--root", str(dataset.root),
                        "--episode-index", str(dataset.meta.total_episodes - 1),
                    ])
                if key != "2":
                    continue
            try:
                result = capture(node, args, dataset)
            except (TimeoutError, ValueError) as exc:
                dataset.clear_episode_buffer()
                print(f"Discarded incomplete episode: {exc}", file=sys.stderr)
                if args.frames:
                    return 1
                continue
            if isinstance(result, Episode):
                result.save(dataset)
            if args.frames or result == "q":
                break
    except (KeyboardInterrupt, EOFError):
        dataset.clear_episode_buffer()
        return 130
    finally:
        dataset.stop_image_writer()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
