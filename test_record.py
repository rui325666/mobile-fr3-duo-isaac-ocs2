"""Offline tests with generated ROS messages. No simulator or ROS graph required."""

import json
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from sensor_msgs.msg import JointState, Image

import audit as validator
import forces
import fr3_schema as schema
from layout import HOME, NAMES
import record as rec


def messages(ns, tactile=False):
    state = JointState(name=NAMES.copy(), position=[1., 2., math.pi / 2, *HOME[3:]],
                       velocity=[1., 0., .1] + [0.] * 17)
    cmd = JointState(name=NAMES.copy(), position=HOME, velocity=[.2, -.1, .3])
    cmd.position[3] += .03
    cmd.position[18] = .4
    forces = JointState(effort=[float(i) for i in range(16)])
    batch = {rec.STATE: state, rec.COMMAND: cmd, rec.FORCES: forces}
    for i, topic in enumerate(rec.RGB | rec.GELS if tactile else rec.RGB):
        h, w = (120, 160) if topic in rec.GELS else (256, 256)
        step = 3 * w + 2  # ROS rows may include padding
        batch[topic] = Image(encoding="rgb8", height=h, width=w, step=step,
                             data=(bytes([22 + i, 42, 84]) * w + b"\x00\x00") * h)
    for msg in batch.values():
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, rec.NS)
    return batch


def feed(episode, batch):
    result = None
    for topic, msg in reversed(list(batch.items())):
        result = episode.receive(topic, msg)
    return result


class RecordTest(unittest.TestCase):
    def test_schema_layout(self):
        self.assertEqual(len(schema.STATE_NAMES), len(schema.STATE_UNITS))
        self.assertEqual(len(schema.ACTION_NAMES), len(schema.ACTION_UNITS))
        self.assertEqual(len(set(schema.STATE_NAMES)), 53)
        self.assertEqual(len(set(schema.ACTION_NAMES)), 20)
        self.assertEqual(schema.STATE_NAMES[-16:], forces.STATE_NAMES)
        self.assertEqual(schema.STATE_NAMES[18:22], tuple("left.ee.quat." + a for a in "xyzw"))
        self.assertEqual(schema.ACTION_NAMES[10:14], tuple("right.ee_target.quat." + a for a in "xyzw"))
        fields = schema.recording_features()
        fields["action"]["names"].reverse()
        self.assertEqual(schema.recording_features()["action"]["names"], list(schema.ACTION_NAMES))

    def test_pose_sign_and_angle_wrap(self):
        p = np.array([1., 2., 3., 0., 0., 0., 1.])
        neg = p.copy()
        neg[-1] = -1.
        np.testing.assert_array_equal(schema.continuous_pose_quaternion(neg, p), p)
        self.assertEqual(neg[-1], -1.)
        with self.assertRaisesRegex(ValueError, "unit"):
            schema.continuous_pose_quaternion(np.zeros(7), None)
        pose = schema.relative_base_pose([0., 0., .1 - math.pi], [0., 0., math.pi - .1])
        self.assertAlmostEqual(pose[2], .2)

    def test_schema_and_frames(self):
        ep = rec.Episode(30, False, "test")
        row = feed(ep, messages(1))
        state, action = row["observation.state"], row["action"]
        self.assertEqual(state.shape, (53,))
        self.assertEqual(action.shape, (20,))
        self.assertEqual(set(row), {*rec.features(False), "task"})
        np.testing.assert_allclose(state[31:37], [0., 0., 0., 0., -1., .1], atol=1e-6)
        np.testing.assert_allclose(state[37:], np.arange(16))
        np.testing.assert_allclose(action[14:], [.4, 0., .2, -.1, .3, .23])
        for start in (0, 7):
            measured = state[15 + start:22 + start]
            goal = action[start:start + 7]
            np.testing.assert_allclose(goal[:3] - measured[:3], [0., 0., .03], atol=1e-6)
            self.assertAlmostEqual(abs(goal[3:] @ measured[3:]), 1., places=5)
        np.testing.assert_array_equal(row[rec.RGB["/rgb_head"]][-1, -1], [22, 42, 84])
        next_sample = messages(33_333_334)
        next_sample[rec.STATE].position[1] += .3
        state = feed(ep, next_sample)["observation.state"]
        np.testing.assert_allclose(state[31:34], [.3, 0., 0.], atol=1e-6)

    def test_exact_stamps_tactile_and_missing_stream(self):
        ep = rec.Episode(30, True, "test")
        row = messages(rec.NS, True)
        held = row.pop("/gelsight_left_right")
        self.assertIsNone(feed(ep, row))
        held.header.stamp.nanosec += 1
        self.assertIsNone(ep.receive("/gelsight_left_right", held))
        self.assertFalse(ep.stamps)
        with self.assertRaisesRegex(TimeoutError, "gelsight_left_right"):
            ep.check_timeout(0.)
        frame = feed(ep, messages(rec.NS + 33_333_333, True))
        self.assertAlmostEqual(frame["observation.tactile_sim_time_s"][0], 1 + 1 / 30, places=6)
        self.assertEqual(frame[rec.GELS["/gelsight_left_left"]].shape, (120, 160, 3))

    def test_incomplete_frame_names_missing_channel(self):
        ep = rec.Episode(30, True, "test")
        feed(ep, messages(0, True))
        partial = messages(33_333_333, True)
        partial.pop("/gelsight_right_left")
        self.assertIsNone(feed(ep, partial))
        with self.assertRaisesRegex(ValueError, "Missing topics: /gelsight_right_left$"):
            feed(ep, messages(66_666_667, True))

    def test_bad_measurements_and_clock(self):
        ep = rec.Episode(30, False, "test")
        row = messages(0)
        row[rec.FORCES].effort[7] = float("nan")
        with self.assertRaises(ValueError):
            feed(ep, row)
        row = messages(1)
        row[rec.STATE].name[-1] = "unknown"
        with self.assertRaises(ValueError):
            feed(ep, row)
        self.assertIsNotNone(feed(ep, messages(100)))
        self.assertIsNone(feed(ep, messages(16_666_767)))
        with self.assertRaisesRegex(ValueError, "Missing synchronized"):
            feed(ep, messages(66_666_767))
        with self.assertRaisesRegex(ValueError, "backwards"):
            feed(ep, messages(10))

    def test_lerobot_round_trip(self):
        os.environ["HF_HUB_OFFLINE"] = "1"
        os.environ["HF_DATASETS_OFFLINE"] = "1"
        from lerobot.datasets.lerobot_dataset import LeRobotDataset

        with TemporaryDirectory() as output:
            for version, tactile in enumerate((False, True), start=1):
                args = SimpleNamespace(output_dir=Path(output), fps=30, tactile=tactile,
                                       task="local test", frames=30, timeout=30.)
                dataset = rec.new_dataset(args)
                try:
                    callbacks = {}

                    def register(_, topic, callback, qos):
                        self.assertEqual(qos.reliability, rec.ReliabilityPolicy.RELIABLE)
                        callbacks[topic] = callback
                        return topic

                    node = SimpleNamespace(create_subscription=register, destroy_subscription=callbacks.pop)
                    stream = (item for i in range(30) for item in
                              messages(rec.NS + round(rec.NS * i / 30), tactile).items())

                    def spin(node, timeout_sec):
                        topic, msg = next(stream)
                        callbacks[topic](msg)

                    with patch.object(rec.rclpy, "ok", return_value=True), patch.object(rec.rclpy, "spin_once", spin):
                        ep = rec.capture(node, args, dataset)
                    self.assertEqual(callbacks, {})
                    ep.save(dataset)
                finally:
                    dataset.stop_image_writer()
                root = Path(output) / f"v{version}"
                audit = json.loads((root / "meta/capture_000000.json").read_text())
                self.assertEqual(audit["stamp_ns"], ep.stamps)
                self.assertEqual(len(list(root.rglob("*.mp4"))), 3)
                validator.audit(root)
                if tactile:
                    validator.audit(Path(output) / "v1", reference=root)
                    with self.assertRaisesRegex(ValueError, "free-to-contact"):
                        validator.audit(root, contact=True)
                with self.assertRaises(FileNotFoundError):
                    validator.audit(root, reference=Path(output) / "missing")
                fields = json.loads((root / "meta/info.json").read_text())["features"]
                fields["action"]["names"].reverse()
                with self.assertRaisesRegex(ValueError, "action.names"):
                    validator.validate_features(fields)
                loaded = LeRobotDataset(repo_id=dataset.repo_id, root=root, video_backend="pyav")
                self.assertEqual(len(loaded), 30)
                self.assertEqual(loaded.meta.fps, 30)
                last = loaded[29]
                self.assertEqual(last["task"], "local test")
                self.assertTrue(set(rec.features(tactile)).issubset(last))
                np.testing.assert_allclose(last["observation.state"][37:], np.arange(16))
                np.testing.assert_allclose(last["action"][14:], [.4, 0., .2, -.1, .3, .23])


if __name__ == "__main__":
    unittest.main()
