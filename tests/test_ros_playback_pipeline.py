"""Optional integration tests: run in a sourced ROS environment with message types."""
import importlib
import multiprocessing
import os
import threading
import time
import unittest
from collections import Counter
from pathlib import Path
from unittest.mock import Mock, patch


@unittest.skipUnless(os.environ.get("ROS_VERSION") in ("1", "2"), "requires a sourced ROS environment")
class RosPlaybackPipelineTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            for name in ("cv2", "geometry_msgs.msg", "sensor_msgs.msg", "rosgraph_msgs.msg"):
                importlib.import_module(name)
        except ImportError as exc:
            raise unittest.SkipTest("ROS messages unavailable in this Python: {}".format(exc))
        from dataloader import player, playback_messages
        cls.player = player
        cls.messages = playback_messages

    def test_integer_nanoseconds_and_ros_time_boundaries(self):
        from dataloader.ros_compat import stamp_from_ns
        for ns in (0, 999999999, 1000000001, 1790667708708566504):
            msg = stamp_from_ns(ns)
            actual = msg.to_nsec() if os.environ["ROS_VERSION"] == "1" else msg.sec * 10**9 + msg.nanosec
            self.assertEqual(actual, ns)
        for value in (1.5, 1790667708708566504.0, True, "123"):
            with self.assertRaises(TypeError):
                stamp_from_ns(value)
        with self.assertRaises(ValueError):
            stamp_from_ns(-1)
        bits = 32 if os.environ["ROS_VERSION"] == "1" else 31
        with self.assertRaises(ValueError):
            stamp_from_ns((1 << bits) * 10**9)

    def test_distinct_livox_header_timebase_and_reserved_are_preserved(self):
        import struct
        import tempfile

        if self.player.CustomMsg is None:
            self.skipTest("Livox interface unavailable")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "cloud.bin"
            path.write_bytes(struct.pack("<fffBBBI", 1, 2, 3, 4, 5, 6, 123))
            meta = {"header_timestamp_ns":"1790667708708566504", "timebase_ns":"0",
                    "lidar_id":"192", "point_count":"1", "reserved":"[1, 2, 3]"}
            msg = self.messages._helipr_livox_avia(path, 1790667709708566504, "recorded", meta)
            stamp = msg.header.stamp
            actual = stamp.to_nsec() if os.environ["ROS_VERSION"] == "1" else stamp.sec * 10**9 + stamp.nanosec
            self.assertEqual(actual, int(meta["header_timestamp_ns"]))
            self.assertEqual(msg.timebase, 0)
            self.assertEqual(list(msg.rsvd), [1, 2, 3])
            self.assertEqual(msg.lidar_id, 192)
            self.assertEqual(msg.points[0].offset_time, 123)

    def test_recorded_zero_header_and_empty_frame_override_defaults(self):
        p, _ = self.make_player()
        event = p.play_events[0]
        p.frame_metadata_cache = {"imu": {(event["timestamp_ns"], ""): {
            "header_timestamp_ns": "0", "frame_id": ""}}}
        messages, warnings, error = p._prepare_event(event)
        self.assertIsNone(error)
        msg = messages[0][1]
        self.assertEqual(msg.header.frame_id, "")
        stamp = msg.header.stamp
        actual = stamp.to_nsec() if os.environ["ROS_VERSION"] == "1" else stamp.sec * 10**9 + stamp.nanosec
        self.assertEqual(actual, 0)
        p.frame_overrides = {"imu": "explicit"}
        self.assertEqual(p._prepare_event(event)[0][0][1].header.frame_id, "explicit")

    def make_player(self, loop=False):
        p = self.player.UnifiedDatasetPlayer.__new__(self.player.UnifiedDatasetPlayer)
        p.sequence_dir = Path(".")
        p.manifest = {"sensors": {"imu": {"kind": "imu", "format": "ros_imu"}}}
        p.frame_overrides = {}
        p.transform_enabled = False
        p.transform_config = {}
        p.frame_metadata_cache = {}
        p.pose_pub = None
        p.clock_pub = None
        p.csv_cache = {"imu": {}}
        p.start_stamp = 1700000000000000001
        p.play_events = []
        for i in range(21):
            stamp = p.start_stamp + i * 20000000
            p.csv_cache["imu"][stamp] = [str(stamp)] + ["0.1"] * 37
            p.play_events.append({"sensor": "imu", "timestamp_ns": stamp, "relative_path": "imu.csv"})
        p.published_counts = Counter()
        p.total_published_counts = Counter()
        p.failed_counts = Counter()
        p.first_failure = None
        p.error_policy = "stop"
        p.playback_report_path = ""
        p.wait_acked_timeout_sec = -1
        p.cloud_schema_cache = {}
        p.cloud_frame_cache = {}
        p.pose_stamps = []
        p.pose_mats = []
        p.static_transform = None
        p.read_ahead_queue_size = 4
        p.read_ahead_worker = "process"
        p.read_ahead_workers = 2
        p.play_rate = 1.0
        p.loop = loop
        p.paused = False
        p.stop_requested = False
        p._control_lock = threading.RLock()
        p._playback_clock = None
        p._playback_thread = None
        p.playback_state = "ready"
        received = []
        def publish(message):
            if isinstance(message, bytes):
                from rclpy.serialization import deserialize_message
                from sensor_msgs.msg import Imu
                message = deserialize_message(message, Imu)
            stamp = message.header.stamp
            value = stamp.sec * 10**9 + stamp.nanosec if os.environ["ROS_VERSION"] == "2" else stamp.to_nsec()
            received.append(value)
        p.publishers = {"imu": Mock(publish=publish)}
        for name in ("_poll_keyboard", "_pause_status", "_restore_keyboard", "_term_newline", "_term_line", "_maybe_log_progress"):
            setattr(p, name, Mock())
        p._color = lambda text, *args: text
        return p, received

    def wait_for(self, condition):
        deadline = time.monotonic() + 10
        while not condition() and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertTrue(condition(), "playback condition timed out")

    def test_spawn_pause_rate_loop_and_stop_preserve_order(self):
        p, received = self.make_player(loop=True)
        ros = Mock()
        ros.is_shutdown.return_value = False
        with patch.object(self.player, "rospy", ros):
            p.play()
            try:
                self.wait_for(lambda: len(received) >= 3)
                p.pause()
                time.sleep(0.06)  # Let any in-flight publish finish.
                count = len(received)
                time.sleep(0.06)
                self.assertEqual(len(received), count)
                p.set_rate(2)
                p.play()
                self.wait_for(lambda: len(received) >= 24)
            finally:
                thread = p._playback_thread
                p.stop()
                if thread is not None:
                    thread.join(timeout=10)
                    self.assertFalse(thread.is_alive())
            expected = [event["timestamp_ns"] for event in p.play_events]
            self.assertEqual(received, [expected[i % len(expected)] for i in range(len(received))])
            self.assertEqual(p.playback_state, "stopped")
            self.assertFalse(multiprocessing.active_children())
            ros.logwarn.assert_not_called()
            # Scheduler latency under shared CI load is not a correctness failure.
            # Decode/publish failures still fail this test; timing is benchmarked
            # separately without competing workloads.
            for call in ros.logwarn_throttle.call_args_list:
                self.assertIn(call.args[1], (
                    "read-ahead buffer empty; decoding cannot keep up with playback",
                    "playback is over 100 ms behind schedule; reduce playback rate or system load",
                ))

    def test_stop_before_prefill_has_no_late_publications(self):
        p, received = self.make_player()
        ros = Mock()
        ros.is_shutdown.return_value = False
        with patch.object(self.player, "rospy", ros):
            p.play()
            thread = p._playback_thread
            p.stop()
            thread.join(timeout=10)
            self.assertFalse(thread.is_alive())
            count = len(received)
            time.sleep(0.06)
            self.assertEqual(len(received), count)
            self.assertFalse(multiprocessing.active_children())
