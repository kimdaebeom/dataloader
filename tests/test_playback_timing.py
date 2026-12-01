"""Playback regressions; ROS transport is separately exercised with real data."""
import importlib.util
import tempfile
import threading
import queue
import time
import unittest
from collections import Counter
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch

from dataloader.playback_clock import PlaybackClock
from dataloader.playback_buffer import ExecutorReadAhead, ReadAhead


class FakeTime:
    def __init__(self):
        self.value = 0.0

    def monotonic(self):
        return self.value

    def sleep(self, seconds):
        self.value += seconds


class PlaybackClockTest(unittest.TestCase):
    def test_processing_time_counts_toward_deadline(self):
        time = FakeTime()
        clock = PlaybackClock(now=time.monotonic)
        time.sleep(0.03)
        self.assertAlmostEqual(clock.delay_until(0.1), 0.07)
        time.sleep(0.2)
        self.assertEqual(clock.delay_until(0.2), 0.0)

    def test_pause_and_rate_changes_preserve_position(self):
        time = FakeTime()
        clock = PlaybackClock(now=time.monotonic)
        time.sleep(0.25)
        clock.set_paused(True)
        time.sleep(10)
        clock.set_rate(2)
        time.sleep(10)
        clock.set_paused(False)
        self.assertAlmostEqual(clock.delay_until(1), 0.375)
        time.sleep(0.125)
        clock.set_rate(0.5)
        self.assertAlmostEqual(clock.delay_until(1), 1.0)

    def test_initial_pause_does_not_advance_playback(self):
        time = FakeTime()
        clock = PlaybackClock(paused=True, now=time.monotonic)
        time.sleep(10)
        clock.set_paused(False)
        self.assertEqual(clock.delay_until(1), 1)

    def test_rejects_invalid_rates(self):
        for rate in (0, -1, float("nan"), float("inf"), -float("inf")):
            with self.subTest(rate=rate), self.assertRaises(ValueError):
                PlaybackClock(rate=rate)


class ReadAheadTest(unittest.TestCase):
    def test_fifo_and_capacity_bound(self):
        prepared = []
        def prepare(event):
            prepared.append(event)
            return event * 2
        buffer = ReadAhead(range(100), prepare, 2).start()
        try:
            self.assertTrue(buffer.ready.wait(1))
            self.assertLessEqual(len(prepared), 3)  # Two queued, at most one in flight.
            self.assertEqual([buffer.get(timeout=1) for _ in range(100)], list(range(0, 200, 2)))
        finally:
            buffer.close()
        self.assertFalse(buffer._thread.is_alive())

    def test_close_unblocks_full_queue(self):
        buffer = ReadAhead(range(100), lambda value: value, 1).start()
        self.assertTrue(buffer.ready.wait(1))
        buffer.close()
        self.assertFalse(buffer._thread.is_alive())

    def test_short_input_and_failure_do_not_deadlock_startup(self):
        buffer = ReadAhead([7], lambda value: value, 100).start()
        try:
            self.assertTrue(buffer.ready.wait(1))
            self.assertEqual(buffer.get(), 7)
        finally:
            buffer.close()
        def fail(_):
            raise ValueError("bad input")
        buffer = ReadAhead([7], fail, 100).start()
        try:
            self.assertTrue(buffer.ready.wait(1))
            with self.assertRaisesRegex(RuntimeError, "read-ahead worker failed"):
                buffer.get()
        finally:
            buffer.close()


class ExecutorReadAheadTest(unittest.TestCase):
    def test_out_of_order_completion_keeps_source_order_and_bounded_submission(self):
        from concurrent.futures import ThreadPoolExecutor
        gate = threading.Event()
        second_done = threading.Event()
        def prepare(value):
            if value == 0:
                gate.wait(2)
            if value == 1:
                second_done.set()
            return value
        with ThreadPoolExecutor(max_workers=2) as executor:
            buffer = ExecutorReadAhead(range(20), prepare, 3, executor).start()
            try:
                self.assertTrue(second_done.wait(1))
                self.assertFalse(buffer.ready.is_set())
                self.assertEqual(len(buffer._pending), 3)
                with self.assertRaises(queue.Empty):
                    buffer.get(timeout=0.001)
                gate.set()
                self.assertTrue(buffer.ready.wait(1))
                self.assertEqual([buffer.get(timeout=1) for _ in range(20)], list(range(20)))
            finally:
                gate.set()
                buffer.close()

    def test_short_empty_and_failed_input_finish_prefill(self):
        from concurrent.futures import ThreadPoolExecutor
        with ThreadPoolExecutor(max_workers=1) as executor:
            for events in ([], [7]):
                buffer = ExecutorReadAhead(events, lambda v: v, 100, executor).start()
                self.assertTrue(buffer.ready.wait(1))
                if events:
                    self.assertEqual(buffer.get(), 7)
                buffer.close()
            def fail(_):
                raise ValueError("bad sample")
            buffer = ExecutorReadAhead([1], fail, 10, executor).start()
            self.assertTrue(buffer.ready.wait(1))
            with self.assertRaisesRegex(RuntimeError, "read-ahead worker failed"):
                buffer.get()
            buffer.close()

    def test_completion_at_timeout_boundary_is_not_a_worker_failure(self):
        from concurrent.futures import TimeoutError
        future = Mock()
        future.result.side_effect = [TimeoutError(), 7]
        future.done.return_value = True
        executor = Mock()
        executor.submit.return_value = future
        buffer = ExecutorReadAhead([1], lambda v: v, 1, executor).start()
        self.assertEqual(buffer.get(), 7)
        buffer.close()

    def test_close_stops_submission_and_drains_only_bounded_work(self):
        from concurrent.futures import ThreadPoolExecutor
        gate = threading.Event()
        with ThreadPoolExecutor(max_workers=1) as executor:
            buffer = ExecutorReadAhead(range(100), lambda v: gate.wait(2), 10, executor).start()
            futures = list(buffer._pending)
            buffer.close()
            gate.set()
        self.assertEqual(len(futures), 10)
        self.assertTrue(all(f.done() and not f.cancelled() for f in futures))
        self.assertEqual(len(buffer._pending), 0)


class FakeImu:
    def __init__(self):
        self.header = SimpleNamespace(stamp=None, frame_id="")
        self.orientation = SimpleNamespace(x=0, y=0, z=0, w=0)
        self.angular_velocity = SimpleNamespace(x=0, y=0, z=0)
        self.linear_acceleration = SimpleNamespace(x=0, y=0, z=0)
        self.orientation_covariance = [0.0] * 9
        self.angular_velocity_covariance = [0.0] * 9
        self.linear_acceleration_covariance = [0.0] * 9


def load_player_without_ros():
    """Load the real player privately; do not install fake ROS modules globally."""
    modules = {}
    for name in ("cv2", "geometry_msgs.msg", "rosgraph_msgs.msg", "sensor_msgs.msg",
                 "dataloader.ros_compat"):
        modules[name] = ModuleType(name)
    modules["geometry_msgs.msg"].PoseStamped = object
    modules["rosgraph_msgs.msg"].Clock = object
    sensor = modules["sensor_msgs.msg"]
    for name in ("Image", "MagneticField", "NavSatFix", "PointCloud2"):
        setattr(sensor, name, object)
    sensor.Imu = FakeImu
    sensor.PointField = SimpleNamespace(FLOAT32=7, UINT32=6, UINT16=4, INT32=5, UINT8=2)
    ros = Mock()
    ros.is_shutdown.return_value = False
    modules["dataloader.ros_compat"].ros = ros
    modules["dataloader.ros_compat"].stamp_from_ns = lambda stamp: stamp
    # catkin devel packages use a relay __init__.py outside the source tree.
    path = importlib.util.find_spec("dataloader.player").origin
    spec = importlib.util.spec_from_file_location("_timing_test_player", path)
    player = importlib.util.module_from_spec(spec)
    # Resolve this lazy import before patch.dict restores sys.modules. Otherwise
    # concurrent.futures retains a class from a removed module, breaking spawn
    # pickling in real ROS tests that run later in the same interpreter.
    importlib.import_module("concurrent.futures.process")
    message_path = importlib.util.find_spec("dataloader.playback_messages").origin
    message_spec = importlib.util.spec_from_file_location("dataloader.playback_messages", message_path)
    messages = importlib.util.module_from_spec(message_spec)
    modules["dataloader.playback_messages"] = messages
    with patch.dict("sys.modules", modules):
        message_spec.loader.exec_module(messages)
        spec.loader.exec_module(player)
    return player, messages


class PlayerRegressionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module, cls.messages = load_player_without_ros()

    def setUp(self):
        self.module.rospy.reset_mock()
        self.p = self.module.UnifiedDatasetPlayer.__new__(self.module.UnifiedDatasetPlayer)
        self.p._control_lock = threading.RLock()
        self.p._playback_clock = None
        self.p.play_rate = 1.0
        self.p.paused = False
        self.p.stop_requested = False
        self.p.loop = False
        self.p.published_counts = Counter()
        self.p.total_published_counts = Counter()
        self.p.failed_counts = Counter()
        self.p.first_failure = None
        self.p.error_policy = "stop"
        self.p.playback_report_path = ""
        self.p.wait_acked_timeout_sec = -1
        self.p.read_ahead_queue_size = 0
        self.p.read_ahead_worker = "thread"
        self.p.read_ahead_workers = 1
        self.p.cloud_schema_cache = {}
        self.p.cloud_frame_cache = {}
        self.p.pose_stamps = []
        self.p.pose_mats = []
        self.p.static_transform = None
        self.p.pose_pub = None
        self.p.publish_flags = {"clock": False, "imu": True, "cloud": True}
        self.p.topic_overrides = {}
        self.p.frame_overrides = {}
        self.p.publishers = {}
        self.p.csv_cache = {}
        self.p.frame_metadata_cache = {}
        self.p.transform_enabled = False
        self.p.transform_config = {}
        self.p.sequence_dir = Path(".")
        self.p.manifest = {"sensors": {}}
        for name in ("_poll_keyboard", "_pause_status", "_restore_keyboard", "_term_newline",
                     "_term_line", "_maybe_log_progress", "_publish_clock"):
            setattr(self.p, name, Mock())
        self.p._color = lambda text, *args: text

    def test_native_cloud_preserves_schema_header_and_payload(self):
        import json
        import struct
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            payload = struct.pack(">fffI", 1, 2, 3, 42) + b"PAD!"
            (root / "cloud.bin").write_bytes(payload)
            schema = {"height": 1, "width": 1, "point_step": 16, "row_step": 20,
                      "is_bigendian": True, "is_dense": False,
                      "fields": [{"name": name, "offset": index * 4, "datatype": 7 if index < 3 else 6, "count": 1}
                                 for index, name in enumerate(("x", "y", "z", "ring"))]}
            (root / "schema.json").write_text(json.dumps({"cloud_schemas": {"s": schema}}))
            (root / "metadata.csv").write_text(
                "timestamp_ns,payload_path,header_timestamp_ns,frame_id,schema_id\n999,cloud.bin,123,recorded,s\n")
            self.p.sequence_dir = root
            self.p.manifest = {"sensors": {"cloud": {"kind": "pointcloud2",
                "format": "native_ros_pointcloud2_payload", "frame_metadata": "metadata.csv",
                "schema_file": "schema.json"}}}
            self.p._prepare_csv_cache()
            event = {"sensor": "cloud", "timestamp_ns": 999, "relative_path": "cloud.bin"}
            def cloud():
                return SimpleNamespace(header=SimpleNamespace(), fields=[])
            with patch.object(self.messages, "PointCloud2", cloud), patch.object(self.messages, "PointField", SimpleNamespace):
                msg = self.p._preparation_state()._load_native_pointcloud(event)
                self.assertEqual(msg.data, payload)
                self.assertEqual(msg.header.stamp, 123)
                self.assertEqual(msg.header.frame_id, "recorded")
                self.assertEqual([vars(f) for f in msg.fields], schema["fields"])
                self.assertEqual(msg.row_step, 20)
                # Older native metadata did not record a scheduling timestamp.
                (root / "metadata.csv").write_text(
                    "relative_path,header_timestamp_ns,frame_id,schema_id\ncloud.bin,123,recorded,s\n")
                self.p._prepare_csv_cache()
                self.assertEqual(self.p._preparation_state()._load_native_pointcloud(event).data, payload)
                cached = self.p.cloud_schema_cache["cloud"]["s"]
                for invalid in ({**cached, "width": True},
                                {**cached, "fields": cached["fields"] + [cached["fields"][0]]}):
                    self.p.cloud_schema_cache["cloud"]["s"] = invalid
                    with self.assertRaises(ValueError):
                        self.p._preparation_state()._load_native_pointcloud(event)
                self.p.cloud_schema_cache["cloud"]["s"] = cached
                (root / "cloud.bin").write_bytes(payload[:-1])
                with self.assertRaisesRegex(ValueError, "payload size"):
                    self.p._preparation_state()._load_native_pointcloud(event)

    def test_cloud_transform_preserves_big_endian_padding_and_non_xyz_fields(self):
        import struct
        import numpy as np
        # Two organized rows, with x/y/z at nonstandard offsets and row padding.
        payload = b"".join(struct.pack(">Ifff", tag, 1, 2, 3) + b"PAD!" for tag in (42, 43))
        msg = SimpleNamespace(height=2, width=1, point_step=16, row_step=20,
            is_bigendian=True, data=payload,
            fields=[SimpleNamespace(name=name, offset=4 + i * 4, datatype=7, count=1)
                    for i, name in enumerate(("x", "y", "z"))])
        transform = np.eye(4)
        transform[:3, 3] = [10, 20, 30]
        self.messages._transform_pointcloud2(msg, transform)
        for i, tag in enumerate((42, 43)):
            self.assertEqual(struct.unpack_from(">Ifff", msg.data, i * 20), (tag, 11, 22, 33))
            self.assertEqual(msg.data[i * 20 + 16:i * 20 + 20], b"PAD!")

    def setup_range(self):
        self.p.primary_lidar = "cloud"
        self.p.start_lidar_frame = 0
        self.p.end_lidar_frame = -1
        self.p.manifest = {"sensors": {
            "cloud": {"format": "livox_custom"},
            "imu": {"format": "ros_imu"},
            "gps": {"format": "ros_navsatfix"},
            "other_cloud": {"format": "helipr_ouster"},
        }}
        self.p.publish_flags.update(gps=True, other_cloud=True)
        self.p.events = [
            {"sensor": sensor, "timestamp_ns": stamp}
            for stamp, sensor in [(1, "imu"), (2, "cloud"), (3, "gps"),
                                  (4, "cloud"), (4, "cloud"), (5, "imu"),
                                  (6, "other_cloud"), (7, "cloud"),
                                  (8, "imu"), (9, "gps"), (10, "other_cloud")]
        ]

    def test_full_range_retains_every_enabled_sensor_before_and_after_lidar(self):
        self.setup_range()
        original = [dict(event) for event in self.p.events]
        self.p._prepare_range()
        self.assertEqual(self.p.play_events, original)
        self.assertEqual((self.p.start_stamp, self.p.end_stamp), (1, 10))
        self.p.publish_flags["other_cloud"] = False
        self.p._prepare_range()
        self.assertEqual(self.p.play_events, [e for e in original if e["sensor"] != "other_cloud"])
        self.assertEqual(self.p.end_stamp, 9)
        self.assertEqual(self.p.events, original)

    def test_explicit_frame_bounds_trim_all_sensors_without_extra_tail(self):
        self.setup_range()
        self.p.start_lidar_frame = 1
        self.p.end_lidar_frame = 2
        self.p._prepare_range()
        self.assertEqual(self.p.play_events, self.p.events[3:5])
        self.assertEqual(self.p.selected_lidar_stamps, [4, 4])
        # Selecting one of two equally stamped frames must not add the other.
        self.p.end_lidar_frame = 1
        self.p._prepare_range()
        self.assertEqual(self.p.play_events, self.p.events[3:4])

    def test_open_end_keeps_all_recorded_post_roll(self):
        self.setup_range()
        self.p.start_lidar_frame = 3
        self.p._prepare_range()
        self.assertEqual(self.p.play_events, self.p.events[7:])
        self.assertEqual((self.p.start_stamp, self.p.end_stamp), (7, 10))

    def test_explicit_end_keeps_pre_roll_and_cuts_at_header(self):
        self.setup_range()
        self.p.end_lidar_frame = 1
        self.p._prepare_range()
        self.assertEqual(self.p.play_events, self.p.events[:4])
        self.assertEqual((self.p.start_stamp, self.p.end_stamp), (1, 4))

    def test_full_range_without_primary_lidar_and_empty_selection(self):
        self.setup_range()
        self.p.events = [e for e in self.p.events if e["sensor"] == "imu"]
        self.p._prepare_range()
        self.assertEqual(self.p.play_events, self.p.events)
        self.assertEqual(self.p.selected_lidar_stamps, [])
        self.p.publish_flags["imu"] = False
        self.p._prepare_range()
        self.assertEqual(self.p.play_events, [])
        self.assertEqual((self.p.start_stamp, self.p.end_stamp), (0, 0))
        self.p.end_lidar_frame = 0
        with self.assertRaisesRegex(ValueError, "no frames"):
            self.p._prepare_range()

    def test_invalid_frame_ranges_are_rejected_instead_of_clamped(self):
        self.setup_range()
        for start, end in [(-1, -1), (0, -2), (4, -1), (0, 4), (3, 1)]:
            with self.subTest(start=start, end=end):
                self.p.start_lidar_frame, self.p.end_lidar_frame = start, end
                with self.assertRaises(ValueError):
                    self.p._prepare_range()

    def test_xsens_covariance_is_unknown_and_missing_measurements_are_marked(self):
        row = ["1"] + [str(i / 100) for i in range(1, 17)]
        mag_type = lambda: SimpleNamespace(
            header=SimpleNamespace(stamp=None, frame_id=""),
            magnetic_field=SimpleNamespace(x=0, y=0, z=0))
        with patch.object(self.messages, "MagneticField", mag_type):
            msg, mag = self.p._preparation_state()._imu_msg(1, row, "imu")
        self.assertEqual(msg.orientation_covariance, [0.0] * 9)
        self.assertEqual(msg.angular_velocity_covariance, [0.0] * 9)
        self.assertEqual(msg.linear_acceleration_covariance, [0.0] * 9)
        self.assertEqual(msg.angular_velocity.x, 0.08)
        self.assertEqual(msg.linear_acceleration.z, 0.13)
        self.assertEqual(mag.magnetic_field.z, 0.16)
        msg, mag = self.p._preparation_state()._imu_msg(1, row[:8], "imu")
        self.assertEqual(msg.orientation.w, 0.04)
        self.assertEqual(msg.orientation_covariance, [0.0] * 9)
        self.assertEqual(msg.angular_velocity_covariance[0], -1.0)
        self.assertEqual(msg.linear_acceleration_covariance[0], -1.0)
        self.assertIsNone(mag)

    def setup_events(self):
        # An epoch-sized ns timestamp must not lose the 100 ms interval.
        self.p.start_stamp = 1700000000000000001
        self.p.play_events = [
            {"timestamp_ns": self.p.start_stamp + i * 100000000, "sensor": "imu"}
            for i in range(3)
        ]

    def test_run_does_not_accumulate_processing_delay_or_drop_late_events(self):
        for processing in (0.03, 0.15, 0.3):
            with self.subTest(processing=processing):
                self.module.rospy.logwarn_throttle.reset_mock()
                self.setup_events()
                time = FakeTime()
                published = []
                def publish(event):
                    published.append((event["timestamp_ns"], time.value))
                    time.sleep(processing)
                self.p._publish_event = publish
                with patch.object(self.module, "time", time):
                    self.p.run()
                self.assertEqual([v[0] for v in published],
                                 [v["timestamp_ns"] for v in self.p.play_events])
                expected = [i * max(0.1, processing) for i in range(3)]
                for (_, actual), deadline in zip(published, expected):
                    self.assertAlmostEqual(actual, deadline)
                if processing == 0.3:
                    self.assertIn("behind schedule", self.module.rospy.logwarn_throttle.call_args[0][1])

    def test_loop_resets_clock_and_preserves_original_stamps(self):
        self.setup_events()
        self.p.loop = True
        time = FakeTime()
        published = []
        def publish(event):
            published.append((event["timestamp_ns"], time.value))
            time.sleep(0.03)
            if len(published) == 6:
                self.p.loop = False
        self.p._publish_event = publish
        with patch.object(self.module, "time", time):
            self.p.run()
        self.assertEqual([s for s, _ in published[:3]], [s for s, _ in published[3:]])
        self.assertAlmostEqual(published[4][1] - published[3][1], 0.1)
        self.assertAlmostEqual(published[5][1] - published[3][1], 0.2)

    def test_controls_update_clock_and_stop_interrupts_wait(self):
        self.setup_events()
        time = FakeTime()
        self.p._playback_clock = PlaybackClock(now=time.monotonic)
        self.p.playback_state = "playing"
        self.p._playback_thread = Mock()
        self.p._playback_thread.is_alive.return_value = True
        time.sleep(0.02)
        self.p.pause()
        time.sleep(10)
        self.p.set_rate(2)
        self.p.play()
        self.assertAlmostEqual(self.p._playback_clock.delay_until(0.1), 0.04)
        def stop_on_poll():
            self.p.stop_requested = True
        self.p._poll_keyboard = stop_on_poll
        with patch.object(self.module, "time", time):
            self.p._wait_until_event(2, self.p.play_events[1])
        self.assertLessEqual(time.value, 10.07)

    def test_ros_imu_descriptive_and_legacy_kinds_publish_same_values(self):
        stamp = 1700000000000000001
        row = [str(stamp)] + [str(i / 100) for i in range(1, 38)]
        with tempfile.TemporaryDirectory() as directory:
            self.p.sequence_dir = Path(directory)
            (self.p.sequence_dir / "imu.csv").write_text(",".join(row) + "\n")
            for kind in ("imu", "csv"):
                with self.subTest(kind=kind):
                    self.p.manifest = {"sensors": {"imu": {
                        "kind": kind, "format": "ros_imu", "out_file": "imu.csv"}}}
                    self.p._prepare_publishers()
                    self.p._prepare_csv_cache()
                    publisher = self.p.publishers["imu"]
                    publisher.reset_mock()
                    self.p._publish_event({"sensor": "imu", "timestamp_ns": stamp,
                                           "relative_path": "imu.csv"})
                    publisher.publish.assert_called_once()
                    msg = publisher.publish.call_args[0][0]
                    self.assertEqual(msg.header.stamp, stamp)
                    self.assertEqual(msg.angular_velocity.x, 0.14)
                    self.assertEqual(msg.linear_acceleration.z, 0.28)
                    self.assertEqual(msg.orientation_covariance, [i / 100 for i in range(5, 14)])
                    self.assertEqual(msg.linear_acceleration_covariance, [i / 100 for i in range(29, 38)])

    def test_ambiguous_csv_is_rejected_and_skip_is_explicit(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "imu.csv"
            with self.assertRaises(FileNotFoundError):
                self.module._load_csv_rows(path)
            path.write_text("timestamp,value\n1,old\n1,new\n")
            with self.assertRaisesRegex(ValueError, "duplicate CSV timestamp"):
                self.module._load_csv_rows(path)
            path.write_text("timestamp,value\n1,old\nbad,row\n")
            with self.assertRaisesRegex(ValueError, "invalid integer timestamp"):
                self.module._load_csv_rows(path)
        self.p.manifest = {"sensors": {"imu": {"kind": "imu", "format": "ros_imu"}}}
        self.p._prepare_publishers()
        publisher = self.p.publishers["imu"]
        publisher.reset_mock()
        self.p.csv_cache = {"imu": {1: ["1", "incomplete"]}}
        event = {"sensor": "imu", "timestamp_ns": 1, "relative_path": "imu.csv"}
        with self.assertRaisesRegex(RuntimeError, "incomplete"):
            self.p._publish_event(event)
        self.p.error_policy = "skip"
        self.p._publish_event(event)
        publisher.publish.assert_not_called()
        self.assertEqual(self.p.failed_counts["imu"], 2)

    def test_failure_state_report_and_nonfinite_imu(self):
        import json
        self.setup_events()
        self.p.manifest = {"sensors": {"imu": {"kind": "imu", "format": "ros_imu"}}}
        self.p._prepare_publishers()
        self.p.csv_cache = {"imu": {}}
        for event in self.p.play_events:
            event["relative_path"] = "imu.csv"
            self.p.csv_cache["imu"][event["timestamp_ns"]] = [str(event["timestamp_ns"])] + ["nan"] * 37
        with tempfile.TemporaryDirectory() as directory:
            self.p.playback_report_path = str(Path(directory) / "report.json")
            with self.assertRaisesRegex(RuntimeError, "non-finite"):
                self.p.run()
            report = json.loads(Path(self.p.playback_report_path).read_text())
            self.assertEqual(report["state"], "error")
            self.assertEqual(report["failed_events"], {"imu": 1})
            self.p.error_policy = "skip"
            self.p.run()
            report = json.loads(Path(self.p.playback_report_path).read_text())
            self.assertEqual(report["state"], "incomplete")
            self.assertEqual(report["failed_events"], {"imu": 3})
            self.assertEqual(report["published"], {})

    def test_ack_timeout_fails_and_success_is_reported(self):
        self.p.wait_acked_timeout_sec = 0
        self.p.clock_pub = self.p.pose_pub = None
        publisher = Mock()
        self.p.publishers = {"imu": publisher}
        publisher.wait_for_all_acked.return_value = False
        with self.assertRaisesRegex(RuntimeError, "acknowledgment timeout"):
            self.p._wait_for_acknowledgments()
        publisher.wait_for_all_acked.return_value = True
        self.p._wait_for_acknowledgments()
        self.assertIn("not application processing", self.p.delivery_confirmation)

    def test_named_metadata_uses_timestamp_sensor_and_path_not_ordinal(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "metadata.csv"
            path.write_text("ordinal,sensor,timestamp_ns,header_timestamp_ns,timebase_ns,payload_path,frame_id\n"
                            "0,cloud,123,120,110,a.bin,recorded\n"
                            "1,cloud,123,121,111,b.bin,recorded\n"
                            "2,imu,123,122,,imu.csv,imu_frame\n")
            rows = self.module._load_frame_metadata(path, "cloud")
            self.assertEqual(len(rows), 2)
            self.assertEqual(rows[(123, "b.bin")]["header_timestamp_ns"], "121")

    def test_prefetch_before_clock_and_publication_on_playback_thread(self):
        self.setup_events()
        self.p.read_ahead_queue_size = 100
        prepared_threads, prepared_times, published = [], [], []
        main_thread = threading.get_ident()
        def prepare(event, serialize=False):
            self.assertTrue(serialize)
            prepared_threads.append(threading.get_ident())
            time.sleep(0.01)
            prepared_times.append(time.monotonic())
            return event["timestamp_ns"]
        def publish(event, prepared):
            self.assertEqual(threading.get_ident(), main_thread)
            self.assertEqual(prepared, event["timestamp_ns"])
            published.append((prepared, time.monotonic() - self.p.play_start_wall_time))
        self.p._prepare_event = prepare
        self.p._publish_prepared = publish
        self.p.run()
        self.assertEqual(len(published), 3)
        self.assertTrue(all(thread != main_thread for thread in prepared_threads))
        # All three 10ms preparations complete before the first scheduled publish.
        self.assertTrue(all(t <= self.p.play_start_wall_time for t in prepared_times))
        self.assertGreaterEqual(published[2][1], 0.2)
        self.assertFalse(any(t.name == "dataloader-read-ahead" for t in threading.enumerate()))

    def test_stop_during_initial_fill_never_publishes(self):
        self.setup_events()
        self.p.read_ahead_queue_size = 100
        def prepare(event, serialize=False):
            self.p.stop_requested = True
            return ([], [])
        self.p._prepare_event = prepare
        self.p._publish_prepared = Mock()
        self.p.run()
        self.p._publish_prepared.assert_not_called()
        self.assertFalse(any(t.name == "dataloader-read-ahead" for t in threading.enumerate()))

    def test_prepare_defers_side_effects_and_handles_corrupt_event(self):
        self.p.manifest = {"sensors": {"imu": {"kind": "imu", "format": "ros_imu"}}}
        self.p._prepare_publishers()
        publisher = self.p.publishers["imu"]
        publisher.reset_mock()
        self.p.csv_cache = {"imu": {1: ["1"] + ["0"] * 37}}
        event = {"sensor": "imu", "timestamp_ns": 1, "relative_path": "imu.csv"}
        prepared = self.p._prepare_event(event)
        publisher.publish.assert_not_called()
        self.assertEqual(self.p.published_counts["imu"], 0)
        self.p._publish_prepared(event, prepared)
        publisher.publish.assert_called_once()
        self.p.csv_cache["imu"][1][14] = "corrupt"
        bad = self.p._prepare_event(event)
        self.assertEqual(bad[0], [])
        self.assertIn("failed to prepare", bad[2])

    def test_unsupported_format_fails_before_playback(self):
        self.p.manifest = {"sensors": {"cloud": {
            "kind": "pointcloud2", "format": "unknown_payload"}}}
        with self.assertRaisesRegex(ValueError, "unsupported playback sensor"):
            self.p._prepare_publishers()
        self.assertEqual(self.p.publishers, {})
        self.p.manifest["sensors"]["cloud"]["kind"] = "pointcloud"
        with self.assertRaisesRegex(ValueError, "unsupported pointcloud format"):
            self.p._prepare_publishers()
        self.assertEqual(self.p.publishers, {})



if __name__ == "__main__":
    unittest.main()
