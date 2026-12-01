import atexit
import csv
import gc
import json
import math
import tempfile
import os
import re
import queue
import multiprocessing
from concurrent.futures import ProcessPoolExecutor
import select
import signal
import shutil
import subprocess
import sys
import termios
import threading
import time
import tty
from bisect import bisect_right
from collections import Counter
from pathlib import Path

import numpy as np
import yaml
from geometry_msgs.msg import PoseStamped
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import (
    Image,
    Imu,
    MagneticField,
    NavSatFix,
    PointCloud2,
)

from dataloader.common import resolve_sequence_dir
from dataloader.metadata import load_frame_metadata as _load_frame_metadata, load_pointcloud_metadata
from dataloader.playback_clock import PlaybackClock
from dataloader.playback_buffer import ExecutorReadAhead, ReadAhead
from dataloader.playback_selection import (
    PlaybackInput,
    build_ros2_bag_play_command,
    discover_playback_inputs,
    select_playback_input,
)
from dataloader.ros_compat import ros as rospy
from dataloader.ros_compat import stamp_from_ns
from dataloader.playback_messages import (
    CSV_FORMATS,
    POINTCLOUD_READERS,
    CustomMsg,
    Inspva,
    MessagePreparer,
    _load_matrix_txt,
    _load_tum_poses,
)

def _read_timeline(path):
    events = []
    with path.open("r", newline="") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            events.append(
                {
                    "timestamp_ns": int(row["timestamp_ns"]),
                    "sensor": row["sensor"],
                    "relative_path": row["relative_path"],
                }
            )
    previous = None
    for event in events:
        stamp = event["timestamp_ns"]
        if stamp < 0 or not event["sensor"] or not event["relative_path"]:
            raise ValueError("invalid timeline event: {}".format(event))
        if previous is not None and stamp < previous:
            raise ValueError("timeline timestamps go backwards; validate the converted dataset")
        previous = stamp
    events.sort(key=lambda event: (event["timestamp_ns"], event["sensor"]))
    return events


def _load_csv_rows(path):
    """Read an unambiguous timestamp index; never silently replace measurements."""
    rows = {}
    with path.open("r", newline="") as handle:
        for line_number, raw in enumerate(csv.reader(handle), 1):
            if not raw:
                continue
            if not rows and raw[0].strip().lower() in ("timestamp", "timestamp_ns", "time"):
                continue
            try:
                stamp = int(raw[0])
            except ValueError as exc:
                raise ValueError("{}:{} invalid integer timestamp".format(path, line_number)) from exc
            if stamp < 0:
                raise ValueError("{}:{} negative timestamp".format(path, line_number))
            if stamp in rows:
                raise ValueError("{}:{} duplicate CSV timestamp {}".format(path, line_number, stamp))
            rows[stamp] = tuple(raw)
    return rows


_worker_preparer = None


def _initialize_preparation_worker(preparer):
    global _worker_preparer
    _worker_preparer = preparer


def _prepare_in_worker(event):
    return _worker_preparer.prepare_event(event, serialize=True)


class UnifiedDatasetPlayer:
    def __init__(self, sequence_dir=None):
        data_root = rospy.get_param("~data_root", "")
        dataset = rospy.get_param("~dataset", "")
        sequence = rospy.get_param("~sequence", "")
        if sequence_dir is None:
            if not data_root or not dataset or not sequence:
                raise RuntimeError(
                    "~data_root, ~dataset, and ~sequence are required when no "
                    "playback folder is selected"
                )
            self.sequence_dir = resolve_sequence_dir(data_root, dataset, sequence)
        else:
            self.sequence_dir = Path(sequence_dir).expanduser().resolve()
        with (self.sequence_dir / "manifest.yaml").open("r") as handle:
            self.manifest = yaml.safe_load(handle)
        self.events = _read_timeline(self.sequence_dir / self.manifest["timeline"])

        self.error_policy = rospy.get_param("~error_policy", "stop")
        if self.error_policy not in ("stop", "skip"):
            raise ValueError("error_policy must be stop or skip")
        self.playback_report_path = rospy.get_param("~playback_report_path", "")
        self.wait_acked_timeout_sec = float(rospy.get_param("~wait_acked_timeout_sec", -1.0))
        if not math.isfinite(self.wait_acked_timeout_sec) or (self.wait_acked_timeout_sec < 0 and self.wait_acked_timeout_sec != -1):
            raise ValueError("wait_acked_timeout_sec must be -1 (disabled) or nonnegative")
        if self.wait_acked_timeout_sec >= 0 and os.environ.get("ROS_VERSION") != "2":
            raise ValueError("DDS acknowledgment waiting requires ROS 2")
        self.play_rate = PlaybackClock.validate_rate(rospy.get_param("~play_rate", 1.0))
        # ROS 1 still transports Python message objects between processes; the
        # measured IPC cost can exceed synchronous preparation. Keep its default.
        default_read_ahead = 100 if os.environ.get("ROS_VERSION") == "2" else 0
        self.read_ahead_queue_size = int(rospy.get_param("~read_ahead_queue_size", default_read_ahead))
        self.read_ahead_worker = rospy.get_param("~read_ahead_worker", "process")
        self.read_ahead_workers = int(rospy.get_param("~read_ahead_workers", 1))
        if self.read_ahead_workers < 1:
            raise ValueError("read_ahead_workers must be positive")
        if self.read_ahead_worker not in ("thread", "process"):
            raise ValueError("read_ahead_worker must be thread or process")
        if self.read_ahead_queue_size < 0:
            raise ValueError("read_ahead_queue_size must be nonnegative")
        self.loop = bool(rospy.get_param("~loop", False))
        self.primary_lidar = rospy.get_param("~primary_lidar", self.manifest.get("primary_lidar", "ouster"))
        self.start_lidar_frame = int(rospy.get_param("~start_lidar_frame", 0))
        self.end_lidar_frame = int(rospy.get_param("~end_lidar_frame", -1))
        self.publish_flags = rospy.get_param("~publish", {})
        self.topic_overrides = rospy.get_param("~topics", {})
        self.frame_overrides = rospy.get_param("~frame_ids", {})
        self.transform_config = rospy.get_param("~transform", {})
        self.transform_enabled = bool(self.transform_config.get("enabled", False))
        self.progress_log_interval_sec = float(rospy.get_param("~progress_log_interval_sec", 2.0))
        self.progress_log_percent_step = float(rospy.get_param("~progress_log_percent_step", 5.0))
        self.terminal_color = bool(rospy.get_param("~terminal_color", True))
        self.terminal_direct_tty = bool(rospy.get_param("~terminal_direct_tty", True))
        self.progress_bar_width = int(rospy.get_param("~progress_bar_width", 28))
        self.term = self._open_terminal()
        self.keyboard_control = bool(rospy.get_param("~keyboard_control", True))
        self.control_ui = bool(rospy.get_param("~control_ui", False))
        self.start_paused = bool(rospy.get_param("~start_paused", True))
        self.paused = self.start_paused
        self.keyboard_fd = None
        self.keyboard_close_fd = False
        self.keyboard_attr = None
        self._control_lock = threading.RLock()
        self._playback_clock = None
        self._playback_thread = None
        self.stop_requested = False
        self.playback_state = "ready"
        self.playback_error = ""
        self.current_event_index = 0
        self.current_event_stamp = 0
        if not self.control_ui:
            self._open_keyboard()
        self.pose_stamps = []
        self.pose_mats = []
        self.static_transform = np.eye(4, dtype=np.float64)
        self.pose_pub = None

        self.csv_cache = {}
        self.frame_metadata_cache = {}
        self.cloud_schema_cache = {}
        self.cloud_frame_cache = {}
        self.publishers = {}
        self.clock_pub = None
        self.play_event_counts = {}
        self.published_counts = Counter()
        self.total_published_counts = Counter()
        self.failed_counts = Counter()
        self.first_failure = None
        self.selected_lidar_stamps = []
        self.total_lidar_frames = 0
        self.range_start_index = 0
        self.range_end_index = 0
        self.last_progress_log_time = 0.0
        self.last_progress_percent = -1.0
        self.play_start_wall_time = 0.0
        self._prepare_transform()
        self._prepare_range()
        self._prepare_publishers()
        self._prepare_csv_cache()
        self._log_startup_summary()

    def _sensor_enabled(self, sensor):
        if sensor not in self.manifest.get("sensors", {}):
            return False
        return bool(self.publish_flags.get(sensor, False))

    def play(self):
        """Start or resume playback from the desktop controller."""
        with self._control_lock:
            if self._playback_thread is not None and self._playback_thread.is_alive():
                if self.stop_requested or self.playback_state == "completed":
                    return
                self._set_paused(False)
                self.playback_state = "playing"
                return
            self.stop_requested = False
            self.paused = False
            self.playback_error = ""
            self.current_event_index = 0
            self.current_event_stamp = self.start_stamp
            self.published_counts.clear()
            self.playback_state = "playing"
            self._playback_thread = threading.Thread(
                target=self._run_in_background,
                daemon=True,
            )
            thread = self._playback_thread
        thread.start()

    def _run_in_background(self):
        try:
            self.run()
        except Exception as exc:
            rospy.logwarn("playback failed: %s", exc)
            self.report_error(str(exc))
        finally:
            with self._control_lock:
                self._playback_thread = None

    def pause(self):
        """Pause playback without losing the current event position."""
        with self._control_lock:
            if self.playback_state == "playing":
                self._set_paused(True)
                self.playback_state = "paused"

    def toggle(self):
        with self._control_lock:
            playing = self.playback_state == "playing"
        if playing:
            self.pause()
        else:
            self.play()

    def stop(self):
        """Stop playback; the next Play starts from the beginning."""
        with self._control_lock:
            self.stop_requested = True
            self.paused = False
            active = self._playback_thread is not None and self._playback_thread.is_alive()
            self.playback_state = "stopping" if active else "stopped"
            self.current_event_index = 0
            self.current_event_stamp = self.start_stamp

    def close(self):
        self.stop()
        rospy.signal_shutdown("playback window closed")

    def _set_paused(self, paused):
        # Called under _control_lock by both terminal and dashboard controls.
        clock = self._playback_clock
        if clock is not None:
            clock.set_paused(paused)
        self.paused = paused

    def set_rate(self, value):
        value = PlaybackClock.validate_rate(value)
        with self._control_lock:
            clock = self._playback_clock
            if clock is not None:
                clock.set_rate(value)
            self.play_rate = value

    def set_loop(self, enabled):
        with self._control_lock:
            self.loop = bool(enabled)

    def report_error(self, message, fatal=True):
        with self._control_lock:
            self.playback_error = str(message)
            if fatal:
                self.playback_state = "error"

    def snapshot(self):
        with self._control_lock:
            duration = max(0.0, (self.end_stamp - self.start_stamp) * 1e-9)
            current = max(
                0.0,
                min(duration, (self.current_event_stamp - self.start_stamp) * 1e-9),
            )
            total = len(self.play_events)
            progress = self.current_event_index * 100.0 / total if total else 0.0
            sensors = ", ".join(sorted(self.play_event_counts)) or "no sensors"
            return {
                "state": self.playback_state,
                "progress": progress,
                "current_time": current,
                "duration": duration,
                "current_event": self.current_event_index,
                "total_events": total,
                "rate": self.play_rate,
                "loop": self.loop,
                "detail": sensors + (" | failed events: {}".format(sum(self.failed_counts.values()))
                                      if self.failed_counts else ""),
                "error": self.playback_error,
            }

    def enable_terminal_control(self):
        """Restore legacy controls when the graphical interface is unavailable."""
        self.control_ui = False
        self.stop_requested = False
        self.playback_state = "ready"
        self.paused = self.start_paused
        self._open_keyboard()

    def _prepare_range(self):
        """Keep all enabled events unless a frame boundary explicitly trims them."""
        lidar_events = [event for event in self.events if event["sensor"] == self.primary_lidar]
        self.total_lidar_frames = len(lidar_events)
        start_index = self.start_lidar_frame
        end_index = self.end_lidar_frame
        if start_index < 0 or end_index < -1:
            raise ValueError("start_lidar_frame must be nonnegative; end_lidar_frame must be -1 or nonnegative")
        if start_index > 0 or end_index >= 0:
            if not lidar_events:
                raise ValueError("primary lidar '{}' has no frames for range selection".format(self.primary_lidar))
            if start_index >= len(lidar_events) or end_index >= len(lidar_events):
                raise ValueError("lidar frame range exceeds {} available frames".format(len(lidar_events)))
            if end_index >= 0 and start_index > end_index:
                raise ValueError("start_lidar_frame must not exceed end_lidar_frame")

        # Default boundaries are open: include recorded pre-roll and post-roll
        # for every enabled sensor, without inferring scan durations or offsets.
        lower = lidar_events[start_index]["timestamp_ns"] if start_index > 0 else None
        upper = lidar_events[end_index]["timestamp_ns"] if end_index >= 0 else None
        self.range_start_index = start_index
        self.range_end_index = end_index if end_index >= 0 else len(lidar_events) - 1
        selected_lidar_events = lidar_events[start_index : self.range_end_index + 1]
        selected_lidar_ids = {id(event) for event in selected_lidar_events}
        self.selected_lidar_stamps = [event["timestamp_ns"] for event in selected_lidar_events]
        enabled = {name for name in self.manifest.get("sensors", {}) if self._sensor_enabled(name)}
        self.play_events = [
            event for event in self.events
            if event["sensor"] in enabled and (
                id(event) in selected_lidar_ids
                or (event["sensor"] != self.primary_lidar
                    and (lower is None or event["timestamp_ns"] >= lower)
                    and (upper is None or event["timestamp_ns"] <= upper))
            )
        ]
        self.start_stamp = self.play_events[0]["timestamp_ns"] if self.play_events else 0
        self.end_stamp = self.play_events[-1]["timestamp_ns"] if self.play_events else 0
        self.play_event_counts = dict(Counter(event["sensor"] for event in self.play_events))

    def _format_counts(self, counts):
        if not counts:
            return "none"
        return ", ".join("{}={}".format(sensor, counts[sensor]) for sensor in sorted(counts))

    def _format_publishers(self):
        if not self.publishers:
            return "none"
        items = []
        for sensor in sorted(self.publishers):
            topic = getattr(self.publishers[sensor], "name", "")
            items.append("{}:{}".format(sensor, topic))
        return ", ".join(items)

    def _format_rate(self):
        text = "{:.3f}".format(self.play_rate).rstrip("0").rstrip(".")
        return text or "0"

    def _open_terminal(self):
        if self.terminal_direct_tty:
            try:
                return open("/dev/tty", "w", buffering=1)
            except OSError:
                pass
        return sys.stdout

    def _open_keyboard(self):
        if not self.keyboard_control:
            self.paused = False
            return
        candidates = []
        try:
            if sys.stdin.isatty():
                candidates.append((sys.stdin.fileno(), False))
        except OSError:
            pass
        try:
            candidates.append((os.open("/dev/tty", os.O_RDONLY), True))
        except OSError:
            pass
        for fd, close_fd in candidates:
            try:
                self.keyboard_fd = fd
                self.keyboard_close_fd = close_fd
                self.keyboard_attr = termios.tcgetattr(self.keyboard_fd)
                tty.setcbreak(self.keyboard_fd)
                atexit.register(self._restore_keyboard)
                return
            except OSError:
                if close_fd:
                    try:
                        os.close(fd)
                    except OSError:
                        pass
                self.keyboard_fd = None
                self.keyboard_close_fd = False
                self.keyboard_attr = None
        if self.paused:
            self.paused = False
            rospy.logwarn("keyboard control unavailable; starting playback immediately")

    def _restore_keyboard(self):
        if self.keyboard_fd is None:
            return
        try:
            if self.keyboard_attr is not None:
                termios.tcsetattr(self.keyboard_fd, termios.TCSADRAIN, self.keyboard_attr)
            if self.keyboard_close_fd:
                os.close(self.keyboard_fd)
        except OSError:
            pass
        self.keyboard_fd = None
        self.keyboard_close_fd = False
        self.keyboard_attr = None

    def _terminal_width(self):
        try:
            return max(40, os.get_terminal_size(self.term.fileno()).columns)
        except OSError:
            pass
        try:
            return max(40, shutil.get_terminal_size(fallback=(100, 20)).columns)
        except OSError:
            return 100

    def _strip_ansi(self, text):
        return re.sub(r"\033\[[0-9;]*m", "", text)

    def _fit_line(self, text):
        width = self._terminal_width() - 1
        if len(self._strip_ansi(text)) <= width:
            return text
        plain = self._strip_ansi(text)
        if len(plain) <= width:
            return plain
        return plain[: max(0, width - 1)] + "…"

    def _color(self, text, code):
        if not self.terminal_color:
            return text
        return "\033[{}m{}\033[0m".format(code, text)

    def _term_line(self, text=""):
        self.term.write(self._fit_line(text) + "\n")
        self.term.flush()

    def _term_status(self, text):
        self.term.write("\r\033[2K" + self._fit_line(text))
        self.term.flush()

    def _term_newline(self):
        self.term.write("\n")
        self.term.flush()

    def _progress_bar(self, percent):
        width = max(8, min(60, self.progress_bar_width))
        filled = int(round(width * max(0.0, min(100.0, percent)) / 100.0))
        return "{}{}".format("#" * filled, "-" * (width - filled))

    def _log_startup_summary(self):
        sensors = sorted(self.manifest.get("sensors", {}))
        enabled = sorted(sensor for sensor in sensors if self._sensor_enabled(sensor))
        duration_sec = max(0.0, (self.end_stamp - self.start_stamp) * 1e-9)
        title = self._color("dataloader playback", "1;36")
        dataset = "{}/{}".format(self.manifest.get("dataset", ""), self.manifest.get("sequence", ""))
        transform = "on" if self.transform_enabled else "off"
        clock = "on" if self.clock_pub is not None else "off"
        self._term_line("")
        self._term_line("{} | {} | {} | rate {}x | loop {}".format(title, dataset, self.manifest.get("storage_mode", ""), self._format_rate(), self.loop))
        self._term_line(
            "{} events | lidar {}:{}-{} ({}/{}) | {:.1f}s | clock {} | tf {}".format(
                self._color(str(len(self.play_events)), "1;32"),
                self.primary_lidar,
                self.range_start_index,
                self.range_end_index,
                len(self.selected_lidar_stamps),
                self.total_lidar_frames,
                duration_sec,
                clock,
                transform,
            )
        )
        self._term_line("sensors: {} | topics: {}".format(", ".join(enabled) if enabled else "none", self._format_publishers()))
        if self.keyboard_fd is not None:
            state = "paused" if self.paused else "playing"
            self._term_line("control: space=pause/resume, q=quit | start={}".format(state))
        if self.transform_enabled:
            pose_source = self.transform_config.get("pose_source", "custom")
            pose_topic = getattr(self.pose_pub, "name", "off") if self.pose_pub is not None else "off"
            self._term_line("transform: pose_source={} poses={} pose_topic={}".format(pose_source, len(self.pose_stamps), pose_topic))

    def _topic_for(self, sensor, spec):
        return self.topic_overrides.get(sensor, spec.get("topic", "/" + sensor))

    def _prepare_publishers(self):
        if bool(self.publish_flags.get("clock", True)):
            self.clock_pub = rospy.Publisher("/clock", Clock, queue_size=10)
        if self.transform_enabled and bool(self.transform_config.get("publish_pose", False)):
            pose_topic = self.transform_config.get("pose_topic", "/dataloader/pose")
            self.pose_pub = rospy.Publisher(pose_topic, PoseStamped, queue_size=10)
        for sensor, spec in self.manifest.get("sensors", {}).items():
            if not self._sensor_enabled(sensor):
                continue
            topic = self._topic_for(sensor, spec)
            kind = spec["kind"]
            if kind == "pointcloud":
                if spec["format"] not in POINTCLOUD_READERS:
                    raise ValueError("unsupported pointcloud format for {}: {}".format(sensor, spec["format"]))
                self.publishers[sensor] = rospy.Publisher(topic, PointCloud2, queue_size=10)
            elif kind == "pointcloud2" and spec["format"] == "native_ros_pointcloud2_payload":
                self.publishers[sensor] = rospy.Publisher(topic, PointCloud2, queue_size=10)
            elif kind == "image":
                self.publishers[sensor] = rospy.Publisher(topic, Image, queue_size=10)
            elif kind == "livox_custom":
                if CustomMsg is None:
                    raise RuntimeError(
                        "livox_ros_driver2 (or a compatible Livox CustomMsg "
                        "package) is required to publish {}".format(sensor)
                    )
                self.publishers[sensor] = rospy.Publisher(topic, CustomMsg, queue_size=10)
            elif spec["format"] == "mulran_gps":
                self.publishers[sensor] = rospy.Publisher(topic, NavSatFix, queue_size=100)
            elif spec["format"] == "ros_navsatfix":
                self.publishers[sensor] = rospy.Publisher(topic, NavSatFix, queue_size=100)
            elif spec["format"] == "xsens_imu":
                self.publishers[sensor] = rospy.Publisher(topic, Imu, queue_size=100)
                if bool(self.publish_flags.get("imu_mag", False)):
                    self.publishers["imu_mag"] = rospy.Publisher(spec.get("mag_topic", "/imu/mag"), MagneticField, queue_size=100)
            elif spec["format"] == "ros_imu":
                self.publishers[sensor] = rospy.Publisher(topic, Imu, queue_size=100)
            elif spec["format"] == "novatel_inspva":
                if Inspva is None:
                    raise RuntimeError("novatel_gps_msgs is required to publish inspva")
                self.publishers[sensor] = rospy.Publisher(topic, Inspva, queue_size=100)
            else:
                raise ValueError(
                    "unsupported playback sensor {} (kind={}, format={})".format(
                        sensor, kind, spec.get("format", ""),
                    )
                )

    def _prepare_csv_cache(self):
        for sensor, spec in self.manifest.get("sensors", {}).items():
            if self._sensor_enabled(sensor) and (
                spec["kind"] == "csv" or spec.get("format") in CSV_FORMATS
            ):
                self.csv_cache[sensor] = _load_csv_rows(self.sequence_dir / spec["out_file"])
            frame_metadata = spec.get("frame_metadata")
            if spec.get("format") == "native_ros_pointcloud2_payload" and self._sensor_enabled(sensor):
                if not frame_metadata:
                    raise ValueError("native PointCloud2 requires frame_metadata")
                schema_file = spec.get("schema_file")
                if not schema_file and self.manifest.get("dataset") == "tpt_bench":
                    schema_file = "tpt_extension.json"  # Recorded TPT extension format.
                if not schema_file:
                    raise ValueError("native PointCloud2 requires schema_file")
                schemas = json.loads((self.sequence_dir / schema_file).read_text())["cloud_schemas"]
                frames = load_pointcloud_metadata(self.sequence_dir / frame_metadata, sensor)
                for row in frames.values():
                    if row["schema_id"] not in schemas:
                        raise ValueError("unknown PointCloud2 schema: " + row["schema_id"])
                self.cloud_schema_cache[sensor] = schemas
                self.cloud_frame_cache[sensor] = frames
            elif frame_metadata and self._sensor_enabled(sensor):
                self.frame_metadata_cache[sensor] = _load_frame_metadata(
                    self.sequence_dir / frame_metadata, sensor
                )

    def _prepare_transform(self):
        if not self.transform_enabled:
            return
        matrix_file = self.transform_config.get("static_matrix_file", "")
        if matrix_file:
            matrix_file = self._resolve_data_path(matrix_file)
            self.static_transform = _load_matrix_txt(matrix_file)
        pose_file = self.transform_config.get("pose_file", "")
        pose_source = self.transform_config.get("pose_source", "custom")
        if pose_source != "custom" and not pose_file:
            pose_file = self._manifest_pose_file(pose_source)
        if pose_file:
            pose_file = self._resolve_data_path(pose_file)
            pose_format = self.transform_config.get("pose_format", "tum")
            if pose_format != "tum":
                raise RuntimeError("unsupported pose_format '{}'; only 'tum' is supported".format(pose_format))
            poses = _load_tum_poses(pose_file)
            if not poses:
                raise RuntimeError("no TUM poses loaded from {}".format(pose_file))
            self.pose_stamps = [stamp for stamp, _ in poses]
            self.pose_mats = [mat for _, mat in poses]
            rospy.loginfo("loaded %d TUM poses from %s", len(poses), pose_file)

    def _resolve_data_path(self, path):
        path = Path(path).expanduser()
        if path.is_absolute():
            return path
        return self.sequence_dir / path

    def _manifest_pose_file(self, pose_source):
        poses = self.manifest.get("poses", {}).get(pose_source, {})
        pose_file = poses.get(self.primary_lidar) or poses.get("default")
        if not pose_file:
            raise RuntimeError("transform.pose_source is '{}', but no matching pose is recorded in manifest".format(pose_source))
        return pose_file

    def run(self):
        self.total_published_counts = Counter()
        self.failed_counts = Counter()
        self.first_failure = None
        self.completed_passes = 0
        self.playback_error = ""
        self.delivery_confirmation = "not requested"
        if not self.play_events:
            rospy.logwarn("no events selected for playback")
            with self._control_lock:
                self.playback_state = "completed"
            self._write_playback_report()
            return
        try:
            with self._control_lock:
                self.playback_state = "paused" if self.paused else "playing"
                self.playback_error = ""
                self.current_event_index = 0
                self.current_event_stamp = self.start_stamp
            self.play_start_wall_time = time.monotonic()
            while not rospy.is_shutdown() and not self.stop_requested:
                self._play_once()
                if rospy.is_shutdown() or self.stop_requested:
                    return
                self._wait_for_acknowledgments()
                if rospy.is_shutdown() or self.stop_requested:
                    return
                self.completed_passes += 1
                self._maybe_log_progress(len(self.play_events), self.play_events[-1], force=True)
                self._term_newline()
                outcome = "playback incomplete:" if self.failed_counts else "playback completed:"
                self._term_line("{} published {}; failed events {}".format(
                    outcome, self._format_counts(self.published_counts), self._format_counts(self.failed_counts)))
                if not self.loop:
                    with self._control_lock:
                        self.playback_state = "incomplete" if self.failed_counts else "completed"
                    return
                self._term_line(self._color("loop enabled: restarting playback", "1;33"))
                self.published_counts.clear()
                with self._control_lock:
                    self.current_event_index = 0
                    self.current_event_stamp = self.start_stamp
        except Exception as exc:
            self.report_error(str(exc))
            raise
        finally:
            with self._control_lock:
                if (self.stop_requested or rospy.is_shutdown()) and self.playback_state != "error":
                    self.playback_state = "stopped"
                    self.current_event_index = 0
                    self.current_event_stamp = self.start_stamp
            self._restore_keyboard()
            self._write_playback_report()

    def _preparation_state(self):
        # Spawn receives decoding inputs only, never ROS entities or control locks.
        return MessagePreparer(
            sequence_dir=self.sequence_dir,
            manifest=self.manifest,
            frame_overrides=self.frame_overrides,
            transform_enabled=self.transform_enabled,
            transform_config=self.transform_config,
            csv_cache=self.csv_cache,
            frame_metadata_cache=self.frame_metadata_cache,
            cloud_schema_cache=self.cloud_schema_cache,
            cloud_frame_cache=self.cloud_frame_cache,
            pose_stamps=self.pose_stamps,
            pose_mats=self.pose_mats,
            static_transform=self.static_transform,
            enabled_sensors=tuple(self.publishers),
            prepare_pose=self.pose_pub is not None,
        )

    def _play_once(self):
        buffer = None
        executor = None
        with self._control_lock:
            self._playback_clock = None
        try:
            capacity = self.read_ahead_queue_size
            if capacity:
                prepare = lambda event: self._prepare_event(event, serialize=True)
                if self.read_ahead_worker == "process":
                    executor = ProcessPoolExecutor(
                        max_workers=self.read_ahead_workers,
                        mp_context=multiprocessing.get_context("spawn"),
                        initializer=_initialize_preparation_worker,
                        initargs=(self._preparation_state(),),
                    )
                    buffer = ExecutorReadAhead(
                        self.play_events, _prepare_in_worker, capacity, executor,
                    ).start()
                else:
                    buffer = ReadAhead(self.play_events, prepare, capacity).start()
                # Buffer before starting dataset time, including at every loop restart.
                while not buffer.ready.wait(0.05):
                    self._poll_keyboard()
                    if rospy.is_shutdown() or self.stop_requested:
                        return
            # Finish startup collection before dataset time advances. In particular,
            # immutable CSV rows no longer need to participate in cyclic GC.
            # Do not disable or change the process-wide GC policy during playback.
            gc.collect()
            if rospy.is_shutdown() or self.stop_requested:
                return
            with self._control_lock:
                self.play_start_wall_time = time.monotonic()
                self._playback_clock = PlaybackClock(
                    rate=self.play_rate, paused=self.paused, now=time.monotonic,
                )
            self.last_progress_log_time = 0.0
            self.last_progress_percent = -1.0
            for index, event in enumerate(self.play_events, start=1):
                if rospy.is_shutdown() or self.stop_requested:
                    return
                prepared = None
                if buffer is not None:
                    while not rospy.is_shutdown() and not self.stop_requested:
                        try:
                            prepared = buffer.get()
                            break
                        except queue.Empty:
                            self._poll_keyboard()
                            rospy.logwarn_throttle(
                                2.0, "read-ahead buffer empty; decoding cannot keep up with playback",
                            )
                    if rospy.is_shutdown() or self.stop_requested:
                        return
                self._wait_until_event(index, event)
                if rospy.is_shutdown() or self.stop_requested:
                    return
                self._publish_clock(event["timestamp_ns"])
                if buffer is None:
                    self._publish_event(event)
                else:
                    self._publish_prepared(event, prepared)
                with self._control_lock:
                    self.current_event_index = index
                    self.current_event_stamp = event["timestamp_ns"]
                self._maybe_log_progress(index, event)
        finally:
            try:
                if buffer is not None:
                    buffer.close()
            finally:
                if executor is not None:
                    executor.shutdown(wait=True)

    def _poll_keyboard(self):
        if self.keyboard_fd is None:
            return
        try:
            while select.select([self.keyboard_fd], [], [], 0.0)[0]:
                char = os.read(self.keyboard_fd, 1)
                if char == b" ":
                    with self._control_lock:
                        self._set_paused(not self.paused)
                        self.playback_state = "paused" if self.paused else "playing"
                    return
                if char in (b"q", b"Q"):
                    rospy.signal_shutdown("keyboard quit")
                    return
        except OSError:
            return

    def _pause_status(self, event_index, event):
        total_events = len(self.play_events)
        event_percent = (event_index * 100.0) / total_events if total_events else 0.0
        bar = self._color(self._progress_bar(event_percent), "1;33")
        prompt = "use dashboard to play" if self.control_ui else "press SPACE to play"
        self._term_status(
            "{} [{}] {:5.1f}% | ev {}/{} | {}"
            .format(
                self._color("paused", "1;33"),
                bar,
                event_percent,
                event_index,
                total_events,
                prompt,
            )
        )

    def _wait_if_paused(self, event_index, event):
        self._poll_keyboard()
        pause_start = None
        while self.paused and not rospy.is_shutdown() and not self.stop_requested:
            if pause_start is None:
                pause_start = time.monotonic()
            self._pause_status(event_index, event)
            # This process publishes /clock, so pausing in ROS time would
            # deadlock while no dataset event can advance simulated time.
            time.sleep(0.05)
            self._poll_keyboard()
        if pause_start is None:
            return 0.0
        return time.monotonic() - pause_start

    def _wait_until_event(self, event_index, event):
        # Subtract integer ns before conversion to avoid epoch float precision loss.
        target = (event["timestamp_ns"] - self.play_events[0]["timestamp_ns"]) * 1e-9
        while not rospy.is_shutdown() and not self.stop_requested:
            self._wait_if_paused(event_index, event)
            with self._control_lock:
                if self.paused:
                    continue
                delay = self._playback_clock.delay_until(target, allow_negative=True)
            if delay <= 0:
                if delay < -0.1:
                    rospy.logwarn_throttle(
                        2.0, "playback is over 100 ms behind schedule; reduce playback rate or system load",
                    )
                return
            # Use monotonic wall time: this process itself advances /clock.
            # Bound the wait so stop, pause, and rate changes remain responsive.
            time.sleep(min(0.05, delay))

    def _maybe_log_progress(self, event_index, event, force=False):
        total_events = len(self.play_events)
        if total_events <= 0:
            return
        event_percent = (event_index * 100.0) / total_events
        if force and self.last_progress_percent >= event_percent:
            return
        now = time.monotonic()
        lidar_index = bisect_right(self.selected_lidar_stamps, event["timestamp_ns"])
        lidar_total = len(self.selected_lidar_stamps)
        should_log = force
        if not should_log and self.progress_log_interval_sec > 0:
            should_log = now - self.last_progress_log_time >= self.progress_log_interval_sec
        if not should_log and self.progress_log_percent_step > 0:
            should_log = event_percent - self.last_progress_percent >= self.progress_log_percent_step
        if not should_log:
            return
        self.last_progress_log_time = now
        self.last_progress_percent = event_percent
        rel_time = (event["timestamp_ns"] - self.start_stamp) * 1e-9
        bar = self._color(self._progress_bar(event_percent), "1;32")
        published_total = sum(self.published_counts.values())
        status = (
            "{} [{}] {:5.1f}% | ev {}/{} | lidar {}/{} | t+{:.2f}s | {} | pub {}"
            .format(
                self._color("play", "1;36"),
                bar,
                event_percent,
                event_index,
                total_events,
                lidar_index,
                lidar_total,
                rel_time,
                event["sensor"],
                published_total,
            )
        )
        self._term_status(status)

    def _publish_clock(self, timestamp_ns):
        if self.clock_pub is None:
            return
        msg = Clock()
        msg.clock = stamp_from_ns(timestamp_ns)
        self.clock_pub.publish(msg)

    def _prepare_event(self, event, serialize=False):
        return self._preparation_state().prepare_event(event, serialize=serialize)

    def _publish_prepared(self, event, prepared):
        messages, warnings, error = prepared
        if error is not None:
            self._record_failure(event, error)
            return
        for warning in warnings:
            rospy.logwarn_throttle(2.0, *warning)
        try:
            for key, message in messages:
                publisher = self.pose_pub if key is None else self.publishers[key]
                publisher.publish(message)
                if key is not None:
                    self.published_counts[key] += 1
                    self.total_published_counts[key] += 1
        except Exception as exc:
            self._record_failure(event, "failed to publish {} at {}: {}".format(
                event["sensor"], event["timestamp_ns"], exc))

    def _record_failure(self, event, message):
        self.failed_counts[event["sensor"]] += 1
        if self.first_failure is None:
            self.first_failure = {"sensor": event["sensor"], "timestamp_ns": event["timestamp_ns"],
                                  "path": event.get("relative_path", ""), "message": message}
        if self.error_policy == "stop":
            raise RuntimeError(message)
        rospy.logwarn_throttle(2.0, "%s", message)

    def _write_playback_report(self):
        path = self.playback_report_path
        if not path:
            return
        path = Path(path).expanduser()
        path.parent.mkdir(parents=True, exist_ok=True)
        report = {
            "sequence_dir": str(self.sequence_dir), "state": self.playback_state,
            "error_policy": self.error_policy,
            "expected_per_pass": dict(Counter(e["sensor"] for e in self.play_events)),
            "completed_passes": self.completed_passes,
            "published": dict(self.total_published_counts), "failed_events": dict(self.failed_counts),
            "first_failure": self.first_failure, "error": self.playback_error,
            "timestamps_modified": False,
            "delivery_confirmation": self.delivery_confirmation,
            "publication_counts_are_not_subscriber_receipt_counts": True,
        }
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(mode="w", dir=str(path.parent), delete=False) as handle:
                temporary = Path(handle.name)
                json.dump(report, handle, indent=2)
                handle.write("\n")
            temporary.replace(path)
        finally:
            if temporary is not None and temporary.exists():
                temporary.unlink()

    def _wait_for_acknowledgments(self):
        timeout = self.wait_acked_timeout_sec
        if timeout < 0:
            return
        publishers = list(self.publishers.values())
        publishers += [p for p in (self.clock_pub, self.pose_pub) if p is not None]
        deadline = time.monotonic() + timeout
        for publisher in publishers:
            while not rospy.is_shutdown() and not self.stop_requested:
                remaining = max(0.0, deadline - time.monotonic())
                if publisher.wait_for_all_acked(min(0.05, remaining)):
                    break
                if remaining <= 0:
                    raise RuntimeError("DDS acknowledgment timeout; delivery not confirmed")
            if rospy.is_shutdown() or self.stop_requested:
                return
        self.delivery_confirmation = "matched reliable DDS readers acknowledged; not application processing"

    def _publish_event(self, event):
        self._publish_prepared(event, self._prepare_event(event))


def _configured_playback_input():
    input_path = rospy.get_param("~input_path", "")
    select_folder = bool(rospy.get_param("~select_folder", False))
    initial_directory = rospy.get_param("~initial_directory", "")
    if not initial_directory:
        data_root = rospy.get_param("~data_root", "")
        dataset = rospy.get_param("~dataset", "")
        if data_root:
            initial_directory = str(Path(data_root).expanduser() / dataset)

    if input_path:
        candidates = discover_playback_inputs(input_path)
        if not candidates:
            raise FileNotFoundError(
                "no manifest.yaml or ROS 2 metadata.yaml found under {}".format(
                    input_path
                )
            )
        if len(candidates) != 1:
            raise RuntimeError(
                "~input_path contains {} playable folders; select one specific "
                "sequence or bag folder".format(len(candidates))
            )
        return candidates[0]
    if select_folder:
        selected = select_playback_input(initial_directory)
        if selected is None:
            raise RuntimeError("playback folder selection was cancelled")
        return selected
    return None


def _raw_bag_command(bag_dir):
    if os.environ.get("ROS_VERSION") != "2":
        raise RuntimeError("raw ROS 2 bag playback requires a ROS 2 environment")
    play_rate = float(rospy.get_param("~play_rate", 1.0))
    loop = bool(rospy.get_param("~loop", False))
    start_paused = bool(rospy.get_param("~raw_bag_start_paused", False))
    return build_ros2_bag_play_command(
        bag_dir,
        play_rate=play_rate,
        loop=loop,
        start_paused=start_paused,
    )


def _stop_process_group(process, first_signal=signal.SIGINT):
    if process.poll() is not None:
        return process.returncode
    os.killpg(process.pid, first_signal)
    try:
        return process.wait(timeout=5.0)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            return process.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            return process.wait()


def _play_raw_ros2_bag(bag_dir):
    command = _raw_bag_command(bag_dir)
    rospy.loginfo("playing ROS 2 bag: %s", bag_dir)
    process = subprocess.Popen(command, start_new_session=True)
    try:
        while process.poll() is None and not rospy.is_shutdown():
            time.sleep(0.1)
        if process.poll() is None:
            return_code = _stop_process_group(process)
        else:
            return_code = process.returncode
    except KeyboardInterrupt:
        return_code = _stop_process_group(process)
    finally:
        if process.poll() is None:
            _stop_process_group(process, first_signal=signal.SIGTERM)
    if return_code not in (0, -signal.SIGINT, -signal.SIGTERM):
        raise RuntimeError("ros2 bag play exited with status {}".format(return_code))


class Ros2BagPlaybackController:
    """Control ``ros2 bag play`` through its documented service interface."""

    def __init__(self, bag_dir):
        self.bag_dir = Path(bag_dir).expanduser().resolve()
        self.rate = float(rospy.get_param("~play_rate", 1.0))
        self.loop = bool(rospy.get_param("~loop", False))
        self.process = None
        self.state = "ready"
        self.error = ""
        self._lock = threading.RLock()

    def _service_call(self, service, service_type, request="{}"):
        result = subprocess.run(
            ["ros2", "service", "call", service, service_type, request],
            capture_output=True,
            text=True,
            timeout=6.0,
        )
        if result.returncode != 0:
            detail = result.stderr.strip() or result.stdout.strip()
            raise RuntimeError(
                "ROS 2 playback control failed for {}: {}".format(
                    service,
                    detail or "unknown error",
                )
            )

    def _monitor(self, process):
        return_code = process.wait()
        with self._lock:
            if self.process is not process:
                return
            self.process = None
            if self.state == "stopped":
                return
            if return_code == 0:
                self.state = "completed"
            elif return_code not in (-signal.SIGINT, -signal.SIGTERM):
                self.state = "error"
                self.error = "ros2 bag play exited with status {}".format(return_code)

    def play(self):
        with self._lock:
            process = self.process
            if process is not None and process.poll() is None:
                should_resume = self.state == "paused"
            else:
                should_resume = False
                command = build_ros2_bag_play_command(
                    self.bag_dir,
                    play_rate=self.rate,
                    loop=self.loop,
                    start_paused=False,
                )
                process = subprocess.Popen(
                    command,
                    stdin=subprocess.DEVNULL,
                    start_new_session=True,
                )
                self.process = process
                self.state = "playing"
                self.error = ""
                threading.Thread(
                    target=self._monitor,
                    args=(process,),
                    daemon=True,
                ).start()
        if should_resume:
            self._service_call(
                "/rosbag2_player/resume",
                "rosbag2_interfaces/srv/Resume",
            )
            with self._lock:
                self.state = "playing"

    def pause(self):
        with self._lock:
            active = self.process is not None and self.process.poll() is None
        if not active:
            return
        self._service_call(
            "/rosbag2_player/pause",
            "rosbag2_interfaces/srv/Pause",
        )
        with self._lock:
            self.state = "paused"

    def toggle(self):
        with self._lock:
            playing = self.state == "playing"
        if playing:
            self.pause()
        else:
            self.play()

    def stop(self):
        with self._lock:
            process = self.process
            self.state = "stopped"
        if process is not None and process.poll() is None:
            _stop_process_group(process)
        with self._lock:
            if self.process is process:
                self.process = None

    def set_rate(self, value):
        value = float(value)
        if value <= 0:
            raise ValueError("playback rate must be greater than zero")
        with self._lock:
            active = self.process is not None and self.process.poll() is None
            self.rate = value
        if active:
            self._service_call(
                "/rosbag2_player/set_rate",
                "rosbag2_interfaces/srv/SetRate",
                "{rate: %.6f}" % value,
            )

    def set_loop(self, enabled):
        with self._lock:
            if self.process is not None and self.process.poll() is None:
                raise RuntimeError(
                    "stop raw bag playback before changing the loop setting"
                )
            self.loop = bool(enabled)

    def report_error(self, message, fatal=True):
        with self._lock:
            self.error = str(message)
            if fatal:
                self.state = "error"

    def snapshot(self):
        with self._lock:
            detail = "Raw ROS 2 bag"
            if self.process is not None and self.process.poll() is None:
                detail = "Streaming original bag topics"
            return {
                "state": self.state,
                "progress": None,
                "current_time": 0.0,
                "duration": 0.0,
                "current_event": 0,
                "total_events": 0,
                "rate": self.rate,
                "loop": self.loop,
                "detail": detail,
                "error": self.error,
            }

    def close(self):
        self.stop()
        rospy.signal_shutdown("playback window closed")


def _controller_for_input(selected):
    if selected.kind == "ros2_bag":
        if os.environ.get("ROS_VERSION") != "2":
            raise RuntimeError("original ROS 2 bags require a ROS 2 environment")
        return Ros2BagPlaybackController(selected.path)
    return UnifiedDatasetPlayer(sequence_dir=selected.path)


def _run_dashboard(
    controller=None,
    source_path=None,
    select_source=None,
    controller_factory=None,
):
    from dataloader.playback_ui import run_playback_dashboard

    run_playback_dashboard(
        controller=controller,
        source_path=source_path,
        select_source=select_source,
        controller_factory=controller_factory,
        shutdown_requested=rospy.is_shutdown,
    )


def main():
    rospy.init_node("dataloader_player")
    control_ui = bool(rospy.get_param("~control_ui", False))
    select_folder = bool(rospy.get_param("~select_folder", False))
    input_path = rospy.get_param("~input_path", "")
    environment_path = os.environ.get("DATALOADER_PLAYBACK_PATH", "")
    if control_ui and select_folder and not input_path and not environment_path:
        initial_directory = rospy.get_param("~initial_directory", "")
        if not initial_directory:
            data_root = rospy.get_param("~data_root", "")
            dataset = rospy.get_param("~dataset", "")
            if data_root:
                initial_directory = str(Path(data_root).expanduser() / dataset)

        def select_source():
            return select_playback_input(initial_directory)

        try:
            _run_dashboard(
                select_source=select_source,
                controller_factory=_controller_for_input,
            )
            return
        except Exception as exc:
            rospy.logwarn(
                "playback UI unavailable; using standalone folder selection: %s",
                exc,
            )

    selected = _configured_playback_input()
    if selected is not None and selected.kind == "ros2_bag":
        if control_ui:
            controller = _controller_for_input(selected)
            try:
                _run_dashboard(controller, selected.path)
                return
            except Exception as exc:
                controller.stop()
                rospy.logwarn("playback UI unavailable; using direct playback: %s", exc)
        _play_raw_ros2_bag(selected.path)
        return
    sequence_dir = selected.path if isinstance(selected, PlaybackInput) else None
    player = UnifiedDatasetPlayer(sequence_dir=sequence_dir)
    if control_ui:
        try:
            _run_dashboard(player, player.sequence_dir)
            return
        except Exception as exc:
            rospy.logwarn("playback UI unavailable; using terminal controls: %s", exc)
            player.stop()
            if player._playback_thread is not None:
                player._playback_thread.join(timeout=1.0)
            player.enable_terminal_control()
    player.run()
    if player.playback_state == "incomplete":
        raise SystemExit(2)


if __name__ == "__main__":
    main()
