"""ROS 2 MCAP converter for Livox, IMU, and GNSS recordings.

The adapter discovers supported message types from rosbag metadata and decodes
them without requiring a ROS installation. Embedded schema names are checked
before payloads are decoded so an unexpected message type fails explicitly.
"""

import csv
import struct
from contextlib import ExitStack

import numpy as np
import yaml

from dataloader.lidar import point_dtype

from .base import BaseConverter


_MESSAGE_TYPES = {
    "livox_ros_driver2/msg/CustomMsg": ("livox", "/livox/lidar"),
    "sensor_msgs/msg/Imu": ("imu", "/livox/imu"),
    "sensor_msgs/msg/NavSatFix": ("gps", "/gps/fix"),
}


class _CdrReader:
    """Small CDR1 reader for the supported fixed ROS message layouts."""

    def __init__(self, data):
        self.data = memoryview(data)
        if len(self.data) < 4 or bytes(self.data[:4]) not in (
            b"\x00\x01\x00\x00",
            b"\x00\x00\x00\x00",
        ):
            raise ValueError("unsupported or truncated CDR encapsulation")
        self.endian = "<" if self.data[1] == 1 else ">"
        self.offset = 4

    def align(self, size):
        relative = self.offset - 4
        self.offset = 4 + ((relative + size - 1) // size) * size

    def unpack(self, code, alignment=None):
        size = struct.calcsize(code)
        self.align(alignment or size)
        if self.offset + size > len(self.data):
            raise ValueError("truncated CDR payload")
        value = struct.unpack_from(self.endian + code, self.data, self.offset)[0]
        self.offset += size
        return value

    def values(self, code, count, alignment=None):
        size = struct.calcsize(code)
        self.align(alignment or size)
        byte_count = size * count
        if self.offset + byte_count > len(self.data):
            raise ValueError("truncated CDR payload")
        values = struct.unpack_from(
            self.endian + str(count) + code,
            self.data,
            self.offset,
        )
        self.offset += byte_count
        return values

    def string(self):
        length = self.unpack("I", 4)
        if length == 0 or self.offset + length > len(self.data):
            raise ValueError("invalid CDR string")
        raw = bytes(self.data[self.offset : self.offset + length])
        self.offset += length
        if raw[-1] != 0:
            raise ValueError("CDR string is not null terminated")
        return raw[:-1].decode("utf-8")

    def header(self):
        sec = self.unpack("i", 4)
        nanosec = self.unpack("I", 4)
        frame_id = self.string()
        return sec * 1_000_000_000 + nanosec, frame_id


def _message_timestamp(header_stamp, fallback):
    return int(header_stamp) if header_stamp > 0 else int(fallback)


def _decode_livox(data, output_path, fallback_stamp):
    reader = _CdrReader(data)
    header_stamp, frame_id = reader.header()
    timebase = reader.unpack("Q", 8)
    point_num = reader.unpack("I", 4)
    lidar_id = reader.unpack("B", 1)
    reader.values("B", 3, 1)
    sequence_count = reader.unpack("I", 4)
    if point_num != sequence_count:
        raise ValueError(
            "Livox point_num {} does not match sequence length {}".format(
                point_num,
                sequence_count,
            )
        )

    point_start = reader.offset
    if point_num:
        required = point_start + (point_num - 1) * 20 + 19
        if required > len(reader.data):
            raise ValueError("truncated Livox point array")

    dtype = point_dtype("livox_custom")
    points = np.empty(point_num, dtype=dtype)
    if point_num:
        byte_order = reader.endian
        point_data = reader.data
        points["offset_time"] = np.ndarray(
            (point_num,),
            dtype=byte_order + "u4",
            buffer=point_data,
            offset=point_start,
            strides=(20,),
        )
        for name, offset in (("x", 4), ("y", 8), ("z", 12)):
            points[name] = np.ndarray(
                (point_num,),
                dtype=byte_order + "f4",
                buffer=point_data,
                offset=point_start + offset,
                strides=(20,),
            )
        for name, offset in (("reflectivity", 16), ("tag", 17), ("line", 18)):
            points[name] = np.ndarray(
                (point_num,),
                dtype="u1",
                buffer=point_data,
                offset=point_start + offset,
                strides=(20,),
            )

    output_path.parent.mkdir(parents=True, exist_ok=True)
    points.tofile(str(output_path))
    stamp = (
        int(timebase)
        if timebase > 0
        else _message_timestamp(header_stamp, fallback_stamp)
    )
    return stamp, frame_id, int(lidar_id), int(point_num)


def _decode_imu(data, fallback_stamp):
    reader = _CdrReader(data)
    header_stamp, frame_id = reader.header()
    orientation = reader.values("d", 4, 8)
    orientation_covariance = reader.values("d", 9, 8)
    angular_velocity = reader.values("d", 3, 8)
    angular_velocity_covariance = reader.values("d", 9, 8)
    linear_acceleration = reader.values("d", 3, 8)
    linear_acceleration_covariance = reader.values("d", 9, 8)
    stamp = _message_timestamp(header_stamp, fallback_stamp)
    return (
        stamp,
        frame_id,
        (
            stamp,
            *orientation,
            *orientation_covariance,
            *angular_velocity,
            *angular_velocity_covariance,
            *linear_acceleration,
            *linear_acceleration_covariance,
        ),
    )


def _decode_navsatfix(data, fallback_stamp):
    reader = _CdrReader(data)
    header_stamp, frame_id = reader.header()
    status = reader.unpack("b", 1)
    service = reader.unpack("H", 2)
    latitude = reader.unpack("d", 8)
    longitude = reader.unpack("d", 8)
    altitude = reader.unpack("d", 8)
    covariance = reader.values("d", 9, 8)
    covariance_type = reader.unpack("B", 1)
    stamp = _message_timestamp(header_stamp, fallback_stamp)
    return (
        stamp,
        frame_id,
        (
            stamp,
            status,
            service,
            latitude,
            longitude,
            altitude,
            *covariance,
            covariance_type,
        ),
    )


def _bag_information(source):
    metadata_path = source / "metadata.yaml"
    if not metadata_path.is_file():
        raise FileNotFoundError(
            "ROS 2 bag metadata not found: {}".format(metadata_path)
        )
    try:
        metadata = yaml.safe_load(metadata_path.read_text()) or {}
        information = metadata["rosbag2_bagfile_information"]
    except (KeyError, TypeError, yaml.YAMLError) as exc:
        raise ValueError(
            "invalid ROS 2 bag metadata: {}".format(metadata_path)
        ) from exc
    if information.get("storage_identifier") != "mcap":
        raise ValueError(
            "ROS 2 MCAP converter requires MCAP storage, found: {}".format(
                information.get("storage_identifier")
            )
        )
    paths = []
    for relative in information.get("relative_file_paths", ()):
        path = (source / relative).resolve()
        if path != source.resolve() and source.resolve() not in path.parents:
            raise ValueError("MCAP path escapes source directory: {}".format(relative))
        if not path.is_file():
            raise FileNotFoundError("MCAP file not found: {}".format(path))
        paths.append(path)
    if not paths:
        raise ValueError("ROS 2 bag metadata lists no MCAP files")
    return information, paths


def _topic_mapping(information):
    topics_by_type = {}
    for entry in information.get("topics_with_message_count", ()):
        metadata = entry.get("topic_metadata", {})
        topic = metadata.get("name")
        message_type = metadata.get("type")
        if topic and message_type:
            topics_by_type.setdefault(message_type, []).append(topic)

    mapping = {}
    for message_type, (sensor, preferred_topic) in _MESSAGE_TYPES.items():
        candidates = sorted(set(topics_by_type.get(message_type, ())))
        if not candidates:
            raise ValueError(
                "ROS 2 bag is missing message type: {}".format(message_type)
            )
        if len(candidates) == 1:
            selected = candidates[0]
        elif preferred_topic in candidates:
            selected = preferred_topic
        else:
            raise ValueError(
                "ROS 2 bag has multiple topics for {}; expected one or the "
                "preferred topic {}: {}".format(
                    message_type,
                    preferred_topic,
                    ", ".join(candidates),
                )
            )
        mapping[selected] = (message_type, sensor)
    return mapping


class Ros2McapConverter(BaseConverter):
    """Convert a Livox/IMU/GNSS ROS 2 MCAP recording."""

    name = "ros2_mcap"

    def validate_options(
        self,
        link_mode,
        start_lidar_frame=None,
        end_lidar_frame=None,
    ):
        if link_mode != "copy":
            raise ValueError("ROS 2 MCAP bags require --link-mode copy")
        if start_lidar_frame is not None or end_lidar_frame is not None:
            raise ValueError(
                "partial LiDAR ranges are not supported for ROS 2 MCAP bags"
            )

    def check_source(self, source):
        information, _ = _bag_information(source)
        _topic_mapping(information)

    def read_timeline(self, source):
        raise RuntimeError(
            "ROS 2 MCAP timelines must be materialized from their payloads"
        )

    def materialize_timeline(self, source, sequence_dir, verbose=False):
        try:
            from mcap.reader import make_reader
        except ImportError as exc:
            raise RuntimeError(
                "ROS 2 MCAP conversion requires the 'mcap' package; install "
                "autodataloader "
                "or run: python3 -m pip install 'mcap>=1.3,<2'"
            ) from exc

        information, paths = _bag_information(source)
        topic_mapping = _topic_mapping(information)
        expected_messages = int(information.get("message_count", 0))
        lidar_dir = sequence_dir / "sensors" / "lidar" / "livox"
        lidar_metadata_path = sequence_dir / "metadata" / "messages.csv"
        imu_path = sequence_dir / "sensors" / "imu" / "imu.csv"
        gps_path = sequence_dir / "sensors" / "gps" / "navsatfix.csv"
        imu_path.parent.mkdir(parents=True, exist_ok=True)
        gps_path.parent.mkdir(parents=True, exist_ok=True)
        lidar_metadata_path.parent.mkdir(parents=True, exist_ok=True)

        rows = []
        seen_stamps = {
            sensor: set() for sensor, _ in _MESSAGE_TYPES.values()
        }
        processed = 0
        next_percent = 5
        with ExitStack() as stack:
            lidar_metadata_handle = stack.enter_context(
                lidar_metadata_path.open("w", newline="")
            )
            imu_handle = stack.enter_context(imu_path.open("w", newline=""))
            gps_handle = stack.enter_context(gps_path.open("w", newline=""))
            metadata_writer = csv.DictWriter(lidar_metadata_handle, fieldnames=[
                "timestamp_ns", "sensor", "header_timestamp_ns", "log_timestamp_ns",
                "publish_timestamp_ns", "frame_id", "timebase_ns", "lidar_id",
                "point_count", "reserved",
            ])
            metadata_writer.writeheader()
            imu_writer = csv.writer(imu_handle)
            gps_writer = csv.writer(gps_handle)
            for mcap_path in paths:
                with mcap_path.open("rb") as handle:
                    reader = make_reader(handle)
                    for schema, channel, message in reader.iter_messages(
                        topics=list(topic_mapping)
                    ):
                        expected_type, sensor = topic_mapping[channel.topic]
                        if schema is None or schema.name != expected_type:
                            raise ValueError(
                                "{} schema is {}; expected {}".format(
                                    channel.topic,
                                    None if schema is None else schema.name,
                                    expected_type,
                                )
                            )
                        if sensor == "livox":
                            provisional_path = lidar_dir / ".frame-{}.tmp".format(
                                processed
                            )
                            stamp, frame_id, lidar_id, point_num = _decode_livox(
                                message.data,
                                provisional_path,
                                message.log_time,
                            )
                            output_path = lidar_dir / "{}.bin".format(stamp)
                            if output_path.exists():
                                provisional_path.unlink()
                                raise ValueError(
                                    "duplicate livox timestamp: {}".format(stamp)
                                )
                            provisional_path.rename(output_path)

                            source_path = output_path
                            source_filename = output_path.name
                        elif sensor == "imu":
                            stamp, _, values = _decode_imu(
                                message.data,
                                message.log_time,
                            )
                            imu_writer.writerow(values)
                            source_path = imu_path
                            source_filename = None
                        else:
                            stamp, _, values = _decode_navsatfix(
                                message.data,
                                message.log_time,
                            )
                            gps_writer.writerow(values)
                            source_path = gps_path
                            source_filename = None

                        if stamp in seen_stamps[sensor]:
                            raise ValueError(
                                "duplicate {} timestamp: {}".format(sensor, stamp)
                            )
                        seen_stamps[sensor].add(stamp)
                        original = _CdrReader(message.data)
                        header_stamp, recorded_frame = original.header()
                        metadata = {"timestamp_ns": stamp, "sensor": sensor,
                                    "header_timestamp_ns": header_stamp,
                                    "log_timestamp_ns": message.log_time,
                                    "publish_timestamp_ns": message.publish_time,
                                    "frame_id": recorded_frame}
                        if sensor == "livox":
                            metadata["timebase_ns"] = original.unpack("Q", 8)
                            metadata["point_count"] = original.unpack("I", 4)
                            metadata["lidar_id"] = original.unpack("B", 1)
                            metadata["reserved"] = bytes(original.values("B", 3, 1)).hex()
                        metadata_writer.writerow(metadata)
                        row = {
                            "timestamp_ns": stamp,
                            "sensor": sensor,
                            "source_path": source_path,
                        }
                        if source_filename is not None:
                            row["source_filename"] = source_filename
                        rows.append(row)
                        processed += 1
                        if verbose and expected_messages:
                            percent = int(processed * 100 / expected_messages)
                            if percent >= next_percent:
                                print(
                                    "      MCAP decode {:3d}% ({}/{})".format(
                                        percent,
                                        processed,
                                        expected_messages,
                                    ),
                                    flush=True,
                                )
                                next_percent = percent + 5

        rows.sort(key=lambda item: (item["timestamp_ns"], item["sensor"]))
        return rows


__all__ = [
    "Ros2McapConverter",
]
