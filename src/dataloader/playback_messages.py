"""ROS message construction without publishers, nodes or playback control.

MessagePreparer contains only decoding inputs. It can be used synchronously,
in a read-ahead thread, or sent to a spawned process without ROS entities.
"""

import json
import math
import os
import struct
from bisect import bisect_left
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image, Imu, MagneticField, NavSatFix, PointCloud2, PointField

from dataloader.lidar import AEVA_INTENSITY_THRESHOLD_NS, native_point_dtype, read_structured_points
from dataloader.pose_utils import matrix_to_quat, quat_to_matrix, timestamp_to_ns
from dataloader.ros_compat import stamp_from_ns

try:
    from novatel_gps_msgs.msg import Inspva
except ImportError:
    Inspva = None

try:
    from livox_ros_driver.msg import CustomMsg, CustomPoint
except ImportError:
    try:
        from livox_ros_driver2.msg import CustomMsg, CustomPoint
    except ImportError:
        CustomMsg = None
        CustomPoint = None

CSV_FORMATS = {"mulran_gps", "ros_navsatfix", "xsens_imu", "ros_imu", "novatel_inspva"}


POINT_FIELD_TYPES = {
    "float32": PointField.FLOAT32,
    "uint32": PointField.UINT32,
    "uint16": PointField.UINT16,
    "int32": PointField.INT32,
    "uint8": PointField.UINT8,
}


def _field(name, offset, datatype):
    return PointField(name=name, offset=offset, datatype=POINT_FIELD_TYPES[datatype], count=1)


def _load_tum_poses(path):
    poses = []
    with Path(path).expanduser().open("r") as handle:
        for line in handle:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.replace(",", " ").split()
            if len(parts) < 8:
                continue
            stamp_ns = timestamp_to_ns(parts[0])
            tx, ty, tz = (float(value) for value in parts[1:4])
            qx, qy, qz, qw = (float(value) for value in parts[4:8])
            transform = np.eye(4, dtype=np.float64)
            transform[:3, :3] = quat_to_matrix(qx, qy, qz, qw)
            transform[:3, 3] = [tx, ty, tz]
            poses.append((stamp_ns, transform))
    poses.sort(key=lambda item: item[0])
    return poses


def _load_matrix_txt(path):
    values = []
    with Path(path).expanduser().open("r") as handle:
        for line in handle:
            line = line.split("#", 1)[0].strip()
            if not line:
                continue
            values.extend(float(value) for value in line.replace(",", " ").split())
    if len(values) != 16:
        raise ValueError("4x4 matrix file must contain 16 numbers: {}".format(path))
    return np.array(values, dtype=np.float64).reshape((4, 4))


def _transform_pointcloud2(msg, transform):
    if msg.width * msg.height == 0:
        return msg
    fields = {field.name: field for field in msg.fields}
    if not {"x", "y", "z"} <= set(fields):
        raise ValueError("PointCloud2 has no x/y/z fields")
    data = bytearray(msg.data)
    endian = ">" if msg.is_bigendian else "<"
    views = []
    for name in ("x", "y", "z"):
        field = fields[name]
        if field.count != 1 or field.datatype not in (7, 8):
            raise ValueError("PointCloud2 coordinates must be scalar FLOAT32 or FLOAT64")
        views.append(np.ndarray(
            shape=(msg.height, msg.width), dtype=endian + ("f4" if field.datatype == 7 else "f8"),
            buffer=data, offset=field.offset, strides=(msg.row_step, msg.point_step),
        ))
    coords = np.stack(views, axis=-1).astype(np.float64)
    transformed = coords @ transform[:3, :3].T + transform[:3, 3]
    for axis, view in enumerate(views):
        view[:] = transformed[..., axis]
    msg.data = bytes(data)
    return msg


def _transform_livox_msg(msg, transform):
    rotation = transform[:3, :3]
    translation = transform[:3, 3]
    for point in msg.points:
        xyz = rotation @ np.array([point.x, point.y, point.z], dtype=np.float64) + translation
        point.x = float(xyz[0])
        point.y = float(xyz[1])
        point.z = float(xyz[2])
    return msg


def _pose_stamped(timestamp_ns, transform, frame_id):
    msg = PoseStamped()
    msg.header.stamp = stamp_from_ns(timestamp_ns)
    msg.header.frame_id = frame_id
    msg.pose.position.x = float(transform[0, 3])
    msg.pose.position.y = float(transform[1, 3])
    msg.pose.position.z = float(transform[2, 3])
    qx, qy, qz, qw = matrix_to_quat(transform)
    msg.pose.orientation.x = float(qx)
    msg.pose.orientation.y = float(qy)
    msg.pose.orientation.z = float(qz)
    msg.pose.orientation.w = float(qw)
    return msg


def _cloud_from_raw(path, timestamp_ns, frame_id, fields, point_step):
    data = path.read_bytes()
    if len(data) % point_step:
        raise ValueError(
            "{} size {} is not divisible by point step {}".format(
                path, len(data), point_step
            )
        )
    point_count = len(data) // point_step
    msg = PointCloud2()
    msg.header.stamp = stamp_from_ns(timestamp_ns)
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = point_count
    msg.fields = fields
    msg.is_bigendian = False
    msg.point_step = point_step
    msg.row_step = point_step * point_count
    msg.data = data
    msg.is_dense = True
    return msg


def _mulran_ouster(path, timestamp_ns, frame_id):
    raw = read_structured_points(path, "mulran_ouster", timestamp_ns)
    point_count = len(raw)
    cloud = np.empty(point_count, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"), ("ring", "<i4")])
    cloud["x"] = raw["x"]
    cloud["y"] = raw["y"]
    cloud["z"] = raw["z"]
    cloud["intensity"] = raw["intensity"]
    cloud["ring"] = (np.arange(point_count, dtype=np.int32) % 64) + 1
    msg = PointCloud2()
    msg.header.stamp = stamp_from_ns(timestamp_ns)
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = point_count
    msg.fields = [
        _field("x", 0, "float32"),
        _field("y", 4, "float32"),
        _field("z", 8, "float32"),
        _field("intensity", 12, "float32"),
        _field("ring", 16, "int32"),
    ]
    msg.is_bigendian = False
    msg.point_step = 20
    msg.row_step = msg.point_step * point_count
    msg.data = cloud.tobytes()
    msg.is_dense = True
    return msg


def _semantic_kitti_velodyne(path, timestamp_ns, frame_id):
    return _cloud_from_raw(
        path,
        timestamp_ns,
        frame_id,
        [
            _field("x", 0, "float32"),
            _field("y", 4, "float32"),
            _field("z", 8, "float32"),
            _field("intensity", 12, "float32"),
        ],
        16,
    )


def _helipr_livox_avia(path, timestamp_ns, frame_id, frame_metadata=None):
    if CustomMsg is None or CustomPoint is None:
        raise RuntimeError(
            "livox_ros_driver2 (or a compatible Livox CustomMsg package) is "
            "required to publish Livox data"
        )
    point_step = 19
    data = path.read_bytes()
    if len(data) % point_step:
        raise ValueError(
            "{} size {} is not divisible by point step {}".format(
                path, len(data), point_step
            )
        )
    msg = CustomMsg()
    msg.header.stamp = stamp_from_ns(timestamp_ns)
    msg.header.frame_id = frame_id
    msg.timebase = int(timestamp_ns)
    if frame_metadata is not None:
        if not isinstance(frame_metadata, dict):
            frame_metadata = dict(zip(("timestamp_ns", "lidar_id", "point_count", "frame_id"), frame_metadata))
        msg.lidar_id = int(frame_metadata.get("lidar_id") or 0)
        if frame_metadata.get("timebase_ns") not in (None, ""):
            msg.timebase = int(frame_metadata["timebase_ns"])
        if frame_metadata.get("header_timestamp_ns") not in (None, ""):
            msg.header.stamp = stamp_from_ns(int(frame_metadata["header_timestamp_ns"]))
        if frame_metadata.get("reserved"):
            reserved = frame_metadata["reserved"]
            msg.rsvd = json.loads(reserved) if reserved.startswith("[") else list(bytes.fromhex(reserved))
    for offset in range(0, len(data) - point_step + 1, point_step):
        x, y, z, reflectivity, tag, line, offset_time = struct.unpack_from("<fffBBBI", data, offset)
        point = CustomPoint()
        point.x = x
        point.y = y
        point.z = z
        point.reflectivity = reflectivity
        point.tag = tag
        point.line = line
        point.offset_time = offset_time
        msg.points.append(point)
    msg.point_num = len(msg.points)
    if (frame_metadata is not None and frame_metadata.get("point_count") not in (None, "")
            and int(frame_metadata["point_count"]) != msg.point_num):
        raise ValueError(
            "Livox frame metadata declares {} points, decoded {}".format(
                frame_metadata["point_count"],
                msg.point_num,
            )
        )
    return msg


def _helipr_aeva(path, timestamp_ns, frame_id):
    has_intensity = timestamp_ns > AEVA_INTENSITY_THRESHOLD_NS
    if has_intensity:
        fields = [
            _field("x", 0, "float32"),
            _field("y", 4, "float32"),
            _field("z", 8, "float32"),
            _field("reflectivity", 12, "float32"),
            _field("velocity", 16, "float32"),
            _field("time_offset_ns", 20, "int32"),
            _field("line_index", 24, "uint8"),
            _field("intensity", 25, "float32"),
        ]
        return _cloud_from_raw(path, timestamp_ns, frame_id, fields, 29)
    fields = [
        _field("x", 0, "float32"),
        _field("y", 4, "float32"),
        _field("z", 8, "float32"),
        _field("reflectivity", 12, "float32"),
        _field("velocity", 16, "float32"),
        _field("time_offset_ns", 20, "int32"),
        _field("line_index", 24, "uint8"),
    ]
    return _cloud_from_raw(path, timestamp_ns, frame_id, fields, 25)


POINTCLOUD_READERS = {
    "mulran_ouster": _mulran_ouster,
    "semantic_kitti_velodyne": _semantic_kitti_velodyne,
    "helipr_ouster": lambda path, stamp, frame: _cloud_from_raw(
        path,
        stamp,
        frame,
        [
            _field("x", 0, "float32"),
            _field("y", 4, "float32"),
            _field("z", 8, "float32"),
            _field("intensity", 12, "float32"),
            _field("t", 16, "uint32"),
            _field("reflectivity", 20, "uint16"),
            _field("ring", 22, "uint16"),
            _field("ambient", 24, "uint16"),
        ],
        26,
    ),
    "helipr_velodyne": lambda path, stamp, frame: _cloud_from_raw(
        path,
        stamp,
        frame,
        [
            _field("x", 0, "float32"),
            _field("y", 4, "float32"),
            _field("z", 8, "float32"),
            _field("intensity", 12, "float32"),
            _field("ring", 16, "uint16"),
            _field("time", 18, "float32"),
        ],
        22,
    ),
    "helipr_aeva": _helipr_aeva,
}


@dataclass
class MessagePreparer:
    """Explicit, serializable inputs for constructing messages in source order."""

    sequence_dir: Path
    manifest: dict
    frame_overrides: dict
    transform_enabled: bool
    transform_config: dict
    csv_cache: dict
    frame_metadata_cache: dict
    cloud_schema_cache: dict
    cloud_frame_cache: dict
    pose_stamps: list
    pose_mats: list
    static_transform: np.ndarray
    enabled_sensors: tuple
    prepare_pose: bool

    def _frame_for(self, sensor, spec):
        return self.frame_overrides.get(sensor, spec.get("frame_id", sensor))

    def _nearest_pose(self, timestamp_ns):
        if not self.pose_stamps:
            return None
        index = bisect_left(self.pose_stamps, timestamp_ns)
        candidates = []
        if index < len(self.pose_stamps):
            candidates.append(index)
        if index > 0:
            candidates.append(index - 1)
        best_index = min(candidates, key=lambda item: abs(self.pose_stamps[item] - timestamp_ns))
        delta = abs(self.pose_stamps[best_index] - timestamp_ns)
        tolerance = int(self.transform_config.get("pose_timestamp_tolerance_ns", 50000000))
        if delta > tolerance:
            return None
        return self.pose_mats[best_index]

    def _event_transform(self, timestamp_ns):
        if not self.transform_enabled:
            return None
        pose = self._nearest_pose(timestamp_ns) if self.pose_stamps else np.eye(4, dtype=np.float64)
        if pose is None:
            return None
        order = self.transform_config.get("static_transform_order", "after_pose")
        if order == "before_pose":
            return pose @ self.static_transform
        return self.static_transform @ pose

    def prepare_event(self, event, serialize=False):
        """Decode without publishing; return ordered messages and deferred diagnostics."""
        sensor = event["sensor"]
        spec = self.manifest["sensors"][sensor]
        path = self.sequence_dir / event["relative_path"]
        messages, warnings = [], []
        error = None
        metadata_index = self.frame_metadata_cache.get(sensor, {})
        metadata = metadata_index.get((event["timestamp_ns"], event["relative_path"]),
                                      metadata_index.get((event["timestamp_ns"], "")))

        def add(key, message):
            if metadata is not None and key in (sensor, "imu_mag"):
                if metadata.get("header_timestamp_ns") not in (None, ""):
                    message.header.stamp = stamp_from_ns(int(metadata["header_timestamp_ns"]))
            if serialize and os.environ.get("ROS_VERSION") == "2":
                from rclpy.serialization import serialize_message

                message = serialize_message(message)
            messages.append((key, message))

        try:
            kind, fmt = spec["kind"], spec["format"]
            if fmt in ("ros_imu", "xsens_imu"):
                row = self.csv_cache[sensor].get(event["timestamp_ns"])
                if fmt == "xsens_imu" and row is not None and len(row) not in (8, 17):
                    raise ValueError("Xsens row must contain 8 or 17 columns")
                if row is not None and not all(math.isfinite(float(v)) for v in row[1:]):
                    raise ValueError("IMU row contains non-finite measurements")
            recorded_frame = (metadata["frame_id"] if metadata is not None and "frame_id" in metadata
                              else self._frame_for(sensor, spec))
            frame = self.frame_overrides.get(sensor, recorded_frame)
            if kind in ("pointcloud", "pointcloud2", "livox_custom"):
                transform = self._event_transform(event["timestamp_ns"])
                if kind == "pointcloud":
                    msg = POINTCLOUD_READERS[fmt](path, event["timestamp_ns"], frame)
                elif kind == "pointcloud2":
                    msg = self._load_native_pointcloud(event)
                else:
                    msg = _helipr_livox_avia(
                        path, event["timestamp_ns"], frame,
                        metadata,
                    )
                if transform is not None and bool(self.transform_config.get("apply_to_pointcloud", True)):
                    msg = (_transform_pointcloud2(msg, transform) if kind != "livox_custom"
                           else _transform_livox_msg(msg, transform))
                    msg.header.frame_id = self.transform_config.get("output_frame_id", msg.header.frame_id)
                if transform is not None and self.prepare_pose:
                    pose_frame = self.transform_config.get("output_frame_id", "map")
                    add(None, _pose_stamped(event["timestamp_ns"], transform, pose_frame))
                elif transform is None and self.transform_enabled:
                    warnings.append(("no pose matched at %d; publishing raw %s", event["timestamp_ns"], sensor))
                add(sensor, msg)
            elif kind == "image":
                add(sensor, self._load_image(path, event["timestamp_ns"], frame))
            elif fmt == "xsens_imu":
                imu_msg, mag_msg = self._imu_msg(
                    event["timestamp_ns"], self.csv_cache[sensor].get(event["timestamp_ns"]), frame,
                )
                if imu_msg is not None:
                    add(sensor, imu_msg)
                if mag_msg is not None and "imu_mag" in self.enabled_sensors:
                    add("imu_mag", mag_msg)
            elif fmt in CSV_FORMATS:
                builders = {
                    "mulran_gps": self._gps_msg, "ros_navsatfix": self._ros_navsatfix_msg,
                    "ros_imu": self._ros_imu_msg, "novatel_inspva": self._inspva_msg,
                }
                msg = builders[fmt](event["timestamp_ns"], self.csv_cache[sensor].get(event["timestamp_ns"]), frame)
                if msg is not None:
                    add(sensor, msg)
            if sensor in self.enabled_sensors and not any(key == sensor for key, _ in messages):
                raise ValueError("missing or incomplete data row")
        except Exception as exc:
            messages = []
            error = "failed to prepare {} at {}: {}".format(sensor, event["timestamp_ns"], exc)
        return messages, warnings, error

    def _load_native_pointcloud(self, event):
        sensor = event["sensor"]
        metadata = self.cloud_frame_cache[sensor][event["relative_path"]]
        schema = self.cloud_schema_cache[sensor][metadata["schema_id"]]
        msg = PointCloud2()
        msg.header.stamp = stamp_from_ns(int(metadata.get("header_timestamp_ns") or event["timestamp_ns"]))
        msg.header.frame_id = self.frame_overrides.get(
            sensor, metadata.get("frame_id", self._frame_for(sensor, self.manifest["sensors"][sensor])),
        )
        # Reader, validator and player use one definition of a valid native layout.
        native_point_dtype(schema)
        for name in ("height", "width", "point_step", "row_step", "is_bigendian", "is_dense"):
            setattr(msg, name, schema[name])
        msg.fields = [PointField(name=f["name"], offset=f["offset"], datatype=f["datatype"], count=f["count"])
                      for f in schema["fields"]]
        data = (self.sequence_dir / event["relative_path"]).read_bytes()
        if len(data) != msg.height * msg.row_step:
            raise ValueError("PointCloud2 payload size does not match its recorded schema")
        msg.data = data
        return msg

    def _load_image(self, path, timestamp_ns, frame_id):
        image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise FileNotFoundError(str(path))
        msg = Image()
        msg.header.stamp = stamp_from_ns(timestamp_ns)
        msg.header.frame_id = frame_id
        msg.height, msg.width = image.shape[:2]
        msg.encoding = "mono8"
        msg.is_bigendian = False
        msg.step = msg.width
        msg.data = image.tobytes()
        return msg

    def _gps_msg(self, timestamp_ns, row, frame_id):
        if row is None or len(row) < 13:
            return None
        msg = NavSatFix()
        msg.header.stamp = stamp_from_ns(timestamp_ns)
        msg.header.frame_id = frame_id
        msg.latitude = float(row[1])
        msg.longitude = float(row[2])
        msg.altitude = float(row[3])
        for index in range(9):
            msg.position_covariance[index] = float(row[4 + index])
        return msg

    def _ros_navsatfix_msg(self, timestamp_ns, row, frame_id):
        if row is None or len(row) < 16:
            return None
        msg = NavSatFix()
        msg.header.stamp = stamp_from_ns(timestamp_ns)
        msg.header.frame_id = frame_id
        msg.status.status = int(row[1])
        msg.status.service = int(row[2])
        msg.latitude = float(row[3])
        msg.longitude = float(row[4])
        msg.altitude = float(row[5])
        for index in range(9):
            msg.position_covariance[index] = float(row[6 + index])
        msg.position_covariance_type = int(row[15])
        return msg

    def _imu_msg(self, timestamp_ns, row, frame_id):
        if row is None or len(row) < 8:
            return None, None
        msg = Imu()
        msg.header.stamp = stamp_from_ns(timestamp_ns)
        msg.header.frame_id = frame_id
        msg.orientation.x = float(row[1])
        msg.orientation.y = float(row[2])
        msg.orientation.z = float(row[3])
        msg.orientation.w = float(row[4])
        mag_msg = None
        if len(row) >= 17:
            msg.angular_velocity.x = float(row[8])
            msg.angular_velocity.y = float(row[9])
            msg.angular_velocity.z = float(row[10])
            msg.linear_acceleration.x = float(row[11])
            msg.linear_acceleration.y = float(row[12])
            msg.linear_acceleration.z = float(row[13])
            # This CSV format records no covariance. ROS defines all zeros
            # as unknown; do not manufacture measurement uncertainty.
            mag_msg = MagneticField()
            mag_msg.header.stamp = stamp_from_ns(timestamp_ns)
            mag_msg.header.frame_id = frame_id
            mag_msg.magnetic_field.x = float(row[14])
            mag_msg.magnetic_field.y = float(row[15])
            mag_msg.magnetic_field.z = float(row[16])
        else:
            # Orientation-only rows contain no angular velocity or acceleration.
            msg.angular_velocity_covariance[0] = -1.0
            msg.linear_acceleration_covariance[0] = -1.0
        return msg, mag_msg

    def _ros_imu_msg(self, timestamp_ns, row, frame_id):
        if row is None or len(row) < 38:
            return None
        msg = Imu()
        msg.header.stamp = stamp_from_ns(timestamp_ns)
        msg.header.frame_id = frame_id
        msg.orientation.x = float(row[1])
        msg.orientation.y = float(row[2])
        msg.orientation.z = float(row[3])
        msg.orientation.w = float(row[4])
        for index in range(9):
            msg.orientation_covariance[index] = float(row[5 + index])
        msg.angular_velocity.x = float(row[14])
        msg.angular_velocity.y = float(row[15])
        msg.angular_velocity.z = float(row[16])
        for index in range(9):
            msg.angular_velocity_covariance[index] = float(row[17 + index])
        msg.linear_acceleration.x = float(row[26])
        msg.linear_acceleration.y = float(row[27])
        msg.linear_acceleration.z = float(row[28])
        for index in range(9):
            msg.linear_acceleration_covariance[index] = float(row[29 + index])
        return msg

    def _inspva_msg(self, timestamp_ns, row, frame_id):
        if row is None or len(row) < 11 or Inspva is None:
            return None
        msg = Inspva()
        msg.header.stamp = stamp_from_ns(timestamp_ns)
        msg.header.frame_id = frame_id
        msg.latitude = float(row[1])
        msg.longitude = float(row[2])
        msg.height = float(row[3])
        msg.north_velocity = float(row[4])
        msg.east_velocity = float(row[5])
        msg.up_velocity = float(row[6])
        msg.roll = float(row[7])
        msg.pitch = float(row[8])
        msg.azimuth = float(row[9])
        status = row[10].strip()
        if status.startswith("status:"):
            status = status.split(":", 1)[1].strip()
        msg.status = int(status)
        return msg

