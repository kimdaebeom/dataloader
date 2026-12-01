"""Validation for converted dataloader sequences."""

import argparse
import csv
import json
import hashlib
import math
import os
from collections import Counter
from dataclasses import asdict, dataclass, field
from pathlib import Path

import yaml

from .common import FORMAT_VERSION
from .lidar import UnsupportedPointCloudFormat, point_step, read_structured_points, read_native_points, native_point_dtype
from .metadata import load_frame_metadata
from .pose_utils import timestamp_to_ns


@dataclass(frozen=True)
class ValidationIssue:
    level: str
    code: str
    message: str


@dataclass
class ValidationReport:
    path: Path
    issues: list = field(default_factory=list)
    stats: dict = field(default_factory=dict)

    @property
    def errors(self):
        return tuple(issue for issue in self.issues if issue.level == "error")

    @property
    def warnings(self):
        return tuple(issue for issue in self.issues if issue.level == "warning")

    @property
    def ok(self):
        return not self.errors

    def add(self, level, code, message):
        self.issues.append(ValidationIssue(level, code, message))

    def to_dict(self):
        return {
            "path": str(self.path),
            "ok": self.ok,
            "errors": len(self.errors),
            "warnings": len(self.warnings),
            "issues": [asdict(issue) for issue in self.issues],
            "stats": self.stats,
        }


def _validate_pose_file(path, report):
    count = 0
    previous = None
    try:
        with path.open("r") as handle:
            for line_number, line in enumerate(handle, start=1):
                line = line.split("#", 1)[0].strip()
                if not line:
                    continue
                parts = line.replace(",", " ").split()
                if len(parts) < 8:
                    report.add(
                        "error",
                        "invalid_pose_row",
                        "{}:{} has fewer than 8 values".format(path, line_number),
                    )
                    continue
                try:
                    stamp = timestamp_to_ns(parts[0])
                    [float(value) for value in parts[1:8]]
                except ValueError:
                    report.add(
                        "error",
                        "invalid_pose_value",
                        "{}:{} contains a non-numeric value".format(path, line_number),
                    )
                    continue
                if previous is not None and stamp < previous:
                    report.add(
                        "error",
                        "unsorted_pose",
                        "{}:{} timestamp is out of order".format(path, line_number),
                    )
                previous = stamp
                count += 1
    except OSError as exc:
        report.add("error", "pose_read_failed", "{}: {}".format(path, exc))
    return count


def validate_dataset(sequence_dir, check_payloads=False):
    """Validate timeline, sensor tables and metadata; optionally read every payload."""
    root = Path(sequence_dir).expanduser().resolve()
    report = ValidationReport(root)
    manifest_path = root / "manifest.yaml"
    if not root.is_dir():
        report.add("error", "directory_missing", "directory not found: {}".format(root))
        return report
    if not manifest_path.is_file():
        report.add("error", "manifest_missing", "manifest.yaml not found")
        return report

    try:
        with manifest_path.open("r") as handle:
            manifest = yaml.safe_load(handle) or {}
    except (OSError, yaml.YAMLError) as exc:
        report.add("error", "manifest_invalid", str(exc))
        return report
    if not isinstance(manifest, dict):
        report.add("error", "manifest_invalid", "manifest must contain a mapping")
        return report

    required = ("format_version", "dataset", "sequence", "timeline", "sensors")
    for name in required:
        if name not in manifest:
            report.add("error", "manifest_key_missing", "missing manifest key: {}".format(name))
    if manifest.get("format_version") != FORMAT_VERSION:
        report.add(
            "error",
            "unsupported_format_version",
            "format_version {} is not supported; expected {}".format(
                manifest.get("format_version"), FORMAT_VERSION
            ),
        )
    sensors = manifest.get("sensors", {})
    if not isinstance(sensors, dict):
        report.add("error", "invalid_sensors", "manifest sensors must be a mapping")
        sensors = {}

    invalid_sensors = [sensor for sensor, spec in sensors.items() if not isinstance(spec, dict)]
    for sensor in invalid_sensors:
        report.add("error", "invalid_sensor", "{} sensor specification must be a mapping".format(sensor))
    sensors = {sensor: spec for sensor, spec in sensors.items() if isinstance(spec, dict)}

    for sensor, spec in sensors.items():
        frame_metadata = spec.get("frame_metadata")
        if not frame_metadata:
            continue
        metadata_name = Path(frame_metadata)
        if metadata_name.is_absolute():
            report.add(
                "error",
                "sensor_metadata_path",
                "{} frame metadata path must be relative".format(sensor),
            )
            continue
        metadata_path = (root / metadata_name).resolve()
        if metadata_path != root and root not in metadata_path.parents:
            report.add(
                "error",
                "sensor_metadata_path",
                "{} frame metadata path escapes the sequence directory".format(sensor),
            )
        elif not metadata_path.is_file():
            report.add(
                "error",
                "sensor_metadata_missing",
                "{} frame metadata not found: {}".format(sensor, metadata_path),
            )

    timeline_name = Path(manifest.get("timeline", "timeline.csv"))
    if timeline_name.is_absolute():
        report.add("error", "timeline_path", "timeline path must be relative")
        return report
    timeline_path = (root / timeline_name).resolve()
    if timeline_path != root and root not in timeline_path.parents:
        report.add(
            "error",
            "timeline_path",
            "timeline path escapes the sequence directory",
        )
        return report
    if not timeline_path.is_file():
        report.add("error", "timeline_missing", "timeline not found: {}".format(timeline_path))
        return report

    storage_mode = manifest.get("storage_mode", "")
    previous_key = None
    sensor_stamps = {}
    duplicate_events = set()
    payload_events = []
    event_counts = Counter()
    unique_paths = set()
    checked_point_files = set()
    start_stamp = None
    end_stamp = None
    try:
        with timeline_path.open("r", newline="") as handle:
            reader = csv.DictReader(handle)
            required_columns = {"timestamp_ns", "sensor", "relative_path"}
            if not required_columns <= set(reader.fieldnames or ()):
                report.add(
                    "error",
                    "timeline_columns",
                    "timeline must contain: {}".format(", ".join(sorted(required_columns))),
                )
                return report
            for line_number, row in enumerate(reader, start=2):
                try:
                    stamp = int(row["timestamp_ns"])
                except (TypeError, ValueError):
                    report.add(
                        "error",
                        "invalid_timestamp",
                        "timeline line {} has an invalid timestamp".format(line_number),
                    )
                    continue
                if stamp < 0:
                    report.add("error", "negative_timestamp", "timeline line {} has a negative timestamp".format(line_number))
                sensor = row.get("sensor", "")
                relative = row.get("relative_path", "")
                if sensor not in sensors:
                    report.add(
                        "error",
                        "unknown_sensor",
                        "timeline line {} references '{}'".format(line_number, sensor),
                    )
                key = (stamp, sensor)
                if previous_key is not None and key < previous_key:
                    report.add(
                        "error",
                        "unsorted_timeline",
                        "timeline line {} is out of order".format(line_number),
                    )
                previous_key = key
                start_stamp = stamp if start_stamp is None else min(start_stamp, stamp)
                end_stamp = stamp if end_stamp is None else max(end_stamp, stamp)
                event_counts[sensor] += 1
                sensor_stamps.setdefault(sensor, []).append(stamp)
                identity = (sensor, stamp, relative)
                if identity in duplicate_events:
                    report.add("error", "duplicate_event", "duplicate timeline event: {}".format(identity))
                duplicate_events.add(identity)

                if not relative:
                    report.add(
                        "error",
                        "empty_path",
                        "timeline line {} has an empty path".format(line_number),
                    )
                    continue
                raw_path = Path(relative)
                if raw_path.is_absolute():
                    path = raw_path
                    if storage_mode != "reference":
                        report.add(
                            "error",
                            "unexpected_absolute_path",
                            "absolute timeline path in '{}' storage: {}".format(
                                storage_mode, relative
                            ),
                        )
                else:
                    path = Path(os.path.abspath(str(root / raw_path)))
                    if path != root and root not in path.parents:
                        report.add(
                            "error",
                            "path_escape",
                            "timeline path escapes sequence directory: {}".format(relative),
                        )
                        continue
                unique_paths.add(str(path))
                if not path.is_file():
                    report.add("error", "file_missing", "file not found: {}".format(path))
                    continue
                spec = sensors.get(sensor, {})
                if spec.get("kind") in ("pointcloud", "livox_custom", "pointcloud2"):
                    payload_events.append((sensor, stamp, relative, path))
                if (
                    spec.get("kind") in ("pointcloud", "livox_custom")
                    and str(path) not in checked_point_files
                ):
                    checked_point_files.add(str(path))
                    format_name = spec.get("format", "")
                    try:
                        step = point_step(format_name, stamp)
                    except (UnsupportedPointCloudFormat, ValueError) as exc:
                        report.add("error", "unsupported_point_format", str(exc))
                    else:
                        size = path.stat().st_size
                        if size % step:
                            report.add(
                                "error",
                                "invalid_point_file_size",
                                "{} size {} is not divisible by {}".format(path, size, step),
                            )
    except (OSError, csv.Error) as exc:
        report.add("error", "timeline_read_failed", str(exc))
        return report

    if not event_counts:
        report.add("error", "timeline_empty", "timeline has no events")
    if (root / "missing_files.txt").exists():
        report.add(
            "error",
            "missing_file_report",
            "missing_files.txt exists; conversion was incomplete",
        )

    primary = manifest.get("primary_lidar")
    if primary and primary not in sensors:
        report.add(
            "error",
            "primary_lidar_missing",
            "primary_lidar '{}' is not in sensors".format(primary),
        )
    declared_frames = manifest.get("primary_lidar_frames")
    if primary and declared_frames is not None and event_counts[primary] != declared_frames:
        report.add(
            "error",
            "primary_lidar_count",
            "manifest declares {} frames but timeline contains {}".format(
                declared_frames, event_counts[primary]
            ),
        )

    csv_counts, metadata_indices, schema_tables = {}, {}, {}
    csv_widths = {"ros_imu": 38, "xsens_imu": 8, "ros_navsatfix": 16, "mulran_gps": 13}
    for sensor, spec in sensors.items():
        if not isinstance(spec, dict):
            continue
        fmt = spec.get("format", "")
        if fmt in csv_widths:
            stamps = set()
            path = root / spec.get("out_file", "")
            try:
                with path.open(newline="") as handle:
                    for number, row in enumerate(csv.reader(handle), 1):
                        if not row or row[0] in ("timestamp", "timestamp_ns", "time"):
                            continue
                        try:
                            stamp = int(row[0])
                            if stamp < 0 or len(row) < csv_widths[fmt]:
                                raise ValueError("negative timestamp or incomplete row")
                            if fmt == "xsens_imu" and len(row) not in (8, 17):
                                raise ValueError("Xsens row must contain 8 or 17 columns")
                            if stamp in stamps:
                                report.add("error", "duplicate_csv_timestamp", "{}:{} timestamp {} is ambiguous".format(path, number, stamp))
                            stamps.add(stamp)
                            if "imu" in fmt and not all(math.isfinite(float(v)) for v in row[1:]):
                                raise ValueError("non-finite IMU measurement")
                        except (ValueError, TypeError) as exc:
                            report.add("error", "invalid_csv_row", "{}:{} {}".format(path, number, exc))
                missing = set(sensor_stamps.get(sensor, ())) - stamps
                if missing:
                    report.add("error", "csv_timeline_mismatch", "{} has {} timeline timestamps without CSV rows; first {}".format(sensor, len(missing), min(missing)))
                csv_counts[sensor] = len(stamps)
            except (OSError, csv.Error) as exc:
                report.add("error", "csv_read_failed", "{}: {}".format(path, exc))
        if spec.get("frame_metadata"):
            try:
                path = (root / spec["frame_metadata"]).resolve()
                if root not in path.parents:
                    continue  # Already diagnosed by the metadata path check.
                metadata_indices[sensor] = load_frame_metadata(path, sensor)
            except (OSError, ValueError, KeyError, csv.Error) as exc:
                report.add("error", "invalid_frame_metadata", "{}: {}".format(sensor, exc))
        if fmt == "native_ros_pointcloud2_payload":
            try:
                name = spec.get("schema_file") or ("tpt_extension.json" if manifest.get("dataset") == "tpt_bench" else "")
                path = (root / name).resolve()
                if not name or root not in path.parents:
                    raise ValueError("native PointCloud2 requires a local schema_file")
                schema_tables[sensor] = json.loads(path.read_text())["cloud_schemas"]
                for schema in schema_tables[sensor].values():
                    native_point_dtype(schema)
            except (OSError, ValueError, KeyError, TypeError) as exc:
                report.add("error", "invalid_point_schema", "{}: {}".format(sensor, exc))

    payload_checked, payload_bytes, checksum_checked = 0, 0, 0
    for sensor, stamp, relative, path in payload_events:
        spec = sensors[sensor]
        index = metadata_indices.get(sensor, {})
        meta = index.get((stamp, relative), index.get((stamp, ""), {}))
        try:
            schema = None
            if spec.get("format") == "native_ros_pointcloud2_payload":
                schema = schema_tables[sensor][meta["schema_id"]]
                if path.stat().st_size != schema["height"] * schema["row_step"]:
                    raise ValueError("payload size does not match PointCloud2 schema")
            if check_payloads:
                if schema is not None:
                    read_native_points(path, schema)
                else:
                    read_structured_points(path, spec["format"], stamp)
                payload_checked += 1
                payload_bytes += path.stat().st_size
                if meta.get("payload_sha256"):
                    digest = hashlib.sha256()
                    with path.open("rb") as handle:
                        for block in iter(lambda: handle.read(1024 * 1024), b""):
                            digest.update(block)
                    checksum_checked += 1
                    if digest.hexdigest() != meta["payload_sha256"]:
                        raise ValueError("recorded payload SHA-256 mismatch")
        except (OSError, ValueError, KeyError, TypeError) as exc:
            report.add("error", "invalid_payload", "{}: {}".format(path, exc))

    pose_files = set()
    pose_rows = 0
    for group in manifest.get("poses", {}).values():
        if not isinstance(group, dict):
            report.add("error", "invalid_poses", "pose groups must be mappings")
            continue
        for relative in group.values():
            path = Path(relative)
            if path.is_absolute():
                report.add(
                    "error",
                    "pose_path",
                    "pose path must be relative: {}".format(path),
                )
                continue
            path = (root / path).resolve()
            if path != root and root not in path.parents:
                report.add(
                    "error",
                    "pose_path",
                    "pose path escapes the sequence directory: {}".format(relative),
                )
                continue
            if path in pose_files:
                continue
            pose_files.add(path)
            if not path.is_file():
                report.add("error", "pose_missing", "pose file not found: {}".format(path))
            else:
                pose_rows += _validate_pose_file(path, report)

    report.stats = {
        "dataset": manifest.get("dataset", ""),
        "sequence": manifest.get("sequence", ""),
        "storage_mode": storage_mode,
        "events": sum(event_counts.values()),
        "event_counts": dict(sorted(event_counts.items())),
        "unique_files": len(unique_paths),
        "pose_files": len(pose_files),
        "pose_rows": pose_rows,
        "duration_ns": 0 if start_stamp is None else end_stamp - start_stamp,
        "csv_rows": csv_counts,
        "payloads_checked": payload_checked, "payload_bytes_checked": payload_bytes,
        "payload_checksums_checked": checksum_checked,
        "timestamp_summary": {
            sensor: {"count": len(stamps), "zero": stamps.count(0),
                     "duplicates": len(stamps) - len(set(stamps)),
                     "first_ns": min(stamps), "last_ns": max(stamps),
                     "max_gap_ns": max((b-a for a,b in zip(stamps, stamps[1:])), default=0)}
            for sensor, stamps in sensor_stamps.items() if stamps
        },
    }
    return report


def build_arg_parser():
    parser = argparse.ArgumentParser(description="Validate a converted dataset sequence.")
    parser.add_argument("sequence_dir")
    parser.add_argument("--check-payloads", action="store_true", help="Read every supported LiDAR payload and verify recorded checksums.")
    parser.add_argument("--json", action="store_true", help="Print a machine-readable report.")
    return parser


def main(argv=None):
    args = build_arg_parser().parse_args(argv)
    report = validate_dataset(args.sequence_dir, check_payloads=args.check_payloads)
    if args.json:
        print(json.dumps(report.to_dict(), indent=2, sort_keys=True))
    else:
        status = "OK" if report.ok else "FAILED"
        print("validation {}: {}".format(status, report.path))
        print(
            "events: {} | unique files: {} | errors: {} | warnings: {}".format(
                report.stats.get("events", 0),
                report.stats.get("unique_files", 0),
                len(report.errors),
                len(report.warnings),
            )
        )
        for issue in report.issues:
            print("{} [{}] {}".format(issue.level.upper(), issue.code, issue.message))
    return 0 if report.ok else 2


if __name__ == "__main__":
    raise SystemExit(main())
