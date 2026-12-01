"""ROS-independent recorded frame metadata."""

import csv


def _frame_metadata_rows(path, sensor):
    """Read named metadata or the original four-column Livox format."""
    with path.open(newline="") as handle:
        first = next(csv.reader(handle), [])
        handle.seek(0)
        if {"timestamp_ns", "relative_path", "payload_path"}.intersection(first):
            rows = csv.DictReader(handle)
        else:
            rows = (dict(zip(("timestamp_ns", "lidar_id", "point_count", "frame_id"), row))
                    for row in csv.reader(handle) if row)
        for row in rows:
            if not row.get("sensor") or row["sensor"] == sensor:
                yield row


def _payload_path(row):
    return row.get("payload_path") or row.get("relative_path") or ""


def load_frame_metadata(path, sensor):
    """Index metadata by sensor, event timestamp and payload path.

    Header timestamps and sensor timebases remain separate recorded fields.
    """
    result = {}
    for row in _frame_metadata_rows(path, sensor):
        key = (int(row["timestamp_ns"]), _payload_path(row))
        if key in result:
            raise ValueError("duplicate frame metadata for {}: {}".format(sensor, key))
        result[key] = row
    return result


def load_pointcloud_metadata(path, sensor):
    """Index native clouds by payload, including older tables without event time."""
    result = {}
    for row in _frame_metadata_rows(path, sensor):
        key = _payload_path(row)
        if not key or key in result:
            raise ValueError("missing or duplicate PointCloud2 metadata path: " + key)
        result[key] = row
    return result
