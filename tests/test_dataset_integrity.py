import csv
import hashlib
import json
import struct
import tempfile
import unittest
from pathlib import Path

import numpy as np
import yaml
from dataloader import Dataset, validate_dataset
from dataloader.lidar import read_native_points


class DatasetIntegrityTest(unittest.TestCase):
    def native_fixture(self, root):
        # Two organized rows, big-endian fields, vector field and row padding.
        schema = dict(height=2, width=1, point_step=20, row_step=24,
                      is_bigendian=True, is_dense=False,
                      fields=[dict(name="x", offset=0, datatype=7, count=1),
                              dict(name="normal", offset=4, datatype=7, count=3),
                              dict(name="ring", offset=16, datatype=4, count=1)])
        data = b"".join(struct.pack(">ffffH", x, 2, 3, 4, 9) + b"\0" * 6 for x in (1, 5))
        (root / "cloud.bin").write_bytes(data)
        (root / "schemas.json").write_text(json.dumps({"cloud_schemas": {"s": schema}}))
        stamp = 1790667708708566504
        with (root / "frames.csv").open("w", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(["timestamp_ns", "payload_path", "schema_id", "header_timestamp_ns", "timebase_ns", "frame_id", "payload_sha256"])
            writer.writerow([stamp, "cloud.bin", "s", stamp - 123, 0, "", hashlib.sha256(data).hexdigest()])
        (root / "timeline.csv").write_text("timestamp_ns,sensor,relative_path\n{},lidar,cloud.bin\n".format(stamp))
        manifest = dict(format_version=1, dataset="test", sequence="test", timeline="timeline.csv",
                        primary_lidar="lidar", primary_lidar_frames=1,
                        sensors={"lidar": dict(kind="pointcloud2", format="native_ros_pointcloud2_payload",
                                               schema_file="schemas.json", frame_metadata="frames.csv")})
        (root / "manifest.yaml").write_text(yaml.safe_dump(manifest))
        return stamp, schema

    def test_native_reader_preserves_layout_and_distinct_timestamps(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            stamp, schema = self.native_fixture(root)
            dataset = Dataset(root)
            frame = dataset.lidar()
            self.assertEqual((frame.timestamp_ns, frame.header_timestamp_ns, frame.timebase_ns), (stamp, stamp - 123, 0))
            self.assertEqual(frame.frame_id, "")
            points = frame.structured()
            np.testing.assert_array_equal(points["x"], [1, 5])
            np.testing.assert_array_equal(points["normal"], [[2, 3, 4], [2, 3, 4]])
            np.testing.assert_array_equal(points["ring"], [9, 9])
            self.assertEqual(frame.fields, ("x", "normal", "ring"))
            self.assertEqual(dataset.nearest("lidar", np.int64(stamp)).timestamp_ns, stamp)
            for invalid in (float(stamp), str(stamp), True):
                with self.assertRaises(TypeError):
                    dataset.nearest("lidar", invalid)
                with self.assertRaises(TypeError):
                    dataset.between("lidar", invalid, stamp)
            (root / "cloud.bin").write_bytes(b"short")
            with self.assertRaises(ValueError):
                read_native_points(root / "cloud.bin", schema)

    def test_deep_validation_detects_same_length_corruption(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self.native_fixture(root)
            report = validate_dataset(root, check_payloads=True)
            self.assertTrue(report.ok, report.issues)
            self.assertEqual(report.stats["payload_checksums_checked"], 1)
            data = bytearray((root / "cloud.bin").read_bytes())
            data[0] ^= 1
            (root / "cloud.bin").write_bytes(data)
            self.assertTrue(validate_dataset(root).ok)
            report = validate_dataset(root, check_payloads=True)
            self.assertFalse(report.ok)
            self.assertTrue(any("SHA-256 mismatch" in issue.message for issue in report.errors))

    def test_csv_validation_rejects_ambiguous_missing_and_nonfinite_rows(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "manifest.yaml").write_text(yaml.safe_dump(dict(format_version=1, dataset="test", sequence="test", timeline="timeline.csv", sensors={"imu": dict(kind="imu", format="xsens_imu", out_file="imu.csv")})))
            (root / "timeline.csv").write_text("timestamp_ns,sensor,relative_path\n1,imu,imu.csv\n2,imu,imu.csv\n")
            (root / "imu.csv").write_text("1,0,0,0,1,0,0,0\n2,0,0,0,1,0,0,0\n")
            self.assertTrue(validate_dataset(root).ok)
            cases = [("1,0,0,0,1,0,0,0\n1,0,0,0,1,0,0,0\n", "duplicate_csv_timestamp"),
                     ("1,0,0,0,1,0,0,0\n", "csv_timeline_mismatch"),
                     ("1,nan,0,0,1,0,0,0\n2,0,0,0,1,0,0,0\n", "invalid_csv_row"),
                     ("1,0,0,0,1,0,0,0,9\n2,0,0,0,1,0,0,0\n", "invalid_csv_row")]
            for rows, code in cases:
                (root / "imu.csv").write_text(rows)
                report = validate_dataset(root)
                self.assertTrue(any(issue.code == code for issue in report.errors), report.issues)


if __name__ == "__main__":
    unittest.main()
