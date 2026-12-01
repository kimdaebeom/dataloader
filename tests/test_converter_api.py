import csv
import io
import struct
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest import mock

import yaml
from mcap.writer import CompressionType, Writer

from dataloader import available_datasets, convert_dataset
from dataloader.converter import main as converter_main
from dataloader.converters import get_converter


class ConverterApiTest(unittest.TestCase):
    def test_available_datasets(self):
        self.assertEqual(
            available_datasets(),
            ("helipr", "mulran", "ros2_mcap", "semantic_kitti"),
        )

    def test_convert_ros2_mcap_with_custom_topic_names(self):
        class CdrWriter:
            def __init__(self):
                self.data = bytearray(b"\x00\x01\x00\x00")

            def align(self, size):
                relative = len(self.data) - 4
                self.data.extend(b"\x00" * ((-relative) % size))

            def pack(self, code, value, alignment=None):
                self.align(alignment or struct.calcsize(code))
                self.data.extend(struct.pack("<" + code, value))

            def values(self, code, values, alignment=None):
                self.align(alignment or struct.calcsize(code))
                self.data.extend(struct.pack("<{}{}".format(len(values), code), *values))

            def string(self, value):
                encoded = value.encode() + b"\x00"
                self.pack("I", len(encoded), 4)
                self.data.extend(encoded)

            def header(self, stamp, frame_id):
                self.pack("i", stamp // 1_000_000_000, 4)
                self.pack("I", stamp % 1_000_000_000, 4)
                self.string(frame_id)

        def imu_payload(stamp):
            writer = CdrWriter()
            writer.header(stamp, "livox_frame")
            writer.values("d", (0.0, 0.0, 0.0, 1.0), 8)
            writer.values("d", (0.0,) * 9, 8)
            writer.values("d", (1.0, 2.0, 3.0), 8)
            writer.values("d", (0.0,) * 9, 8)
            writer.values("d", (4.0, 5.0, 6.0), 8)
            writer.values("d", (0.0,) * 9, 8)
            return bytes(writer.data)

        def gps_payload(stamp):
            writer = CdrWriter()
            writer.header(stamp, "gps")
            writer.pack("b", 2, 1)
            writer.pack("H", 1, 2)
            writer.pack("d", 36.0, 8)
            writer.pack("d", 127.0, 8)
            writer.pack("d", 42.0, 8)
            writer.values("d", (0.1,) * 9, 8)
            writer.pack("B", 1, 1)
            return bytes(writer.data)

        def lidar_payload(stamp):
            writer = CdrWriter()
            writer.header(stamp - 123, "livox_frame")
            writer.pack("Q", stamp, 8)
            writer.pack("I", 2, 4)
            writer.pack("B", 192, 1)
            writer.values("B", (0, 0, 0), 1)
            writer.pack("I", 2, 4)
            for index, values in enumerate(
                (
                    (0, 1.0, 2.0, 3.0, 4, 5, 6),
                    (100, 7.0, 8.0, 9.0, 10, 11, 12),
                )
            ):
                if index:
                    writer.align(4)
                offset_time, x, y, z, reflectivity, tag, line = values
                writer.pack("I", offset_time, 4)
                writer.pack("f", x, 4)
                writer.pack("f", y, 4)
                writer.pack("f", z, 4)
                writer.pack("B", reflectivity, 1)
                writer.pack("B", tag, 1)
                writer.pack("B", line, 1)
            return bytes(writer.data)

        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            source = root / "raw" / "test_bag"
            source.mkdir(parents=True)
            bag_path = source / "test.mcap"
            stamp = 1_800_000_000_123_456_789
            with bag_path.open("wb") as handle:
                writer = Writer(handle, compression=CompressionType.NONE)
                writer.start(profile="ros2")
                messages = (
                    (
                        "/sensors/lidar",
                        "livox_ros_driver2/msg/CustomMsg",
                        lidar_payload(stamp),
                    ),
                    ("/sensors/imu", "sensor_msgs/msg/Imu", imu_payload(stamp + 1)),
                    (
                        "/sensors/gnss/fix",
                        "sensor_msgs/msg/NavSatFix",
                        gps_payload(stamp + 2),
                    ),
                )
                for index, (topic, schema_name, payload) in enumerate(messages):
                    schema_id = writer.register_schema(schema_name, "ros2msg", b"test")
                    channel_id = writer.register_channel(topic, "cdr", schema_id)
                    writer.add_message(
                        channel_id,
                        log_time=stamp + index,
                        publish_time=stamp + index,
                        data=payload,
                    )
                writer.finish()
            metadata = {
                "rosbag2_bagfile_information": {
                    "storage_identifier": "mcap",
                    "message_count": 3,
                    "relative_file_paths": ["test.mcap"],
                    "topics_with_message_count": [
                        {
                            "topic_metadata": {"name": topic, "type": schema_name},
                            "message_count": 1,
                        }
                        for topic, schema_name, _ in messages
                    ],
                }
            }
            (source / "metadata.yaml").write_text(yaml.safe_dump(metadata))

            result = convert_dataset("ros2_mcap", source, root / "converted")
            self.assertTrue(result["ok"])
            self.assertEqual(result["events"], 3)
            self.assertEqual(result["sensor_event_counts"], {"livox": 1, "imu": 1, "gps": 1})
            dataset = __import__("dataloader").Dataset(result["sequence_dir"])
            points = dataset.lidar().structured()
            manifest = yaml.safe_load(result["manifest_path"].read_text())
            frame_metadata = result["sequence_dir"] / manifest["sensors"]["livox"]["frame_metadata"]
            with frame_metadata.open() as handle:
                records = list(csv.DictReader(handle))
            record = next(row for row in records if row["sensor"] == "livox")
            self.assertEqual(record["header_timestamp_ns"], str(stamp - 123))
            self.assertEqual(record["timebase_ns"], str(stamp))
            self.assertEqual(record["lidar_id"], "192")
            self.assertEqual(len(records), 3)
            self.assertEqual(manifest["sensors"]["imu"]["frame_metadata"], manifest["sensors"]["livox"]["frame_metadata"])
            self.assertEqual(len(points), 2)
            self.assertEqual(tuple(points.dtype.names), ("x", "y", "z", "reflectivity", "tag", "line", "offset_time"))
            self.assertEqual(int(points[1]["offset_time"]), 100)
            self.assertAlmostEqual(float(points[1]["x"]), 7.0)

    def test_convert_minimal_mulran_sequence(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            source = root / "raw" / "DCC01"
            output = root / "converted"
            (source / "sensor_data" / "Ouster").mkdir(parents=True)

            stamp = 1_500_000_000_000_000_000
            (source / "sensor_data" / "Ouster" / f"{stamp}.bin").write_bytes(b"lidar")
            with (source / "sensor_data" / "data_stamp.csv").open("w", newline="") as handle:
                writer = csv.writer(handle)
                writer.writerow([stamp, "ouster"])

            result = convert_dataset(
                dataset="mulran",
                source=source,
                output_root=output,
            )

            self.assertEqual(result["events"], 1)
            self.assertTrue(result["ok"])
            self.assertEqual(result["primary_lidar_frames"], 1)
            self.assertEqual(result["sensors"], ["ouster"])
            self.assertTrue(result["manifest_path"].is_file())

            manifest = yaml.safe_load(result["manifest_path"].read_text())
            self.assertEqual(manifest["dataset"], "mulran")
            self.assertEqual(manifest["sequence"], "DCC01")
            converted_lidar = result["sequence_dir"] / "sensors" / "lidar" / "ouster" / f"{stamp}.bin"
            self.assertEqual(converted_lidar.read_bytes(), b"lidar")

    def test_invalid_link_mode_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "unknown link_mode"):
            convert_dataset(
                dataset="mulran",
                source="/unused",
                output_root="/unused",
                link_mode="invalid",
            )

    def test_sequence_must_not_escape_output_root(self):
        with self.assertRaisesRegex(ValueError, "one non-empty path component"):
            convert_dataset(
                dataset="mulran",
                source="/unused",
                output_root="/unused",
                sequence="../outside",
            )

    def test_source_and_output_must_not_overlap(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            source = root / "mulran" / "sequence"
            (source / "sensor_data").mkdir(parents=True)
            with self.assertRaisesRegex(ValueError, "must not overlap"):
                convert_dataset(
                    dataset="mulran",
                    source=source,
                    output_root=root,
                    sequence="sequence",
                    overwrite=True,
                )

    def test_empty_timeline_is_rejected_without_partial_output(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            source = root / "raw" / "EMPTY"
            (source / "sensor_data").mkdir(parents=True)
            (source / "sensor_data" / "data_stamp.csv").write_text("")
            with self.assertRaisesRegex(ValueError, "no supported events"):
                convert_dataset("mulran", source, root / "converted")
            self.assertFalse((root / "converted" / "mulran" / "EMPTY").exists())

    def test_missing_primary_lidar_marks_conversion_incomplete(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            source = root / "raw" / "MISSING"
            (source / "sensor_data" / "Ouster").mkdir(parents=True)
            stamp = 1_500_000_000_000_000_000
            (source / "sensor_data" / "data_stamp.csv").write_text(
                "{},ouster\n".format(stamp)
            )
            result = convert_dataset("mulran", source, root / "converted")
            self.assertFalse(result["ok"])
            self.assertEqual(result["primary_lidar_frames"], 0)
            self.assertEqual(len(result["missing_files"]), 1)

            cli_output = io.StringIO()
            with redirect_stdout(cli_output):
                exit_code = converter_main(
                    [
                        "--dataset",
                        "mulran",
                        "--source",
                        str(source),
                        "--output",
                        str(root / "cli-converted"),
                    ]
                )
            self.assertEqual(exit_code, 2)
            self.assertIn("status               : INCOMPLETE", cli_output.getvalue())

    def test_failed_overwrite_preserves_existing_output(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            source = root / "raw" / "DCC01"
            (source / "sensor_data" / "Ouster").mkdir(parents=True)
            stamp = 1_500_000_000_000_000_000
            (source / "sensor_data" / "Ouster" / "{}.bin".format(stamp)).write_bytes(
                b"original"
            )
            (source / "sensor_data" / "data_stamp.csv").write_text(
                "{},ouster\n".format(stamp)
            )
            converted = convert_dataset("mulran", source, root / "converted")
            manifest_before = converted["manifest_path"].read_bytes()

            adapter = get_converter("mulran")
            with mock.patch.object(
                adapter, "convert_poses", side_effect=RuntimeError("pose failure")
            ):
                with self.assertRaisesRegex(RuntimeError, "pose failure"):
                    convert_dataset(
                        "mulran", source, root / "converted", overwrite=True
                    )

            self.assertEqual(converted["manifest_path"].read_bytes(), manifest_before)
            self.assertFalse(
                any(converted["sequence_dir"].parent.glob(".DCC01.convert-*"))
            )

    def test_semantic_kitti_adapter_converts_timeline_and_pose(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            source = root / "raw" / "00"
            (source / "pcd").mkdir(parents=True)
            (source / "pcd" / "000000.bin").write_bytes(
                struct.pack("<ffff", 1.0, 2.0, 3.0, 4.0)
            )
            (source / "odom_tum.txt").write_text(
                "1000000000 0 0 0 0 0 0 1\n"
            )

            result = convert_dataset("semantic_kitti", source, root / "converted")
            manifest = yaml.safe_load(result["manifest_path"].read_text())
            self.assertEqual(result["events"], 1)
            self.assertEqual(manifest["poses"]["gt"]["velodyne"], "poses/gt.txt")

    def test_helipr_adapter_converts_sensor_specific_pose(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            source = root / "raw" / "DCC01"
            (source / "LiDAR" / "Ouster").mkdir(parents=True)
            (source / "LiDAR_GT").mkdir()
            stamp = 1_700_000_000_000_000_000
            (source / "LiDAR" / "Ouster" / "{}.bin".format(stamp)).write_bytes(
                struct.pack("<ffffIHHH", 1.0, 2.0, 3.0, 4.0, 5, 6, 7, 8)
            )
            (source / "stamp.csv").write_text("{},ouster\n".format(stamp))
            (source / "LiDAR_GT" / "Ouster_gt.txt").write_text(
                "{} 0 0 0 0 0 0 1\n".format(stamp)
            )

            result = convert_dataset("helipr", source, root / "converted")
            manifest = yaml.safe_load(result["manifest_path"].read_text())
            self.assertEqual(result["events"], 1)
            self.assertEqual(
                manifest["poses"]["gt"]["ouster"],
                "poses/gt_ouster.txt",
            )


if __name__ == "__main__":
    unittest.main()
