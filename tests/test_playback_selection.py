import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from dataloader.playback_selection import (
    PlaybackInput,
    build_ros2_bag_play_command,
    choose_playback_folder,
    discover_playback_inputs,
)


class PlaybackSelectionTest(unittest.TestCase):
    def test_detects_converted_sequence(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            sequence = Path(temporary_directory) / "converted" / "ros2_mcap" / "test"
            sequence.mkdir(parents=True)
            (sequence / "manifest.yaml").write_text("dataset: ros2_mcap\n")

            self.assertEqual(
                discover_playback_inputs(sequence),
                [PlaybackInput("converted", sequence.resolve())],
            )

    def test_detects_ros2_bag(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            bag = Path(temporary_directory) / "example_bag"
            bag.mkdir()
            (bag / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")

            self.assertEqual(
                discover_playback_inputs(bag),
                [PlaybackInput("ros2_bag", bag.resolve())],
            )

    def test_discovers_multiple_inputs_below_selected_parent(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            converted = root / "converted" / "sequence_a"
            raw = root / "raw" / "day" / "sequence_b"
            converted.mkdir(parents=True)
            raw.mkdir(parents=True)
            (converted / "manifest.yaml").touch()
            (raw / "metadata.yaml").touch()
            nested_payload = converted / "sensors" / "metadata.yaml"
            nested_payload.parent.mkdir()
            nested_payload.touch()

            self.assertEqual(
                discover_playback_inputs(root),
                [
                    PlaybackInput("converted", converted.resolve()),
                    PlaybackInput("ros2_bag", raw.resolve()),
                ],
            )

    def test_rejects_ambiguous_direct_folder(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            (root / "manifest.yaml").touch()
            (root / "metadata.yaml").touch()
            with self.assertRaisesRegex(ValueError, "both"):
                discover_playback_inputs(root)

    def test_environment_path_avoids_gui(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            with patch.dict(
                os.environ,
                {"DATALOADER_PLAYBACK_PATH": temporary_directory},
            ):
                self.assertEqual(
                    choose_playback_folder(),
                    Path(temporary_directory),
                )

    def test_builds_ros2_bag_play_command(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            bag = Path(temporary_directory) / "bag with spaces"
            bag.mkdir()
            (bag / "metadata.yaml").touch()
            self.assertEqual(
                build_ros2_bag_play_command(
                    bag,
                    play_rate=0.5,
                    loop=True,
                    start_paused=True,
                ),
                [
                    "ros2",
                    "bag",
                    "play",
                    str(bag.resolve()),
                    "--rate",
                    "0.5",
                    "--loop",
                    "--start-paused",
                ],
            )

    def test_ros2_bag_command_rejects_missing_metadata_and_bad_rate(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            bag = Path(temporary_directory)
            with self.assertRaises(FileNotFoundError):
                build_ros2_bag_play_command(bag)
            (bag / "metadata.yaml").touch()
            with self.assertRaisesRegex(ValueError, "greater than zero"):
                build_ros2_bag_play_command(bag, play_rate=0)


if __name__ == "__main__":
    unittest.main()
