import unittest

from dataloader.playback_ui import _format_time


class PlaybackUiTest(unittest.TestCase):
    def test_formats_duration_without_sixty_second_rollover(self):
        self.assertEqual(_format_time(0), "00:00.0")
        self.assertEqual(_format_time(59.96), "01:00.0")
        self.assertEqual(_format_time(3661.24), "1:01:01.2")


if __name__ == "__main__":
    unittest.main()
