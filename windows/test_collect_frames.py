"""Offline checks for frame capture helpers: numbering and saving."""
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from collect_red_frames import next_frame_index, save_frame


def scene():
    image = np.zeros((240, 320, 3), np.uint8)
    image[:] = (240, 60, 0)          # blue floor (BGR)
    image[100:122, 150:172] = (0, 0, 220)   # a 22 px red block
    return image


class NumberingTest(unittest.TestCase):
    def test_empty_folder_starts_at_zero(self):
        with tempfile.TemporaryDirectory() as folder:
            self.assertEqual(next_frame_index(Path(folder)), 0)

    def test_existing_frames_are_not_overwritten(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            for index in (0, 1, 7):
                (root / f"frame_{index:05d}.jpg").write_bytes(b"x")
            self.assertEqual(next_frame_index(root), 8)

    def test_save_frame_continues_the_sequence(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            rows = []
            name = save_frame(scene(), root, rows, start_index=8)
            self.assertEqual(name, "frame_00008.jpg")
            self.assertTrue((root / name).exists())
            self.assertEqual(rows[0]["file"], "frame_00008.jpg")


if __name__ == "__main__":
    unittest.main()
