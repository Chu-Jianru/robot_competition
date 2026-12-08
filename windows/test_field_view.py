"""Offline checks for unordered field calibration clicks."""

from itertools import permutations
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import cv2
import numpy as np

from field_view import FieldCalibration


class FieldCalibrationTest(unittest.TestCase):
    def setUp(self):
        self.corners = np.float32([[18, 27], [161, 14], [182, 125], [29, 143]])
        self.square = np.empty((120, 120, 3), np.uint8)
        self.square[:60] = (10, 230, 240)
        self.square[60:] = (230, 50, 30)

    def test_every_click_order_in_all_four_field_directions(self):
        for turns in range(4):
            expected = np.roll(self.corners, turns, axis=0)
            projection = FieldCalibration(expected, size=120)
            image = cv2.warpPerspective(self.square, np.linalg.inv(projection.homography()), (200, 160))
            for order in permutations(range(4)):
                with self.subTest(turns=turns, order=order):
                    calib = FieldCalibration.from_clicks(image, expected[list(order)], size=120)
                    np.testing.assert_array_equal(calib.corners, expected)
                    self.assertEqual(calib.source_size, (200, 160))
                    self.assertEqual(calib.size, 120)

    def test_rejects_repeated_corner_and_missing_blue_yellow_seam(self):
        image = np.zeros((160, 200, 3), np.uint8)
        with self.assertRaisesRegex(ValueError, "四边形"):
            FieldCalibration.from_clicks(image, self.corners[[0, 1, 2, 2]])
        with self.assertRaisesRegex(ValueError, "蓝黄分界线"):
            FieldCalibration.from_clicks(image, self.corners)

    def test_round_trip_preserves_measured_seam_off_geometric_centre(self):
        square = np.repeat(np.repeat(self.square, 3, axis=0), 3, axis=1)
        square[180:188] = square[179]
        projection = FieldCalibration(self.corners, size=360)
        image = cv2.warpPerspective(square, np.linalg.inv(projection.homography()), (200, 160))
        calib = FieldCalibration.from_clicks(image, self.corners, size=360)
        self.assertAlmostEqual(calib.seam_px, 187.5, delta=2)
        with TemporaryDirectory() as directory:
            path = Path(directory) / "field.json"
            calib.save(path)
            self.assertEqual(FieldCalibration.load(path).seam_px, calib.seam_px)
        old_data = calib.to_dict()
        del old_data["seam_px"]
        self.assertIsNone(FieldCalibration.from_dict(old_data).seam_px)


if __name__ == "__main__":
    unittest.main()
