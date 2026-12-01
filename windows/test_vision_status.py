"""Window title and wait-reason text stay readable on the Windows console."""

import unittest
from unittest import mock

import vision_status


class TitleTest(unittest.TestCase):
    def setUp(self):
        vision_status._HANDLES.clear()

    def test_uses_the_wide_api_when_the_hwnd_is_known(self):
        with mock.patch.object(vision_status, "_native_handle", return_value=4242), \
                mock.patch.object(vision_status, "_set_native_title") as native, \
                mock.patch("cv2.setWindowTitle") as fallback:
            vision_status.show_status_title("Sweep Robot", "清扫机器人 | 规划失败")
        native.assert_called_once_with(4242, "清扫机器人 | 规划失败")
        fallback.assert_not_called()

    def test_falls_back_to_opencv_without_a_handle(self):
        with mock.patch.object(vision_status, "_native_handle", return_value=None), \
                mock.patch.object(vision_status, "_set_native_title") as native, \
                mock.patch("cv2.setWindowTitle") as fallback:
            vision_status.show_status_title("Sweep Robot", "清扫机器人")
        native.assert_not_called()
        fallback.assert_called_once_with("Sweep Robot", "清扫机器人")

    def test_native_failure_falls_back_and_drops_the_stale_handle(self):
        vision_status._HANDLES["Sweep Robot"] = 4242
        with mock.patch.object(vision_status, "_native_handle", return_value=4242), \
                mock.patch.object(vision_status, "_set_native_title", side_effect=OSError), \
                mock.patch("cv2.setWindowTitle") as fallback:
            vision_status.show_status_title("Sweep Robot", "清扫机器人")
        fallback.assert_called_once_with("Sweep Robot", "清扫机器人")
        self.assertNotIn("Sweep Robot", vision_status._HANDLES)

    def test_no_handle_outside_windows(self):
        with mock.patch.object(vision_status.sys, "platform", "linux"):
            self.assertIsNone(vision_status._native_handle("Sweep Robot"))

    def test_unknown_wait_label_passes_through(self):
        self.assertEqual(vision_status.vision_wait_reason("something else"),
                         "something else")


if __name__ == "__main__":
    unittest.main()
