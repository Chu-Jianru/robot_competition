"""Offline checks: run with Python after installing requirements."""
import io
from fractions import Fraction
import socket
import sys
from pathlib import Path
from subprocess import CompletedProcess, DEVNULL, TimeoutExpired
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import av
import cv2
import numpy as np

from usb_camera import (H264Decoder, LatestFrame, RetryingCamera, UsbCamera, annotate_detections,
                        inspect_image, prepare_image, save_snapshot)


def sample_stream():
    output = io.BytesIO()
    container = av.open(output, mode="w", format="h264")
    stream = container.add_stream("libx264", rate=30)
    stream.width, stream.height, stream.pix_fmt = 128, 96, "yuv420p"
    stream.options = {"preset": "ultrafast", "tune": "zerolatency", "bf": "0"}
    for index in range(18):
        image = np.zeros((96, 128, 3), np.uint8)
        image[:, :, 0] = index * 10
        frame = av.VideoFrame.from_ndarray(image, format="bgr24")
        frame.pts, frame.time_base = index, Fraction(1, 30)
        for packet in stream.encode(frame):
            container.mux(packet)
    for packet in stream.encode():
        container.mux(packet)
    container.close()
    return output.getvalue()


class CameraChecks(unittest.TestCase):
    def test_close_waits_for_camera_session_cleanup(self):
        cleaning = threading.Event()
        finish_cleanup = threading.Event()
        closed = threading.Event()

        class FakeCamera:
            def __init__(self):
                self.stop = threading.Event()
                self.error = None

            def start(self):
                self.stop.wait()

            def close(self):
                cleaning.set()
                finish_cleanup.wait()

        created = threading.Event()

        def factory(_):
            camera = FakeCamera()
            created.set()
            return camera

        camera = RetryingCamera(factory)
        camera.start()
        self.addCleanup(camera.close)
        self.addCleanup(finish_cleanup.set)
        self.assertTrue(created.wait(2.))

        def shutdown():
            camera.close()
            closed.set()

        caller = threading.Thread(target=shutdown)
        caller.start()
        try:
            self.assertTrue(cleaning.wait(2.))
            self.assertFalse(closed.wait(1.1))
        finally:
            finish_cleanup.set()
            caller.join(timeout=2.)
        self.assertTrue(closed.is_set())

    def test_adb_cleanup_has_no_pipes_and_attempts_both_commands_on_timeout(self):
        camera = UsbCamera('.', serial='PHONE')
        camera.port = 12345
        camera.remote_file = '/data/local/tmp/scrcpy-vision-test.jar'
        with patch('usb_camera.subprocess.run', side_effect=[
                TimeoutExpired(['adb'], 3), CompletedProcess([], 0)]) as run:
            camera.close()
        self.assertEqual([call.args[0][1:] for call in run.call_args_list], [
            ['-s', 'PHONE', 'forward', '--remove', 'tcp:12345'],
            ['-s', 'PHONE', 'shell', 'rm', '-f', camera.remote_file],
        ])
        for call in run.call_args_list:
            self.assertEqual(call.kwargs, dict(stdout=DEVNULL, stderr=DEVNULL, timeout=3))

    def test_adb_resources_and_lock_are_released_when_stopping_process_fails(self):
        camera = UsbCamera('.', serial='PHONE')
        camera.port = 12345
        camera.remote_file = '/data/local/tmp/scrcpy-vision-test.jar'
        camera.process = Mock()
        camera.process.wait.side_effect = TimeoutExpired(['adb'], 3)
        camera.process.terminate.side_effect = OSError("process ended during terminate")
        camera.reader = threading.Thread()
        camera.log_reader = threading.Thread()
        lease = camera._lease = Mock()
        with patch('usb_camera.subprocess.run', return_value=CompletedProcess([], 0)) as run:
            with self.assertRaisesRegex(OSError, "process ended"):
                camera.close()
        camera.process.terminate.assert_called_once()
        self.assertEqual(run.call_count, 2)
        lease.close.assert_called_once()
        self.assertIsNone(camera._lease)

    def test_retry_recovers_after_camera_close_raises(self):
        recovered = threading.Event()
        next_frame = object()
        sessions = []

        def factory(attempt):
            session = SimpleNamespace(stop=threading.Event(), error=None, close=Mock())
            sessions.append(session)
            if attempt == 0:
                def fail():
                    session.latest.put(object())
                    raise OSError("USB disconnected")
                session.start = fail
                session.close.side_effect = RuntimeError("cleanup failed")
            else:
                self.assertIsNone(camera.latest.get()[0])
                session.start = lambda: session.latest.put(next_frame)
            return session

        def report(message, **_):
            if "自动重连成功" in message:
                recovered.set()

        camera = RetryingCamera(factory, retry_s=.01)
        with (patch("usb_camera.print", side_effect=report) as output,
              patch("threading.excepthook") as uncaught):
            camera.start()
            try:
                self.assertTrue(recovered.wait(2.))
                self.assertEqual(camera.latest.get()[::2], (next_frame, 2))
                self.assertIsNone(camera.error)
            finally:
                camera.close()
        uncaught.assert_not_called()
        self.assertEqual(len(sessions), 2)
        for session in sessions:
            session.close.assert_called_once()
        self.assertTrue(any("cleanup failed" in call.args[0] for call in output.call_args_list))

    def test_retry_closes_previous_connection_and_keeps_frame_sequence(self):
        cameras = []
        recovery_reported = threading.Event()
        first_frame = object()
        next_frame = object()

        class FakeCamera:
            error = None
            closed = False

            def __init__(self):
                self.stop = threading.Event()

            def start(self):
                if len(cameras) == 1:
                    self.latest.put(first_frame)
                    self.error = "USB stream closed"
                else:
                    self.latest.put(next_frame)

            def close(self):
                self.closed = True

        def factory(_):
            if cameras:
                self.assertTrue(cameras[-1].closed)
            camera = FakeCamera()
            cameras.append(camera)
            return camera

        messages = []

        def report(message, **_):
            messages.append(message)
            if "自动重连成功" in message:
                recovery_reported.set()

        camera = RetryingCamera(factory, retry_s=.01)
        with patch("usb_camera.print", side_effect=report):
            camera.start()
            try:
                self.assertTrue(recovery_reported.wait(2.))
                frame, _, sequence = camera.latest.get()
                self.assertIs(frame, next_frame)
                self.assertEqual(sequence, 2)
            finally:
                camera.close()
        self.assertTrue(all(item.closed for item in cameras))
        self.assertEqual(len(messages), 2)
        self.assertIn("USB stream closed", messages[0])
        self.assertIn("正在自动重连", messages[0])

    def test_selects_physical_phone_when_an_emulator_is_running(self):
        camera = UsbCamera(".")

        def adb(*args, **kwargs):
            if args == ("devices",):
                return "List of devices attached\nemulator-5554\tdevice\nPHONE\tdevice\n"
            if args == ("shell", "getprop", "ro.build.version.sdk"):
                self.assertEqual(camera.serial, "PHONE")
                return "31"
            raise OSError("stop before uploading the server")

        # 用临时锁文件：真机上菜单 10 正在跑时 `log/.usb_camera.lock` 被占用，
        # 这个用例会误报「手机相机已由另一个项目窗口使用」。单元测试不该依赖
        # 外部进程有没有开着取图窗口。
        with tempfile.TemporaryDirectory() as folder:
            lock = Path(folder) / ".usb_camera.lock"
            with (patch.object(Path, "is_file", return_value=True),
                  patch("usb_camera.subprocess.run",
                        return_value=CompletedProcess([], 0, "scrcpy 5.0.1", "")),
                  patch.object(type(camera), "lock_path", return_value=lock),
                  patch.object(camera, "run_adb", side_effect=adb),
                  self.assertRaisesRegex(OSError, "stop before uploading")):
                camera.start()

    def test_fragmented_h264_and_latest_frame(self):
        slot = LatestFrame()
        decoder = H264Decoder(slot.put)
        data = sample_stream()
        # Splits cross NAL start codes, packet boundaries and frame boundaries.
        sizes = (1, 3, 17, 2, 509, 7)
        offset, index = 0, 0
        while offset < len(data):
            size = sizes[index % len(sizes)]
            decoder.feed(data[offset:offset + size])
            offset += size
            index += 1
        frame, received, sequence = slot.get()
        # The incremental parser may hold the final access unit until more data.
        self.assertGreaterEqual(sequence, 16)
        self.assertGreater(received, 0)
        self.assertEqual((frame.width, frame.height), (128, 96))
        self.assertGreater(frame.to_ndarray(format="bgr24")[:, :, 0].mean(), 120)

    def test_rotation_and_letterbox(self):
        image = np.zeros((20, 40, 3), np.uint8)
        image[:, :20] = (0, 0, 255)
        image[:, 20:] = (255, 0, 0)
        result = prepare_image(image, 90)
        self.assertEqual(result.shape, (480, 640, 3))
        self.assertTrue(np.all(result[:, :190] == 0))
        self.assertGreater(result[80, 320, 2], 240)
        self.assertGreater(result[400, 320, 0], 240)

    def test_usb_ready_byte_is_consumed(self):
        listener = socket.socket()
        listener.bind(("127.0.0.1", 0))
        listener.listen()
        def serve():
            conn, _ = listener.accept()
            with conn:
                conn.sendall(b"\x00\x00\x00\x00\x01\x67")
            listener.close()
        thread = threading.Thread(target=serve)
        thread.start()
        camera = UsbCamera(".")
        camera.port = listener.getsockname()[1]
        camera.process = type("Running", (), {"poll": lambda self: None})()
        conn = camera._connect_ready()
        with conn:
            self.assertEqual(conn.recv(5), b"\x00\x00\x00\x01\x67")
        thread.join(timeout=1)

    def test_field_outline_has_no_crossing_diagonals(self):
        image = np.full((480, 640, 3), 40, np.uint8)
        # This is the existing homography pairing order, not a perimeter order.
        result = {"homography": np.eye(3), "field_px": np.float32(
            [[80, 80], [80, 400], [560, 80], [560, 400]]),
            "block_px": [], "robot_px": None, "blocks": [], "own_count": 0,
            "red_enabled": True, "field_enabled": True, "red_candidate_boxes": []}
        annotated = annotate_detections(image, result)
        np.testing.assert_array_equal(annotated[240, 320], image[240, 320])
        np.testing.assert_array_equal(annotated[80, 320], [0, 255, 0])
        self.assertTrue(np.all(image == 40))

    def test_sparse_color_is_not_a_field_and_red_survives(self):
        image = np.full((480, 640, 3), 150, np.uint8)
        # Closing joins thin colored wires into an apparently large field.
        for x in range(180, 421, 12):
            cv2.line(image, (x, 100), (x, 240), (230, 64, 13), 2)
            cv2.line(image, (x, 241), (x, 380), (13, 204, 242), 2)
        cv2.rectangle(image, (480, 200), (510, 230), (13, 13, 242), -1)
        result = inspect_image(image, field_enabled=True)
        self.assertTrue(result["field_rejected"])
        self.assertIsNone(result["homography"])
        self.assertIsNone(result["robot"])
        self.assertEqual(result["blocks"], [])
        self.assertTrue(any(x <= 495 < x + w and y <= 215 < y + h
                            for x, y, w, h in result["red_candidate_boxes"]))

    def test_real_ground_still_passes_preview_validation(self):
        image = np.full((480, 640, 3), 150, np.uint8)
        image[80:240, 140:500] = (13, 204, 242)
        image[240:400, 140:500] = (230, 64, 13)
        cv2.rectangle(image, (300, 270), (308, 278), (13, 13, 242), -1)
        result = inspect_image(image, field_enabled=True)
        self.assertFalse(result["field_rejected"])
        self.assertIsNotNone(result["homography"])
        self.assertEqual(len(result["blocks"]), 1)
        self.assertEqual(result["own_count"], 1)

    def test_red_runs_without_importing_the_field_module(self):
        image = np.full((160, 240, 3), 150, np.uint8)
        cv2.rectangle(image, (80, 60), (110, 90), (0, 0, 240), -1)
        with patch.dict(sys.modules, {"field_vision": None}):
            result = inspect_image(image)
        self.assertEqual(len(result["red_detections"]), 1)
        self.assertFalse(result["field_enabled"])
        self.assertIsNone(result["homography"])
        self.assertEqual(result["blocks"], [])

    def test_field_switch_does_not_change_red_pixel_results(self):
        image = np.full((480, 640, 3), 150, np.uint8)
        image[80:240, 140:500] = (13, 204, 242)
        image[240:400, 140:500] = (230, 64, 13)
        cv2.rectangle(image, (300, 270), (308, 278), (13, 13, 242), -1)
        # Outside-field red must remain visible in independent pixel results.
        cv2.rectangle(image, (50, 120), (70, 140), (13, 13, 242), -1)
        red_only = inspect_image(image)
        both = inspect_image(image, field_enabled=True)
        field_only = inspect_image(image, red_enabled=False, field_enabled=True)
        self.assertEqual(red_only["red_candidate_boxes"], both["red_candidate_boxes"])
        self.assertEqual(len(red_only["red_detections"]), 2)
        self.assertEqual(len(both["blocks"]), 1)
        self.assertIsNotNone(field_only["homography"])
        self.assertEqual(field_only["red_detections"], [])
        self.assertEqual(field_only["blocks"], [])
        self.assertEqual(field_only["own_count"], -1)

    def test_snapshot_pair_preserves_pixels_and_unicode_path(self):
        original = np.full((80, 100, 3), 140, np.uint8)
        annotated = original.copy()
        cv2.rectangle(annotated, (10, 10), (30, 30), (0, 255, 0), 2)
        with tempfile.TemporaryDirectory() as folder:
            paths = save_snapshot(Path(folder) / "标注照片", original, annotated)
            self.assertTrue(paths[0].name.endswith("_raw.png"))
            self.assertTrue(paths[1].name.endswith("_annotated.png"))
            self.assertEqual(paths[0].name.removesuffix("_raw.png"),
                             paths[1].name.removesuffix("_annotated.png"))
            for path, expected in zip(paths, (original, annotated)):
                actual = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)
                np.testing.assert_array_equal(actual, expected)


if __name__ == "__main__":
    unittest.main()
