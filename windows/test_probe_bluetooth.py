"""probe_bluetooth 的离线回归：缓存清理与文件损坏都不能让探针崩掉。

不需要硬件：只测不碰串口的部分。
    python windows/test_probe_bluetooth.py
"""
from __future__ import annotations

import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))

import probe_bluetooth  # noqa: E402


class ClearCacheTest(unittest.TestCase):
    def setUp(self):
        self.folder = TemporaryDirectory()
        self.path = Path(self.folder.name) / "caps.json"
        self.previous = probe_bluetooth.CAPS_CACHE_PATH
        probe_bluetooth.CAPS_CACHE_PATH = self.path

    def tearDown(self):
        probe_bluetooth.CAPS_CACHE_PATH = self.previous
        self.folder.cleanup()

    def test_removes_only_the_requested_port(self):
        self.path.write_text(json.dumps({
            "COM6": {"saved_at": 1.0, "lines": ["CAPS MOTORS=ABCD"]},
            "COM7": {"saved_at": 1.0, "lines": ["CAPS MOTORS=ABCD"]}}), encoding="utf-8")
        self.assertTrue(probe_bluetooth.clear_cache("com6"))
        entries = json.loads(self.path.read_text(encoding="utf-8"))
        self.assertNotIn("COM6", entries)
        self.assertIn("COM7", entries)

    def test_a_missing_file_is_not_an_error(self):
        self.assertFalse(probe_bluetooth.clear_cache("COM6"))

    def test_a_corrupt_file_is_not_an_error(self):
        self.path.write_text("{not json", encoding="utf-8")
        self.assertFalse(probe_bluetooth.clear_cache("COM6"))

    def test_an_unknown_port_leaves_the_file_untouched(self):
        original = json.dumps({"COM7": {"saved_at": 1.0, "lines": ["CAPS MOTORS=ABCD"]}})
        self.path.write_text(original, encoding="utf-8")
        self.assertFalse(probe_bluetooth.clear_cache("COM6"))
        self.assertEqual(self.path.read_text(encoding="utf-8"), original)


if __name__ == "__main__":
    unittest.main(verbosity=2)
