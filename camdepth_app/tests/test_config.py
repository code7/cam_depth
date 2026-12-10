# -*- coding: utf-8 -*-
"""配置加密与“未授权不解锁”测试。"""

import os
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

import cam_config as cfgmod


class ConfigLockTest(unittest.TestCase):
    def test_fail_closed(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "cam_config.enc")
            store = cfgmod.ConfigStore(path, authorized=("cam1",))
            store.load()
            cfg = store.camera("cam1")
            cfg["filter"]["min_mm"] = 123.0
            store.mark_dirty()
            self.assertTrue(store.save())

            locked = cfgmod.ConfigStore(path, authorized=())
            self.assertTrue(locked.load())
            report = locked.unlock(["cam1", "cam2"])
            self.assertEqual(report["unlocked"], [])
            self.assertIn("cam1", report["rejected"])

            ok = cfgmod.ConfigStore(path, authorized=("cam1",))
            ok.load()
            report = ok.unlock(["cam1"])
            self.assertEqual(report["unlocked"], ["cam1"])
            self.assertEqual(ok.camera("cam1")["filter"]["min_mm"], 123.0)

    def test_corrupt_file_reports_failure(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "cam_config.enc")
            with open(path, "wb") as f:
                f.write(b"not a config file")
            store = cfgmod.ConfigStore(path, authorized=("cam1",))
            self.assertFalse(store.load())
            self.assertTrue(store.warnings)

    def test_plaintext_not_visible(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "cam_config.enc")
            store = cfgmod.ConfigStore(path, authorized=("cam1",))
            store.load()
            store.camera("cam1")["filter"]["min_mm"] = 777.0
            store.mark_dirty()
            store.save()
            with open(path, "rb") as f:
                raw = f.read()
            self.assertNotIn(b"777", raw)
            self.assertNotIn(b"min_mm", raw)


if __name__ == "__main__":
    unittest.main()
