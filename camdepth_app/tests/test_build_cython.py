# -*- coding: utf-8 -*-
"""Cython 构建脚本的源码收集/模块发现逻辑测试（不触发真实编译）。"""

import importlib.util
import os
import tempfile
import unittest
from pathlib import Path

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _load_builder():
    path = os.path.join(ROOT, "deploy", "build_cython.py")
    spec = importlib.util.spec_from_file_location("build_cython", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class BuildCythonStageTest(unittest.TestCase):
    def test_stage_and_discover(self):
        builder = _load_builder()
        with tempfile.TemporaryDirectory() as tmp:
            stage = Path(tmp) / "src"
            stage.mkdir()
            builder._stage_sources(stage)
            mods = builder._discover_modules(stage)

            self.assertEqual(len(mods), 15)
            for expected in ("backend.main", "backend.camera", "backend.modbus",
                             "core.measure", "core.gate", "common.license",
                             "common.paths", "common.public_key",
                             "cam_config", "modbus_rtu"):
                self.assertIn(expected, mods)
            self.assertNotIn("common.__init__", mods)
            self.assertTrue((stage / "common" / "__init__.py").exists())
            self.assertEqual(list(stage.rglob("*.so")), [])
            self.assertEqual(list(stage.rglob("*.pyd")), [])


if __name__ == "__main__":
    unittest.main()
