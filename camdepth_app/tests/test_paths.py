# -*- coding: utf-8 -*-
"""运行目录解析测试。"""

import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from common import paths


class BundleRootTest(unittest.TestCase):
    def test_source_mode_returns_repo_root(self):
        self.assertEqual(paths.bundle_root(compiled=False), ROOT)

    def test_compiled_mode_uses_executable_dir(self):
        exe = os.path.join(ROOT, "dist-backend", "main.dist",
                           "camdepth-backend")
        self.assertEqual(
            paths.bundle_root(compiled=True, argv0=exe),
            os.path.dirname(exe))

    def test_compiled_mode_without_argv0_falls_back(self):
        # 至少要返回一个绝对目录，且不抛异常。
        result = paths.bundle_root(compiled=True, argv0="")
        self.assertTrue(os.path.isabs(result))

    def test_cython_extension_detected_as_compiled(self):
        so = "/opt/camdepth/backend/common/paths.cpython-313-aarch64-linux-gnu.so"
        pyd = r"C:\camdepth\backend\common\paths.cp313-win_amd64.pyd"
        self.assertTrue(paths.is_compiled(module_file=so))
        self.assertTrue(paths.is_compiled(module_file=pyd))
        self.assertFalse(
            paths.is_compiled(module_file=os.path.join(ROOT, "common", "paths.py")))
        # 源码运行时默认就是源码模式
        self.assertFalse(paths.is_compiled())


if __name__ == "__main__":
    unittest.main()
