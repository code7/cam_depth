# -*- coding: utf-8 -*-
"""机器码读取：开发用 Serial 覆盖只能在源码运行模式下生效。"""

import os
import sys
import unittest
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from common import machine_code


class PiSerialOverrideTest(unittest.TestCase):
    def test_override_only_in_source_mode(self):
        fake = "feedfacecafebeef"
        with mock.patch.dict(os.environ, {"CAM_DEPTH_PI_SERIAL": fake}):
            with mock.patch("common.machine_code.paths.is_compiled",
                            return_value=False):
                self.assertEqual(machine_code.pi_serial(), fake)
            with mock.patch("common.machine_code.paths.is_compiled",
                            return_value=True):
                self.assertNotEqual(machine_code.pi_serial(), fake)


if __name__ == "__main__":
    unittest.main()
