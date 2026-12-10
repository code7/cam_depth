# -*- coding: utf-8 -*-
"""测量门禁测试：没有授权时算法入口必须直接拒绝。"""

import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from core.gate import LicenseError, MeasureGate


class _Deny:
    reason = "denied"

    def require(self):
        raise RuntimeError(self.reason)


class _Allow:
    def require(self):
        return None


class GateTest(unittest.TestCase):
    def test_deny(self):
        gate = MeasureGate(_Deny())
        for fn in (gate.require,
                   lambda: gate.plane_center((0, 0, 1000), (10, 10)),
                   lambda: gate.auto_roi_bbox(None)):
            with self.assertRaises(LicenseError):
                fn()

    def test_allow(self):
        gate = MeasureGate(_Allow())
        z = gate.plane_center((0.0, 0.0, 1000.0), (10, 10))
        self.assertAlmostEqual(z, 1000.0)
        self.assertEqual(gate.clamp_roi((0, 0, 10, 10), (20, 20)),
                         (0, 0, 10, 10))


if __name__ == "__main__":
    unittest.main()
