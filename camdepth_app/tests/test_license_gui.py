# -*- coding: utf-8 -*-
"""授权签发工具（GUI 背后的逻辑）测试。"""

import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)
TOOLS = os.path.join(ROOT, "tools")
if TOOLS not in sys.path:
    sys.path.insert(0, TOOLS)

from common.license import LicenseManager
import license_gui

KEY = Path.home() / ".camdepth" / "keys" / "license_private.pem"


class ParseTest(unittest.TestCase):
    def test_parse_cameras(self):
        got = license_gui.parse_cameras("SIM0001\nsim0002, SIM0001；X1\r\n")
        self.assertEqual(got, ["sim0001", "sim0002", "x1"])

    def test_build_payload(self):
        payload = license_gui.build_payload(
            "ABCD", ["SIM2", "sim1", "SIM1"], " U1 ", ["measure"])
        self.assertEqual(payload["pi"], "abcd")
        self.assertEqual(payload["cameras"], ["sim1", "sim2"])
        self.assertEqual(payload["unit"], "U1")
        self.assertEqual(payload["features"], ["measure"])
        self.assertNotIn("expires", payload)
        self.assertNotIn("issued", payload)


@unittest.skipUnless(KEY.exists(), "需要 tools/make_keys.py 生成的私钥")
class SignTest(unittest.TestCase):
    def test_sign_and_verify(self):
        payload = license_gui.build_payload(
            "10000000deadbeef", ["sim1", "sim2"], "T",
            ["measure", "modbus"])
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "license.lic"
            license_gui.sign_license(payload, KEY, out)
            self.assertTrue(out.exists())

            ok = license_gui.verify_license(
                out, "10000000deadbeef", ["SIM1", "SIM2"])
            self.assertTrue(ok["valid"], ok.get("reason"))

            wrong = license_gui.verify_license(
                out, "ffffffffffffffff", ["sim1", "sim2"])
            self.assertFalse(wrong["valid"])

            missing = license_gui.verify_license(
                out, "10000000deadbeef", ["sim1"])
            self.assertFalse(missing["valid"])

    def test_tamper_detected(self):
        payload = license_gui.build_payload(
            "1000", ["sim1"], "T", ["measure"])
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "license.lic"
            license_gui.sign_license(payload, KEY, out)
            doc = json.loads(out.read_text(encoding="utf-8"))
            doc["unit"] = "HACKED"
            out.write_text(json.dumps(doc), encoding="utf-8")

            lic = LicenseManager(out, pi="1000")
            lic.bind_cameras(["sim1"])
            self.assertFalse(lic.state["signature_ok"])
            self.assertFalse(lic.valid)


if __name__ == "__main__":
    unittest.main()
