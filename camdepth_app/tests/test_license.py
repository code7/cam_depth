# -*- coding: utf-8 -*-
"""License 签名、绑定、热失效测试。"""

import base64
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from common.license import LicenseManager, canonical_bytes

KEY = Path.home() / ".camdepth" / "keys" / "license_private.pem"

try:
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import padding
except ImportError:
    hashes = serialization = padding = None


@unittest.skipUnless(KEY.exists() and serialization is not None,
                     "需要 tools/make_keys.py 生成的私钥")
class LicenseTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.key = serialization.load_pem_private_key(
            KEY.read_bytes(), password=None)

    def sign(self, payload):
        doc = dict(payload)
        doc["sig"] = base64.b64encode(
            self.key.sign(canonical_bytes(payload),
                          padding.PKCS1v15(), hashes.SHA256())
        ).decode("ascii")
        return doc

    def write(self, path, doc):
        Path(path).write_text(json.dumps(doc), encoding="utf-8")

    def test_valid_and_bind(self):
        payload = {"v": 1, "pi": "*", "cameras": ["cam1", "cam2"],
                   "unit": "T", "issued": "2026-01-01",
                   "features": ["measure"]}
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "license.lic")
            self.write(path, self.sign(payload))
            lic = LicenseManager(path, pi="1000")
            self.assertFalse(lic.valid)          # 还没扫描到相机
            lic.bind_cameras(["CAM1", "CAM2"])
            self.assertTrue(lic.valid)
            lic.require()                        # 不抛异常

    def test_wrong_pi(self):
        payload = {"v": 1, "pi": "1000", "cameras": ["cam1"],
                   "unit": "T", "features": ["measure"]}
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "license.lic")
            self.write(path, self.sign(payload))
            lic = LicenseManager(path, pi="9999")
            lic.bind_cameras(["cam1"])
            self.assertFalse(lic.valid)
            with self.assertRaises(Exception):
                lic.require()

    def test_wrong_camera(self):
        payload = {"v": 1, "pi": "1000", "cameras": ["cam1"],
                   "unit": "T", "features": ["measure"]}
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "license.lic")
            self.write(path, self.sign(payload))
            lic = LicenseManager(path, pi="1000")
            lic.bind_cameras(["cam2"])
            self.assertFalse(lic.valid)

    def test_tamper(self):
        payload = {"v": 1, "pi": "1000", "cameras": ["cam1"],
                   "unit": "T", "features": ["measure"]}
        doc = self.sign(payload)
        doc["unit"] = "HACKED"
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "license.lic")
            self.write(path, doc)
            lic = LicenseManager(path, pi="1000")
            lic.bind_cameras(["cam1"])
            self.assertFalse(lic.state["signature_ok"])
            self.assertFalse(lic.valid)

    def test_delete_blocks_next_call(self):
        payload = {"v": 1, "pi": "1000", "cameras": ["cam1"],
                   "unit": "T", "features": ["measure"]}
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "license.lic")
            self.write(path, self.sign(payload))
            lic = LicenseManager(path, pi="1000")
            lic.bind_cameras(["cam1"])
            lic.require()
            os.remove(path)
            with self.assertRaises(Exception):
                lic.require()


if __name__ == "__main__":
    unittest.main()
