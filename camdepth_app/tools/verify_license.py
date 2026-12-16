# -*- coding: utf-8 -*-
"""校验 license.lic（在厂商 PC 或设备上运行）。

用法::

    python tools/verify_license.py license.lic
    python tools/verify_license.py license.lic --pi 10000000abcdef01 \\
        --camera 207000187846 --camera 207000187862
"""

import argparse
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from common.license import LicenseManager


def main():
    parser = argparse.ArgumentParser(description="校验 license.lic")
    parser.add_argument("path")
    parser.add_argument("--pi", default=None, help="模拟设备 Pi Serial")
    parser.add_argument("--camera", action="append", default=[],
                        help="模拟设备上发现的相机序列号")
    args = parser.parse_args()

    pi = args.pi
    if pi is None and not args.camera:
        # 直接在当前机器上验证：未指定就按真实 Pi Serial + 不校验相机
        # 这是厂商校验工具，允许校验 pi="*" 的开发 license。
        lic = LicenseManager(args.path, allow_wildcard=True)
        print(json.dumps(lic.snapshot(), ensure_ascii=False, indent=2))
        return

    lic = LicenseManager(args.path, pi=pi or "", allow_wildcard=True)
    lic.bind_cameras(args.camera)
    print(json.dumps(lic.snapshot(), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
