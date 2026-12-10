# -*- coding: utf-8 -*-
"""在厂商电脑上签发 license.lic。

典型流程：

1. 设备装配好后启动后端；
2. 运行 ``tools/read_machine_code.py --host <Pi地址> --out machine.json``；
3. 运行::

       python tools/make_license.py --machine machine.json \\
           --unit CUSTOMER-001 --out license.lic

4. 把 license.lic 拷到设备（与后端同级，或 /etc/camdepth/license.lic），
   重启后端。

私钥默认在 ``~/.camdepth/keys/license_private.pem``。
"""

import argparse
import base64
import datetime
import json
import os
import sys
from pathlib import Path

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from common.license import canonical_bytes

try:
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import padding
except ImportError:
    raise SystemExit("需要 cryptography：pip install cryptography")

DEFAULT_KEY = Path.home() / ".camdepth" / "keys" / "license_private.pem"


def _camera_serials(machine: dict):
    out = []
    for item in machine.get("cameras") or []:
        serial = (item.get("serial") if isinstance(item, dict) else item)
        serial = str(serial or "").strip().lower()
        if serial and serial not in out:
            out.append(serial)
    return out


def _load_machine(path):
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def main():
    parser = argparse.ArgumentParser(description="签发 license.lic")
    src = parser.add_mutually_exclusive_group(required=True)
    src.add_argument("--machine", help="read_machine_code.py 输出的 JSON 文件")
    src.add_argument("--dev", action="store_true",
                     help="开发用：pi=*，相机 SIM0001/SIM0002")
    parser.add_argument("--pi", help="覆盖 Pi Serial（--machine 时可选）")
    parser.add_argument("--camera", action="append", default=[],
                        help="覆盖/追加相机序列号，可重复")
    parser.add_argument("--unit", default="CUSTOMER-001", help="客户/整机编号")
    parser.add_argument("--issued", default=datetime.date.today().isoformat())
    parser.add_argument("--expires", default=None,
                        help="可选，YYYY-MM-DD；不填=永久")
    parser.add_argument("--features", default="measure,modbus",
                        help="逗号分隔，默认 measure,modbus")
    parser.add_argument("--key", default=str(DEFAULT_KEY),
                        help="私钥路径")
    parser.add_argument("--out", default="license.lic")
    args = parser.parse_args()

    if args.dev:
        pi = args.pi or "*"
        cameras = args.camera or ["SIM0001", "SIM0002"]
    else:
        machine = _load_machine(args.machine)
        pi = (args.pi or machine.get("pi_serial") or "").strip().lower()
        cameras = args.camera or _camera_serials(machine)

    cameras = [str(c).strip().lower() for c in cameras if str(c).strip()]
    if not pi:
        raise SystemExit("机器码里没有 pi_serial，无法签发（可用 --pi 指定）")
    if not cameras:
        raise SystemExit("机器码里没有相机序列号，无法签发（可用 --camera 指定）")

    features = [x.strip() for x in args.features.split(",") if x.strip()]
    payload = {
        "v": 1,
        "pi": pi,
        "cameras": sorted(set(cameras)),
        "unit": args.unit,
        "issued": args.issued,
        "features": features,
    }
    if args.expires:
        payload["expires"] = args.expires

    key_path = Path(args.key).expanduser()
    if not key_path.exists():
        raise SystemExit(f"私钥不存在：{key_path}\n先运行 tools/make_keys.py")
    private_key = serialization.load_pem_private_key(
        key_path.read_bytes(), password=None)
    signature = private_key.sign(canonical_bytes(payload),
                                 padding.PKCS1v15(), hashes.SHA256())

    doc = dict(payload)
    doc["sig"] = base64.b64encode(signature).decode("ascii")
    out = Path(args.out)
    out.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n",
                   encoding="utf-8")

    print(f"license 已生成：{out.resolve()}")
    print(f"  Pi Serial : {pi}")
    print(f"  相机      : {', '.join(payload['cameras'])}")
    print(f"  客户/整机 : {args.unit}")
    print(f"  功能      : {', '.join(features)}")
    if pi == "*":
        print("  注意：pi=* 只适合开发/演示，正式设备必须绑定真实 Serial。")


if __name__ == "__main__":
    main()
