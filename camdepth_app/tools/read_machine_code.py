# -*- coding: utf-8 -*-
"""读取设备机器码（在厂商 PC 上运行）。

设备端后端启动后，会响应 ``camdepth/v1/system/req`` 的 ``machine_code``。
这个接口只枚举相机，不需要 license。

用法::

    python tools/read_machine_code.py --host 192.168.1.50 --out machine.json
    python tools/read_machine_code.py --host 127.0.0.1
"""

import argparse
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from common import topics
from common.mqtt_node import MqttNode


def main():
    parser = argparse.ArgumentParser(description="读取树莓派机器码")
    parser.add_argument("--host", default="127.0.0.1", help="设备 IP 或 localhost")
    parser.add_argument("--port", type=int, default=1883)
    parser.add_argument("--timeout", type=float, default=12.0)
    parser.add_argument("--out", help="把结果写入 JSON 文件")
    args = parser.parse_args()

    node = MqttNode("provision", args.host, args.port)
    node.start(wait=5.0)
    try:
        data = node.request_ok(topics.SYSTEM_REQ, topics.SYSTEM_RES,
                               "machine_code", {}, timeout=args.timeout)
    finally:
        node.stop()

    text = json.dumps(data, ensure_ascii=False, indent=2)
    print(text)

    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            f.write(text + "\n")
        print(f"\n已写入：{os.path.abspath(args.out)}")

    cameras = data.get("cameras") or []
    if len(cameras) < 2:
        print(f"\n警告：只发现 {len(cameras)} 台相机，正常设备应有 2 台。",
              file=sys.stderr)
    if not data.get("pi_serial"):
        print("\n警告：没有读到 Pi Serial。"
              "在开发机上属正常；正式设备请检查 /proc/cpuinfo。",
              file=sys.stderr)


if __name__ == "__main__":
    main()
