# -*- coding: utf-8 -*-
"""手工联调：授权文件运行中删除/恢复的热失效测试。

前提：
- 本机 mosquitto 监听 127.0.0.1:1883
- 后端以 --simulate --license dev_license.lic 启动

运行：python tests/manual_hotswap.py
"""

import json
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from common import topics
from common.mqtt_node import MqttNode

LIC = os.path.join(ROOT, "dev_license.lic")
BAK = LIC + ".swapbak"


def measure(node, label):
    try:
        r = node.request(topics.CAMERA_REQ, topics.CAMERA_RES, "measure",
                         {"delay_s": 0, "timeout_s": 3}, timeout=15)
        ok = r.get("ok")
        print(f"{label}: ok={ok} A={(r.get('data') or {}).get('A')} "
              f"error={r.get('error')}")
        return ok
    except Exception as e:
        print(f"{label}: request failed: {e}")
        return False


def license_state(node):
    try:
        return node.request_ok(topics.SYSTEM_REQ, topics.SYSTEM_RES,
                               "license", {}, timeout=5)
    except Exception as e:
        return {"error": str(e)}


def modbus_state(node):
    try:
        return node.request_ok(topics.MODBUS_REQ, topics.MODBUS_RES,
                               "state", {}, timeout=5)
    except Exception as e:
        return {"error": str(e)}


def main():
    node = MqttNode("hotswap", "127.0.0.1", 1883)
    node.start(wait=5.0)
    try:
        time.sleep(1.0)
        print("license:", json.dumps(license_state(node), ensure_ascii=False))
        assert measure(node, "1) 正常授权"), "初始授权应可用"

        os.rename(LIC, BAK)
        print("\n>>> 已删除 license（重命名为 .swapbak）")
        time.sleep(1.5)
        st = license_state(node)
        print("license:", st.get("authorized"), st.get("reason"))
        assert not st.get("authorized"), "删除后应显示未授权"
        assert not measure(node, "2) 删除后"), "删除后必须拒绝运算"
        mb = modbus_state(node)
        print("modbus status:", mb.get("status_code"), mb.get("last_error"))
        assert mb.get("status_code") == 3, "删除后 40001 应为 3"

        os.rename(BAK, LIC)
        print("\n>>> 已恢复 license")
        time.sleep(2.5)
        st = license_state(node)
        print("license:", st.get("authorized"), st.get("reason"))
        assert st.get("authorized"), "恢复后应重新授权"
        mb = modbus_state(node)
        print("modbus status:", mb.get("status_code"), mb.get("last_error"))
        assert mb.get("status_code") != 3, "恢复后 40001 应退出故障态"
        assert measure(node, "3) 恢复后"), "恢复后应重新可用"
        print("\n热失效测试通过")
    finally:
        if os.path.exists(BAK) and not os.path.exists(LIC):
            os.rename(BAK, LIC)
        node.stop()


if __name__ == "__main__":
    main()
