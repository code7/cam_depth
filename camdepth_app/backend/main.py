# -*- coding: utf-8 -*-
"""后端主程序：配置 + 相机 + 测量核心 + Modbus/PLC，全部在一个进程内。

对外仍然是原来的 MQTT 主题，UI 不需要重写；但测量值不再经过 MQTT：
PLC 触发 → ModbusBridge → CameraService.measure() → core.gate → 写 40003/40004。

未授权时（严格模式）：
- 不打开相机、不产生任何测量结果；
- Modbus 从站照常运行，40001=3；
- UI 只显示“设备未就绪，请联系供应商”。
"""

import argparse
import copy
import os
import signal
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from common import machine_code, paths, topics
from common.license import LicenseManager
from common.mqtt_node import MqttNode

from backend.camera import CameraService
from backend.config_service import ConfigService
from backend.modbus import ModbusBridge

DEFAULT_CONFIG = os.path.join(paths.bundle_root(), "config", "cam_config.enc")
STATUS_PERIOD_S = 0.5


class SystemService:
    """生产/售后接口：机器码、授权状态。不参与测量。"""

    def __init__(self, node, license_manager, camera, modbus=None):
        self.node = node
        self.license = license_manager
        self.camera = camera
        self.modbus = modbus
        self._stop = False
        self._last_version = -1
        node.subscribe(topics.SYSTEM_REQ, self._on_request)

    # -------------------------------------------------- 请求
    def _on_request(self, topic, obj):
        if not isinstance(obj, dict):
            return
        threading.Thread(target=self._handle,
                         args=(obj.get("id"), obj.get("action")),
                         daemon=True).start()

    def _handle(self, rid, action):
        try:
            if action == "ping":
                data = {"pong": time.time()}
            elif action == "machine_code":
                data = self._machine_code()
            elif action == "license":
                data = self._license_payload()
            elif action == "state":
                data = {
                    "license": self._license_payload(),
                    "inventory": self.camera._last_inventory or {},
                    "modbus": (self.modbus._registers_payload()
                               if self.modbus is not None else None),
                }
            else:
                raise ValueError(f"未知 action：{action}")
            self.node.reply(topics.SYSTEM_RES, rid, True, data)
        except Exception as e:
            self.node.reply(topics.SYSTEM_RES, rid, False, error=str(e))

    def _machine_code(self):
        # 只枚举相机，不打开采集、不计算。未授权时也可以调用。
        deadline = time.monotonic() + 6.0
        while self.camera.scanning and time.monotonic() < deadline:
            time.sleep(0.05)
        if not self.camera.infos and not self.camera.scan_error:
            self.camera.start_scan()
            while self.camera.scanning and time.monotonic() < deadline:
                time.sleep(0.05)
        data = machine_code.collect(self.camera.infos)
        data["scan_error"] = self.camera.scan_error
        return data

    # -------------------------------------------------- 广播
    def _license_payload(self):
        state = self.license.snapshot()
        return {
            "online": True,
            "authorized": bool(state.get("valid")),
            "reason": state.get("public_reason") or "",
            "detail": state.get("reason") or "",
            "pi_serial": state.get("pi") or "",
            "cameras": list(state.get("cameras") or []),
            "unit": state.get("unit") or "",
            "issued": state.get("issued") or "",
            "expires": state.get("expires"),
            "ts": time.time(),
            "version": state.get("version"),
        }

    def publish_license(self, force=False):
        version = self.license.version
        if not force and version == self._last_version:
            return
        self._last_version = version
        self.node.publish_json(topics.LICENSE_STATE, self._license_payload(),
                               qos=1, retain=True)

    def stop(self):
        self._stop = True
        self.node.publish_json(topics.LICENSE_STATE,
                               {"online": False, "authorized": False,
                                "reason": "后端已离线", "ts": time.time()},
                               qos=1, retain=True)


def _signal_stop(stop):
    def _handler(_signum, _frame):
        stop.set()
    return _handler


def main():
    parser = argparse.ArgumentParser(description="深度测量后端（单进程）")
    parser.add_argument("--mqtt-host",
                        default=os.environ.get("MQTT_HOST", "127.0.0.1"))
    parser.add_argument("--mqtt-port", type=int,
                        default=int(os.environ.get("MQTT_PORT", "1883")))
    parser.add_argument("--config", default=DEFAULT_CONFIG)
    parser.add_argument("--license",
                        default=os.environ.get("CAM_DEPTH_LICENSE") or "")
    parser.add_argument("--simulate", action="store_true",
                        help="无相机 SDK 时生成合成深度图（仍需开发 license）")
    args = parser.parse_args()

    stop = threading.Event()
    signal.signal(signal.SIGINT, _signal_stop(stop))
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _signal_stop(stop))
    if hasattr(signal, "SIGBREAK"):
        signal.signal(signal.SIGBREAK, _signal_stop(stop))

    # 每个逻辑服务保留自己的 MQTT 客户端，日志/主题与旧版完全一致。
    node_cfg = MqttNode("config", args.mqtt_host, args.mqtt_port)
    node_cam = MqttNode("camera", args.mqtt_host, args.mqtt_port)
    node_mb = MqttNode("modbus", args.mqtt_host, args.mqtt_port)
    node_sys = MqttNode("backend", args.mqtt_host, args.mqtt_port)
    for node in (node_cfg, node_cam, node_mb, node_sys):
        node.start(wait=1.5)

    # 清掉上一次运行遗留的 retained 状态，避免 Modbus/UI 在启动瞬间
    # 把“旧的已就绪”当成当前状态。
    for panel in topics.PANELS:
        node_cam.publish_json(
            topics.camera_status(panel),
            {"panel": panel, "online": False, "ready": False,
             "state": "服务启动中", "state_kind": "warn", "running": False,
             "ts": time.time()}, qos=1, retain=True)
    node_cam.publish_json(topics.CAMERA_INVENTORY,
                          {"online": False, "error": "相机服务启动中",
                           "ts": time.time()}, qos=1, retain=True)

    license_path = args.license or None
    lic = LicenseManager(license_path)
    node_sys.log("info", f"授权文件：{lic.path}")
    if lic.valid:
        node_sys.log("ok", f"授权有效：{lic.state.get('unit') or '-'}")
    else:
        node_sys.log("warn", f"未授权：{lic.reason}")

    # 配置只允许 license 绑定的相机来解锁；未授权时保持锁定。
    authorized = lic.camera_serials
    config_svc = ConfigService(node_cfg, args.config, authorized=authorized)
    camera_svc = CameraService(node_cam, config_svc, lic,
                               simulate=args.simulate)
    modbus_svc = ModbusBridge(node_mb, config_svc, camera_svc, lic)
    system_svc = SystemService(node_sys, lic, camera_svc, modbus_svc)
    system_svc.publish_license(force=True)

    if args.simulate:
        node_cam.log("warn", "模拟模式：使用合成深度图，不会写入配置文件")
    node_cam.log("info", "测量输出模式：相对校准面（relative-delta-v1）")
    node_cam.log("info", "后端启动，开始扫描相机（只枚举，未授权不打开）")
    camera_svc.start_scan()

    last_status = 0.0
    try:
        while not stop.is_set():
            camera_svc.pump()
            camera_svc.refresh_license()
            modbus_svc.tick()
            system_svc.publish_license()
            now = time.monotonic()
            if now - last_status >= STATUS_PERIOD_S:
                last_status = now
                camera_svc.publish_status()
            time.sleep(0.02)
    finally:
        node_sys.log("info", "后端退出中…")
        system_svc.stop()
        modbus_svc.stop()
        camera_svc.stop()
        config_svc.stop()
        for node in (node_sys, node_mb, node_cam, node_cfg):
            node.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
