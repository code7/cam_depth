# -*- coding: utf-8 -*-
"""配置服务：唯一持有加密配置文件 cam_config.enc 的进程。

其他进程（相机服务、UI）只能通过 MQTT 的 config/req 访问配置，不允许直接读写文件。
"""

import copy
import os
import threading
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

import cam_config as cfgmod

from common import topics

DEFAULT_CONFIG = os.path.join(ROOT, "config", cfgmod.DEFAULT_FILE_NAME)


def _deep_merge(base, patch):
    if not isinstance(base, dict) or not isinstance(patch, dict):
        return copy.deepcopy(patch)
    out = copy.deepcopy(base)
    for key, value in patch.items():
        if key in out and isinstance(out[key], dict) and isinstance(value, dict):
            out[key] = _deep_merge(out[key], value)
        else:
            out[key] = copy.deepcopy(value)
    return out


class ConfigService:
    def __init__(self, node, path, authorized=()):
        self.node = node
        self.path = path
        # authorized 来自 license；空元组表示全部拒绝（fail closed）。
        self.store = cfgmod.ConfigStore(path, authorized=authorized)
        self.present = os.path.exists(path)
        self.file_exists = self.store.load()
        # 文件存在但解析失败 = 损坏：禁止测量，避免用默认参数继续出数。
        self.corrupt = bool(self.present and not self.file_exists)
        self._lock = threading.RLock()
        self._unlocked = []
        self._last_report = None
        self.node.subscribe(topics.CONFIG_REQ, self._on_request)
        self.node.log("info", f"配置文件：{path}（存在={self.present}，"
                              f"段数={self.store.segment_count()}）")
        if self.corrupt:
            self.node.log("err", "配置文件损坏：已锁定测量，请恢复配置或重新下发")
        self._publish_ready()

    @property
    def usable(self) -> bool:
        return not self.corrupt

    # -------------------------------------------------- 请求入口
    def set_authorized(self, serials):
        """授权变化时更新可解锁的相机列表（来自 license）。

        空元组 = 全部拒绝；不允许传 None 变成“不限制”。
        """
        with self._lock:
            self.store.authorized = tuple(str(s) for s in serials or ())

    def _on_request(self, topic, obj):
        if not isinstance(obj, dict):
            return
        rid = obj.get("id")
        action = obj.get("action")
        if not action:
            self.node.reply(topics.CONFIG_RES, rid, False, error="缺少 action")
            return
        threading.Thread(target=self._handle, args=(rid, obj), daemon=True).start()

    def _handle(self, rid, req):
        action = req.get("action")
        try:
            with self._lock:
                data = self._dispatch(req)
            self.node.reply(topics.CONFIG_RES, rid, True, data)
        except Exception as e:
            self.node.log("err", f"配置请求失败（{action}）：{e}")
            self.node.reply(topics.CONFIG_RES, rid, False, error=str(e))

    def call(self, action, req=None):
        """同进程内直接调用，不经过 MQTT。

        camera/modbus 使用它，避免 broker 断开时连配置都读不到。
        """
        req = dict(req or {})
        req["action"] = action
        with self._lock:
            return self._dispatch(req)

    def _dispatch(self, req):
        action = req.get("action")
        source = str(req.get("source") or "unknown")
        if action == "ping":
            return {"pong": time.time()}
        if action == "get_all":
            return self._snapshot()
        if action == "get_camera":
            serial = self._serial(req)
            return {"camera": copy.deepcopy(self.store.camera(serial))}
        if action == "unlock":
            return self._unlock(req.get("serials") or [], req.get("force"))
        if action == "set_camera":
            return self._set_camera(req, source)
        if action == "set_app":
            return self._set_app(req, source)
        if action == "save":
            return self._save(source)
        if action == "status":
            return self._snapshot(include_cameras=False)
        raise ValueError(f"未知 action：{action}")

    # -------------------------------------------------- 动作
    @staticmethod
    def _serial(req):
        serial = str(req.get("serial") or "").strip()
        if not serial:
            raise ValueError("缺少 serial")
        return serial

    def _snapshot(self, include_cameras=True):
        data = {
            "file_exists": self.file_exists,
            "present": self.present,
            "corrupt": self.corrupt,
            "path": self.path,
            "segments": self.store.segment_count(),
            "locked": self.store.locked,
            "dirty": bool(self.store.dirty),
            "warnings": list(self.store.warnings),
            "app": copy.deepcopy(self.store.app),
            "unlocked": list(self._unlocked),
            "report": copy.deepcopy(self._last_report),
            "ts": time.time(),
        }
        if include_cameras:
            data["cameras"] = {s: copy.deepcopy(c) for s, c in self.store.cameras.items()}
        return data

    def _unlock(self, serials, force=False):
        serials = [str(s) for s in serials if str(s)]
        with self._lock:
            if set(serials) == set(self._unlocked) and not force:
                return self._snapshot()
            old_cameras = {s: copy.deepcopy(self.store.cameras[s])
                           for s in serials if s in self.store.cameras}
            old_seg = dict(self.store.segment_of)
            self.store.reset_decoded()
            rep = self.store.unlock(serials)
            for serial, cfg in old_cameras.items():
                self.store.cameras.setdefault(serial, cfg)
                if serial in old_seg and serial not in self.store.segment_of:
                    self.store.segment_of[serial] = old_seg[serial]
            for serial in serials:
                self.store.camera(serial)
            self._unlocked = serials
            self._last_report = rep
            self.node.log(
                "info",
                f"配置解锁：成功 {len(rep['unlocked'])}，缺配置 {len(rep['missing'])}，"
                f"未授权 {len(rep['rejected'])}，失败 {len(rep['failed'])}")
            self._publish_ready()
            self.node.publish_json(topics.CONFIG_CHANGED,
                                   {"source": "unlock", "serials": serials,
                                    "ts": time.time()}, qos=1)
            return self._snapshot()

    def _set_camera(self, req, source):
        serial = self._serial(req)
        if (self.store.authorized is not None
                and serial not in self.store.authorized):
            raise ValueError(f"未授权序列号，不能写入配置：{serial}")
        patch = req.get("patch")
        if not isinstance(patch, dict):
            raise ValueError("patch 必须是对象")
        base = copy.deepcopy(self.store.camera(serial))
        merged = _deep_merge(base, patch)
        cfg, warnings = cfgmod.validate_camera_config(merged, serial)
        if cfg.get("panel") not in (None, 0, 1):
            cfg["panel"] = None
            warnings.append("panel 只支持 0/1/None，已改为 None")
        cfg["serial"] = serial
        self.store.cameras[serial] = cfg
        self.store.mark_dirty()
        if req.get("save", False):
            if not self.store.save():
                raise RuntimeError(self.store.warnings[-1]
                                   if self.store.warnings else "配置写入失败")
        if req.get("notify", True):
            self._notify_change(source, [serial])
        return {"camera": copy.deepcopy(cfg), "warnings": warnings,
                "saved": bool(req.get("save", False)),
                "snapshot": self._snapshot(include_cameras=False)}

    def _set_app(self, req, source):
        patch = req.get("patch")
        if not isinstance(patch, dict):
            raise ValueError("patch 必须是对象")
        merged = _deep_merge(self.store.app, patch)

        try:
            display = int(merged.get("display_interval_ms", 80))
        except (TypeError, ValueError):
            display = 80
        merged["display_interval_ms"] = max(10, min(5000, display))
        merged["auto_start_modbus"] = bool(merged.get("auto_start_modbus", True))

        m = dict(cfgmod.DEFAULT_MODBUS)
        m.update(merged.get("modbus") or {})
        try:
            m["baudrate"] = max(1200, min(4000000, int(m.get("baudrate", 9600))))
        except (TypeError, ValueError):
            m["baudrate"] = 9600
        try:
            m["slave_addr"] = max(1, min(247, int(m.get("slave_addr", 1))))
        except (TypeError, ValueError):
            m["slave_addr"] = 1
        try:
            m["addr_base"] = 1 if int(m.get("addr_base", 0)) else 0
        except (TypeError, ValueError):
            m["addr_base"] = 0
        try:
            m["timeout_s"] = max(0.2, min(60.0, float(m.get("timeout_s", 3.0))))
        except (TypeError, ValueError):
            m["timeout_s"] = 3.0
        try:
            m["measure_delay_s"] = max(
                0.0, min(60.0, float(m.get("measure_delay_s", 2.0))))
        except (TypeError, ValueError):
            m["measure_delay_s"] = 2.0
        m["port"] = str(m.get("port") or "").strip()
        merged["modbus"] = m
        self.store.app = merged
        self.store.mark_dirty()
        if req.get("save", False):
            if not self.store.save():
                raise RuntimeError(self.store.warnings[-1]
                                   if self.store.warnings else "配置写入失败")
        if req.get("notify", True):
            self._notify_change(source, [])
        return {"app": copy.deepcopy(merged), "saved": bool(req.get("save", False)),
                "snapshot": self._snapshot(include_cameras=False)}

    def _save(self, source):
        ok = self.store.save()
        if not ok:
            raise RuntimeError(self.store.warnings[-1]
                               if self.store.warnings else "配置写入失败")
        self.file_exists = True
        self._publish_ready()
        self._notify_change(source, list(self.store.cameras))
        return {"saved": True, "snapshot": self._snapshot(include_cameras=False)}

    def _notify_change(self, source, serials):
        self.node.publish_json(
            topics.CONFIG_CHANGED,
            {"source": source, "serials": list(serials), "ts": time.time()},
            qos=1)
        self.node.publish_json(topics.CONFIG_READY, self._ready_payload(),
                               qos=1, retain=True)

    def _publish_ready(self):
        self.node.publish_json(topics.CONFIG_READY, self._ready_payload(),
                               qos=1, retain=True)

    def _ready_payload(self):
        return {"online": True, "file_exists": self.file_exists,
                "present": self.present, "corrupt": self.corrupt,
                "segments": self.store.segment_count(),
                "locked": self.store.locked, "dirty": bool(self.store.dirty),
                "unlocked": list(self._unlocked), "ts": time.time()}

    def stop(self):
        with self._lock:
            try:
                if self.store.dirty:
                    self.store.save()
            except Exception as e:
                self.node.log("err", f"退出保存配置失败：{e}")
        self.node.publish_json(topics.CONFIG_READY, {"online": False,
                                                     "ts": time.time()},
                               qos=1, retain=True)


# 服务入口由 backend.main 统一创建；本模块不再单独启动。
