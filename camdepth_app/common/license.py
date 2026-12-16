# -*- coding: utf-8 -*-
"""License 解析与本地验签。

设计要点（与“本机生成密钥”方案的区别）：

- 私钥只在厂商电脑上，设备里只有公钥；
- license 绑定 Pi Serial + 相机序列号；
- 后端本地验签，不信任 MQTT 上的任何“已授权”布尔值；
- 每次运算入口都会重新检查文件是否被删除/替换；
- 授权永久有效，不读取系统时间：树莓派 4B 没有 RTC，时间不对也不影响校验。

文件格式（UTF-8 JSON）::

    {
      "v": 1,
      "pi": "10000000abcdef01",
      "cameras": ["207000187846", "207000187862"],
      "unit": "CUSTOMER-001",
      "features": ["measure", "modbus"],
      "sig": "base64(RSA PKCS#1 v1.5 SHA-256 签名)"
    }

签名内容 = 去掉 ``sig`` 后按 key 排序、紧凑分隔符序列化的 UTF-8 字节。
旧 license 里如果带有 ``issued`` / ``expires`` 字段，只作为签名载荷的一部分
参与验签，不做任何时间判断。
"""

import base64
import hashlib
import hmac
import json
import os
import threading
import time

from . import machine_code, paths
from .public_key import RSA_E, RSA_N_HEX

DEFAULT_FILE_NAME = "license.lic"
REQUIRED_FEATURE = "measure"

# DigestInfo prefix for SHA-256 (RFC 8017)
_SHA256_PREFIX = bytes.fromhex("3031300d060960864801650304020105000420")


class LicenseError(RuntimeError):
    """授权无效，调用方应拒绝运算。"""


def default_path() -> str:
    env = os.environ.get("CAM_DEPTH_LICENSE")
    if env:
        return os.path.abspath(os.path.expanduser(env))
    return os.path.join(paths.bundle_root(), DEFAULT_FILE_NAME)


def canonical_bytes(payload: dict) -> bytes:
    """签名/验签共用的规范化序列化。"""
    return json.dumps(payload, ensure_ascii=False, sort_keys=True,
                      separators=(",", ":")).encode("utf-8")


def verify_signature(payload: dict, signature_b64: str) -> bool:
    """纯标准库 RSA PKCS#1 v1.5 + SHA-256 验签。"""
    try:
        n = int(RSA_N_HEX, 16)
        if n <= 0:
            return False
        sig = base64.b64decode(signature_b64, validate=True)
    except (ValueError, TypeError):
        return False

    k = (n.bit_length() + 7) // 8
    if not sig or len(sig) > k:
        return False

    try:
        message = pow(int.from_bytes(sig, "big"), int(RSA_E), n)
        em = message.to_bytes(k, "big")
    except (ValueError, OverflowError):
        return False

    digest_info = _SHA256_PREFIX + hashlib.sha256(
        canonical_bytes(payload)).digest()
    padding_len = k - len(digest_info) - 3
    if padding_len < 8:
        return False
    expected = b"\x00\x01" + b"\xff" * padding_len + b"\x00" + digest_info
    return hmac.compare_digest(em, expected)


def _norm_serial(value) -> str:
    return machine_code.normalize_serial(value)


class LicenseManager:
    """读取、验签、绑定机器，并给运算入口提供 require()。"""

    def __init__(self, path=None, pi=None, allow_wildcard=False):
        self.path = os.path.abspath(os.path.expanduser(path or default_path()))
        self._pi = _norm_serial(pi) if pi is not None else machine_code.pi_serial()
        # 通配 pi="*" 只允许开发/模拟模式显式打开，正式后端默认拒绝。
        self._allow_wildcard = bool(allow_wildcard)
        self._discovered = []
        self._token = None
        self._doc = {}
        self._license_cameras = ()
        self._camera_reason = ""
        self._version = 0
        self._lock = threading.RLock()
        self.state = self._empty_state()
        self.reload()

    # -------------------------------------------------- 状态
    def _empty_state(self):
        return {
            "path": self.path,
            "present": False,
            "signature_ok": False,
            "pi_ok": False,
            "cameras_ok": False,
            "features_ok": False,
            "valid": False,
            "reason": "正在检查授权",
            "public_reason": "设备未就绪，请联系供应商",
            "pi": self._pi,
            "license_pi": "",
            "cameras": [],
            "unit": "",
            "checked_at": time.time(),
            "version": self._version,
        }

    @property
    def valid(self) -> bool:
        with self._lock:
            return bool(self.state.get("valid"))

    @property
    def reason(self) -> str:
        with self._lock:
            return str(self.state.get("reason") or "")

    @property
    def public_reason(self) -> str:
        with self._lock:
            return str(self.state.get("public_reason") or "设备未就绪，请联系供应商")

    @property
    def version(self) -> int:
        return self._version

    @property
    def camera_serials(self):
        """可交给配置层解锁的相机列表。

        只有授权整体有效（签名、设备、功能、相机都通过）才返回；
        否则返回空，配置保持锁定（fail closed）。
        """
        with self._lock:
            if not self.state.get("valid"):
                return ()
            return tuple(self._license_cameras)

    def snapshot(self) -> dict:
        with self._lock:
            data = dict(self.state)
            data["version"] = self._version
            data["license_cameras"] = list(self._license_cameras)
            return data

    # -------------------------------------------------- 读取 / 校验
    def _file_token(self):
        # 带上 ctime/inode：只改 mtime 无法让旧状态蒙混过关。
        try:
            st = os.stat(self.path)
            return (st.st_mtime_ns, st.st_size, st.st_ctime_ns, st.st_ino)
        except OSError:
            return None

    def _compose_reason(self):
        if not self.state.get("pi_ok"):
            return "授权文件与当前设备不匹配"
        if not self.state.get("features_ok"):
            return "授权文件缺少测量权限"
        if not self.state.get("cameras_ok"):
            return self._camera_reason or "授权相机未连接"
        return ""

    def _set_failure(self, reason, **kw):
        self.state = self._empty_state()
        self.state.update(kw)
        self.state["reason"] = reason
        self.state["public_reason"] = "设备未就绪，请联系供应商"
        self._license_cameras = ()
        self._camera_reason = ""
        self._doc = {}
        self._version += 1
        self.state["version"] = self._version
        return self.state

    def reload(self, discovered=None) -> dict:
        """重新读取并验签；discovered 是当前扫描到的相机序列号。"""
        with self._lock:
            if discovered is not None:
                self._discovered = [_norm_serial(s) for s in discovered
                                    if str(s).strip()]

            token = self._file_token()
            self._token = token

            if token is None:
                return self._set_failure("未找到授权文件", present=False)

            try:
                with open(self.path, "rb") as f:
                    doc = json.loads(f.read().decode("utf-8"))
            except (OSError, UnicodeDecodeError, json.JSONDecodeError) as e:
                return self._set_failure(f"授权文件无法读取或格式错误：{e}",
                                         present=True)
            if not isinstance(doc, dict):
                return self._set_failure("授权文件格式错误", present=True)

            sig = doc.get("sig")
            payload = {k: v for k, v in doc.items() if k != "sig"}
            if not isinstance(sig, str) or not verify_signature(payload, sig):
                return self._set_failure("授权文件签名无效", present=True,
                                         license_pi=str(payload.get("pi") or ""),
                                         unit=str(payload.get("unit") or ""))

            # 从这里开始，内容已确认由厂商签发，可以安全地展示/使用。
            self._doc = payload
            license_pi = _norm_serial(payload.get("pi"))
            cameras = tuple(sorted({
                _norm_serial(s) for s in (payload.get("cameras") or [])
                if str(s).strip()
            }))

            if license_pi == "*":
                pi_ok = self._allow_wildcard
            else:
                pi_ok = bool(license_pi) and license_pi == self._pi

            features = payload.get("features")
            features_ok = (isinstance(features, list)
                           and REQUIRED_FEATURE in [str(x) for x in features])

            if not cameras:
                cameras_ok = False
                camera_reason = "授权文件未绑定相机"
            elif not self._discovered:
                cameras_ok = False
                camera_reason = "尚未扫描到相机，无法校验授权"
            else:
                missing = [s for s in cameras if s not in self._discovered]
                cameras_ok = not missing
                camera_reason = ("授权相机未连接：" + "、".join(missing)
                                 if missing else "")

            self._camera_reason = camera_reason
            self.state = {
                "path": self.path,
                "present": True,
                "signature_ok": True,
                "pi_ok": bool(pi_ok),
                "cameras_ok": bool(cameras_ok),
                "features_ok": bool(features_ok),
                "valid": False,
                "reason": "",
                "public_reason": "",
                "pi": self._pi,
                "license_pi": license_pi,
                "cameras": list(cameras),
                "unit": str(payload.get("unit") or ""),
                "checked_at": time.time(),
                "version": self._version,
            }
            valid = bool(pi_ok and features_ok and cameras_ok)
            self.state["valid"] = valid
            self.state["reason"] = self._compose_reason()
            self.state["public_reason"] = ("" if valid
                                           else "设备未就绪，请联系供应商")
            self._license_cameras = cameras
            self._version += 1
            self.state["version"] = self._version
            return self.state

    def bind_cameras(self, serials) -> dict:
        """扫描到相机后调用；会重新校验一次相机绑定。"""
        return self.reload(discovered=serials)

    def refresh(self, discovered=None) -> dict:
        """文件没变就什么都不做；变了才重读，避免版本号空转。"""
        with self._lock:
            if self._file_token() != self._token:
                return self.reload(discovered=discovered)
            return self.state

    # -------------------------------------------------- 运算门禁
    def require(self):
        """每次运算入口调用；文件被删/换掉会立即失效。"""
        with self._lock:
            if self._file_token() != self._token:
                self.reload(discovered=self._discovered)
            if not self.state.get("valid"):
                raise LicenseError(self.state.get("reason") or "设备未授权")

    def check_cameras(self, serials) -> bool:
        """供扫描结果变化时使用，不抛异常。"""
        state = self.bind_cameras(serials)
        return bool(state.get("valid"))
