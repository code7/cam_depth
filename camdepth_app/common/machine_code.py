# -*- coding: utf-8 -*-
"""机器码读取：Pi 序列号、MAC、相机序列号。

这些值都不是秘密，破解者本来就能从 /proc/cpuinfo 和相机 SDK 读到；
授权安全性的边界是“私钥只在厂商手里”，不是“别人不知道机器码”。

注意：
- 树莓派 4B 的 CPU 型号（MIDR）同型号完全一样，不能当唯一号；
  真正唯一的是 OTP 里的 Serial。
- MAC 可以修改、可以换网卡，只作为辅助信息，不参与 license 主键绑定。
"""

import hashlib
import os
import platform
import re
import uuid

from . import paths


def normalize_serial(value) -> str:
    return str(value or "").strip().lower()


def pi_serial() -> str:
    """返回树莓派 Serial，读不到返回空字符串。

    开发机可以用 CAM_DEPTH_PI_SERIAL 覆盖，方便在没有 Pi 的环境联调。
    出厂签发的正式 license 不要使用 ``pi: "*"``。
    """
    override = os.environ.get("CAM_DEPTH_PI_SERIAL")
    # 只有源码/开发运行允许覆盖；打包后的正式程序忽略该变量。
    # 否则拷贝者只要在启动脚本里写上 license 中明文的 pi 值，就能绕过设备绑定。
    if override and not paths.is_compiled():
        return normalize_serial(override)

    cpuinfo = "/proc/cpuinfo"
    try:
        with open(cpuinfo, "r", encoding="utf-8", errors="ignore") as f:
            for line in f:
                if line.lower().startswith("serial"):
                    _, _, value = line.partition(":")
                    value = normalize_serial(value)
                    if value:
                        return value
    except OSError:
        pass

    # 部分内核不在 cpuinfo 暴露 Serial，设备树里还有一个
    dt = "/sys/firmware/devicetree/base/serial-number"
    try:
        with open(dt, "rb") as f:
            value = normalize_serial(f.read().replace(b"\x00", b"").decode(
                "ascii", "ignore"))
            if value:
                return value
    except OSError:
        pass
    return ""


def mac_addresses():
    """返回本机网卡 MAC 列表（辅助信息）。"""
    macs = []

    if platform.system() == "Linux":
        base = "/sys/class/net"
        try:
            names = sorted(os.listdir(base))
        except OSError:
            names = []
        for name in names:
            if name == "lo":
                continue
            try:
                with open(os.path.join(base, name, "address"),
                          "r", encoding="ascii", errors="ignore") as f:
                    mac = f.read().strip().lower()
            except OSError:
                continue
            if re.fullmatch(r"([0-9a-f]{2}:){5}[0-9a-f]{2}", mac):
                if mac not in macs:
                    macs.append(mac)

    if not macs:
        try:
            node = uuid.getnode()
            if (node >> 40) & 1 == 0:  # 不是随机生成的伪 MAC
                mac = ":".join(f"{(node >> (8 * i)) & 0xff:02x}"
                               for i in range(5, -1, -1))
                macs.append(mac)
        except Exception:
            pass
    return macs


def machine_id(pi="", macs=None) -> str:
    """给生产工具一个短标识，便于人眼核对；授权仍然用 pi + cameras。"""
    seed = normalize_serial(pi) or "|".join(macs or []) or platform.node()
    return hashlib.sha256(seed.encode("utf-8")).hexdigest()[:16]


def collect(camera_infos=None):
    """组装 system/req 返回的机器码对象。

    camera_infos 是 [{"serial": "...", "model": "...", "firmware": "..."}]。
    """
    pi = pi_serial()
    macs = mac_addresses()
    cameras = []
    for info in camera_infos or []:
        serial = normalize_serial(info.get("serial"))
        if not serial:
            continue
        cameras.append({
            "serial": serial,
            "model": str(info.get("model") or ""),
            "firmware": str(info.get("firmware") or ""),
        })
    return {
        "v": 1,
        "pi_serial": pi,
        "machine_id": machine_id(pi, macs),
        "macs": macs,
        "cameras": cameras,
        "ts": __import__("time").time(),
    }
