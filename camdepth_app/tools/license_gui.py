# -*- coding: utf-8 -*-
"""授权签发工具（Tk）：连接设备 MQTT，读取机器码，直接生成 license.lic。

只在厂商 PC 上运行，不随设备发布。交互流程：

1. 填设备 IP / MQTT 端口，点“连接”；
2. 点“读取机器码”，自动填入 Pi Serial、MAC、相机序列号；
3. 填客户/整机编号，点“生成 license.lic”。

私钥默认在 ``~/.camdepth/keys/license_private.pem``。
生成后会立刻用设备端同一套公钥验签自检，避免签错密钥。
"""

import argparse
import base64
import datetime
import json
import os
import queue
import sys
import threading
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

# pythonw 下没有控制台，MqttNode 里的 print 不能炸。
if sys.stdout is None:
    sys.stdout = open(os.devnull, "w")
if sys.stderr is None:
    sys.stderr = open(os.devnull, "w")

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from common import topics
from common.license import LicenseManager, canonical_bytes
from common.mqtt_node import MqttNode

try:
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import padding
except ImportError:
    hashes = serialization = padding = None

DEFAULT_KEY = Path.home() / ".camdepth" / "keys" / "license_private.pem"
SETTINGS = Path.home() / ".camdepth" / "license_gui.json"

C_OK = "#0a7a2f"
C_ERR = "#c00000"
C_WARN = "#b06000"
C_IDLE = "#888888"


# ---------------------------------------------------------------- 纯逻辑
def parse_cameras(text):
    """把界面里一行一个 / 逗号分隔的相机序列号解析成去重列表。"""
    raw = str(text or "").replace("，", ",").replace(";", ",")
    raw = raw.replace("；", ",").replace("\n", ",").replace("\r", ",")
    out = []
    for part in raw.split(","):
        serial = part.strip().lower()
        if serial and serial not in out:
            out.append(serial)
    return out


def build_payload(pi, cameras, unit, issued, expires=None,
                  features=("measure", "modbus")):
    payload = {
        "v": 1,
        "pi": str(pi or "").strip().lower(),
        "cameras": sorted(set(str(c).strip().lower()
                              for c in cameras if str(c).strip())),
        "unit": str(unit or "").strip(),
        "issued": str(issued or "").strip(),
        "features": [str(f).strip() for f in features if str(f).strip()],
    }
    if expires:
        payload["expires"] = str(expires).strip()
    return payload


def sign_license(payload, key_path, out_path):
    """用私钥签名并写出 license.lic，返回输出路径。"""
    if serialization is None:
        raise RuntimeError("缺少 cryptography：pip install cryptography")
    key_path = Path(key_path).expanduser()
    if not key_path.exists():
        raise RuntimeError(f"私钥不存在：{key_path}")
    private_key = serialization.load_pem_private_key(
        key_path.read_bytes(), password=None)
    signature = private_key.sign(canonical_bytes(payload),
                                 padding.PKCS1v15(), hashes.SHA256())
    doc = dict(payload)
    doc["sig"] = base64.b64encode(signature).decode("ascii")
    out = Path(out_path).expanduser()
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n",
                   encoding="utf-8")
    return out


def verify_license(path, pi, cameras):
    """用设备端同一套逻辑自检生成的 license。"""
    lic = LicenseManager(path, pi="DEV-PC" if pi == "*" else pi)
    lic.bind_cameras(cameras)
    return lic.snapshot()


# ---------------------------------------------------------------- 界面
class LicenseTool:
    def __init__(self, root, smoke=0.0):
        self.root = root
        self.node = None
        self._closed = False
        self._results = queue.Queue()
        self._saved_pi = ""
        self.settings = self._load_settings()

        root.title("CamDepth 授权签发工具")
        root.minsize(760, 700)
        root.protocol("WM_DELETE_WINDOW", self._on_close)

        self._build_ui()
        self._apply_settings()
        self._on_license_mode()
        self.root.after(100, self._poll_results)
        if smoke:
            root.after(int(smoke * 1000), self._on_close)

    # -------------------------------------------------- 布局
    def _build_ui(self):
        pad = {"padx": 8, "pady": 4}
        outer = ttk.Frame(self.root, padding=10)
        outer.pack(fill="both", expand=True)
        outer.columnconfigure(0, weight=1)

        # --- MQTT
        box = ttk.LabelFrame(outer, text="1. 连接设备", padding=8)
        box.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        box.columnconfigure(3, weight=1)

        ttk.Label(box, text="设备 IP").grid(row=0, column=0, sticky="w")
        self.var_host = tk.StringVar(value="127.0.0.1")
        ttk.Entry(box, textvariable=self.var_host, width=20).grid(
            row=0, column=1, sticky="w", **pad)

        ttk.Label(box, text="端口").grid(row=0, column=2, sticky="w")
        self.var_port = tk.StringVar(value="1883")
        ttk.Entry(box, textvariable=self.var_port, width=8).grid(
            row=0, column=3, sticky="w", **pad)

        self.btn_connect = ttk.Button(box, text="连接", command=self._toggle_connect)
        self.btn_connect.grid(row=0, column=4, padx=(8, 4), pady=4)

        self.lbl_conn = tk.Label(box, text="未连接", fg=C_IDLE)
        self.lbl_conn.grid(row=0, column=5, sticky="w", padx=8)

        ttk.Label(box, text="提示：设备后端启动后即可读取机器码，此接口不需要授权。",
                  foreground="#666666").grid(row=1, column=0, columnspan=6,
                                             sticky="w", pady=(4, 0))

        # --- 机器码
        box = ttk.LabelFrame(outer, text="2. 机器码", padding=8)
        box.grid(row=1, column=0, sticky="ew", pady=(0, 8))
        box.columnconfigure(1, weight=1)

        ttk.Label(box, text="Pi Serial").grid(row=0, column=0, sticky="w")
        self.var_pi = tk.StringVar()
        self.ent_pi = ttk.Entry(box, textvariable=self.var_pi)
        self.ent_pi.grid(row=0, column=1, sticky="ew", **pad)

        ttk.Label(box, text="机器 ID").grid(row=1, column=0, sticky="w")
        self.var_mid = tk.StringVar()
        ttk.Entry(box, textvariable=self.var_mid, state="readonly").grid(
            row=1, column=1, sticky="ew", **pad)

        ttk.Label(box, text="MAC（辅助）").grid(row=2, column=0, sticky="w")
        self.var_mac = tk.StringVar()
        ttk.Entry(box, textvariable=self.var_mac, state="readonly").grid(
            row=2, column=1, sticky="ew", **pad)

        ttk.Label(box, text="相机序列号（一行一个）").grid(
            row=3, column=0, sticky="nw", pady=4)
        self.txt_cams = tk.Text(box, height=3, width=40, wrap="none")
        self.txt_cams.grid(row=3, column=1, sticky="ew", **pad)

        row = ttk.Frame(box)
        row.grid(row=4, column=1, sticky="w")
        self.btn_read = ttk.Button(row, text="读取机器码", command=self._read_machine)
        self.btn_read.pack(side="left")
        self.var_dev = tk.BooleanVar(value=False)
        ttk.Checkbutton(row, text="Pi 不绑定（开发用 *）",
                        variable=self.var_dev,
                        command=self._on_license_mode).pack(side="left", padx=12)

        ttk.Label(
            box,
            text="Pi Serial 来自树莓派 OTP，只有真实 Pi 才有；后端跑在 Windows PC 上时为空。\n"
                 "PC 测试可勾选上面的开发模式，或启动后端前设置 CAM_DEPTH_PI_SERIAL。",
            foreground="#666666", justify="left").grid(
            row=5, column=0, columnspan=2, sticky="w", pady=(6, 0))

        # --- 授权内容
        box = ttk.LabelFrame(outer, text="3. 授权内容", padding=8)
        box.grid(row=2, column=0, sticky="ew", pady=(0, 8))
        box.columnconfigure(1, weight=1)
        box.columnconfigure(3, weight=1)

        ttk.Label(box, text="客户/整机编号").grid(row=0, column=0, sticky="w")
        self.var_unit = tk.StringVar(value="CUSTOMER-001")
        ttk.Entry(box, textvariable=self.var_unit).grid(
            row=0, column=1, sticky="ew", **pad)

        ttk.Label(box, text="签发日期").grid(row=0, column=2, sticky="w")
        self.var_issued = tk.StringVar(value=datetime.date.today().isoformat())
        ttk.Entry(box, textvariable=self.var_issued, width=14).grid(
            row=0, column=3, sticky="w", **pad)

        ttk.Label(box, text="有效期（留空=永久）").grid(
            row=1, column=0, sticky="w")
        self.var_expires = tk.StringVar()
        ttk.Entry(box, textvariable=self.var_expires, width=14).grid(
            row=1, column=1, sticky="w", **pad)

        ttk.Label(box, text="功能").grid(row=1, column=2, sticky="w")
        feats = ttk.Frame(box)
        feats.grid(row=1, column=3, sticky="w")
        self.var_feat_measure = tk.BooleanVar(value=True)
        self.var_feat_modbus = tk.BooleanVar(value=True)
        ttk.Checkbutton(feats, text="measure", variable=self.var_feat_measure,
                        state="disabled").pack(side="left")
        ttk.Checkbutton(feats, text="modbus", variable=self.var_feat_modbus).pack(
            side="left", padx=8)

        ttk.Label(box, text="私钥").grid(row=2, column=0, sticky="w")
        self.var_key = tk.StringVar(value=str(DEFAULT_KEY))
        ttk.Entry(box, textvariable=self.var_key).grid(
            row=2, column=1, columnspan=2, sticky="ew", **pad)
        ttk.Button(box, text="选择…", command=self._pick_key).grid(
            row=2, column=3, sticky="w", **pad)

        ttk.Label(box, text="输出文件").grid(row=3, column=0, sticky="w")
        self.var_out = tk.StringVar(value=str(Path.cwd() / "license.lic"))
        ttk.Entry(box, textvariable=self.var_out).grid(
            row=3, column=1, columnspan=2, sticky="ew", **pad)
        ttk.Button(box, text="另存为…", command=self._pick_out).grid(
            row=3, column=3, sticky="w", **pad)

        self.btn_gen = ttk.Button(outer, text="生成 license.lic",
                                  command=self._generate)
        self.btn_gen.grid(row=3, column=0, sticky="ew", pady=(0, 8))

        # --- 日志
        box = ttk.LabelFrame(outer, text="日志", padding=6)
        box.grid(row=4, column=0, sticky="nsew")
        outer.rowconfigure(4, weight=1)
        box.columnconfigure(0, weight=1)
        box.rowconfigure(0, weight=1)
        self.txt_log = tk.Text(box, height=9, state="disabled", wrap="word")
        self.txt_log.grid(row=0, column=0, sticky="nsew")
        scroll = ttk.Scrollbar(box, command=self.txt_log.yview)
        scroll.grid(row=0, column=1, sticky="ns")
        self.txt_log.configure(yscrollcommand=scroll.set)

        self._set_enabled(False)

    # -------------------------------------------------- 设置持久化
    def _load_settings(self):
        try:
            with open(SETTINGS, "r", encoding="utf-8") as f:
                data = json.load(f)
            return data if isinstance(data, dict) else {}
        except (OSError, json.JSONDecodeError):
            return {}

    def _apply_settings(self):
        s = self.settings
        self.var_host.set(str(s.get("host") or "127.0.0.1"))
        self.var_port.set(str(s.get("port") or "1883"))
        self.var_unit.set(str(s.get("unit") or "CUSTOMER-001"))
        self.var_key.set(str(s.get("key") or DEFAULT_KEY))
        self.var_out.set(str(s.get("out") or (Path.cwd() / "license.lic")))

    def _save_settings(self):
        data = {
            "host": self.var_host.get().strip(),
            "port": self.var_port.get().strip(),
            "unit": self.var_unit.get().strip(),
            "key": self.var_key.get().strip(),
            "out": self.var_out.get().strip(),
        }
        try:
            SETTINGS.parent.mkdir(parents=True, exist_ok=True)
            SETTINGS.write_text(json.dumps(data, ensure_ascii=False, indent=2),
                                encoding="utf-8")
        except OSError:
            pass

    # -------------------------------------------------- 小工具
    def log(self, msg):
        line = time_text() + "  " + str(msg)
        self.txt_log.configure(state="normal")
        self.txt_log.insert("end", line + "\n")
        self.txt_log.see("end")
        self.txt_log.configure(state="disabled")

    def _set_enabled(self, connected):
        state = "normal" if connected else "disabled"
        self.btn_read.configure(state=state)
        self.btn_gen.configure(state=state)

    def _set_conn(self, text, color):
        self.lbl_conn.configure(text=text, fg=color)

    def _bg(self, work, on_ok, on_err):
        """后台线程执行 work()，结果经队列回到 Tk 主线程。

        不能在子线程里直接调用 root.after（没有 mainloop 时会报
        “main thread is not in main loop”），统一用队列 + 主线程轮询。
        """
        def runner():
            try:
                result = work()
            except Exception as e:      # noqa: BLE001 - 统一回到界面显示
                self._results.put((on_err, e))
            else:
                self._results.put((on_ok, result))
        threading.Thread(target=runner, daemon=True).start()

    def _poll_results(self):
        if self._closed:
            return
        while True:
            try:
                callback, payload = self._results.get_nowait()
            except queue.Empty:
                break
            try:
                callback(payload)
            except Exception as e:      # 回调异常不能让轮询停掉
                self.log(f"界面回调异常：{e}")
        try:
            self.root.after(100, self._poll_results)
        except tk.TclError:
            pass

    # -------------------------------------------------- 连接
    def _toggle_connect(self):
        if self.node is not None:
            self.node.stop()
            self.node = None
            self._set_conn("未连接", C_IDLE)
            self._set_enabled(False)
            self.btn_connect.configure(text="连接")
            self.log("已断开 MQTT")
            return

        host = self.var_host.get().strip() or "127.0.0.1"
        try:
            port = int(self.var_port.get().strip() or "1883")
        except ValueError:
            messagebox.showerror("端口无效", "MQTT 端口必须是数字。", parent=self.root)
            return

        self._set_conn("连接中…", C_WARN)
        self.btn_connect.configure(state="disabled")

        def work():
            node = MqttNode("license-gui", host, port)
            if not node.start(wait=6.0):
                node.stop()
                raise RuntimeError(f"连接失败：{host}:{port}")
            return node

        def ok(node):
            self.node = node
            self.btn_connect.configure(state="normal", text="断开")
            self._set_conn(f"已连接 {host}:{port}", C_OK)
            self._set_enabled(True)
            self.log(f"MQTT 已连接 {host}:{port}")
            self._save_settings()

        def err(e):
            self.btn_connect.configure(state="normal")
            self._set_conn("连接失败", C_ERR)
            self.log(f"连接失败：{e}")
            messagebox.showerror("连接失败", str(e), parent=self.root)

        self._bg(work, ok, err)

    # -------------------------------------------------- 机器码
    def _read_machine(self):
        if self.node is None:
            messagebox.showwarning("未连接", "请先连接设备 MQTT。", parent=self.root)
            return
        self.btn_read.configure(state="disabled")
        self.log("读取机器码…")

        def work():
            return self.node.request_ok(topics.SYSTEM_REQ, topics.SYSTEM_RES,
                                        "machine_code", {}, timeout=15.0)

        def ok(data):
            self.btn_read.configure(state="normal")
            pi = str(data.get("pi_serial") or "")
            self.var_pi.set(pi)
            if self.var_dev.get():
                self._saved_pi = pi
                self.var_pi.set("*")
            self.var_mid.set(str(data.get("machine_id") or ""))
            self.var_mac.set("、".join(data.get("macs") or []))
            cams = []
            for item in data.get("cameras") or []:
                serial = (item.get("serial") if isinstance(item, dict)
                          else item)
                serial = str(serial or "").strip().lower()
                if serial and serial not in cams:
                    cams.append(serial)
            self.txt_cams.delete("1.0", "end")
            self.txt_cams.insert("1.0", "\n".join(cams))
            self.log(f"读取成功：Pi={pi or '-'}，相机 {len(cams)} 台。")
            if data.get("scan_error"):
                self.log(f"相机扫描错误：{data['scan_error']}")
                messagebox.showwarning("相机扫描异常",
                                       f"设备报告：{data['scan_error']}",
                                       parent=self.root)
            if len(cams) < 2:
                self.log("警告：相机少于 2 台，正常设备应有 2 台。")
            if not pi:
                self.log("警告：没有读到 Pi Serial；若在开发机上，"
                         "可勾选“Pi 不绑定”。")

        def err(e):
            self.btn_read.configure(state="normal")
            self.log(f"读取失败：{e}")
            messagebox.showerror("读取失败", str(e), parent=self.root)

        self._bg(work, ok, err)

    # -------------------------------------------------- 生成
    def _generate(self):
        dev = bool(self.var_dev.get())
        pi = "*" if dev else self.var_pi.get().strip().lower()
        cams = parse_cameras(self.txt_cams.get("1.0", "end"))
        if dev and not cams:
            cams = ["sim0001", "sim0002"]
            self.txt_cams.delete("1.0", "end")
            self.txt_cams.insert("1.0", "\n".join(cams))

        if not pi:
            messagebox.showerror("缺少 Pi Serial",
                                 "请先读取机器码，或勾选“Pi 不绑定（开发用 *）”。",
                                 parent=self.root)
            return
        if not cams:
            messagebox.showerror("缺少相机", "至少需要一个相机序列号。",
                                 parent=self.root)
            return

        unit = self.var_unit.get().strip()
        if not unit:
            messagebox.showerror("缺少编号", "请填写客户/整机编号。",
                                 parent=self.root)
            return

        issued = self.var_issued.get().strip()
        expires = self.var_expires.get().strip() or None
        try:
            datetime.date.fromisoformat(issued)
            if expires:
                datetime.date.fromisoformat(expires)
        except ValueError:
            messagebox.showerror("日期格式错误",
                                 "日期应为 YYYY-MM-DD，例如 2026-12-10。",
                                 parent=self.root)
            return

        features = ["measure"]
        if self.var_feat_modbus.get():
            features.append("modbus")

        key_path = self.var_key.get().strip()
        out_path = self.var_out.get().strip()
        if not key_path or not Path(key_path).expanduser().exists():
            messagebox.showerror("私钥不存在",
                                 f"找不到私钥：\n{key_path}\n\n先运行 tools/make_keys.py。",
                                 parent=self.root)
            return
        if not out_path:
            messagebox.showerror("缺少输出路径", "请选择 license.lic 保存位置。",
                                 parent=self.root)
            return
        if Path(out_path).exists():
            if not messagebox.askyesno("覆盖确认",
                                       f"文件已存在，是否覆盖？\n{out_path}",
                                       parent=self.root):
                return

        payload = build_payload(pi, cams, unit, issued, expires, features)
        self.btn_gen.configure(state="disabled")
        self.log(f"签发中：Pi={pi}，相机={', '.join(sorted(payload['cameras']))}")

        def work():
            out = sign_license(payload, key_path, out_path)
            try:
                state = verify_license(out, pi, payload["cameras"])
            except Exception as e:      # 自检失败不阻止文件生成
                state = {"valid": False, "reason": f"自检异常：{e}"}
            return out, state

        def ok(result):
            out, state = result
            self.btn_gen.configure(state="normal")
            self._save_settings()
            self.log(f"已生成：{out}")
            if state.get("valid"):
                self.log("自检通过：签名、Pi 绑定、相机绑定均正确。")
                messagebox.showinfo(
                    "生成成功",
                    f"license 已生成：\n{out}\n\n"
                    f"客户/整机：{unit}\n"
                    f"Pi Serial：{pi}\n"
                    f"相机：{', '.join(payload['cameras'])}\n"
                    + ("有效期：永久" if not expires else f"有效期：{expires}"),
                    parent=self.root)
            else:
                self.log(f"自检未通过：{state.get('reason')}")
                messagebox.showwarning(
                    "文件已生成，但自检未通过",
                    f"license 已写入：\n{out}\n\n"
                    f"原因：{state.get('reason') or '-'}\n\n"
                    f"常见原因：私钥与 common/public_key.py 不匹配。",
                    parent=self.root)

        def err(e):
            self.btn_gen.configure(state="normal")
            self.log(f"生成失败：{e}")
            messagebox.showerror("生成失败", str(e), parent=self.root)

        self._bg(work, ok, err)

    # -------------------------------------------------- 杂项
    def _on_license_mode(self):
        if self.var_dev.get():
            current = self.var_pi.get().strip()
            if current and current != "*":
                self._saved_pi = current
            self.ent_pi.configure(state="disabled")
            self.var_pi.set("*")
        else:
            self.ent_pi.configure(state="normal")
            if self.var_pi.get().strip() == "*":
                self.var_pi.set(self._saved_pi or "")

    def _pick_key(self):
        path = filedialog.askopenfilename(
            title="选择授权私钥", parent=self.root,
            initialdir=str(Path(self.var_key.get()).expanduser().parent),
            filetypes=[("PEM 私钥", "*.pem"), ("所有文件", "*.*")])
        if path:
            self.var_key.set(path)

    def _pick_out(self):
        path = filedialog.asksaveasfilename(
            title="保存 license.lic", parent=self.root,
            initialdir=str(Path(self.var_out.get()).expanduser().parent),
            initialfile="license.lic",
            defaultextension=".lic",
            filetypes=[("License", "*.lic"), ("所有文件", "*.*")])
        if path:
            self.var_out.set(path)

    def _on_close(self):
        self._closed = True
        self._save_settings()
        if self.node is not None:
            try:
                self.node.stop()
            except Exception:
                pass
            self.node = None
        try:
            self.root.destroy()
        except Exception:
            pass


def time_text():
    return datetime.datetime.now().strftime("%H:%M:%S")


def main():
    parser = argparse.ArgumentParser(description="CamDepth 授权签发工具")
    parser.add_argument("--smoke", type=float, default=0.0,
                        help="启动 N 秒后自动关闭（冒烟测试用）")
    args = parser.parse_args()

    if serialization is None:
        root = tk.Tk()
        root.withdraw()
        messagebox.showerror(
            "缺少依赖",
            "需要 cryptography：\n\npip install cryptography",
            parent=root)
        root.destroy()
        return 1

    root = tk.Tk()
    LicenseTool(root, smoke=args.smoke)
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
