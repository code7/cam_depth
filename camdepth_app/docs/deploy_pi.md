# 树莓派 4B 部署与打包

目标：单机运行 `camdepth-backend`（受保护、开机自启）和 `camdepth-ui`（Tk 界面，
桌面自动启动）。mosquitto 只监听本机，生产环境下不把 MQTT 暴露到局域网。

## 1. 系统依赖

以 Raspberry Pi OS Bookworm 64-bit（aarch64）为例：

```bash
sudo apt update
sudo apt install -y python3-venv python3-pip python3-dev python3-tk \
                    mosquitto mosquitto-clients \
                    libgl1 libglib2.0-0 \
                    libusb-1.0-0 libusb-1.0-0-dev \
                    build-essential gcc g++ patchelf ccache

# 可选：用 clang 编译 C（构建时 CLANG=1）
sudo apt install -y clang
```

> 相机 SDK 运行时会 `dlopen("libusb-1.0.so")`。这一步由厂商的
> `vcamera/libtycam.so` 完成，**即使只接网口（GigE）相机也会尝试加载**，
> 所以新系统上通常都要装。Debian 的运行包只提供
> `libusb-1.0.so.0`，不带 `.so` 这个开发用软链；`libusb-1.0-0-dev`
> 才会提供。如果不想装开发包，也可以手动建软链：
>
> ```bash
> sudo ln -sf /usr/lib/aarch64-linux-gnu/libusb-1.0.so.0 \
>             /usr/lib/aarch64-linux-gnu/libusb-1.0.so
> sudo ldconfig
> ```
>
> 路径因系统而异，可用 `find /usr/lib -name 'libusb-1.0.so.0*'` 确认。

相机 SDK 用厂商提供的 wheel（示例）：

```bash
pip install /path/to/vcamera_python-26.1.10-cp313-cp313-linux_aarch64.whl
```

> wheel 的 `cp313` 必须和构建机的 Python 版本一致，先 `python3 -VV` 确认。
> 公钥验签是纯标准库实现，**设备上不需要 cryptography**。
> cryptography 只在厂商 PC 的 `tools/` 里使用。

## 2. mosquitto 只监听本机

`/etc/mosquitto/conf.d/camdepth.conf`（模板见 `deploy/mosquitto-camdepth.conf`）：

```conf
listener 1883 127.0.0.1
allow_anonymous true
```

```bash
sudo systemctl restart mosquitto
sudo systemctl enable mosquitto
```

出厂配置机器码时，可临时把监听改成 `0.0.0.0` 或加一条 LAN listener，
签完 license 后再改回 `127.0.0.1` 并重启。

## 3. 目录与授权文件

建议布局：

```
/opt/camdepth/
├── backend/            # build_pi.sh 的产物
├── ui/                 # build_ui_pi.sh 的单文件，或明文 ui/
├── config/cam_config.enc
└── license.lic
```

或把 license 放系统位置：

```bash
sudo install -d -m 755 /etc/camdepth
sudo install -m 644 license.lic /etc/camdepth/license.lic
```

后端通过 `--license` 或 `CAM_DEPTH_LICENSE` 找到它。授权文件丢失/损坏时
设备进入严格模式，不会使用旧测量值。

> 打包版的默认查找路径是「可执行文件所在目录」：即
> `backend/config/cam_config.enc` 和 `backend/license.lic`。
> 生产环境建议始终显式指定（systemd 服务文件已经这样配置）：
>
> ```bash
> camdepth-backend --config /opt/camdepth/config/cam_config.enc
> # 或
> CAM_DEPTH_LICENSE=/etc/camdepth/license.lic camdepth-backend
> ```

## 4. 打包后端（在 Pi 上构建）

开发 PC 是 Windows，无法交叉编译 Linux ARM；请在 Pi 上构建。
**构建机的系统镜像要和量产设备一致**（同 glibc、同 Python 版本）。

```bash
cd ~/camdepth_app

# 首次
python3 -m venv ~/camdepth-build
source ~/camdepth-build/bin/activate
pip install --upgrade pip
pip install nuitka ordered-set zstandard
pip install -r requirements.txt
pip install /path/to/vcamera_python-*-linux_aarch64.whl

# 构建（每次重新进入终端后都要先 activate）
bash deploy/build_pi.sh
```

产物：

```
dist-backend/main.dist/camdepth-backend
```

可调参数：

| 环境变量 | 作用 |
| --- | --- |
| `JOBS=2` | 降低并行编译数，内存不足时用 |
| `CLANG=1` | 用 clang 代替 gcc |
| `CLEAN=1` | 删除 `dist-backend/` 彻底重建 |

### 为什么快

`build_pi.sh` 让 Nuitka 只编译我们自己的代码：

- 标准库：Nuitka 自动以字节码打包，不编译；
- `numpy` / `cv2` / `paho` / `vcamera` 的纯 Python 层：
  `--noinclude-custom-mode=包:bytecode`，同样不编译；
- 只有 `backend/`、`core/`、`common/`、`cam_config`、`modbus_rtu` 会被 C 编译。

不要对受保护代码使用 `:bytecode`——字节码可以被反编译。

### 增量编译

Nuitka 的增量状态在 `dist-backend/main.build/`。日常改代码直接重新运行脚本即可，
**不要每次 `rm -rf dist`**；只有换 Python/依赖或构建异常时才 `CLEAN=1`。

### 部署

```bash
sudo install -d /opt/camdepth/backend
sudo cp -a dist-backend/main.dist/. /opt/camdepth/backend/
sudo systemctl restart camdepth-backend
```

## 4.1 备选：Cython 编译后端（不用 Nuitka）

思路：只用 Cython 把自有代码编译成原生扩展（`.so`），第三方库仍由 venv 提供。

```bash
# 在构建用的 venv 里（与运行设备同 Python 版本/镜像）
pip install cython setuptools
pip install -r requirements.txt
pip install /path/to/vcamera_python-*-linux_aarch64.whl

# 系统需要 C 编译器（若未装）
sudo apt install -y build-essential python3-dev

bash deploy/build_cython.sh
# 产物：dist-backend/
#   backend/*.so  core/*.so  common/*.so  cam_config.*.so  modbus_rtu.*.so
#   backend/__init__.py  core/__init__.py  common/__init__.py
#   run_backend.py
```

可调环境变量：`JOBS=2`（降低并行编译数）、`STRIP=0`（不裁剪符号表）、
`OUT=/path`（改输出目录）、`KEEP=1`（保留 `build-cython/` 便于排查）。
构建会检查产物里不残留 `.py` 源码（`__init__.py` 与启动器除外）。

部署（venv 放在 `/opt/camdepth/venv`）：

```bash
sudo install -d /opt/camdepth/backend
sudo cp -a dist-backend/. /opt/camdepth/backend/
sudo cp deploy/camdepth-backend-cython.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl restart camdepth-backend
```

`camdepth-backend-cython.service` 的启动命令是：

```ini
ExecStart=/opt/camdepth/venv/bin/python /opt/camdepth/backend/run_backend.py --config /opt/camdepth/config/cam_config.enc
```

注意点：

- `.so` 绑定 **Python 版本 + 架构**（如 `cp313-aarch64`），换 Python 版本必须重编；
  构建机的 Python 版本、系统镜像要和设备一致。
- `common/paths.py` 的 `is_compiled()` 会把 `.so` 识别为打包模式：默认配置/授权
  路径按启动入口所在目录计算（即 `/opt/camdepth/backend/`），因此生产环境仍按
  systemd 里的 `--config` 与 `CAM_DEPTH_LICENSE` 显式指定最稳妥。
- Cython 保护强度属“中等”：没有 `.pyc`、源码变成原生二进制，但常量/字符串
  仍可被提取；需要更强保护时可把 `core/` 单独改用 PyArmor Pro BCC（二选一，
  不要对同一模块重复处理）。

## 5. 打包界面（可选，单文件）

界面不含 `core/`，只通过 MQTT 和后端通信。打包只是为了设备端不依赖 Python 环境。

```bash
bash deploy/build_ui_pi.sh
```

产物：

```
dist-ui/camdepth-ui
```

可调参数：

| 环境变量 | 作用 |
| --- | --- |
| `UI_COMPRESS=1` | 启用 onefile 压缩，体积更小、构建更慢；发布版建议开启 |
| `APP_VER=1.0.1` | 同时更换首次解压的缓存目录 |
| `JOBS=2` / `CLANG=1` / `CLEAN=1` | 同后端 |

部署：

```bash
sudo install -d /opt/camdepth/ui
sudo install -m 0755 dist-ui/camdepth-ui /opt/camdepth/ui/camdepth-ui
```

首次启动会把自身解压到 `~/.cache/camdepth-ui-<版本>`，约几秒。
升级后如行为异常，删除该缓存目录再启动。

> 也可以不打包，直接把 `ui/main.py` + `common/` + `cam_config.py` 放上去，
> 用系统 Python 运行；这样现场改界面方便，但设备需要装 Python 和依赖。

## 6. systemd 后端服务

`deploy/camdepth-backend.service` 拷贝到 `/etc/systemd/system/`：

```bash
sudo cp deploy/camdepth-backend.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now camdepth-backend
journalctl -u camdepth-backend -f
```

服务文件里已设置：

- `ExecStart=/opt/camdepth/backend/camdepth-backend`
- `CAM_DEPTH_LICENSE=/etc/camdepth/license.lic`
- `Restart=always`
- 工作目录 `/opt/camdepth`

## 7. 界面开机直显（Kiosk，不进入桌面）

当前 Raspberry Pi OS（Debian 13 / Trixie 桌面）默认是 **Wayland + labwc** 会话并自动
登录到桌面。Tk 界面本质是 X11 程序（在 Wayland 会话里经 XWayland 运行）。下面两种
方式任选，推荐方案 A：启动最快、资源最省、真正不进入桌面。

### 方案 A（推荐）：Console Autologin + startx 只跑 UI

不启动 labwc/桌面面板，tty1 自动登录后直接用 Xorg 拉起 Tk 全屏界面。

```bash
# 1) 确认 X11 启动组件（桌面镜像一般已自带）
sudo apt install -y xserver-xorg xinit x11-xserver-utils

# 2) 中文字体（否则中文可能显示成方块）
sudo apt install -y fonts-noto-cjk

# 3) 部署启动脚本
sudo install -Dm755 deploy/start-ui-kiosk.sh /opt/camdepth/ui/start-ui-kiosk.sh
#    默认用 /opt/camdepth/venv/bin/python /opt/camdepth/ui/main.py；
#    如果 UI 是打包版（Nuitka/PyInstaller），把脚本最后一行改成：
#    exec /opt/camdepth/ui/camdepth-ui --kiosk --mqtt-host 127.0.0.1

# 4) 切到文本控制台自动登录
sudo raspi-config
#    System Options → Boot / Auto Login → Console Autologin（文本控制台自动登录）
```

在 `pi` 用户下配置自动启动（`~/.xinitrc` 与 `~/.bash_profile`）：

```bash
cat > ~/.xinitrc <<'EOF'
#!/bin/sh
exec /opt/camdepth/ui/start-ui-kiosk.sh
EOF
chmod +x ~/.xinitrc

cat >> ~/.bash_profile <<'EOF'
if [ -z "$DISPLAY" ] && [ "$(tty)" = "/dev/tty1" ]; then
  exec startx -- -nocursor
fi
EOF
```

`--kiosk` 模式会 `overrideredirect(True)` 铺满整屏并隐藏鼠标指针；因为不启动窗口
管理器，全屏不依赖 WM 的 EWMH 提示。UI 退出后 tty1 会自动重新登录并再次拉起界面
（天然的重启恢复）。临时维护可 SSH 登录后 `pkill -f ui/main.py`，或临时注释
`~/.bash_profile` 里的 `startx` 行。

### 方案 B：保留 labwc 会话，autostart 全屏启动

仍自动登录桌面会话，但不显示桌面窗口，直接把 UI 拉满全屏：

```bash
mkdir -p ~/.config/labwc
cat >> ~/.config/labwc/autostart <<'EOF'
/opt/camdepth/ui/start-ui-kiosk.sh &
EOF
```

如果面板/桌面图标仍然出现：查看 `/etc/xdg/labwc/autostart`（以及
`~/.config/labwc/autostart`）里启动面板和桌面管理器的行并注释掉（不同镜像里
进程名可能是 `lxpanel-pi`、`wf-panel-pi`、`pcmanfm-pi` 等），或在启动脚本前
`pkill` 对应进程。Tk 在 Wayland 下经 XWayland 运行，如遇焦点/全屏异常，改用
方案 A 更稳。

### 普通桌面模式（调试/开发用）

`deploy/camdepth-ui.desktop` 仍可放到 `~/.config/autostart/` 作为普通自启动，
文件里默认是打包版 `Exec=/opt/camdepth/ui/camdepth-ui`；明文版改成
`Exec=python3 /opt/camdepth/ui/main.py`。

> 后端始终由 `camdepth-backend.service` 独立管理，UI 只通过本机 MQTT
> （127.0.0.1）与后端通信，两者启动方式互不影响。

## 8. 换 license / 返修

1. 在厂商 PC 上运行 `python tools/license_gui.py`（或双击
   `tools/license_tool.cmd`）：连接设备 MQTT → 读取机器码 → 生成 license。
   批量/脚本场景仍可用 `tools/read_machine_code.py` + `tools/make_license.py`。
2. 覆盖设备上的 `license.lic`，无需重启：后端会在下一次运算前检测
   文件变化（mtime/size/ctime/inode）并重新验签；界面状态最多延迟一个轮询周期。
   授权永久有效、不依赖系统时间，树莓派没接 RTC 或时间不准也不影响校验。

换相机后必须重新签发（license 绑定相机序列号）。

## 9. 现场故障排查

| 现象 | 检查 |
| --- | --- |
| 界面“设备未就绪，请联系供应商” | `license.lic` 是否存在、Pi Serial/相机是否匹配；看 `journalctl` 里的 `[backend]` 日志 |
| 40001=3 且一直不恢复 | 未授权时这是预期行为；授权恢复后会自动清零 |
| 40001=3 且日志有“配置文件损坏” | 恢复 `cam_config.enc`（重新下发/从备份还原）；损坏时不会用默认参数出数 |
| 40001=3 但授权正常 | 相机未就绪/断流；看 `camera/{A,B}/status` |
| Modbus 无响应 | RS-485 设备名、站号、波特率；`ls /dev/ttySC*` 或 `/dev/ttyUSB*` |
| UI 连不上 | mosquitto 是否在跑；UI 与后端是否用同一 `MQTT_HOST/PORT` |
| 后端启动报缺少 `.so` | 构建时漏了 `--include-package-data=vcamera`；重新构建 |
| `Failed loading lib: libusb-1.0.so` | 该日志来自 `vcamera/libtycam.so`（USB3 Vision），装 `libusb-1.0-0` 并补 `.so` 软链（见第 1 节） |
| `mDNS: failed to open socket on iface eth0` | 5353 端口被 avahi 占用；先停 avahi 再重启后端。见下方说明 |
| 目标机报 `GLIBC_2.xx not found` | 构建机系统比目标机新；换同版本镜像构建 |
| 单文件 UI 启动很慢 | 首次解压；确认 `--onefile-tempdir-spec` 生效并保留缓存目录 |

### 相机 SDK 依赖检查

```bash
# 主程序和 SDK 的 .so 是否还有未解析依赖
ldd /opt/camdepth/backend/camdepth-backend | grep "not found" || echo "主程序依赖 OK"

for f in /opt/camdepth/backend/vcamera/*.so /opt/camdepth/backend/vcamera/*.so.*; do
  [ -e "$f" ] || continue
  ldd "$f" | grep "not found" && echo "  ^ 缺少依赖：$f"
done

# libusb 是否可被 dlopen（需要不带版本号的 .so）
ldconfig -p | grep libusb
ls -l /usr/lib/*/libusb-1.0.so* 2>/dev/null
```

### mDNS 报错

`mDNS: failed to open socket on iface eth0` 由 `vcamera/libtycam.so` 的
GigE Vision 发现线程打印。最常见原因是 **5353/UDP 已被 `avahi-daemon` 占用**，
SDK 自己 bind 失败，于是发现不到网口相机。其余可能：

- 接口没有加入组播；
- 相机不在同一网段，或网线/交换机不支持组播。

先确认相机是否仍能枚举：

```bash
journalctl -u camdepth-backend -n 100 | grep -i -E "camera|serial|inventory"
# 或
mosquitto_sub -h 127.0.0.1 -t 'camdepth/v1/camera/inventory' -C 1 -W 5
```

能看到相机序列号，说明这个 mDNS 报错不影响测量，可以忽略。
如果枚举不到，再检查：

```bash
systemctl status avahi-daemon --no-pager
ss -lunp | grep 5353
ip -br addr show eth0
```

如果确认是 avahi 占用、且没有别的服务依赖 mDNS，可临时停掉再试：

```bash
sudo systemctl disable --now avahi-daemon avahi-daemon.socket
```

后端由 systemd 以 root 运行；排查网络权限问题时不要用普通用户手动启动。

## 10. 验证清单

```bash
# 后端启动日志应包含授权结果与相机枚举
journalctl -u camdepth-backend -n 50

# 查看授权状态
mosquitto_sub -h 127.0.0.1 -t 'camdepth/v1/license/state' -C 1

# 读取机器码
python tools/read_machine_code.py --host 127.0.0.1 --out machine.json
```

发布前按 `tests/` 里的用例覆盖：无 license、错误 Pi、错误相机、运行中删除
license、配置损坏、UI 重启、相机断流。
