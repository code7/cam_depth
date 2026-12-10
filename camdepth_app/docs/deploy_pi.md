# 树莓派 4B 部署与打包

目标：单机运行 `camdepth-backend`（受保护、开机自启）和 `camdepth-ui`（Tk 界面，
桌面自动启动）。mosquitto 只监听本机，生产环境下不把 MQTT 暴露到局域网。

## 1. 系统依赖

以 Raspberry Pi OS Bookworm 64-bit（aarch64）为例：

```bash
sudo apt update
sudo apt install -y python3-venv python3-pip mosquitto mosquitto-clients \
                    libgl1 libglib2.0-0 build-essential patchelf
```

相机 SDK 用厂商提供的 wheel（示例）：

```bash
pip install /path/to/vcamera_python-26.1.10-cp313-cp313-linux_aarch64.whl
```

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
├── backend/            # Nuitka 产物（或源码 + venv）
├── ui/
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

## 4. 打包后端（在 Pi 上构建）

开发 PC 是 Windows，无法交叉编译 Linux ARM；请在 Pi 上构建一次。

```bash
pip install nuitka ordered-set zstandard
cd /opt/camdepth
bash deploy/build_pi.sh
```

`build_pi.sh` 的等价命令：

```bash
python -m nuitka \
  --standalone --assume-yes-for-downloads \
  --enable-plugin=numpy \
  --include-package=backend --include-package=core \
  --include-package=common --include-package=cam_config \
  --include-package=modbus_rtu \
  --include-package=vcamera \
  --include-package-data=vcamera \
  --output-dir=dist --output-filename=camdepth-backend \
  backend/main.py
```

也可以先只做 Cython 保护 `core/`：

```bash
pip install cython
# 对 core/*.py 执行 cythonize -3 -i，然后删除对应的 .py 源文件
```

Nuitka standalone 的 `dist/main.dist/` 即发布目录；把 `main.bin` 重命名为
`camdepth-backend` 便于 systemd 引用。

## 5. systemd 后端服务

`deploy/camdepth-backend.service` 拷贝到 `/etc/systemd/system/`：

```bash
sudo cp deploy/camdepth-backend.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now camdepth-backend
journalctl -u camdepth-backend -f
```

服务文件里已设置：

- `CAM_DEPTH_LICENSE=/etc/camdepth/license.lic`
- `Restart=always`
- 工作目录 `/opt/camdepth`

## 6. 界面自启动

桌面会话（LXDE/Wayfire 等）下把 `deploy/camdepth-ui.desktop` 放到
`~/.config/autostart/`：

```bash
install -Dm644 deploy/camdepth-ui.desktop ~/.config/autostart/camdepth-ui.desktop
```

如果现场是 kiosk 模式，也可以由 systemd + `xinit` 启动，或在
`/etc/xdg/autostart/` 放同一文件。

## 7. 换 license / 返修

1. 在厂商 PC 上运行 `python tools/license_gui.py`（或双击
   `tools/license_tool.cmd`）：连接设备 MQTT → 读取机器码 → 生成 license。
   批量/脚本场景仍可用 `tools/read_machine_code.py` + `tools/make_license.py`。
2. 覆盖设备上的 `license.lic`，无需重启：后端会在下一次运算前检测
   mtime/size 变化并重新验签；界面状态最多延迟一个轮询周期。

换相机后必须重新签发（license 绑定相机序列号）。

## 8. 现场故障排查

| 现象 | 检查 |
| --- | --- |
| 界面“设备未就绪，请联系供应商” | `license.lic` 是否存在、Pi Serial/相机是否匹配；看 `journalctl` 里的 `[backend]` 日志 |
| 40001=3 且一直不恢复 | 未授权时这是预期行为；授权恢复后会自动清零 |
| 40001=3 且日志有“配置文件损坏” | 恢复 `cam_config.enc`（重新下发/从备份还原）；损坏时不会用默认参数出数 |
| 40001=3 但授权正常 | 相机未就绪/断流；看 `camera/{A,B}/status` |
| Modbus 无响应 | RS-485 设备名、站号、波特率；`ls /dev/ttySC*` 或 `/dev/ttyUSB*` |
| UI 连不上 | mosquitto 是否在跑；UI 与后端是否用同一 `MQTT_HOST/PORT` |

## 9. 验证清单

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
