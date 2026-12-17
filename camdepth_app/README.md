# camdepth_app — 双相机深度测量（出厂受控版）

树莓派 4B 单机部署：后端一个进程（配置 + 相机 + 测量核心 + Modbus/PLC），
界面是普通 Tk 程序。授权由厂商在 PC 上签发的 `license.lic` 决定，
设备端只做本地验签。

## 目录

```
camdepth_app/
├── backend/            后端（需要保护、打包发布）
│   ├── main.py         单进程入口：config + camera + modbus + system
│   ├── camera.py       相机采集/预览/测量/校准（调用 core.gate）
│   ├── modbus.py       Modbus RTU 从站，PLC 触发→测量→写 40003/40004
│   └── config_service.py 配置读写 + config/req MQTT 适配
├── core/               测量核心（保护重点）
│   ├── measure.py      测距/拟合/切平面算法
│   ├── cut_plane.py    拟合依赖
│   └── gate.py         授权门禁：所有算法入口都从这里走
├── common/             公共模块
│   ├── license.py      授权文件解析 + RSA 验签 + 机器绑定
│   ├── machine_code.py Pi Serial / MAC / 相机序列号
│   ├── public_key.py   厂商公钥（由 tools/make_keys.py 生成）
│   ├── mqtt_node.py    MQTT 节点封装
│   └── topics.py       主题定义
├── ui/main.py          Tk 界面（可明文运行，也可打成单文件）
├── tools/              仅厂商 PC 使用，不随设备发布
│   ├── license_gui.py       ★ 图形化签发工具：连接 MQTT → 读机器码 → 生成 license.lic
│   ├── license_tool.cmd     Windows 双击启动上面的 GUI
│   ├── make_keys.py         生成密钥对，写公钥进 common/（一次性）
│   ├── read_machine_code.py 命令行读取设备机器码（自动化用）
│   ├── make_license.py      命令行签发 license.lic（自动化用）
│   └── verify_license.py    命令行校验 license.lic
├── deploy/             构建与部署资产
│   ├── build_pi.sh         后端 Nuitka 打包（只编译自己的代码）
│   ├── build_cython.sh     后端 Cython 打包（不用 Nuitka 的备选方案）
│   ├── build_ui_pi.sh      UI Nuitka 单文件打包
│   ├── camdepth-backend.service
│   ├── camdepth-backend-cython.service
│   ├── start-ui-kiosk.sh    UI 开机直显（--kiosk）启动脚本
│   ├── camdepth-ui.desktop
│   └── mosquitto-camdepth.conf
├── docs/deploy_pi.md   树莓派部署与打包说明
└── tests/              单元测试与手工联调脚本
```

## 开发机快速验证

```powershell
# 1. 生成过密钥后，签发一份开发 license（Pi Serial 用 *，相机用 SIM0001/2）
python tools/make_license.py --dev --unit DEV-TEST --out dev_license.lic

# 2. 启动后端（模拟相机，本机需有 mosquitto 监听 127.0.0.1:1883）
python backend/main.py --simulate --license dev_license.lic --config tests/tmp_cam_config.enc

# 3. 另开一个终端启动界面
python ui/main.py
```

没有 license 时后端仍然启动，但只枚举相机：不打开采集、不计算，
Modbus 40001=3，界面显示“设备未就绪，请联系供应商”。

## 授权流程（出厂）

1. 在厂商 PC 上运行一次 `python tools/make_keys.py`。
   私钥默认存到 `~/.camdepth/keys/license_private.pem`，**离线保管**；
   公钥自动写入 `common/public_key.py`，随后编译进后端。
2. 设备装配完成、能启动后端后，在厂商 PC 上打开图形化工具：

   ```powershell
   python tools\license_gui.py
   # 或直接双击 tools\license_tool.cmd
   ```

   界面里依次：填设备 IP → 连接 → 读取机器码 → 填客户/整机编号 →
   生成 `license.lic`（生成后自动用设备端公钥自检）。

   > 需要批量/脚本化时，仍可用命令行版本：
   > `read_machine_code.py` + `make_license.py`，参数见各自 `--help`。

3. 把 `license.lic` 放到设备上，例如 `/etc/camdepth/license.lic`，
   后端用 `--license /etc/camdepth/license.lic` 或环境变量
   `CAM_DEPTH_LICENSE=/etc/camdepth/license.lic` 指定。
4. 重启后端。授权状态可在界面或 `camdepth/v1/license/state` 查看。

授权文件绑定 **Pi Serial + 相机序列号**；MAC 只作辅助信息展示，不参与判定。
运行中删除/替换 license 会在下一次运算入口立即失效；恢复后自动重新授权。
授权**永久有效，不读取系统时间**（Pi 4B 没有 RTC，时间不准不影响校验）；
license 不写日期字段，旧文件里若带 `issued`/`expires` 只参与验签、不做时间判断。
`pi: "*"` 通配只允许 `--dev` 签发、且只被 `--simulate` 后端接受；
`CAM_DEPTH_PI_SERIAL` 覆盖仅在源码调试时生效，打包后的程序会忽略它。

## 授权边界（重要）

- 私钥只在厂商 PC，设备镜像里只有公钥，破解者无法伪造 license。
- 授权判断只发生在后端本地；MQTT 上的 `license/state` 仅用于显示。
- `core/` 与后端一起用 Nuitka 打包发布；`ui/` 可明文运行，也可用
  `deploy/build_ui_pi.sh` 打成单文件（单文件里不含 `core/`）。
- 配置文件仍然使用原有加密格式（PBKDF2 + encrypt-then-HMAC）；
  未授权时相机序列号列表为空，配置保持锁定（fail closed）。
- 机器码（Pi Serial、MAC、相机序列号）不保密，通过 `system/req`
  公开读取，方便生产与售后。
- 定位：防止普通拷贝/改配置绕过，不防有 root、会逆向的专业破解。

## MQTT 主题

| 主题 | 方向 | 说明 |
| --- | --- | --- |
| `camdepth/v1/config/req|res` | UI ↔ 后端 | 配置读写 |
| `camdepth/v1/config/ready` | 后端 → UI | 配置加载状态 |
| `camdepth/v1/camera/req|res` | UI ↔ 后端 | 测量/校准/探测等动作 |
| `camdepth/v1/camera/{A,B}/frame|status` | 后端 → UI | 预览帧与状态 |
| `camdepth/v1/camera/inventory` | 后端 → UI | 发现的相机与绑定 |
| `camdepth/v1/modbus/status|registers` | 后端 → UI | 从站状态与寄存器快照 |
| `camdepth/v1/system/req|res` | 生产工具 ↔ 后端 | `machine_code` / `license` / `state` |
| `camdepth/v1/license/state` | 后端 → UI | 授权状态（仅展示） |
| `camdepth/v1/log/{service}` | 后端 → 任意 | 日志 |

测量值不再经过 MQTT：PLC 触发后由 ModbusBridge 直接调用相机服务，
校验授权后直接写 40003/40004。

## 测试

```powershell
python -m unittest discover -s tests -v
python tests/manual_hotswap.py      # 需先启动后端 + mosquitto
```

## 发布打包（在树莓派上）

```bash
# 后端：standalone 文件夹，只编译 backend/core/common 等自有代码
bash deploy/build_pi.sh
# 产物：dist-backend/main.dist/camdepth-backend

# 界面：单文件（可选；UI_COMPRESS=1 体积更小、构建更慢）
bash deploy/build_ui_pi.sh
# 产物：dist-ui/camdepth-ui
```

标准库和第三方纯 Python 包以字节码打包，不参与 C 编译；
Nuitka 的增量缓存保留在 `dist-backend/main.build/`，日常改代码不必 `CLEAN=1`。
完整说明见 `docs/deploy_pi.md`。

### 备选：后端 Cython 方案（不用 Nuitka）

在装好依赖的 venv 里执行（需要 `gcc`、`python3-dev`、`pip install cython setuptools`）：

```bash
bash deploy/build_cython.sh
# 产物：dist-backend/  （15 个 .so + 各包 __init__.py + run_backend.py）
```

只编译 `backend/`、`core/`、`common/`、`cam_config.py`、`modbus_rtu.py`，
numpy/cv2/paho/serial/vcamera 继续由 venv 提供；部署后 systemd 用
`deploy/camdepth-backend-cython.service`（`venv/bin/python run_backend.py ...`）。
`common/paths.py` 的 `is_compiled()` 已能识别 `.so` 扩展，Pi 绑定与环境变量
覆盖规则在 Cython 打包版下与 Nuitka 版一致。

## 文档

- 树莓派打包含 systemd、mosquitto、自启动：见 `docs/deploy_pi.md`。
- Modbus 寄存器与 PLC 状态机沿用原 `../docs/modbus_comm.md`。
