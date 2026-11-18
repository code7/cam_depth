# -*- coding: utf-8 -*-
"""统一启动器：按顺序拉起配置、相机、Modbus、UI 四个进程。

也可只启动部分服务，例如：:

    python launcher.py --only config,camera --simulate
    python launcher.py --simulate
"""

import argparse
import os
import signal
import subprocess
import sys
import time
import traceback

# 编译后每个子进程都是同一个独立 exe；开发运行时则重新执行本脚本。
IS_COMPILED = "__compiled__" in globals()
ROOT = (os.path.dirname(os.path.abspath(sys.argv[0])) if IS_COMPILED
        else os.path.dirname(os.path.abspath(__file__)))
SERVICES = ("config", "camera", "modbus", "ui")


def _resolve_self_exe():
    """定位当前可执行文件。

    Nuitka standalone 下 sys.executable 并不保证指向本 exe（可能是构建时的
    python.exe，也可能是根本不存在的路径），直接拿它去 Popen 会报
    FileNotFoundError。因此优先用 sys.argv[0]。
    """
    candidates = []
    argv0 = sys.argv[0] if sys.argv else ""
    if argv0:
        candidates.append(os.path.abspath(argv0))
    if sys.executable:
        candidates.append(os.path.abspath(sys.executable))
    for path in candidates:
        if os.path.isfile(path):
            return path
    return candidates[0] if candidates else ""


SELF_EXE = _resolve_self_exe()

_LOG_STREAM = None
_LOG_PATH = None


def _log_dir():
    path = os.environ.get("CAM_DEPTH_LOG_DIR")
    if not path:
        base = os.environ.get("LOCALAPPDATA") or os.path.expanduser("~")
        path = os.path.join(base, "CamDepth", "logs")
    return path


def log(message):
    """写日志文件；控制台可用时同时打印。"""
    if _LOG_STREAM is not None:
        try:
            _LOG_STREAM.write(message + "\n")
            _LOG_STREAM.flush()
        except (OSError, ValueError):
            pass
    if sys.stdout is not None and sys.stdout is not _LOG_STREAM:
        try:
            print(message, flush=True)
        except (OSError, ValueError):
            pass


def _configure_logging(role):
    """固定写一份日志文件：窗口模式下没有控制台，否则用户看不到任何报错。"""
    global _LOG_STREAM, _LOG_PATH

    try:
        log_dir = _log_dir()
        os.makedirs(log_dir, exist_ok=True)
        _LOG_PATH = os.path.join(log_dir, f"{role}.log")
        _LOG_STREAM = open(_LOG_PATH, "a", encoding="utf-8", buffering=1)
    except OSError:
        _LOG_PATH = os.path.join(ROOT, f"{role}.log")
        _LOG_STREAM = open(_LOG_PATH, "a", encoding="utf-8", buffering=1)

    # 没有控制台时，把 stdout/stderr 也接到日志上，保证 traceback 不丢
    if sys.stdout is None or sys.stderr is None:
        sys.stdout = _LOG_STREAM
        sys.stderr = _LOG_STREAM

    log(f"\n=== CamDepth [{role}] {time.strftime('%Y-%m-%d %H:%M:%S')} ===")
    log(f"log={_LOG_PATH}")
    log(f"compiled={IS_COMPILED} argv0={sys.argv[0]!r}")
    log(f"sys.executable={sys.executable!r}")
    log(f"SELF_EXE={SELF_EXE!r} ROOT={ROOT!r}")


def _detect_role(argv):
    """当前进程是启动器还是某个服务子进程。"""
    if "--_service" in argv:
        index = argv.index("--_service")
        if index + 1 < len(argv):
            return argv[index + 1]
    return "main"


def _run_service(name, host, port, simulate=False, ui_smoke=0):
    """静态导入服务入口，使 Nuitka 能把所有入口编译进同一 exe。"""
    if name == "config":
        from services.config_service import main as service_main
    elif name == "camera":
        from services.camera_service import main as service_main
    elif name == "modbus":
        from services.modbus_service import main as service_main
    elif name == "ui":
        from frontend.ui_main import main as service_main
    else:
        raise ValueError(f"未知服务：{name}")
    # 子服务入口各自使用 argparse；移除 launcher 私有参数并只转发
    # 当前服务真正支持的参数，避免二次解析时报“unrecognized arguments”。
    service_argv = [sys.argv[0], "--mqtt-host", host,
                    "--mqtt-port", str(port)]
    if name == "camera" and simulate:
        service_argv.append("--simulate")
    if name == "ui" and ui_smoke:
        service_argv.extend(["--smoke", str(ui_smoke)])
    if name == "config":
        service_argv.extend(["--config", os.path.join(ROOT, "config", "cam_config.enc")])
    sys.argv = service_argv
    service_main()


def _popen(name, host, port, simulate, ui_smoke):
    if IS_COMPILED:
        exe = SELF_EXE or os.path.abspath(sys.argv[0])
        if not os.path.isfile(exe):
            raise RuntimeError(f"无法定位可执行文件：{exe!r}")
        cmd = [exe, "--_service", name]
    else:
        cmd = [sys.executable, "-u", os.path.abspath(__file__),
               "--_service", name]
    cmd.extend(["--mqtt-host", host, "--mqtt-port", str(port)])
    env = dict(os.environ)
    env["PYTHONUNBUFFERED"] = "1"
    env["PYTHONIOENCODING"] = "utf-8"
    # 服务专属开关走环境变量：命令行上它们会被启动器自己的 argparse 拒绝。
    env.pop("CAM_DEPTH_SIMULATE", None)
    env.pop("CAM_DEPTH_UI_SMOKE", None)
    if simulate:
        env["CAM_DEPTH_SIMULATE"] = "1"
    if ui_smoke:
        env["CAM_DEPTH_UI_SMOKE"] = str(ui_smoke)
    flags = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
    return subprocess.Popen(cmd, cwd=ROOT, env=env, creationflags=flags)


def _ask_stop(proc):
    if proc.poll() is not None:
        return
    if os.name == "nt":
        try:
            proc.send_signal(signal.CTRL_BREAK_EVENT)
            return
        except Exception:
            pass
    try:
        proc.terminate()
    except Exception:
        pass


def main():
    _configure_logging(_detect_role(sys.argv[1:]))
    parser = argparse.ArgumentParser(description="深度相机系统统一启动器")
    parser.add_argument("--_service", choices=sorted(SERVICES),
                        help=argparse.SUPPRESS)
    parser.add_argument("--mqtt-host", default="127.0.0.1")
    parser.add_argument("--mqtt-port", type=int, default=1883)
    parser.add_argument("--only", default="config,camera,modbus,ui",
                        help="逗号分隔：config,camera,modbus,ui")
    parser.add_argument("--no-ui", action="store_true")
    parser.add_argument("--simulate", action="store_true",
                        help="相机服务使用合成深度图")
    parser.add_argument("--ui-smoke", type=int, default=0,
                        help="UI 运行 N 秒后自动退出（联调用）")
    args = parser.parse_args()

    # 子进程由 _popen 通过环境变量传入服务专属开关
    simulate = args.simulate or os.environ.get("CAM_DEPTH_SIMULATE") == "1"
    ui_smoke = args.ui_smoke or int(os.environ.get("CAM_DEPTH_UI_SMOKE") or 0)

    if args._service:
        try:
            _run_service(args._service, args.mqtt_host, args.mqtt_port,
                         simulate, ui_smoke)
            return 0
        except SystemExit as exc:
            code = exc.code if isinstance(exc.code, int) else 1
            log(f"[{args._service}] 退出 code={code}")
            return code
        except BaseException:
            log(f"[{args._service}] 启动失败：\n{traceback.format_exc()}")
            return 1

    order = [n.strip() for n in args.only.split(",") if n.strip()]
    if args.no_ui and "ui" in order:
        order.remove("ui")
    bad = [n for n in order if n not in SERVICES]
    if bad:
        parser.error(f"未知服务：{', '.join(bad)}")

    procs = []
    stopping = False

    def _stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, _stop)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _stop)

    for name in order:
        if stopping:
            break
        proc = _popen(name, args.mqtt_host, args.mqtt_port, simulate,
                      ui_smoke)
        procs.append((name, proc))
        log(f"[launcher] {name} 已启动 pid={proc.pid}")
        if name in ("config", "camera"):
            time.sleep(0.6)

    if not procs:
        return 0

    exit_code = 0
    try:
        while not stopping:
            for name, proc in procs:
                code = proc.poll()
                if code is not None:
                    log(f"[launcher] {name} 已退出 code={code}")
                    exit_code = code
                    stopping = True
                    break
            time.sleep(0.5)
    finally:
        # 逆序停止：UI → modbus → camera → config，配置服务最后退出，
        # 便于其把未保存的配置写回文件。
        for name, proc in reversed(procs):
            _ask_stop(proc)
        deadline = time.time() + 5
        for name, proc in reversed(procs):
            if proc.poll() is None:
                try:
                    proc.wait(timeout=max(0.1, deadline - time.time()))
                except Exception:
                    try:
                        proc.kill()
                    except Exception:
                        pass
        log("[launcher] 已全部停止")
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
