#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用 Cython 把后端自有代码编译成原生扩展（不依赖 Nuitka）。

只编译我们自己的模块：backend/、core/、common/、cam_config.py、modbus_rtu.py；
第三方库（numpy / cv2 / paho / serial / vcamera 等）不参与编译，由运行环境的
Python 提供。产物是一个目录，里面只有 ``.so``（Windows 上是 ``.pyd``）、
各包的 ``__init__.py``（仅 docstring）和一个极小的启动入口 ``run_backend.py``。

用法（在树莓派上，激活装好依赖的 venv 后）::

    python3 deploy/build_cython.py
    JOBS=2 python3 deploy/build_cython.py      # 降低并行编译数
    STRIP=0 python3 deploy/build_cython.py     # 不裁剪符号表
    OUT=/tmp/out python3 deploy/build_cython.py
    KEEP=1 python3 deploy/build_cython.py      # 保留 build-cython/ 便于排查

构建环境需要：Cython、setuptools、C 编译器（Linux 上 gcc + python3-dev）。
"""

import importlib.util
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# 需要编译的自有代码（按依赖顺序无关，Cython 只做逐模块翻译）
OWN_PACKAGES = ("backend", "core", "common")
OWN_MODULES = ("cam_config.py", "modbus_rtu.py")

LAUNCHER = '''# -*- coding: utf-8 -*-
"""打包后的后端启动入口（由 deploy/build_cython.py 生成）。"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from backend.main import main

if __name__ == "__main__":
    sys.exit(main())
'''

SETUP_TEMPLATE = '''# -*- coding: utf-8 -*-
from setuptools import Extension, setup
from Cython.Build import cythonize

MODULES = {modules!r}

extensions = [
    Extension(name, [name.replace(".", "/") + ".py"])
    for name in MODULES
]

setup(
    name="camdepth-backend",
    ext_modules=cythonize(
        extensions,
        build_dir="cython-build",
        compiler_directives={{"language_level": "3"}},
    ),
)
'''


def _stage_sources(stage: Path):
    """把自有代码拷到临时构建目录，避免污染仓库。"""
    ignore = shutil.ignore_patterns("__pycache__", "*.pyc", "*.pyo",
                                    "*.so", "*.pyd", "*.c")
    for pkg in OWN_PACKAGES:
        shutil.copytree(ROOT / pkg, stage / pkg, ignore=ignore)
    for name in OWN_MODULES:
        src = ROOT / name
        if not src.exists():
            raise SystemExit(f"缺少源文件：{src}")
        shutil.copy2(src, stage / name)


def _discover_modules(stage: Path):
    modules = []
    for pkg in OWN_PACKAGES:
        for py in sorted((stage / pkg).glob("*.py")):
            if py.name == "__init__.py":
                continue
            modules.append(f"{pkg}.{py.stem}")
    for name in OWN_MODULES:
        if (stage / name).exists():
            modules.append(Path(name).stem)
    return modules


def _check_env():
    missing = [m for m in ("Cython", "setuptools")
               if importlib.util.find_spec(m) is None]
    if missing:
        raise SystemExit(
            "缺少构建依赖：" + "、".join(missing) +
            "\n请先执行：pip install cython setuptools")
    if os.name == "posix":
        if not (shutil.which("gcc") or shutil.which("cc") or shutil.which("clang")):
            raise SystemExit(
                "缺少 C 编译器：sudo apt install -y build-essential python3-dev")


def _run_build(stage: Path, jobs: str):
    cmd = [sys.executable, "setup.py", "build_ext", "--inplace"]
    if jobs and jobs != "1":
        cmd += ["--parallel", jobs]
    print("编译命令：" + " ".join(cmd))
    proc = subprocess.run(cmd, cwd=str(stage))
    if proc.returncode != 0:
        raise SystemExit(f"Cython 编译失败（退出码 {proc.returncode}）")


def _strip_extensions(exts):
    if os.name != "posix" or os.environ.get("STRIP", "1") == "0":
        return
    strip = shutil.which("strip")
    if not strip:
        return
    for ext in exts:
        subprocess.run([strip, "--strip-unneeded", str(ext)],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main() -> int:
    _check_env()
    jobs = os.environ.get("JOBS") or str(os.cpu_count() or 1)
    out_dir = Path(os.environ.get("OUT") or (ROOT / "dist-backend")).resolve()
    build_root = ROOT / "build-cython"
    stage = build_root / "src"

    if build_root.exists():
        shutil.rmtree(build_root)
    stage.mkdir(parents=True)

    _stage_sources(stage)
    modules = _discover_modules(stage)
    if not modules:
        raise SystemExit("没有找到需要编译的模块")
    (stage / "setup.py").write_text(
        SETUP_TEMPLATE.format(modules=modules), encoding="utf-8")

    print(f"构建目录：{ROOT}")
    print(f"待编译模块（{len(modules)} 个）：{', '.join(modules)}")
    _run_build(stage, jobs)

    # 收集扩展产物（排除 cython-build 中间目录）
    artifacts = []
    for p in sorted(stage.rglob("*")):
        if not p.is_file():
            continue
        if p.suffix not in (".so", ".pyd"):
            continue
        if "cython-build" in p.relative_to(stage).parts:
            continue
        artifacts.append(p)
    if len(artifacts) != len(modules):
        raise SystemExit(
            f"编译产物数量不符：期望 {len(modules)} 个，实际 {len(artifacts)} 个")

    _strip_extensions(artifacts)

    if out_dir.exists():
        shutil.rmtree(out_dir)
    out_dir.mkdir(parents=True)
    for pkg in OWN_PACKAGES:
        (out_dir / pkg).mkdir(parents=True, exist_ok=True)
        # __init__.py 只有 docstring，保持明文即可
        shutil.copy2(ROOT / pkg / "__init__.py", out_dir / pkg / "__init__.py")
    for art in artifacts:
        dst = out_dir / art.relative_to(stage)
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(art, dst)
    (out_dir / "run_backend.py").write_text(LAUNCHER, encoding="utf-8")

    # 检查产物目录里不应残留源码
    leaked = [p for p in out_dir.rglob("*.py")
              if p.name not in ("__init__.py", "run_backend.py")]
    if leaked:
        raise SystemExit("产物目录残留源码：" + ", ".join(map(str, leaked)))

    if os.environ.get("KEEP", "0") != "1":
        shutil.rmtree(build_root)

    print()
    print(f"构建完成：{out_dir}")
    print(f"  扩展模块：{len(artifacts)} 个（{artifacts[0].suffix}）")
    print(f"  启动入口：{out_dir / 'run_backend.py'}")
    print()
    print("部署示例（venv 里装好 requirements.txt 和 vcamera wheel）：")
    print("  sudo install -d /opt/camdepth/backend")
    print(f"  sudo cp -a \"{out_dir}/.\" /opt/camdepth/backend/")
    print("  # systemd ExecStart 改为：")
    print("  # /opt/camdepth/venv/bin/python /opt/camdepth/backend/run_backend.py \\")
    print("  #     --config /opt/camdepth/config/cam_config.enc")
    print("  # 环境变量仍用 CAM_DEPTH_LICENSE=/etc/camdepth/license.lic")
    return 0


if __name__ == "__main__":
    sys.exit(main())
