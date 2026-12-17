#!/usr/bin/env bash
# 在树莓派上构建受保护的后端（Cython 原生扩展，不依赖 Nuitka）。
#
# 只编译我们自己的代码：backend/  core/  common/  cam_config.py  modbus_rtu.py
# 第三方库（numpy / cv2 / paho / serial / vcamera）不编译，由 venv 提供。
#
# 前置条件（在装好依赖的 venv 里）：
#   sudo apt install -y build-essential python3-dev
#   pip install cython setuptools
#   pip install -r requirements.txt
#   pip install /path/to/vcamera_python-*-linux_aarch64.whl
#
# 用法：
#   bash deploy/build_cython.sh
#   JOBS=2 bash deploy/build_cython.sh      # 降低并行编译数
#   STRIP=0 bash deploy/build_cython.sh     # 不裁剪符号表
#   OUT=/tmp/out bash deploy/build_cython.sh
#   KEEP=1 bash deploy/build_cython.sh      # 保留 build-cython/ 便于排查
#
# 产物：
#   dist-backend/  （.so 扩展 + __init__.py + run_backend.py）
set -euo pipefail

cd "$(dirname "$0")/.."
ROOT="$(pwd)"
echo "构建目录：$ROOT"

if ! command -v python3 >/dev/null 2>&1; then
  echo "错误：找不到 python3（请先激活构建用的 venv）" >&2
  exit 1
fi

if ! python3 -c "import Cython, setuptools" >/dev/null 2>&1; then
  echo "缺少 Cython 或 setuptools，先执行：" >&2
  echo "  pip install cython setuptools" >&2
  exit 1
fi

if [ "$(uname -s)" = "Linux" ] \
   && ! command -v gcc >/dev/null 2>&1 \
   && ! command -v cc >/dev/null 2>&1; then
  echo "缺少 C 编译器，先执行：" >&2
  echo "  sudo apt install -y build-essential python3-dev" >&2
  exit 1
fi

python3 deploy/build_cython.py
