#!/usr/bin/env bash
# 在树莓派上构建受保护的后端（Nuitka standalone）。
# 开发 PC 是 Windows，无法交叉编译 Linux ARM，所以必须在 Pi 上执行。
set -euo pipefail

cd "$(dirname "$0")/.."
ROOT="$(pwd)"
echo "构建目录：$ROOT"

if ! python3 -c "import nuitka" >/dev/null 2>&1; then
  echo "未安装 Nuitka，先执行：pip install nuitka ordered-set zstandard" >&2
  exit 1
fi

rm -rf build dist
python3 -m nuitka \
  --standalone \
  --assume-yes-for-downloads \
  --enable-plugin=numpy \
  --include-package=backend \
  --include-package=core \
  --include-package=common \
  --include-package=cam_config \
  --include-package=modbus_rtu \
  --include-package=vcamera \
  --include-package-data=vcamera \
  --output-dir=dist \
  --output-filename=camdepth-backend \
  backend/main.py

echo
echo "构建完成：dist/main.dist/"
echo "部署时把 main.dist 内容放到 /opt/camdepth，并把可执行文件命名为"
echo "camdepth-backend（或修改 deploy/camdepth-backend.service 的 ExecStart）。"
