#!/usr/bin/env bash
# 在树莓派上构建受保护的后端（Nuitka standalone）。
#
# 只编译我们自己的代码：
#   backend/  core/  common/  cam_config  modbus_rtu
#
# 标准库由 Nuitka 自动以「字节码」形式打包，不参与 C 编译；
# numpy / cv2 / paho / vcamera 的纯 Python 层也强制走字节码，
# 只有它们的 .so 扩展被原样复制。
#
# 注意：不要对 core/backend/common 使用 :bytecode —— 那些是受保护代码，
# 字节码可以被反编译。
#
# 如果提示不认识 --noinclude-custom-mode，先升级 Nuitka：
#   pip install -U nuitka ordered-set zstandard
#
# 用法：
#   bash deploy/build_pi.sh
#   JOBS=2 bash deploy/build_pi.sh          # 内存不足时降低并行度
#   CLANG=1 bash deploy/build_pi.sh         # 用 clang 编译 C（需 apt install clang）
#   CLEAN=1 bash deploy/build_pi.sh         # 彻底重建（会删掉增量缓存）
#
# 产物：
#   dist-backend/main.dist/camdepth-backend
set -euo pipefail

cd "$(dirname "$0")/.."
ROOT="$(pwd)"
echo "构建目录：$ROOT"

if ! command -v python3 >/dev/null 2>&1; then
  echo "错误：找不到 python3" >&2
  exit 1
fi

if ! python3 -c "import nuitka" >/dev/null 2>&1; then
  echo "未安装 Nuitka，先执行：" >&2
  echo "  pip install nuitka ordered-set zstandard" >&2
  exit 1
fi

# Nuitka 用 PYTHONPATH 解析顶层模块（core / common / cam_config / modbus_rtu）
export PYTHONPATH="$ROOT"

JOBS="${JOBS:-$(nproc)}"
EXTRA=()
if [ "${CLANG:-0}" = "1" ]; then
  EXTRA+=(--clang)
fi

# 默认保留 main.build/ 做增量编译；只有 CLEAN=1 才删除。
if [ "${CLEAN:-0}" = "1" ]; then
  echo "CLEAN=1：删除 dist-backend/（含增量缓存）"
  rm -rf dist-backend
fi

python3 -m nuitka \
  --standalone \
  --assume-yes-for-downloads \
  --enable-plugin=anti-bloat \
  --noinclude-custom-mode=numpy:bytecode \
  --noinclude-custom-mode=cv2:bytecode \
  --noinclude-custom-mode=paho:bytecode \
  --noinclude-custom-mode=vcamera:bytecode \
  --include-package=backend \
  --include-package=core \
  --include-package=common \
  --include-module=cam_config \
  --include-module=modbus_rtu \
  --include-package=vcamera \
  --include-package-data=vcamera \
  --nofollow-import-to=tools \
  --nofollow-import-to=tests \
  --jobs="$JOBS" \
  ${EXTRA[@]+"${EXTRA[@]}"} \
  --output-dir=dist-backend \
  --output-filename=camdepth-backend \
  backend/main.py

DIST="$ROOT/dist-backend/main.dist"
if [ ! -x "$DIST/camdepth-backend" ]; then
  echo "构建结束，但没找到 $DIST/camdepth-backend" >&2
  echo "请检查 dist-backend/ 下的实际输出目录。" >&2
  exit 1
fi

echo
echo "构建完成：$DIST"
echo "可执行文件：$DIST/camdepth-backend"
echo
echo "部署到设备："
echo "  sudo install -d /opt/camdepth/backend"
echo "  sudo cp -a \"$DIST/.\" /opt/camdepth/backend/"
echo "  sudo systemctl restart camdepth-backend"
echo
echo "提示：日常改代码直接重新运行本脚本即可（会增量编译）；"
echo "     只有换 Python/依赖或构建异常时才用 CLEAN=1。"
