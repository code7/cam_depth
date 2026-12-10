#!/usr/bin/env bash
# 在树莓派上把 Tk 界面打成单文件（Nuitka onefile）。
#
# 界面不包含 core/，只通过 MQTT 和后端通信；打包只是为了设备端
# 不依赖 Python 环境，不是为了保护算法。
#
# 如果提示不认识 --noinclude-custom-mode，先升级 Nuitka：
#   pip install -U nuitka ordered-set zstandard
#
# 用法：
#   bash deploy/build_ui_pi.sh
#   UI_COMPRESS=1 bash deploy/build_ui_pi.sh   # 发布版：体积更小，构建更慢
#   JOBS=2 bash deploy/build_ui_pi.sh
#   CLANG=1 bash deploy/build_ui_pi.sh
#   CLEAN=1 bash deploy/build_ui_pi.sh
#   APP_VER=1.0.1 bash deploy/build_ui_pi.sh   # 同时更换 onefile 缓存目录
#
# 产物：
#   dist-ui/camdepth-ui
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

# tkinter 由 Nuitka 的 tk-inter 插件处理；构建机需先 apt install python3-tk
if ! python3 -c "import tkinter" >/dev/null 2>&1; then
  echo "构建机缺少 tkinter：sudo apt install python3-tk" >&2
  exit 1
fi

export PYTHONPATH="$ROOT"

APP_VER="${APP_VER:-1.0.0}"
JOBS="${JOBS:-$(nproc)}"
EXTRA=()

if [ "${CLANG:-0}" = "1" ]; then
  EXTRA+=(--clang)
fi

# 默认关闭压缩以缩短构建时间（文件更大）。
# 发布给客户时建议 UI_COMPRESS=1。
if [ "${UI_COMPRESS:-0}" = "1" ]; then
  echo "UI_COMPRESS=1：启用 onefile 压缩"
else
  EXTRA+=(--onefile-no-compression)
fi

if [ "${CLEAN:-0}" = "1" ]; then
  echo "CLEAN=1：删除 dist-ui/（含增量缓存）"
  rm -rf dist-ui
fi

python3 -m nuitka \
  --onefile \
  --assume-yes-for-downloads \
  --enable-plugin=anti-bloat \
  --enable-plugin=tk-inter \
  --noinclude-custom-mode=numpy:bytecode \
  --noinclude-custom-mode=cv2:bytecode \
  --noinclude-custom-mode=paho:bytecode \
  --noinclude-custom-mode=PIL:bytecode \
  --include-module=common.topics \
  --include-module=common.mqtt_node \
  --include-module=cam_config \
  --nofollow-import-to=backend \
  --nofollow-import-to=core \
  --nofollow-import-to=modbus_rtu \
  --nofollow-import-to=vcamera \
  --nofollow-import-to=tools \
  --nofollow-import-to=tests \
  --onefile-tempdir-spec="{CACHE_DIR}/camdepth-ui-${APP_VER}" \
  --jobs="$JOBS" \
  ${EXTRA[@]+"${EXTRA[@]}"} \
  --output-dir=dist-ui \
  --output-filename=camdepth-ui \
  ui/main.py

BIN="$ROOT/dist-ui/camdepth-ui"
if [ ! -x "$BIN" ]; then
  echo "构建结束，但没找到 $BIN" >&2
  ls -l "$ROOT/dist-ui" 2>/dev/null || true
  exit 1
fi

chmod +x "$BIN"
SIZE="$(du -h "$BIN" | cut -f1)"

echo
echo "构建完成：$BIN（$SIZE）"
echo
echo "部署到设备："
echo "  sudo install -d /opt/camdepth/ui"
echo "  sudo install -m 0755 \"$BIN\" /opt/camdepth/ui/camdepth-ui"
echo
echo "首次启动会解压到 {CACHE_DIR}/camdepth-ui-$APP_VER（约几秒）。"
echo "升级后如行为异常，删除该缓存目录再启动："
echo "  rm -rf ~/.cache/camdepth-ui-$APP_VER"
