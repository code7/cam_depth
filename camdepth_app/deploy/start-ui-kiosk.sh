#!/bin/sh
# 开机直显启动 UI（全屏无边框，不进入桌面）。
#
# 两种用法：
#   1) startx 直启（推荐，彻底不进入桌面）：见 docs/deploy_pi.md 第 7 节
#   2) labwc 桌面会话自动启动：~/.config/labwc/autostart 里调用本脚本
#
# 可用环境变量覆盖默认路径：
#   UI_PYTHON=/opt/camdepth/venv/bin/python
#   UI_ENTRY=/opt/camdepth/ui/main.py
#   MQTT_HOST=127.0.0.1
set -eu

PY="${UI_PYTHON:-/opt/camdepth/venv/bin/python}"
ENTRY="${UI_ENTRY:-/opt/camdepth/ui/main.py}"
HOST="${MQTT_HOST:-127.0.0.1}"

exec "$PY" "$ENTRY" --kiosk --mqtt-host "$HOST"
