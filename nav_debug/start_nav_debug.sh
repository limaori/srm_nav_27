#!/usr/bin/env bash
set -euo pipefail
APP_DIR="$(dirname "$(readlink -f "$0")")"
cd "$APP_DIR/.."
url="http://${NAV_DEBUG_HOST:-127.0.0.1}:${NAV_DEBUG_PORT:-8765}/"
if curl -fsS --max-time 2 "${url}api/launch/status" >/dev/null 2>&1; then
  echo "导航调试后端已运行: $url"
else
  exec python3 "$APP_DIR/nav_debug_server.py"
fi
