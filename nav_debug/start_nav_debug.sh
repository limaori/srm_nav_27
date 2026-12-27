#!/usr/bin/env bash
set -euo pipefail
APP_DIR="$(dirname "$(readlink -f "$0")")"
cd "$APP_DIR/.."
# The dashboard can be started by a desktop launcher or a long-lived shell
# whose ROS overlay points at another workspace. Always initialize this
# workspace before starting the server so conversion requests inherit the
# correct ament index and Python package paths.
# shellcheck source=/dev/null
set +e
set +u
source "$PWD/scripts/setup/env_srm27.sh"
setup_status=$?
set -u
set -e
if [ "$setup_status" -ne 0 ]; then
  echo "工作区环境初始化失败（状态码 $setup_status）" >&2
  exit "$setup_status"
fi
url="http://${NAV_DEBUG_HOST:-127.0.0.1}:${NAV_DEBUG_PORT:-8765}/"
if curl -fsS --max-time 2 "${url}api/launch/status" >/dev/null 2>&1; then
  echo "导航调试后端已运行: $url"
else
  exec python3 "$APP_DIR/nav_debug_server.py"
fi
