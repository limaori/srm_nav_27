#!/usr/bin/env bash
# 只清理本工作空间、本用户、指定 ROBOT_NS 的进程。WAIT_SECONDS 控制优雅退出等待时间。
# 传 --running 可只读检查。进程选择与分阶段收尾由三个入口共用。
set -eu
SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
exec python3 "$SCRIPT_DIR/stack_processes.py" rviz "$@"
