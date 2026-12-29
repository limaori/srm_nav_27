#!/usr/bin/env bash
# =============================================================
# 仿真 SLAM 建图一键启动（Gazebo → Point-LIO / ZLIO → slam_toolbox 建 2D 栅格）
#
# 链路（详见 srm27_nav_bringup/launch/sim_slam_launch.py 的注释）:
#   Gazebo gpu_lidar ─bridge─► livox/lidar ─ign_sim_pointcloud_tool─► velodyne_points
#   livox/imu ─────────────────────────────────────────────────────────┘
#                              ▼
#                          Point-LIO ──► odom->base_link（经 loam_interface + sensor_scan_generation）
#                              └────────► 3D 点云地图: ~/srm_nav_27_data/generated_pcd/point_lio/scans.pcd（退出时落盘）
#                          ZLIO ──► zlio_bridge ──► sensor_scan_generation
#                          slam_toolbox ──► 2D 栅格 map（另存 pgm/yaml）
#
# 用法:
#   ./scripts/bringup/start_sim_slam.sh                        # 默认 2027 UC 世界，底盘和云台静止
#   ./scripts/bringup/start_sim_slam.sh -w rmuc_2025           # 指定世界
#   ./scripts/bringup/start_sim_slam.sh -w rmuc_2025 --no-gui  # 关掉 Gazebo GUI，省一大半 GPU
#   ./scripts/bringup/start_sim_slam.sh --no-clean             # 不清理上次残留
#   ./scripts/bringup/start_sim_slam.sh --chassis-spin         # 底盘 2.0 rad/s 自转 (边转边建图)
#   ./scripts/bringup/start_sim_slam.sh --gimbal-spin          # 云台 -1.0 rad/s 自转 (雷达跟着转)
#   ./scripts/bringup/start_sim_slam.sh --chassis-spin 1.0 --gimbal-spin 0.5   # 自己给转速
#   DRY_RUN=1 ./scripts/bringup/start_sim_slam.sh              # 只打印将执行的命令
#
#   建完图之后（关掉 slam 标签页，Point-LIO 收到 Ctrl-C 才落盘）:
#   ./scripts/bringup/start_sim_slam.sh --collect              # 把 scans.pcd 收回 maps/pcd/
#   ./scripts/bringup/start_sim_slam.sh --collect --name rmuc_2025
#   ./scripts/bringup/start_sim_slam.sh --view maps/pcd/rmuc_2025.pcd   # 在 RViz 里看这个 PCD
#
# 参数:
#   -w, --world <name>     rmuc_2027（默认）/ rmul_2027 / 2024–2025 场地 / srm_empty
#   --chassis-spin [rad/s] 底盘恒速自转，不给数值时默认 2.0 rad/s（负值=反向）。
#                          **不加这个参数 = 底盘不转**（默认行为）。
#                          rotation_cmd → srm_cmd_mux → cmd_vel_sim → Gazebo。
#                          停转: SPIN_CMD_TOPIC=/<ns>/rotation_cmd scripts/manual/spin_control.sh off
#   --no-chassis-spin      等价于 --chassis-spin 0（显式关掉，覆盖环境变量）。
#   --gimbal-spin [rad/s]  云台恒速自转，不给数值时默认 -1.0 rad/s（负值=反向）。
#                          **不加这个参数 = 云台不转**（默认行为）。
#                          由仿真器 SrmVelocitySystem 直接施加，雷达跟着转。
#   --no-gimbal-spin       等价于 --gimbal-spin 0。
#       --dongshao-mode normal|passage  洞哨姿态，重启生效，不发送实车变形指令
#       --robot-model legacy|cos|dongshao  老哨兵（默认）、COS 哨兵或洞哨
#   --gui / --no-gui       Gazebo 是否带 GUI (默认开启)
#   --rviz / --no-rviz     是否启动 RViz (默认启动)
#   --lio-frontend <name>  点云建图前端: point_lio（默认）/ zlio
#   --params <路径>        用别的参数文件 (默认 config/simulation/nav2_params_srm.yaml)
#   --no-clean             跳过启动前的 kill_gzb/kill_nav/kill_rviz
#   -o, --out <目录>       --collect 的输出目录 (默认 <工作空间>/maps/pcd)
#   -n, --name <名字>      --collect 的输出文件名 (默认 sim_<世界>_<时间戳>)
#   --collect              把外部数据目录里的 scans.pcd 拷到输出目录并报告
#   --view <文件.pcd>      用 pcl_ros 把 PCD 发成 PointCloud2，配合 RViz 查看
#
# 环境变量:
#   --min-free-gb <数值>   启动前要求的最小可用内存（GB），默认 3；0 = 不检查
#   CHASSIS_SPIN_WZ / GIMBAL_SPIN_WZ   等价于两个自转参数的数值形式
#   CHASSIS_SPIN_READY_TIMEOUT         等待 rotation_cmd 订阅者的最长秒数 (默认 120)
#   PREKILL=0              等价于 --no-clean
#   DRY_RUN=1              只打印命令
#   TERMINAL               终端程序 (默认 gnome-terminal)
#   OPEN_MODE              tab|window|direct；direct 不弹终端，各步骤日志写 .sim_run/logs/
# =============================================================

set -u

SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
# Point-LIO links PCL 1.12, whose libpcl_io needs libusb_set_option. The Hikrobot
# MVS SDK prepends an older libusb without that symbol, making pointlio_mapping
# exit 127 before it can publish odometry/TF; sanitize this launcher and children.
. "$SCRIPT_DIR/../lib/srm_lib_path_guard.sh"
WS_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
DATA_DIR="${SRM27_DATA_DIR:-$HOME/srm_nav_27_data}"
PCD_DATA_DIR="${SRM27_SIM_MAPPING_DIR:-$DATA_DIR/generated_pcd/point_lio}"
export SRM27_PCD_DIR="$PCD_DATA_DIR"
mkdir -p "$PCD_DATA_DIR"

WORLD="${WORLD:-rmuc_2027}"
USE_GUI="${USE_GUI:-true}"
USE_RVIZ="${USE_RVIZ:-True}"
PARAMS_FILE="${PARAMS_FILE:-}"
ROBOT_NS="${ROBOT_NS:-red_standard_robot1}"
TERMINAL="${TERMINAL:-gnome-terminal}"
OPEN_MODE="${OPEN_MODE:-tab}"
DRY_RUN="${DRY_RUN:-0}"
PREKILL="${PREKILL:-1}"
OUT_DIR="${OUT_DIR:-$WS_DIR/maps/pcd}"
CLIP_NAME="${CLIP_NAME:-}"
ACTION="start"
MIN_FREE_GB="${MIN_FREE_GB:-3}"

# 底盘 / 云台自转：**默认都不转**（2026-11-05 起；旧版云台默认 2.0 rad/s 一直转已取消）。
# 显式给参数但不带数值时用各自的默认转速：--chassis-spin -> 2.0，--gimbal-spin -> -1.0。
CHASSIS_SPIN_WZ="${CHASSIS_SPIN_WZ:-}"
[ -n "$CHASSIS_SPIN_WZ" ] && CHASSIS_SPIN_GIVEN=1
CHASSIS_SPIN_GIVEN="${CHASSIS_SPIN_GIVEN:-0}"
CHASSIS_SPIN_DEFAULT="2.0"
GIMBAL_SPIN_WZ="${GIMBAL_SPIN_WZ:-}"
[ -n "$GIMBAL_SPIN_WZ" ] && GIMBAL_SPIN_GIVEN=1
GIMBAL_SPIN_GIVEN="${GIMBAL_SPIN_GIVEN:-0}"
GIMBAL_SPIN_DEFAULT="-1.0"
# 等待 rotation_cmd 订阅者的最长秒数。
CHASSIS_SPIN_READY_TIMEOUT="${CHASSIS_SPIN_READY_TIMEOUT:-120}"
# 建图栈没有 MINCO，自转请求从 rotation_cmd 输入注入（见文件头）。
CHASSIS_SPIN_TOPIC="/${ROBOT_NS}/rotation_cmd"

# Point-LIO 通过运行期 SRM27_PCD_DIR 落盘（见 point_lio/src/laserMapping.cpp）
PCD_SRC="$PCD_DATA_DIR/scans.pcd"

log() { printf '%s\n' "$*"; }
die() { printf '[错误] %s\n' "$*" >&2; exit 1; }

usage() {
  # 打印文件头注释块 (跳过 shebang 与首尾分隔线), 避免帮助文本与代码不同步。
  awk 'NR == 1 { next }
       /^# =+[[:space:]]*$/ { sep++; if (sep == 2) exit; next }
       { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
}

# --chassis-spin / --gimbal-spin 是"可带数值"的开关: 下一个参数是数字就当转速,
# 否则用各自的默认值（`--gimbal-spin --no-gui` 不会被误吞成转速）。
is_spin_rate() {
  case "${1:-}" in
    ''|*[!0-9.eE+-]*) return 1 ;;
  esac
  awk -v v="$1" 'BEGIN{ exit !(v == v + 0) }'
}

ROBOT_MODEL=""
LIO_FRONTEND="point_lio"
DONGSHAO_MODE="${SRM27_DONGSHAO_MODE:-normal}"
while [ $# -gt 0 ]; do
  case "$1" in
    --robot-model) ROBOT_MODEL="${2:?--robot-model 需要 legacy、cos 或 dongshao}"; shift 2 ;;
    --lio-frontend) LIO_FRONTEND="${2:?--lio-frontend 需要 point_lio 或 zlio}"; shift 2 ;;
    --dongshao-mode) DONGSHAO_MODE="${2:?--dongshao-mode 需要 normal 或 passage}"; shift 2 ;;
    -w|--world)   WORLD="${2:?--world 需要世界名}"; shift 2 ;;
    --gui)        USE_GUI="true"; shift ;;
    --no-gui)     USE_GUI="false"; shift ;;
    --rviz)       USE_RVIZ="True"; shift ;;
    --no-rviz)    USE_RVIZ="False"; shift ;;
    --params)     PARAMS_FILE="${2:?--params 需要绝对路径}"; shift 2 ;;
    --no-clean)   PREKILL="0"; shift ;;
    --chassis-spin)
                  CHASSIS_SPIN_GIVEN=1
                  if [ $# -ge 2 ] && is_spin_rate "$2"; then
                    CHASSIS_SPIN_WZ="$2"; shift 2
                  else
                    CHASSIS_SPIN_WZ="$CHASSIS_SPIN_DEFAULT"; shift
                  fi ;;
    --no-chassis-spin) CHASSIS_SPIN_WZ="0"; CHASSIS_SPIN_GIVEN=1; shift ;;
    --gimbal-spin)
                  GIMBAL_SPIN_GIVEN=1
                  if [ $# -ge 2 ] && is_spin_rate "$2"; then
                    GIMBAL_SPIN_WZ="$2"; shift 2
                  else
                    GIMBAL_SPIN_WZ="$GIMBAL_SPIN_DEFAULT"; shift
                  fi ;;
    --no-gimbal-spin) GIMBAL_SPIN_WZ="0"; GIMBAL_SPIN_GIVEN=1; shift ;;
    -o|--out)     OUT_DIR="${2:?--out 需要目录}"; shift 2 ;;
    -n|--name)    CLIP_NAME="${2:?--name 需要名字}"; shift 2 ;;
    --min-free-gb) MIN_FREE_GB="${2:?--min-free-gb 需要数值(GB)}"; shift 2 ;;
    --collect)    ACTION="collect"; shift ;;
    --view)       ACTION="view"; VIEW_FILE="${2:?--view 需要 .pcd 路径}"; shift 2 ;;
    -h|--help)    usage; exit 0 ;;
    *)            die "未知参数: $1（--help 看用法）" ;;
  esac
done
case "$LIO_FRONTEND" in
  point_lio) frontend_pkgs=(point_lio loam_interface) ;;
  zlio) frontend_pkgs=(frontend srm27_localization_adapter) ;;
  *) die "--lio-frontend 只支持 point_lio 或 zlio: $LIO_FRONTEND" ;;
esac

source "$SCRIPT_DIR/robot_model.sh"
select_robot_model "$ROBOT_MODEL" "$DONGSHAO_MODE" || exit 2

# 没给参数 = 不转；给了但不带数值 = 用默认转速。
if [ "$CHASSIS_SPIN_GIVEN" = "1" ]; then
  [ -n "$CHASSIS_SPIN_WZ" ] || CHASSIS_SPIN_WZ="$CHASSIS_SPIN_DEFAULT"
else
  CHASSIS_SPIN_WZ="0"
fi
if [ "$GIMBAL_SPIN_GIVEN" = "1" ]; then
  [ -n "$GIMBAL_SPIN_WZ" ] || GIMBAL_SPIN_WZ="$GIMBAL_SPIN_DEFAULT"
else
  GIMBAL_SPIN_WZ="0"
fi

check_spin_rate() {
  local label="$1" value="$2"
  case "$value" in
    ''|*[!0-9.eE+-]*) die "${label}必须是数字 (rad/s): $value" ;;
  esac
  awk -v v="$value" 'BEGIN{ exit !(v == v + 0) }' || die "${label}必须是数字 (rad/s): $value"
}
check_spin_rate "底盘自转速度" "$CHASSIS_SPIN_WZ"
check_spin_rate "云台自转速度" "$GIMBAL_SPIN_WZ"
adapt_robot_model_runtime

# 启动动作会在子终端中 source 同一份工作区；先检查安装结果，避免
# launch 解析到一半才因新拆出的辅助包缺失而失败。
require_pkg_from_ws() {
  local pkg="$1" prefix
  prefix="$(bash -c "source '$WS_DIR/install/setup.bash' >/dev/null 2>&1; ros2 pkg prefix '$pkg' 2>/dev/null" || true)"
  if [ -z "$prefix" ]; then
    die "找不到包 $pkg，请先在 $WS_DIR 构建工作区"
  fi
  case "$prefix" in
    "$WS_DIR"/*) ;;
    *) die "包 $pkg 解析到了其它工作区: $prefix（请只 source $WS_DIR/install/setup.bash）" ;;
  esac
}

if [ "$ACTION" = "start" ] && [ "$DRY_RUN" != "1" ]; then
  [ -f "$WS_DIR/install/setup.bash" ] || die "未找到 $WS_DIR/install/setup.bash，请先构建工作区"
  for _pkg in srm27_gazebo_simulator srm27_nav_bringup srm27_nav_tools \
    srm27_chassis_control ign_sim_pointcloud_tool "${frontend_pkgs[@]}" \
    sensor_scan_generation terrain_analysis terrain_analysis_ext \
    pointcloud_to_laserscan srm27_nav_plugins srm27_costmap_plugins \
    srm27_nav_behavior_plugins srm27_omni_pid_controller; do
    require_pkg_from_ws "$_pkg"
  done
fi

# ---------------------------------------------------------------- --collect
if [ "$ACTION" = "collect" ]; then
  [ "$LIO_FRONTEND" = point_lio ] || die "--collect 只用于 Point-LIO 的 scans.pcd"
  [ -f "$PCD_SRC" ] || die "找不到点云文件: $PCD_SRC
  它只在 Point-LIO **正常退出** 时才会生成 —— 建图结束后要 Ctrl-C 掉 slam 那个标签页，
  看到 'current scan saved to ...' 之类的日志再回来收。"
  mkdir -p "$OUT_DIR" || die "无法创建输出目录: $OUT_DIR"
  if [ -z "$CLIP_NAME" ]; then
    CLIP_NAME="sim_${WORLD}_$(date +%Y%m%d_%H%M%S)"
  fi
  DEST="$OUT_DIR/${CLIP_NAME}.pcd"
  cp -f "$PCD_SRC" "$DEST" || die "拷贝失败: $PCD_SRC -> $DEST"
  SIZE="$(du -h "$DEST" | cut -f1)"
  log "已收集 3D 点云: $DEST  ($SIZE)"
  log ""
  log "在 RViz 里查看它:"
  log "  ./scripts/bringup/start_sim_slam.sh --view \"$DEST\""
  log "（另开一个 RViz，加 PointCloud2 显示，Topic 选 /cloud_pcd）"
  exit 0
fi

# ---------------------------------------------------------------- --view
if [ "$ACTION" = "view" ]; then
  [ -f "$VIEW_FILE" ] || die "找不到 PCD: $VIEW_FILE"
  command -v ros2 >/dev/null 2>&1 || die "没找到 ros2，先 source /opt/ros/humble/setup.bash"
  log "把 $VIEW_FILE 发成 PointCloud2（话题 /cloud_pcd，frame map）"
  log "另开 RViz: Fixed Frame 设 map，加 PointCloud2 显示，Topic 选 /cloud_pcd"
  log "Ctrl-C 结束发布。"
  # 注意: pcl_ros 的 pcd_to_pointcloud 用 tf_frame 指定 frame_id，
  # 写成 frame_id:= 会被忽略并退化成 /base_link。
  exec ros2 run pcl_ros pcd_to_pointcloud --ros-args \
    -p file_name:="$VIEW_FILE" -p tf_frame:=map -p rate:=1.0
fi

# ---------------------------------------------------------------- 启动
[ -n "$PARAMS_FILE" ] || PARAMS_FILE="$WS_DIR/src/bringup/srm27_nav_bringup/config/simulation/nav2_params_srm.yaml"
[ -f "$PARAMS_FILE" ] || die "参数文件不存在: $PARAMS_FILE"

if [ "$DRY_RUN" != "1" ] && [ "$OPEN_MODE" != "direct" ] && ! command -v "$TERMINAL" >/dev/null 2>&1; then
  die "未找到终端程序: $TERMINAL（可用 TERMINAL=konsole 等指定）"
fi

open_term() {
  local title="$1" cmd="$2"
  local full_cmd="cd '$WS_DIR' && source install/setup.bash && ${cmd}; exec bash"
  if [ "$DRY_RUN" = "1" ]; then
    log "--- [dry-run] 标签页: $title"
    log "$full_cmd"
    return 0
  fi
  if [ "$OPEN_MODE" = "direct" ]; then
    # 本地调试台/无桌面环境：不弹终端，各步骤输出落到独立日志文件。
    local direct_log_dir="$WS_DIR/.sim_run/logs"
    mkdir -p "$direct_log_dir"
    local direct_log_file="$direct_log_dir/$(printf '%s' "$title" | tr -c 'A-Za-z0-9_.-' '_').log"
    echo "[direct] $title -> $direct_log_file"
    bash -c "cd '$WS_DIR' && source install/setup.bash && ${cmd}" >"$direct_log_file" 2>&1 &
    direct_pid=$!
    direct_log=$direct_log_file
    return 0
  fi
  "$TERMINAL" --tab --title="$title" -- bash -c "$full_cmd"
}

prekill_leftovers() {
  if [ "$DRY_RUN" = "1" ]; then
    log "[dry-run] 跳过启动前清理。"; return 0
  fi
  if [ "$PREKILL" = "0" ]; then
    log "[提示] 跳过启动前清理。"; return 0
  fi
  log "[清理] 结束残留的 Gazebo / 导航栈 / RViz..."
  local name failed=0
  for name in kill_nav.sh kill_gzb.sh kill_rviz.sh; do
    if ! ROBOT_NS="$ROBOT_NS" "$SCRIPT_DIR/$name"; then
      echo "[错误] $name 清理失败。" >&2
      failed=1
    fi
  done
  if [ "$failed" != 0 ]; then
    echo "[错误] 清理未完成，取消启动以免重复起栈。" >&2
    return 1
  fi
}

prekill_leftovers || exit 1

# ---------- 内存预检 ----------
# 这台机器实测被 OOM killer 杀过 nav2 容器(3.3 GB) 和 slam_toolbox(3.8 GB)：
# 两个一起崩 -> 地图停止更新、odom->base_link 消失，RViz 里就表现为"地图被拉长/漂飞"。
# 建图链路常驻内存大约需要：Gazebo 1.5~2 GB + Point-LIO 0.5 GB + nav2 容器 2~3 GB
# + RViz 0.5~1 GB，所以启动前先看可用内存，不够就明确拦下来而不是让它中途被 OOM 杀掉。
check_memory() {
  [ "$MIN_FREE_GB" = "0" ] && return 0
  local avail_gb
  avail_gb="$(awk '/MemAvailable/ {printf "%.1f", $2/1048576}' /proc/meminfo)"
  local swap_used_pct
  swap_used_pct="$(awk '/SwapTotal/ {t=$2} /SwapFree/ {f=$2} END {if (t>0) printf "%d", (t-f)*100/t; else print 0}' /proc/meminfo)"
  log "[检查] 可用内存 ${avail_gb} GB (要求 ≥ ${MIN_FREE_GB} GB)，swap 使用率 ${swap_used_pct}%"
  if awk -v a="$avail_gb" -v m="$MIN_FREE_GB" 'BEGIN {exit !(a < m)}'; then
    log "[警告] 可用内存不足 ${MIN_FREE_GB} GB，建图很可能被 OOM killer 杀掉。" >&2
    log "        建议：关掉 Gazebo GUI(--no-gui)、关浏览器/IDE、或先扩 swap。" >&2
    log "        确认强行启动：--min-free-gb 0" >&2
    [ "$DRY_RUN" = "1" ] && return 0
    exit 1
  fi
}
check_memory

# 上次的 scans.pcd 先挪走，免得这次没落盘时 --collect 收错文件
if [ "$LIO_FRONTEND" = point_lio ] && [ "$DRY_RUN" != "1" ] && [ -f "$PCD_SRC" ]; then
  BAK="${PCD_SRC%.pcd}.prev_$(date +%H%M%S).pcd"
  mv -f "$PCD_SRC" "$BAK" 2>/dev/null && log "[提示] 旧点云已备份为: $BAK"
fi

log ""
log "========== SRM27 仿真 SLAM 建图 (世界: ${WORLD:-默认场地}) =========="
log "工作空间  : $WS_DIR"
log "参数文件  : $PARAMS_FILE"
log "Gazebo GUI: $USE_GUI      RViz: $USE_RVIZ"
log "建图前端  : $LIO_FRONTEND"
[ "$LIO_FRONTEND" = point_lio ] && log "点云落盘  : $PCD_SRC"
if awk -v v="$CHASSIS_SPIN_WZ" 'BEGIN{ exit (v == 0) ? 0 : 1 }'; then
  log "底盘自转  : 关 (默认; 要转加 --chassis-spin [rad/s], 缺省 2.0)"
else
  log "底盘自转  : ${CHASSIS_SPIN_WZ} rad/s (注入 ${CHASSIS_SPIN_TOPIC} -> srm_cmd_mux)"
fi
if awk -v v="$GIMBAL_SPIN_WZ" 'BEGIN{ exit (v == 0) ? 0 : 1 }'; then
  log "云台自转  : 关 (默认; 要转加 --gimbal-spin [rad/s], 缺省 -1.0)"
else
  log "云台自转  : ${GIMBAL_SPIN_WZ} rad/s (仿真器直接施加, 雷达随之转动)"
fi
log ""

# 云台转速必须传给这里：Gazebo 是单独一条命令拉起的，漏了就一直用 launch 默认值。
GAZEBO_CMD="ros2 launch srm27_gazebo_simulator srm_sim.launch.py robot_name:=${ROBOT_NS} robot_model:=${SRM27_ROBOT_MODEL} dongshao_mode:=${SRM27_DONGSHAO_MODE} world:='${WORLD}' gui:=${USE_GUI} run_immediately:=true gimbal_spin_rate:=${GIMBAL_SPIN_WZ} velocity_command_frame:=chassis odom_link:=base_link gimbal_driver:=system"
RVIZ_ARG=""
[ "$USE_RVIZ" = "False" ] && RVIZ_ARG=" rviz:=false"
SLAM_CMD="ros2 launch srm27_nav_bringup sim_slam_launch.py robot_model:=${SRM27_ROBOT_MODEL} dongshao_mode:=${SRM27_DONGSHAO_MODE} namespace:=${ROBOT_NS} world:='${WORLD}' params_file:=\"${PARAMS_FILE}\" mapping_frontend:=${LIO_FRONTEND}${RVIZ_ARG}"

log "[1/4] Gazebo 世界 + 车 + 传感器桥..."
open_term "SRM27 建图-Gazebo" "$GAZEBO_CMD"
gazebo_pid=${direct_pid:-}

if [ "$DRY_RUN" != "1" ]; then
  log "[提示] 等 Gazebo 起来（约 8 s）再拉建图栈..."
  sleep 8
fi

log "[2/4] 建图栈: $LIO_FRONTEND + sensor_scan_generation + slam_toolbox (RViz=$USE_RVIZ)..."
open_term "SRM27 建图-SLAM" "$SLAM_CMD"

# ---------- 底盘自转（小陀螺）----------
# 自转独立走 rotation_cmd，平移走 cmd_vel_nav，两者由 srm_cmd_mux 合成。
# 与手动方式等价（同一发布器、同一 PID 文件）:
#   SPIN_CMD_TOPIC=<topic> scripts/manual/spin_control.sh on <rad/s> | off | status
# 没给 --chassis-spin 时这里什么都不做（默认不转）。
if awk -v v="$CHASSIS_SPIN_WZ" 'BEGIN{ exit (v == 0) ? 0 : 1 }'; then
  : # 默认不转（未给参数或显式 --no-chassis-spin）
else
  chassis_spin_abs="$(awk -v v="$CHASSIS_SPIN_WZ" 'BEGIN{ printf "%.3f", (v < 0) ? -v : v }')"
  if awk -v v="$chassis_spin_abs" 'BEGIN{ exit !(v > 6.0) }'; then
    log "[提示] 请求 ${CHASSIS_SPIN_WZ} rad/s 超过 mux 的 wz_max（speed_limits.yaml 当前 6.0），实际执行会被限幅。" >&2
  fi
  if [ "$DRY_RUN" = "1" ]; then
    log "--- [dry-run] 底盘自转: 等 ${CHASSIS_SPIN_TOPIC} 有订阅者(srm_cmd_mux)后执行"
    log "SRM27_WS_DIR='$WS_DIR' SPIN_CMD_TOPIC='$CHASSIS_SPIN_TOPIC' SPIN_MAX_WZ='$chassis_spin_abs' '$SCRIPT_DIR/../manual/spin_control.sh' on '$CHASSIS_SPIN_WZ'"
  else
    log "[3/4] 底盘自转: 直接使用 rotation_cmd（${CHASSIS_SPIN_TOPIC} 有订阅者，最长 ${CHASSIS_SPIN_READY_TIMEOUT}s）..."
    spin_deadline=$(( $(date +%s) + CHASSIS_SPIN_READY_TIMEOUT ))
    spin_subs=""
    while [ "$(date +%s)" -lt "$spin_deadline" ]; do
      spin_subs="$(bash -c "source '$WS_DIR/install/setup.bash' >/dev/null 2>&1; timeout 6 ros2 topic info '$CHASSIS_SPIN_TOPIC' 2>/dev/null" 2>/dev/null \
        | sed -n 's/^Subscription count: //p' | head -n 1)" || true
      if [ -n "$spin_subs" ] && [ "$spin_subs" != "0" ]; then
        break
      fi
      sleep 2
    done
    if [ -z "$spin_subs" ] || [ "$spin_subs" = "0" ]; then
      log "[警告] ${CHASSIS_SPIN_READY_TIMEOUT}s 内没等到 ${CHASSIS_SPIN_TOPIC} 的订阅者（srm_cmd_mux 还没起来？）" >&2
      log "       仍会启动发布器：等它上线后请求会自动被消费。" >&2
    fi
    if SRM27_WS_DIR="$WS_DIR" SPIN_CMD_TOPIC="$CHASSIS_SPIN_TOPIC" SPIN_MAX_WZ="$chassis_spin_abs" \
       "$SCRIPT_DIR/../manual/spin_control.sh" on "$CHASSIS_SPIN_WZ"; then
      log "底盘自转已下发 ${CHASSIS_SPIN_WZ} rad/s；停转: SPIN_CMD_TOPIC=${CHASSIS_SPIN_TOPIC} $SCRIPT_DIR/../manual/spin_control.sh off"
    else
      log "[警告] spin_control.sh on 失败，底盘不会自转。" >&2
    fi
  fi
fi

log "[4/4] 操作指引"
log ""
cat <<'TIPS'
驱动车走一圈（建图要靠运动把扫描环补成面）：
  从调试台启动仿真建图后，点“键盘控制”，保持独立小窗有焦点，等待“已启用”。
  按住 WASD/方向键移动（默认固定场地方向，可切换跟随车头），Q/E 自转，空格或失焦停车。
  键盘控制只在调试台启动的仿真建图任务中开放；不要直接向 cmd_vel_sim（mux 输出）发布速度。

确认里程计和地图在动：
  ros2 topic hz   /red_standard_robot1/odometry
  ros2 topic echo /red_standard_robot1/odometry --once
  ros2 topic echo /red_standard_robot1/map --once --field info

TIPS
if [ -n "${SRM27_SIM_MAPPING_DIR:-}" ]; then
  log "调试台点“保存地图 / PCD”命名导出，勾选 PCD 将正常结束建图。"
elif [ "$LIO_FRONTEND" = point_lio ]; then
  log "结束建图时正常停止 Point-LIO，等点云落盘后再执行："
  log "  ./scripts/bringup/start_sim_slam.sh --collect --name ${WORLD}"
else
  log "ZLIO 建图不生成 Point-LIO 的 scans.pcd，请勿用 --collect 收取旧点云。"
fi
cat <<'TIPS'
保存 2D 栅格地图（可选，slam_toolbox 的 map_saver）：
  ros2 service call /red_standard_robot1/map_saver/save_map nav2_msgs/srv/SaveMap \
    "{map_topic: map, map_url: $(pwd)/maps/simulation/rmuc_2025_slam, \
      image_format: pgm, map_mode: trinary, free_thresh: 0.25, occupied_thresh: 0.65}"

清理残留：
  ./scripts/bringup/kill_gzb.sh && ./scripts/bringup/kill_rviz.sh
TIPS
log ""
# ---------- direct 模式：脚本作为宿主托管全部子进程 ----------
if [ "$OPEN_MODE" = "direct" ] && [ "$DRY_RUN" != "1" ]; then
  echo "[direct] 宿主模式：本脚本保持运行以托管子进程；结束建图 = 结束本脚本（或其进程组）。"
  # 任一 launch 退出即向调试台报告，不能让仅存的 Gazebo 掩盖 SLAM 启动失败。
  wait -n -p finished "$gazebo_pid" "$direct_pid"
  rc=$?
  if [ "${finished:-}" = "$direct_pid" ]; then
    echo "[错误] 建图栈退出 (rc=$rc)：$direct_log" >&2
    tail -n 15 "$direct_log" >&2
    kill -TERM "$gazebo_pid" 2>/dev/null || true
  else
    echo "[错误] Gazebo 退出 (rc=$rc)，结束建图。" >&2
    kill -INT "$direct_pid" 2>/dev/null || true
  fi
  [ "$rc" -ne 0 ] || rc=1
  exit "$rc"
fi
