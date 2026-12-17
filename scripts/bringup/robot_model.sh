# 四个导航/建图入口共用；在参数解析后、清理旧进程之前校验。
select_robot_model() {
  local model="${1:-${SRM27_ROBOT_MODEL:-}}"
  if [[ -z "$model" && -n "${SRM27_SENTRY_GEOMETRY:-}" ]]; then
    model=custom
  fi
  case "${model:-legacy}" in
    legacy|cos|dongshao) ;;
    custom)
      [[ -f "${SRM27_SENTRY_GEOMETRY:-}" ]] || {
        echo '[错误] 自定义车模需要有效的 SRM27_SENTRY_GEOMETRY' >&2; return 2;
      }
      export SRM27_SENTRY_GEOMETRY="$(realpath -- "$SRM27_SENTRY_GEOMETRY")" ;;
    *) echo '[错误] --robot-model 只能是 legacy（老哨兵）、cos（COS 哨兵）或 dongshao（洞哨）' >&2; return 2 ;;
  esac
  local posture="${2:-${SRM27_DONGSHAO_MODE:-normal}}"
  case "$posture" in
    normal|passage) ;;
    *) echo '[错误] --dongshao-mode 只能是 normal 或 passage' >&2; return 2 ;;
  esac
  export SRM27_DONGSHAO_MODE="$posture"
  export SRM27_ROBOT_MODEL="${model:-legacy}"
  echo "[车模] $SRM27_ROBOT_MODEL"
}

# 在脚本自转默认值解析后调用。SDF 生成端也独立禁止过洞连续自转。
adapt_robot_model_runtime() {
  if [[ "$SRM27_ROBOT_MODEL" == dongshao ]]; then
    echo "[洞哨] 姿态 $SRM27_DONGSHAO_MODE，CAD 外参与动力学待实车标定"
    if [[ "$SRM27_DONGSHAO_MODE" == passage ]]; then
      GIMBAL_SPIN_WZ=0
      echo '[洞哨] 过洞大 yaw 范围未知，运行模型保持截图角度，连续自转已关闭'
    fi
  fi
}
