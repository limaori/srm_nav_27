# 四个导航/建图入口共用；在参数解析后、清理旧进程之前校验。
select_robot_model() {
  local model="${1:-${SRM27_ROBOT_MODEL:-}}"
  if [[ -z "$model" && -n "${SRM27_SENTRY_GEOMETRY:-}" ]]; then
    model=custom
  fi
  case "${model:-legacy}" in
    legacy|cos) ;;
    custom)
      [[ -f "${SRM27_SENTRY_GEOMETRY:-}" ]] || {
        echo '[错误] 自定义车模需要有效的 SRM27_SENTRY_GEOMETRY' >&2; return 2;
      }
      export SRM27_SENTRY_GEOMETRY="$(realpath -- "$SRM27_SENTRY_GEOMETRY")" ;;
    *) echo '[错误] --robot-model 只能是 legacy（老哨兵）或 cos（COS 哨兵）' >&2; return 2 ;;
  esac
  export SRM27_ROBOT_MODEL="${model:-legacy}"
  echo "[车模] $SRM27_ROBOT_MODEL"
}
