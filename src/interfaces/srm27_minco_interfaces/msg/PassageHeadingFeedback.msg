# 下位机（实车 STM32 / 仿真底盘插件）回报的过洞对齐与云台压低就绪状态。
builtin_interfaces/Time stamp
uint64 request_id
# 保姿期间只确认 gimbal_lowered，aligned 和 ready 仅在请求对准洞口后有效。
bool aligned
bool gimbal_lowered
bool ready
# 诊断或未启用下位机直控时的参考角速度；下位机直控模式下由执行端直接闭环执行。
float64 yaw_rate_command
