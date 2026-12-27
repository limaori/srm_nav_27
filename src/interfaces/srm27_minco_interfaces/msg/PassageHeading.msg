# 地图系绝对航向（弧度）与过洞云台压低请求。同一次穿洞的编号保持不变。
# 仿真与上位机共用的底盘航向容差（±10°）。实车还需收到固件独立判定的到位反馈。
float64 YAW_TOLERANCE_RAD=0.17453292519943295
builtin_interfaces/Time stamp
uint64 request_id
bool enabled
float64 yaw
bool lower_gimbal
# enabled 时，false 只刹停自转、保姿，禁止追踪洞口 yaw。收到本次压头完成反馈后才能置 true。
bool align_yaw
