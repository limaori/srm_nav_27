# 决策层下发给过洞模块的控制指令：放行协同、洞外取消或洞内受控轴向退洞。
builtin_interfaces/Time stamp
uint8 ACTION_ALLOW=0
uint8 ACTION_ABORT_OUTSIDE=1
uint8 ACTION_REVERSE_EXIT=2
uint8 action
bool inhibit_spin
bool lower_gimbal
