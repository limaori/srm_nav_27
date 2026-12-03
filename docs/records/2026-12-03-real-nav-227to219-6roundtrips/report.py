exec(open(__file__.replace('report.py','analyze.py')).read().split('fig,axes=plt.subplots(1,3')[0])
fig,axes=plt.subplots(1,3,figsize=(14,6),constrained_layout=True)
for ax,title,lim in zip(axes,['主转角：回程','主转角：前进','起点附近：短时近障点'],[(-15,-11,10.5,15),(-15,-11,10.5,15),(-2,2,-.8,3)]):
 bg(ax);ax.set_xlim(lim[0],lim[1]);ax.set_ylim(lim[2],lim[3]);ax.set_title(title)
for i,ax in enumerate(axes):
 for leg in range(1,13):
  if i<2 and leg%2!=(1-i):continue
  ix=a['leg']==leg;ax.plot(a['map_x'][ix],a['map_y'][ix],lw=1,alpha=.8,label=f'第{leg}段')
  if i<2:
   p=path_for(leg)
   if len(p):ax.plot(*p.T,'--',lw=.6,color='gray',alpha=.4)
 if i<2:ax.legend(fontsize=7,loc='upper left')
near=(a['local_clearance']<.15)&(np.hypot(a['actual_vx'],a['actual_vy'])>.2)
axes[2].scatter(a['map_x'][near],a['map_y'][near],facecolors='none',edgecolors='red',s=80,zorder=10)
for idx in np.flatnonzero(near):axes[2].annotate(f"第{int(a['leg'][idx])}段 {a['local_clearance'][idx]*100:.1f}cm",(a['map_x'][idx],a['map_y'][idx]),xytext=(-70,20+int(a['leg'][idx])%3*15),textcoords='offset points',fontsize=8,arrowprops={'arrowstyle':'-'})
fig.suptitle('前进转角存在横向反复修正，回程更顺；起点附近有短时近障',fontsize=13);fig.savefig(D+'/corner_closeup.png',dpi=180);plt.close(fig)
valid=(a['leg']>0)&(np.hypot(a['actual_vx'],a['actual_vy'])>.2)&np.isfinite(a['local_clearance']);drift=np.hypot(a['map_x']-a['fixed_lio_x'],a['map_y']-a['fixed_lio_y'])
lines=['# 227to219_1125 实车长路径 6 次往复记录','', '测试日期：2026-12-03（Asia/Shanghai）。从前进末端先返回起点，随后交替运行，共12段，全部 NavigateToPose SUCCEEDED。最后停在前进末端，mux stop_all 已锁定零输出，底盘反馈平动约0.0024m/s、转速约0.008rad/s。','', '起点：(0.40, -0.03)m；末端：(-6.131, 22.871)m。定位 ZLIO + Z-Localization 先验持续匹配 + 回环；全局 YAstar，局部 MINCO/MPC，test_spin_speed 行为树。测试期间未改导航参数。','', '## 结果','',f"- 记录时长 {a['t'][-1]:.1f}s；12段导航累计 {sum(r['seconds'] for r in results):.1f}s；融合定位轨迹采样累计长度约 {sum(r['distance_m'] for r in metrics):.1f}m（含定位抖动，不等同轮式测距）。",f"- 定位采样 {len(rows)} 个，全部 NORMAL；未记录 SUSPECT/LOST。融合轨迹与固定起始对齐的 LIO 轨迹差异：中位 {np.median(drift):.3f}m，95分位 {np.percentile(drift,95):.3f}m，最大 {np.max(drift):.3f}m。两者共享LIO输入；读取最新TF非严格时间同步，峰值可能混入时间错位，不能据此宣称外部定位精度。",f"- 到达误差 {min(r['error_m'] for r in results)*100:.1f}–{max(r['error_m'] for r in results)*100:.1f}cm（Action完成时的位置估计）。",f"- 行进中估计车身最小净空 {np.min(a['local_clearance'][valid])*100:.1f}cm；低于10cm采样为0，低于15cm有 {np.sum(a['local_clearance'][valid]<.15)} 个10Hz采样点，比例 {np.mean(a['local_clearance'][valid]<.15)*100:.2f}%。",'- 短时近障发生在第7、8、9段的起点附近，约 map=(-0.33,1.14)、(-0.36,1.26)、(-0.54,1.12)m；不是主转角持续贴墙，但这一区域应继续关注。局部障碍来源可能包含墙及其他点云障碍，未以视觉确认接触。','- **主转角存在方向相关问题**：前进方向多段出现横向摆动与反复修正，回程更平顺。相对各段初始平滑规划，前进转角最大偏离约0.47–1.11m，回程约0.42–0.53m；这是路径差异，不等于定位误差。主转角约 map=(-13.5,13)m。除每段两端1m外，没有检测到平动<0.15m/s连续≥0.5s的停顿，也没有沿初始平滑参考回退>0.3m的事件。这些纵向/停顿阈值没有捕获横向摆动，不能据此判定转角完全正常。当前证据足以确认转角横向调整问题，尚不足区分定位、局部轨迹规划与跟踪各自贡献。','- 第一段刚启动时出现一次 no validated trajectory available yet，Nav2 自动清空局部代价图并重试；反馈 recovery计数=1。控制器内部脱困计数始终0。运行日志还有速度/加速度或临近终点短前缀校验拒绝，均未造成目标失败。诊断约2.5Hz抽样，不用于统计所有校验拒绝次数。','', '## 图','', '![路线总览](route_comparison.png)','','![六次往复](six_roundtrips.png)','','![转角与起点局部](corner_closeup.png)','','![遥测曲线](telemetry.png)','','## 每段结果','','|段|方向|耗时s|到达误差cm|行进最小车身净空cm|','|---|---|---:|---:|---:|']
for r in metrics:lines.append(f"|{r['leg']}|{r['direction']}|{r['seconds']:.1f}|{r['arrival_error_m']*100:.1f}|{r['min_body_clearance_m']*100:.1f}|")
lines+=['','## 数据定义与限制','','- 融合定位：map→gimbal_yaw实时TF，约10Hz，作为导航实际行走的估计轨迹。','- LIO实走轨迹：odom→gimbal_yaw里程计，以记录开始时map→odom固定变换换算，便于与融合定位和规划比较。无外部运动捕捉/真值；两路都不是独立真实位置测量。','- 规划：记录 /plan、/plan_smoothed、/FollowPath/planning_input_path、/local_plan；六次图虚线为各段初始平滑规划。','- 净空：实时局部代价图的致命障碍栅格距离，扣除配置车身半径0.245m和栅格半对角线。是近障估计，不是卷尺实测墙间距，也不覆盖未被雷达识别的物体。','- 底盘速度反馈和指令用于判断运动/停顿。低频姿态下积分的底盘路线受到旋转坐标系时间不同步影响，未用于路线图或位置精度结论；原始实验字段仍保存在samples.csv中。','- 起初记录程序因uint8诊断字段序列化错误中断并停车，修复后重新从第1段计数；正式12段不含该次尝试。','', '原始数据：events.jsonl（路径/诊断/任务事件）、samples.csv（姿态/速度/净空）、results.json、metrics.csv。所有原始记录在 /home/srm/nav_ws/.tmp_roslog/roundtrip_20261203/；测试脚本同目录 run_mission.py。']
open(D+'/report.md','w').write('\n'.join(lines)+'\n')
print('report generated')
