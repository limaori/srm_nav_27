import os
os.environ['OPENBLAS_NUM_THREADS']='1'
import json,csv,math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from PIL import Image
from scipy.spatial import cKDTree
D=os.path.dirname(os.path.abspath(__file__))
fonts=font_manager.findSystemFonts();chosen=next((f for f in fonts if 'NotoSansCJK' in f or 'NotoSerifCJK' in f),None)
if chosen:plt.rcParams['font.family']=font_manager.FontProperties(fname=chosen).get_name()
plt.rcParams['axes.unicode_minus']=False
with open(D+'/samples.csv') as f:rows=list(csv.DictReader(f))
num=[k for k in rows[0] if k!='state'];a={k:np.array([float(r[k]) for r in rows]) for k in num};states=[r['state'] for r in rows]
events=[json.loads(l) for l in open(D+'/events.jsonl')];results=json.load(open(D+'/results.json'));paths=[e for e in events if e['kind']=='path' and len(e['points'])>2]
pgm=np.array(Image.open('/home/srm/nav_ws/maps/227to219_1125/227to219_1125.pgm'));extent=[-20.1,-20.1+pgm.shape[1]*.05,-9.09,-9.09+pgm.shape[0]*.05]
def bg(ax):
 ax.imshow(np.flipud(pgm),origin='lower',extent=extent,cmap='gray',vmin=0,vmax=255,alpha=.65);ax.set_xlim(-16,3);ax.set_ylim(-3,26);ax.set_aspect('equal');ax.set_xlabel('map x / m');ax.set_ylabel('map y / m')
def path_for(leg,topic='/plan_smoothed'):
 p=[e for e in paths if e['leg']==leg and e['topic']==topic]
 return np.array(p[0]['points']) if p else np.empty((0,2))
def groups(mask,t,minsec=.4):
 runs=[];start=None
 for i,v in enumerate(mask):
  if v and start is None:start=i
  if start is not None and (not v or i==len(mask)-1):
   end=i if v else i-1
   if t[end]-t[start]>=minsec:runs.append([start,end])
   start=None
 return runs
metrics=[];progress=np.full(len(rows),np.nan);cte=np.full(len(rows),np.nan);hesitations=[];reverse_events=[]
for leg in range(1,13):
 ix=np.flatnonzero(a['leg']==leg)
 if len(ix)<2:continue
 t=a['t'][ix];xy=np.c_[a['map_x'][ix],a['map_y'][ix]];speeds=np.hypot(a['actual_vx'][ix],a['actual_vy'][ix]);p=path_for(leg)
 if len(p)<2:p=path_for(leg,'/plan')
 if len(p)>1:
  arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))];dd,nn=cKDTree(p).query(xy);pr=arc[nn];progress[ix]=pr;cte[ix]=dd
  smooth=np.convolve(np.pad(pr,(2,2),mode='edge'),np.ones(5)/5,mode='valid');peak=smooth[0];peak_i=0;maxret=0;active=None
  for j in range(len(smooth)):
   if smooth[j]>=peak:peak=smooth[j];peak_i=j
   retreat=peak-smooth[j];maxret=max(maxret,retreat)
   if retreat>.3 and active is None and 1<pr[j]<arc[-1]-1:active=peak_i
   if active is not None and (retreat<.1 or j==len(smooth)-1):
    reverse_events.append(dict(leg=leg,start_s=float(t[active]),end_s=float(t[j]),retreat_m=float(np.max(smooth[active:j+1])-np.min(smooth[active:j+1])),xy=xy[active].tolist()));active=None
  pauses=groups((speeds<.15)&(pr>1)&(pr<arc[-1]-1),t,.5)
  for st,en in pauses:hesitations.append(dict(leg=leg,start_s=float(t[st]),duration_s=float(t[en]-t[st]),xy=xy[st].tolist()))
 else:maxret=float('nan')
 moving=speeds>.2;cl=a['local_clearance'][ix];v=cl[moving&np.isfinite(cl)];res=next((r for r in results if r['leg']==leg),{})
 metrics.append(dict(leg=leg,direction='返回起点' if leg%2 else '前进末端',seconds=res.get('seconds'),arrival_error_m=res.get('error_m'),distance_m=float(np.sum(np.linalg.norm(np.diff(xy,axis=0),axis=1))),min_body_clearance_m=float(np.min(v)) if len(v) else None,p05_body_clearance_m=float(np.percentile(v,5)) if len(v) else None,wall_lt_10cm_pct=float(np.mean(v<.1)*100) if len(v) else None,wall_lt_15cm_pct=float(np.mean(v<.15)*100) if len(v) else None,max_retreat_m=float(maxret),low_speed_pauses=len(pauses) if len(p)>1 else 0,initial_path_mean_error_m=float(np.nanmean(cte[ix])),max_speed_mps=float(np.max(speeds))))
np.savez(D+'/analysis_arrays.npz',progress=progress,cte=cte)
with open(D+'/metrics.json','w') as f:json.dump(dict(legs=metrics,hesitations=hesitations,reverse_events=reverse_events,states={s:states.count(s) for s in set(states)}),f,indent=2,ensure_ascii=False)
with open(D+'/metrics.csv','w') as f:w=csv.DictWriter(f,fieldnames=metrics[0]);w.writeheader();w.writerows(metrics)
fig,axes=plt.subplots(1,3,figsize=(16,10),constrained_layout=True)
for ax,title in zip(axes,['规划与融合定位轨迹','融合定位与独立记录的 LIO 里程计','局部障碍净空与停顿']):bg(ax);ax.set_title(title)
colors=plt.cm.tab10(np.linspace(0,.8,6))
for i,c in enumerate(colors):
 ix=(a['leg']==2*i+1)|(a['leg']==2*i+2)
 axes[0].plot(a['map_x'][ix],a['map_y'][ix],color=c,lw=1,label=f'往复 {i+1}')
for l in [1,2]:
 p=path_for(l,'/plan')
 if len(p):axes[0].plot(*p.T,'--',color='black' if l==1 else '#e08e00',lw=1.4,label='YAstar 回程' if l==1 else 'YAstar 前进')
for x,y,label,color in [(a['map_x'],a['map_y'],'融合定位 / map TF','#159447'),(a['fixed_lio_x'],a['fixed_lio_y'],'LIO里程计 / 固定初始对齐','#9252a0')]:axes[1].plot(x,y,lw=1,label=label,color=color,alpha=.8)
valid=(a['leg']>0)&np.isfinite(a['local_clearance']);sc=axes[2].scatter(a['map_x'][valid],a['map_y'][valid],c=np.clip(a['local_clearance'][valid],0,.5),s=5,cmap='RdYlGn',vmin=0,vmax=.5);fig.colorbar(sc,ax=axes[2],shrink=.5,label='局部代价图估计车身净空 / m')
near=valid & (a['local_clearance']<.15) & (np.hypot(a['actual_vx'],a['actual_vy'])>.2)
axes[2].scatter(a['map_x'][near],a['map_y'][near],facecolors='none',edgecolors='red',s=80,lw=1.3,label='净空<15cm')
axes[2].legend(fontsize=8,loc='lower left')
for h in hesitations:axes[2].plot(*h['xy'],'o',mfc='none',mec='#e60000',ms=8)
for h in reverse_events:axes[2].plot(*h['xy'],'x',color='#9e00cc',ms=9)
for ax in axes:
 ax.plot(.4,-.03,'*',color='blue',ms=12);ax.plot(-6.131,22.871,'*',color='red',ms=12)
axes[0].legend(fontsize=8,loc='lower left');axes[1].legend(fontsize=8,loc='lower left')
fig.suptitle('227to219_1125 实车长路径：6 次往复 / 12 航段\n融合定位与 LIO 均为估计轨迹；净空扣除车身半径0.245m及栅格半对角线',fontsize=13);fig.savefig(D+'/route_comparison.png',dpi=180);plt.close(fig)
fig,axes=plt.subplots(2,3,figsize=(15,13),constrained_layout=True)
for i,ax in enumerate(axes.flat):
 bg(ax)
 for l,co in [(2*i+1,'#156bb5'),(2*i+2,'#e36c00')]:
  ix=a['leg']==l;p=path_for(l)
  if len(p):ax.plot(*p.T,'--',color=co,lw=.9,alpha=.8)
  ax.plot(a['map_x'][ix],a['map_y'][ix],color=co,lw=1.3,label=f'第{l}段 '+('回程' if l%2 else '前进'))
 ax.set_title(f'第 {i+1} 次往复：虚线平滑规划，实线融合定位');ax.legend(fontsize=8,loc='lower left')
fig.savefig(D+'/six_roundtrips.png',dpi=160);plt.close(fig)
fig,axes=plt.subplots(4,1,figsize=(16,12),sharex=True,constrained_layout=True);t=a['t'];speed=np.hypot(a['actual_vx'],a['actual_vy'])
axes[0].plot(t,speed,label='底盘平动反馈',lw=.9);axes[0].plot(t,np.hypot(a['cmd_vx'],a['cmd_vy']),label='平动指令',alpha=.55,lw=.8);axes[0].set_ylabel('速度 / m/s');axes[0].legend()
axes[1].plot(t,a['local_clearance'],lw=.8);axes[1].axhline(.1,color='red',ls='--',label='10cm');axes[1].axhline(.15,color='orange',ls='--',label='15cm');axes[1].set_ylabel('车身净空估计 / m');axes[1].set_ylim(0,1);axes[1].legend()
axes[2].plot(t,progress,lw=.9);axes[2].set_ylabel('沿初始规划进度 / m')
drift=np.hypot(a['map_x']-a['fixed_lio_x'],a['map_y']-a['fixed_lio_y']);deaderr=np.hypot(a['map_x']-a['feedback_x'],a['map_y']-a['feedback_y']);axes[3].plot(t,drift,label='融合定位 vs 固定对齐 LIO');axes[3].set_ylabel('轨迹差异 / m');axes[3].set_xlabel('记录时间 / s');axes[3].legend()
for ax in axes:
 for e in events:
  if e['kind']=='goal':ax.axvline(e['t'],color='gray',alpha=.25)
 ax.grid(alpha=.2)
fig.suptitle('平动速度、贴墙净空、路径进度与定位差异（非外部真值误差）');fig.savefig(D+'/telemetry.png',dpi=160);plt.close(fig)
print(json.dumps(dict(legs=metrics,pauses=hesitations,reversals=reverse_events,states={s:states.count(s) for s in set(states)},max_lio_difference_m=float(np.max(drift)),max_feedback_difference_m=float(np.max(deaderr))),ensure_ascii=False,indent=2))
