#!/usr/bin/env python3
import json,subprocess,time,urllib.request,signal,os
API='http://127.0.0.1:8765'
ROOT='/home/srm/srm_nav_27'
CFG={"task":"navigation","mode":"sim","map":"rmul_2027","world":"rmul_2027","robot_model":"dongshao","dongshao_mode":"passage","localization_mode":"ground_truth","localization_frontend":"zlio","backend_enabled":False,"planner_frontend":"yastar","planner_backend":"minimum_snap","controller":"minco_mpc","behavior":False,"rviz":False,"gazebo_gui":False,"localization_backend":"none"}
LOG='/tmp/rmul_8h_supervisor.log'
def post(path,obj=None):
 data=b'' if obj is None else json.dumps(obj).encode(); req=urllib.request.Request(API+path,data=data,headers={'Content-Type':'application/json'},method='POST')
 with urllib.request.urlopen(req,timeout=15) as r: return json.load(r)
def get(path):
 with urllib.request.urlopen(API+path,timeout=15) as r:return json.load(r)
def log(s):
 with open(LOG,'a') as f:f.write(time.strftime('%F %T ')+s+'\n'); f.flush()
def main():
 end=time.time()+8*3600; n=0
 while time.time()<end:
  n+=1
  try:
   post('/api/waypoints/stop'); post('/api/launch/stop'); time.sleep(3)
   post('/api/launch/start',CFG); time.sleep(12)
   dyn=subprocess.Popen(['bash','-lc',f'source {ROOT}/install/local_setup.bash; exec python3 -u {ROOT}/scripts/simulation/rmul_dynamic_obstacles.py'],start_new_session=True,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
   post('/api/waypoints/start',{'file':'rmul_2027_waypoint1.yaml','pass_through':True,'backtrack_guard':False})
   t0=time.time(); last=''
   while time.time()-t0<180:
    st=get('/api/waypoints/status'); tail=st.get('log_tail','')
    if tail!=last:
     last=tail
    if '[终点 16/16] 到达, 任务完成' in tail:
     log(f'round={n} success tail={tail[-180:].replace(chr(10)," | ")}'); break
    if '导航失败 (ABORTED)' in tail:
     log(f'round={n} failed tail={tail[-220:].replace(chr(10)," | ")}'); break
    time.sleep(2)
   else: log(f'round={n} timeout')
  except Exception as e: log(f'round={n} exception={e!r}')
  finally:
   try: os.killpg(dyn.pid,signal.SIGTERM)
   except Exception: pass
   time.sleep(2)
 log('supervisor finished')
if __name__=='__main__': main()
