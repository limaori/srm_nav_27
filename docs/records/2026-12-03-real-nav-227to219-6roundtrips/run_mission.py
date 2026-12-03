import os
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import rclpy,time,json,math,csv,signal
import numpy as np
from scipy.ndimage import distance_transform_edt
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path,OccupancyGrid,Odometry
from geometry_msgs.msg import Twist,TwistStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from diagnostic_msgs.msg import DiagnosticArray
from tf2_ros import Buffer,TransformListener
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
OUT=os.path.dirname(os.path.abspath(__file__))
def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def apply(x,y,t):
 a=yaw(t.transform.rotation);c,s=math.cos(a),math.sin(a);p=t.transform.translation;return [c*x-s*y+p.x,s*x+c*y+p.y]
class Mission(Node):
 def __init__(self):
  super().__init__('roundtrip_observer');self.t0=time.monotonic();self.leg=0;self.state={};self.state_time=0;self.pose=None;self.cmd=(0.,0.,0.);self.speed=(0.,0.,0.);self.odom=None;self.cost=None;self.initial_tf=None;self.dead=None;self.prev_t=None;self.last_path={};self.last_diag=0;self.fault=None;self.goal=None
  self.buf=Buffer();self.listener=TransformListener(self.buf,self);self.action=ActionClient(self,NavigateToPose,'/navigate_to_pose');self.stop_client=self.create_client(Trigger,'/srm_cmd_mux/stop_all')
  self.file=open(OUT+'/events.jsonl','w',buffering=1);self.samples=open(OUT+'/samples.csv','w',buffering=1);self.writer=csv.writer(self.samples);self.writer.writerow(['t','leg','map_x','map_y','yaw','odom_x','odom_y','fixed_lio_x','fixed_lio_y','feedback_x','feedback_y','cmd_vx','cmd_vy','cmd_wz','actual_vx','actual_vy','actual_wz','local_clearance','state'])
  self.subs=[self.create_subscription(String,'/backend_node/localization_state',self.on_state,10),self.create_subscription(Twist,'/cmd_vel_chassis',lambda m:setattr(self,'cmd',(m.linear.x,m.linear.y,m.angular.z)),10),self.create_subscription(TwistStamped,'/chassis_speed',lambda m:setattr(self,'speed',(m.twist.linear.x,m.twist.linear.y,m.twist.angular.z)),10),self.create_subscription(Odometry,'/odometry',lambda m:setattr(self,'odom',m),10),self.create_subscription(OccupancyGrid,'/local_costmap/costmap',self.on_cost,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)),self.create_subscription(DiagnosticArray,'/FollowPath/diagnostics',self.on_diag,10)]
  for topic in ['/plan','/plan_smoothed','/FollowPath/planning_input_path','/local_plan']:
   self.subs.append(self.create_subscription(Path,topic,lambda m,t=topic:self.on_path(t,m),5))
  self.timer=self.create_timer(.1,self.sample)
 def event(self,kind,**kw):self.file.write(json.dumps(dict(t=time.monotonic()-self.t0,leg=self.leg,kind=kind,**kw),default=lambda v:int.from_bytes(v,'little') if isinstance(v,bytes) else str(v))+'\n')
 def on_state(self,m):
  d=dict(p.split('=',1) for p in m.data.split(';') if '=' in p);old=self.state.get('status');self.state=d;self.state_time=time.monotonic()
  if old!=d.get('status'):self.event('state',data=d);print('STATE',d,flush=True)
  if self.leg and d.get('status')=='LOST':self.fault='localization LOST'
 def on_cost(self,m):
  a=np.asarray(m.data,dtype=np.int16).reshape(m.info.height,m.info.width);dist=distance_transform_edt(a<100)*m.info.resolution;self.cost=(m.info,dist,time.monotonic())
 def on_diag(self,m):
  if time.monotonic()-self.last_diag<.4:return
  self.last_diag=time.monotonic();self.event('diagnostics',data=[dict(name=s.name,level=s.level,message=s.message,values={v.key:v.value for v in s.values}) for s in m.status])
 def on_path(self,topic,m):
  now=time.monotonic()
  if now-self.last_path.get(topic,0)<.45:return
  self.last_path[topic]=now;pts=[[p.pose.position.x,p.pose.position.y] for p in m.poses]
  if m.header.frame_id!='map':
   try:t=self.buf.lookup_transform('map',m.header.frame_id,Time());pts=[apply(*p,t) for p in pts]
   except Exception:return
  self.event('path',topic=topic,points=pts)
 def sample(self):
  try:
   tr=self.buf.lookup_transform('map','gimbal_yaw',Time());ot=self.buf.lookup_transform('odom','gimbal_yaw',Time());mt=self.buf.lookup_transform('map','odom',Time())
  except Exception:return
  p=tr.transform.translation;ang=yaw(tr.transform.rotation);now=time.monotonic();x,y=p.x,p.y;self.pose=(x,y,ang)
  if self.initial_tf is None:self.initial_tf=mt;self.dead=[x,y]
  if self.prev_t is not None:
   dt=min(now-self.prev_t,.2);c,s=math.cos(ang),math.sin(ang);vx,vy,_=self.speed;self.dead[0]+=(c*vx-s*vy)*dt;self.dead[1]+=(s*vx+c*vy)*dt
  self.prev_t=now;o=ot.transform.translation;fixed=apply(o.x,o.y,self.initial_tf);clear=float('nan')
  if self.cost:
   info,d,stamp=self.cost;ix=int((o.x-info.origin.position.x)/info.resolution);iy=int((o.y-info.origin.position.y)/info.resolution)
   if 0<=ix<info.width and 0<=iy<info.height:clear=max(0,float(d[iy,ix])-.245-info.resolution*math.sqrt(2)/2)
  self.writer.writerow([round(now-self.t0,3),self.leg,x,y,ang,o.x,o.y,*fixed,*self.dead,*self.cmd,*self.speed,clear,self.state.get('status','')])
  if self.leg and now-self.state_time>3:self.fault='localization state stale >3s'
 def spin_until(self,fut,timeout):
  end=time.monotonic()+timeout
  while not fut.done() and time.monotonic()<end and not self.fault:rclpy.spin_once(self,timeout_sec=.1)
  return fut.done()
 def stop(self,reason):
  print('STOP',reason,flush=True);self.event('stop',reason=reason)
  if self.goal:self.goal.cancel_goal_async()
  if self.stop_client.wait_for_service(timeout_sec=3):
   f=self.stop_client.call_async(Trigger.Request());end=time.monotonic()+5
   while not f.done() and time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.1)
 def run(self):
  end=time.monotonic()+20
  while (not self.pose or self.state.get('status')!='NORMAL') and time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.1)
  if not self.pose or self.state.get('status')!='NORMAL':raise RuntimeError('initial pose/state not ready')
  if not self.action.wait_for_server(timeout_sec=10):raise RuntimeError('action missing')
  self.event('mission_start',start=[.40,-.03],far=[-6.131,22.871],roundtrips=6,initial_pose=self.pose)
  legs=[]
  for i in range(12):
   self.leg=i+1;target=(.40,-.03) if i%2==0 else (-6.131,22.871);self.event('goal',target=target);print(f'LEG {self.leg}/12 -> {target}',flush=True)
   g=NavigateToPose.Goal();g.pose.header.frame_id='map';g.pose.header.stamp=self.get_clock().now().to_msg();g.pose.pose.position.x=target[0];g.pose.pose.position.y=target[1];g.pose.pose.orientation.w=1.
   begin=time.monotonic();f=self.action.send_goal_async(g,feedback_callback=lambda msg:self.feedback(msg))
   if not self.spin_until(f,12):raise RuntimeError(self.fault or 'goal acceptance timeout')
   self.goal=f.result()
   if not self.goal.accepted:raise RuntimeError('goal rejected')
   result=self.goal.get_result_async()
   if not self.spin_until(result,180):raise RuntimeError(self.fault or 'leg timeout 180s')
   status=result.result().status;elapsed=time.monotonic()-begin;err=math.hypot(self.pose[0]-target[0],self.pose[1]-target[1]);entry=dict(leg=self.leg,status=status,seconds=elapsed,error_m=err,target=target);legs.append(entry);self.event('result',**{k:v for k,v in entry.items() if k!='leg'});print('RESULT',entry,flush=True)
   with open(OUT+'/results.json','w') as out:json.dump(legs,out,indent=2)
   if status!=4:raise RuntimeError(f'leg {self.leg} failed status={status}')
   self.goal=None;end=time.monotonic()+1
   while time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.1)
  self.stop('completed 6 roundtrips / 12 legs');self.event('mission_complete');print('MISSION COMPLETE',flush=True)
 def feedback(self,msg):
  m=msg.feedback;now=time.monotonic()
  if now-getattr(self,'last_feedback',0)<1:return
  self.last_feedback=now;self.event('feedback',distance_remaining=m.distance_remaining,recoveries=m.number_of_recoveries)
rclpy.init();n=Mission()
try:n.run()
except BaseException as e:n.stop(str(e));n.event('mission_failed',error=str(e));print('MISSION FAILED',repr(e),flush=True)
finally:n.samples.close();n.file.close();n.destroy_node();rclpy.shutdown()
