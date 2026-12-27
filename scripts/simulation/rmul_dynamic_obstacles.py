#!/usr/bin/env python3
"""Spawn and move four legacy-sentry obstacle cars in rmul_2027."""
import math, random, subprocess, time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
SDF=(ROOT/'maps/rmul_2027/simulation/models/legacy_obstacle.sdf').read_text()
OBSTACLES=[
 ('legacy_obstacle_1',(-3.0,-3.0),(-3.0,-1.0)),
 ('legacy_obstacle_2',(12.0,10.0),(12.0,12.0)),
 ('legacy_obstacle_3',(-3.0,10.0),(-1.0,10.0)),
 ('legacy_obstacle_4',(12.0,-3.0),(10.0,-3.0)),
]
rng=random.Random(20271225)

def run(args, timeout=4):
    try:
        return subprocess.run(args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=timeout, check=False)
    except subprocess.TimeoutExpired:
        return None

def spawn(name,x,y):
    run(['ros2','run','ros_gz_sim','create','-string',SDF,'-name',name,'-x',str(x),'-y',str(y),'-z','0.02'])

def pose(name,x,y,yaw):
    req=f'name: "{name}" position {{x: {x} y: {y} z: 0.02}} orientation {{z: {math.sin(yaw/2)} w: {math.cos(yaw/2)}}}'
    run(['ign','service','-s','/world/default/set_pose','--reqtype','ignition.msgs.Pose','--reptype','ignition.msgs.Boolean','--req',req])

def main():
    for name,a,b in OBSTACLES: spawn(name,*a)
    t0=time.monotonic(); phases={name:rng.uniform(0,6.28) for name,_,_ in OBSTACLES}
    while True:
        t=time.monotonic()-t0
        for i,(name,a,b) in enumerate(OBSTACLES):
            amp=0.5+0.55*rng.random(); speed=0.18+0.38*rng.random(); phase=phases[name]
            u=0.5+0.5*math.sin(speed*t+phase)
            x=a[0]*(1-u)+b[0]*u; y=a[1]*(1-u)+b[1]*u
            yaw=math.atan2(b[1]-a[1],b[0]-a[0])
            pose(name,x,y,yaw)
        time.sleep(0.25)
if __name__=='__main__': main()
