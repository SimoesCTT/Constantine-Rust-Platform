#!/usr/bin/env python3
"""Independent numerical smoke model for the configured deterministic UGV scenario.

This mirrors the runtime equations in Python as a cross-check; it is not a Rust
build or an execution of constantine-runtime.
"""
from pathlib import Path
import math, tomllib
ROOT=Path(__file__).resolve().parents[1]
config=tomllib.loads((ROOT/'configs/ugv-simulation.toml').read_text())
safety=config['safety']; control=config['control']
W,H=16,12
start=(1,1); goal=(14,10)
blocked={(7,y) for y in range(2,10) if y!=6}
def free(c): return 0<=c[0]<W and 0<=c[1]<H and c not in blocked
def heuristic(a,b): return abs(a[0]-b[0])+abs(a[1]-b[1])
# Row-major open-set selection and neighbor order mirror constantine-navigation.
open_cells={start}; g={start:0}; parent={}
found=False
for _ in range(W*H):
    if not open_cells: break
    best=None; best_f=2**31-1
    for y in range(H):
        for x in range(W):
            c=(x,y)
            if c in open_cells:
                f=g[c]+heuristic(c,goal)
                if f<best_f: best,best_f=c,f
    if best is None: break
    if best==goal: found=True;break
    open_cells.remove(best)
    for n in ((best[0]+1,best[1]),(best[0]-1,best[1]),(best[0],best[1]+1),(best[0],best[1]-1)):
        if not free(n):continue
        tentative=g[best]+1
        if tentative<g.get(n,2**31-1):
            g[n]=tentative;parent[n]=best;open_cells.add(n)
assert found,'A* did not find the configured path'
path=[goal]
while path[-1]!=start:path.append(parent[path[-1]])
path.reverse()
def line_is_free(a,b):
    if not free(a) or not free(b):return False
    x,y=a; nx=abs(b[0]-a[0]);ny=abs(b[1]-a[1])
    sx=(b[0]-a[0]>0)-(b[0]-a[0]<0);sy=(b[1]-a[1]>0)-(b[1]-a[1]<0)
    ix=iy=0
    while ix<nx or iy<ny:
        decision=(1+2*ix)*ny-(1+2*iy)*nx
        if decision==0:
            if not free((x+sx,y)) or not free((x,y+sy)):return False
            x+=sx;y+=sy;ix+=1;iy+=1
        elif decision<0:x+=sx;ix+=1
        else:y+=sy;iy+=1
        if not free((x,y)):return False
    return True
smoothed=[path[0]];anchor=0
while anchor+1<len(path):
    farthest=anchor+1
    for candidate in range(anchor+1,len(path)):
        if line_is_free(path[anchor],path[candidate]):farthest=candidate
    smoothed.append(path[farthest]);anchor=farthest
assert len(smoothed)<len(path)
assert all(line_is_free(smoothed[i],smoothed[i+1]) for i in range(len(smoothed)-1))
# Dynamics/controller equations, with limits from the profile.
max_lv=safety['max_linear_velocity_m_s'];max_av=safety['max_angular_velocity_rad_s']
acc_l=safety['max_linear_acceleration_m_s2'];acc_a=safety['max_angular_acceleration_rad_s2']
lin_gain=control['linear_gain'];heading_gain=control['heading_gain'];yaw_hold=control['yaw_hold_gain']
tol=control['waypoint_tolerance_m'];dt=control['control_period_s']
x,y,yaw=float(start[0]),float(start[1]),0.0
lv=av=0.0;steps=0
for wx,wy in smoothed[1:]:
    tx,ty=float(wx),float(wy);reached=False
    for _ in range(1000):
        dx,dy=tx-x,ty-y;dist=math.hypot(dx,dy);desired=math.atan2(dy,dx)
        err=(desired-yaw+math.pi)%(2*math.pi)-math.pi
        yawerr=(0.0-yaw+math.pi)%(2*math.pi)-math.pi
        cmd_a=max(-max_av,min(max_av,heading_gain*err+yaw_hold*yawerr))
        cmd_l=max(0.0,min(max_lv,lin_gain*dist*max(math.cos(err),0.0)))
        lv+=max(-acc_l*dt,min(acc_l*dt,cmd_l-lv))
        av+=max(-acc_a*dt,min(acc_a*dt,cmd_a-av))
        midyaw=yaw+0.5*av*dt
        yaw=(yaw+av*dt+math.pi)%(2*math.pi)-math.pi
        x+=lv*math.cos(midyaw)*dt;y+=lv*math.sin(midyaw)*dt
        steps+=1
        if math.hypot(tx-x,ty-y)<tol:reached=True;break
    assert reached,f'waypoint convergence timeout at {(tx,ty)}'
for _ in range(100):
    if abs(lv)<1e-3 and abs(av)<1e-3:break
    lv+=max(-acc_l*dt,min(acc_l*dt,-lv))
    av+=max(-acc_a*dt,min(acc_a*dt,-av))
    midyaw=yaw+0.5*av*dt
    yaw=(yaw+av*dt+math.pi)%(2*math.pi)-math.pi
    x+=lv*math.cos(midyaw)*dt;y+=lv*math.sin(midyaw)*dt;steps+=1
endpoint_error=math.hypot(goal[0]-x,goal[1]-y)
assert endpoint_error<=tol,f'endpoint error {endpoint_error} exceeds configured tolerance {tol}'
assert abs(lv)<1e-3 and abs(av)<1e-3,'plant did not stop after final braking phase'
assert safety['emergency_stop_latched_on_start'] and safety['manual_ack_required_to_clear']
print(f'NUMERICAL SMOKE PASS: A* nodes={len(path)}; smoothed waypoints={len(smoothed)}; steps={steps}; endpoint error={endpoint_error:.6f}/{tol:.3f}; stopped v={lv:.6f} m/s; stopped yaw-rate={av:.6f} rad/s')
