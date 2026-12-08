#!/usr/bin/env python3
"""Independent four-agent formation smoke model; not Rust runtime execution."""
import math
positions=[(0.0,0.0,0.0),(-1.0,0.0,0.0),(0.0,-1.0,0.0),(-1.0,-1.0,0.0)]
offsets=list(positions)
target=(4.0,3.0,1.0)
max_speed=1.0; dt=0.02; minimum_separation=0.75

def distance(a,b): return math.sqrt(sum((x-y)**2 for x,y in zip(a,b)))
def move_toward(current, goal, max_distance):
    delta=tuple(g-c for c,g in zip(current,goal)); norm=math.sqrt(sum(x*x for x in delta))
    if norm<=max_distance or norm==0.0:return goal
    return tuple(c+d*max_distance/norm for c,d in zip(current,delta))
for tick in range(500):
    leader_next=move_toward(positions[0],target,max_speed*dt)
    next_positions=[leader_next]
    for i in range(1,len(positions)):
        goal=tuple(a+b for a,b in zip(leader_next,offsets[i]))
        next_positions.append(move_toward(positions[i],goal,max_speed*dt))
    for i in range(len(next_positions)):
        for j in range(i+1,len(next_positions)):
            separation=distance(next_positions[i],next_positions[j])
            assert separation>=minimum_separation, f'collision bound violation tick={tick} pair={i},{j} distance={separation}'
    positions=next_positions
leader_error=distance(positions[0],target)
formation_errors=[distance(positions[i],tuple(a+b for a,b in zip(positions[0],offsets[i]))) for i in range(len(positions))]
assert leader_error<=0.03 and max(formation_errors)<=0.03, f'formation did not converge: leader={leader_error}, errors={formation_errors}'
print(f'FORMATION NUMERICAL SMOKE PASS: agents={len(positions)} ticks=500 leader_error={leader_error:.6f}m max_formation_error={max(formation_errors):.6f}m separation_floor={minimum_separation:.2f}m')
