#!/usr/bin/env python3
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src/rm_bringup/real_bringup/scripts'))
from spin_navigation_adapter import SpinNavigationAdapter as Guard
assert Guard.guarded_velocity(.5,0,[(2.,0)])==(.5,0)
assert Guard.guarded_velocity(.5,0,[(.46,0)])==(0.,0.)
x,y=Guard.guarded_velocity(.5,0,[(.5,0)]);assert 0<x<.1 and y==0
assert Guard.guarded_velocity(-.5,0,[(.5,0)])==(-.5,0)
x,y=Guard.guarded_velocity(0,.5,[(0,.5)]);assert x==0 and 0<y<.1
assert Guard.guarded_velocity(.5,0,[(0,1)])==(.5,0)
print('PASS swept circle collision limiting in forward/lateral/reverse directions, retreat and clear-space motion')
