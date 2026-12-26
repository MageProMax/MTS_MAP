"""Shared deterministic motion functions, independent of ROS and Gazebo."""
import math
def person_pose(person,seconds):
    a,b=person['path'];distance=math.dist(a,b);speed=person['speed_mps']
    if distance<=0 or speed<=0:raise ValueError('Path and speed must be positive')
    cycle=2*distance/speed;u=((max(0,seconds)+person.get('phase_s',0))%cycle)/(cycle/2)
    forward=u<1;v=u if forward else 2-u
    return [a[0]+v*(b[0]-a[0]),a[1]+v*(b[1]-a[1]),0,math.atan2(b[1]-a[1],b[0]-a[0])+(0 if forward else math.pi)]
def approach_angle(current,target,dt,speed=.8):
    step=max(0,min(dt,.5))*speed
    return current+max(-step,min(step,target-current))
def door_pose(door,angle):return door['hinge']+[angle]
def pose_vector_request(poses):
    # Names come from the local fixed configuration, not shell input.
    fields=[]
    for name,(x,y,z,yaw) in poses.items():
        if not name.replace('_','').isalnum():raise ValueError('Invalid entity name')
        fields.append('pose { name: "%s" position { x: %.8f y: %.8f z: %.8f } orientation { z: %.9f w: %.9f } }'%(name,x,y,z,math.sin(yaw/2),math.cos(yaw/2)))
    return ' '.join(fields)
