#!/usr/bin/env python3
"""Capture raw costmaps and localization during isolated reproduction of a failed goal."""
import json,os,signal,subprocess,tempfile,time
from pathlib import Path
import numpy as np
from PIL import Image
from scipy.ndimage import label,distance_transform_edt
import yaml
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry
from action_msgs.msg import GoalStatusArray
from rcl_interfaces.msg import Log
from tf2_ros import Buffer,TransformListener

ROOT=Path(__file__).resolve().parents[2]
DIRECTORY=ROOT/'log/narrow_passage_20261014'/os.environ.get('NARROW_RUN_LABEL','current30')

def main():
    assert os.environ.get('ROS_DOMAIN_ID') and os.environ.get('GAZEBO_MASTER_URI')
    DIRECTORY.mkdir(parents=True,exist_ok=True)
    meta=yaml.safe_load((ROOT/'src/rm_bnrobot_nav/maps/room.yaml').read_text())
    image=np.flipud(np.asarray(Image.open(ROOT/'src/rm_bnrobot_nav/maps/room.pgm')))
    static=image<100
    factor=float(os.environ.get('NARROW_LOCAL_FACTOR','30'))
    result={'samples':[],'planner_events':[],'goal':[2.87,-5.05],'status':{},'parameters':{'local_decay':factor,'global_decay':2.5,'robot_radius':.43,'planner_use_astar':yaml.safe_load((ROOT/'src/rm_bringup/real_bringup/config/real_nav2_params_3d.yaml').read_text())['planner_server']['ros__parameters']['GridBased']['use_astar']}}
    rclpy.init();node=rclpy.create_node('narrow_passage_diagnostic')
    buffer=Buffer();listener=TransformListener(buffer,node)
    latest={};truth=None;events=[]
    def cost(name,msg):latest[name]=msg
    def odom(msg):
        nonlocal truth
        truth=[msg.pose.pose.position.x,msg.pose.pose.position.y]
    def status(msg):
        for s in msg.status_list:result['status'][bytes(s.goal_info.goal_id.uuid).hex()]=s.status
    def log(msg):
        if msg.name=='planner_server' and msg.level>=30:
            events.append(msg.msg)
    subscriptions=[node.create_subscription(Costmap,'/global_costmap/costmap_raw',lambda m:cost('global',m),1),
        node.create_subscription(Costmap,'/local_costmap/costmap_raw',lambda m:cost('local',m),1),
        node.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data),
        node.create_subscription(GoalStatusArray,'/navigate_to_pose/_action/status',status,10),
        node.create_subscription(Log,'/rosout',log,100)]
    def snapshot():
        if 'global' not in latest:return
        msg=latest['global'];m=msg.metadata
        grid=np.asarray(msg.data,dtype=np.uint8).reshape(m.size_y,m.size_x)
        try:t=buffer.lookup_transform('map','base_link',Time());xy=[t.transform.translation.x,t.transform.translation.y]
        except Exception:return
        def cell(xy):return int((xy[1]-m.origin.position.y)/m.resolution),int((xy[0]-m.origin.position.x)/m.resolution)
        def value(array,xy):
            r,c=cell(xy)
            return int(array[r,c]) if 0<=r<array.shape[0] and 0<=c<array.shape[1] else -1
        components,_=label((grid<253)|(grid==255),np.ones((3,3)))
        sample={'wall_elapsed_s':time.monotonic()-start,'localized_xy':xy,'truth_xy':truth,
            'pose_cost':value(grid,xy),'goal_cost':value(grid,result['goal']),
            'pose_component':value(components,xy),'goal_component':value(components,result['goal'])}
        sample['connected']=sample['pose_component']>0 and sample['pose_component']==sample['goal_component']
        if truth:sample['localization_error_m']=float(np.linalg.norm(np.array(xy)-truth))
        if grid.shape==static.shape:
            # Quantify lethal cells absent in the paired static map, ignoring a one-cell boundary raster margin.
            clearance=distance_transform_edt(~static)*m.resolution
            sample['extra_lethal_cells']=int(np.sum((grid==254)&(clearance>.1)))
        index=len(result['samples']);result['samples'].append(sample)
        if events or not sample['connected'] or index%5==0:
            payload={'global_grid':grid,'global_origin':np.array([m.origin.position.x,m.origin.position.y,m.resolution]),'localized_xy':np.array(xy),'truth_xy':np.array(truth),'static_obstacles':static}
            if 'local' in latest:
                loc=latest['local'];lm=loc.metadata
                payload['local_grid']=np.asarray(loc.data,dtype=np.uint8).reshape(lm.size_y,lm.size_x)
                payload['local_origin']=np.array([lm.origin.position.x,lm.origin.position.y,lm.resolution])
            np.savez_compressed(DIRECTORY/f'snapshot_{index:03}.npz',**payload)
        while events:result['planner_events'].append({'sample_index':index,'message':events.pop(0)})
        (DIRECTORY/'diagnostic.json').write_text(json.dumps(result,indent=2))
    with tempfile.TemporaryDirectory(prefix='narrow_goal_') as tmp:
        path=Path(tmp)/'goal.yaml';path.write_text('''nav_to_pose_client:
  ros__parameters:
    patrol:
      loop: false
      wait_seconds: 1.0
      point_names: [passage]
      points:
        passage: [2.87, -5.05, 0.0]
''')
        params=yaml.safe_load((ROOT/'src/rm_bringup/real_bringup/config/real_nav2_params_3d.yaml').read_text())
        params['local_costmap']['local_costmap']['ros__parameters']['inflation_layer']['cost_scaling_factor']=factor
        param_path=Path(tmp)/'nav2.yaml';param_path.write_text(yaml.safe_dump(params))
        with (DIRECTORY/'gazebo_nodes.log').open('w') as log:
            process=subprocess.Popen(['ros2','launch','sim_bringup','sim_nav_3d_total.launch.py','enable_motion_guard:=false','enable_semantic_ground_truth:=false','use_nav_plan:=true','gui:=false','use_rviz:=false','patrol_mode:=test',f'patrol_file:={path}',f'param_file:={param_path}'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            start=time.monotonic();last=0.
            try:
                while time.monotonic()-start<180:
                    rclpy.spin_once(node,timeout_sec=.01)
                    assert process.poll() is None,'Launch exited'
                    if time.monotonic()-last>=1.:
                        snapshot();last=time.monotonic()
                    if result['status'] and all(s in (4,5,6) for s in result['status'].values()):break
                snapshot();print(json.dumps(result,indent=2))
            finally:
                (DIRECTORY/'diagnostic.json').write_text(json.dumps(result,indent=2))
                process.send_signal(signal.SIGINT)
                try:process.wait(timeout=12)
                except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
    node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
