#!/usr/bin/env python3
"""Launch conditions and planner overrides without starting any ROS nodes."""
import importlib.util
from pathlib import Path
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument,TimerAction,GroupAction
from launch.utilities import perform_substitutions,normalize_to_list_of_substitutions
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml
ROOT=Path(__file__).resolve().parents[2]
path=ROOT/'src/rm_bringup/real_bringup/launch/navigation_3d_core.launch.py'
spec=importlib.util.spec_from_file_location('navigation_core',path);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)

def walk(actions,context):
    result=[]
    for action in actions:
        if action.condition and not action.condition.evaluate(context):continue
        if isinstance(action,Node):result.append((perform_substitutions(context,normalize_to_list_of_substitutions(action.node_package)),perform_substitutions(context,normalize_to_list_of_substitutions(action.node_executable))))
        elif isinstance(action,TimerAction):result+=walk(action.actions,context)
        elif isinstance(action,GroupAction):result+=walk(action.get_sub_entities(),context)
    return result

for mode in ['prior','explore']:
    context=LaunchContext();context.launch_configurations.update(navigation_mode=mode,use_nav_plan='true')
    description=module.generate_launch_description()
    for a in description.entities:
        if isinstance(a,DeclareLaunchArgument):a.execute(context)
    nodes=walk(description.entities,context);packages=[p for p,e in nodes]
    assert nodes.count(('rm_bnrobot_function','nav_pose'))==1,nodes
    assert 'slam_toolbox' not in packages
    assert ('pgo','online_pgo_node') in nodes if mode=='explore' else ('pgo','online_pgo_node') not in nodes
    assert ('localizer' in packages)==(mode=='prior')
    assert ('nav2_map_server' in packages)==(mode=='prior')
    assert ('nav_plan' in packages)==(mode=='prior')
    assert ('real_bringup','frontier_explorer.py') in nodes if mode=='explore' else ('real_bringup','frontier_explorer.py') not in nodes
    rewrites={
        'planner_server.ros__parameters.GridBased.plugin':module.ModeParameter(['planner_server','ros__parameters','GridBased','plugin'],'nav2_smac_planner/SmacPlanner2D'),
        'planner_server.ros__parameters.GridBased.allow_unknown':module.ModeParameter(['planner_server','ros__parameters','GridBased','allow_unknown'],False)}
    file=RewrittenYaml(source_file=context.launch_configurations['param_file'],param_rewrites=rewrites,convert_types=True).perform(context)
    c=yaml.safe_load(Path(file).read_text())['planner_server']['ros__parameters']['GridBased']
    if mode=='explore':assert c['plugin']=='nav2_smac_planner/SmacPlanner2D' and c['allow_unknown'] is False
    else:
        original=yaml.safe_load(Path(context.launch_configurations['param_file']).read_text())['planner_server']['ros__parameters']['GridBased']
        assert c==original
    print('PASS',mode,'map authority, one client, mutually exclusive target source, planner settings')
