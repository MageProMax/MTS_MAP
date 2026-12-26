"""Factory RGB-D -> live MTS -> risk costmaps -> checked waypoint navigation."""
from pathlib import Path
import json
import os
import tempfile
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rm_mts_map.bundle import load_bundle
from rm_mts_map.nav_profile import navigation_profile
from rm_task_agent.private_env import load_private_env


def start(context):
    base=Path(__file__).resolve().parent
    root=base.parents[3]
    def value(name):return LaunchConfiguration(name).perform(context)
    model,_=load_bundle(value('bundle'))
    config,_=navigation_profile(yaml.safe_load(Path(value('param_file')).read_text()),model,center_mask=True)
    for scope in ('global_costmap','local_costmap'):
        config[scope][scope]['ros__parameters']['semantic_risk_layer']['enabled']=True
    with tempfile.NamedTemporaryFile('w',prefix='fire-mts-nav-',suffix='.yaml',delete=False) as stream:
        yaml.safe_dump(config,stream,sort_keys=False);parameters=stream.name
    navigation=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(base/'navigation_test.launch.py')),
        launch_arguments={**{k:value(k) for k in ('gui','use_rviz','use_ui','initial_pose_x','initial_pose_y','initial_pose_yaw')},
            'param_file':parameters,'enable_motion_guard':'true','lio_config':value('lio_config'),
            'client_action_name':'/mts/navigate_to_pose','perception_yaw_tracking':'true'}.items())
    runtime=base/'mts/runtime';runtime.mkdir(parents=True,exist_ok=True)
    shared={'use_sim_time':True,'map_id':model.map_id}
    # Navigation configurations remain in the main context for delayed nodes.
    # The semantic nodes use concrete typed parameters, not scoped substitutions.
    vision_python=value('vision_python')
    pythonpath=str(root/'.venv-vision/lib/python3.10/site-packages')+os.pathsep+os.environ.get('PYTHONPATH','')
    actions=[navigation,
        Node(package='rm_visual_perception',executable='rgbd_observer',prefix=vision_python,output='screen',parameters=[shared,{
            'detector':value('visual_detector'),'model_path':value('visual_model'),'device':'cpu',
            'confidence':float(value('visual_confidence')),
            'allowed_labels':['fire','person','goods','drum','pallet','board'],'process_period_s':.1}],
            additional_env={'PYTHONPATH':pythonpath,'YOLO_CONFIG_DIR':str(runtime/'ultralytics_config'),'MPLCONFIGDIR':'/tmp/factory_vision_matplotlib'}),
        Node(package='rm_mts_map',executable='mts_map_node',output='screen',parameters=[{
            'use_sim_time':True,'bundle':value('bundle'),'state_path':value('state_path'),
            'enable_online_semantics':True,'incident_object_policy':value('incident_object_policy')}]),
        Node(package='rm_semantic_memory',executable='semantic_memory_node',output='screen',parameters=[{
            'use_sim_time':True,'scene_topic':'/mts_map/scene','db_path':value('semantic_db')}]),
        Node(package='rm_semantic_navigation',executable='semantic_risk_node',output='screen',parameters=[shared,{
            'scene_topic':'/mts_map/scene','mts_bundle':value('bundle'),'padding_m':model.radius,'soft_margin_m':.35}]),
        Node(package='rm_mts_map',executable='mts_navigation_gateway',output='screen',parameters=[shared,{
            'require_motion_guard':True,'require_registration_health':True,'registration_timeout_s':5.0,
            'enable_localization_recovery':True}]),
        Node(package='rm_task_agent',executable='factory_patrol_agent',output='screen',parameters=[{
            'use_sim_time':True,'bundle':value('bundle'),'task_db_path':value('patrol_db'),
            'coverage_fraction':float(value('coverage_fraction')),
            'coverage_stall_timeout_s':float(value('coverage_stall_timeout_s')),
            'coverage_max_observations':int(value('coverage_max_observations'))}])]
    if value('enable_llm_agent').lower()=='true':
        try:private=load_private_env(str(root/'.env'))
        except (ValueError,OSError):private={}
        private.setdefault('DEEPSEEK_API_KEY','')
        actions.append(Node(package='rm_task_agent',executable='task_agent_node',output='screen',parameters=[shared,{
            'execution_backend':'factory_patrol','model':value('llm_model'),'task_db_path':value('agent_db'),
            'factory_region_timeout_s':float(value('factory_region_timeout_s'))}],additional_env=private))
    return actions


def generate_launch_description():
    base=Path(__file__).resolve().parent
    root=base.parents[3];models=root/'src/rm_visual_perception/models'
    confidence=json.loads((models/'factory_six_class_v1.json').read_text())['confidence']
    defaults={'gui':'true','use_rviz':'true','use_ui':'true',
        'bundle':str(base/'mts/bundle_factory_v3'),
        'state_path':str(base/'mts/runtime/closures_factory_v3.json'),
        'param_file':str(base/'nav2_params_no_mts.yaml'),
        'lio_config':str(base/'lio_factory.yaml'),
        'visual_detector':'yolo' if (root/'.venv-vision/bin/python').is_file() else 'factory_rgbd','visual_model':str(models/'factory_six_class_v1.pt'),
        'visual_confidence':str(confidence),'vision_python':str(root/'.venv-vision/bin/python') if (root/'.venv-vision/bin/python').is_file() else '/usr/bin/python3',
        'enable_llm_agent':'false','llm_model':'deepseek-flash',
        'patrol_db':str(base/'mts/runtime/factory_patrol_v3.sqlite3'),
        'agent_db':str(base/'mts/runtime/factory_agent_v3.sqlite3'),
        'semantic_db':str(base/'mts/runtime/online_memory.sqlite3'),
        'incident_object_policy':'lidar',
        'coverage_fraction':'0.95','coverage_max_observations':'64',
        'coverage_stall_timeout_s':'20','factory_region_timeout_s':'3600',
        'initial_pose_x':'-0.8','initial_pose_y':'-17.4','initial_pose_yaw':'0.0'}
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[OpaqueFunction(function=start)])
