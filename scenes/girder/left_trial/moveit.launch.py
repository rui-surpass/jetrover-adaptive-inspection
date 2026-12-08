"""Isolated 0.9-scale vendor mock stack for the left-bay inspection."""
from pathlib import Path
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
import yaml

sys.path.insert(0,str(Path(__file__).resolve().parent))
from sensor import scaled_urdf


def rviz_config(share):
    paths=(share/'rviz/moveit.rviz',
           Path.home()/'ros2_ws/src/hiwonder_moveit_config/rviz/moveit.rviz')
    cfg={}
    for source in paths:
        try:
            cfg=yaml.safe_load(source.read_text(encoding='utf-8')) or {}
        except (OSError,yaml.YAMLError):
            continue
        if isinstance(cfg,dict):
            break
        cfg={}
    manager=cfg.setdefault('Visualization Manager',{})
    manager.setdefault('Global Options',{}).update({'Fixed Frame':'base_footprint','Frame Rate':15})
    displays=manager.setdefault('Displays',[])
    cfg.setdefault('Panels',[{'Class':'rviz_common/Displays','Name':'Displays'},
                             {'Class':'rviz_common/Views','Name':'Views'}])
    for display in (
        {'Name':'Grid','Class':'rviz_default_plugins/Grid','Enabled':True,'Cell Size':0.10},
        {'Name':'MotionPlanning','Class':'moveit_rviz_plugin/MotionPlanning','Enabled':True,
         'Robot Description':'robot_description','Planning Scene Topic':'/monitored_planning_scene',
         'Planning Request':{'Planning Group':'arm','Query Goal State':False}},
        {'Name':'Inspection markers','Class':'rviz_default_plugins/MarkerArray','Enabled':True,
         'Topic':{'Value':'/inspection/markers','Durability Policy':'Transient Local'}},
    ):
        if not any(d.get('Class')==display['Class'] for d in displays):
            displays.append(display)
    displays.append({'Name':'Steel girder and crack','Class':'rviz_default_plugins/MarkerArray',
                     'Enabled':True,'Topic':{'Value':'/left_girder/visuals',
                                              'Durability Policy':'Transient Local',
                                              'Reliability Policy':'Reliable'}})
    displays.append({'Name':'Left bay camera','Class':'rviz_default_plugins/Image','Enabled':True,
                     'Topic':{'Value':'/left_girder/rgb','Durability Policy':'Transient Local',
                              'Reliability Policy':'Reliable','Depth':1}})
    for display in displays:
        if display.get('Class') in ('moveit_rviz_plugin/MotionPlanning','moveit_rviz_plugin/PlanningScene'):
            display.setdefault('Scene Geometry',{}).update({'Show Scene Geometry':True,'Scene Alpha':.35})
    view=manager.setdefault('Views',{}).setdefault('Current',{})
    view.update({'Class':'rviz_default_plugins/Orbit','Distance':1.9,'Pitch':.45,
                 'Yaw':.76,'Focal Point':{'X':0.,'Y':0.,'Z':.30}})
    target=Path(os.environ['LEFT_TRIAL_RUN'])/'left_trial.rviz'
    target.write_text(yaml.safe_dump(cfg,sort_keys=False),encoding='utf-8')
    return target


def generate_launch_description():
    share=Path(get_package_share_directory('hiwonder_moveit_config'))
    moveit=(MoveItConfigsBuilder('hiwonder',package_name='hiwonder_moveit_config')
            .robot_description(file_path='config/jetrover.urdf.xacro',
                               mappings={'ros2_control_hardware_type':'mock_components'})
            .robot_description_semantic(file_path='config/jetrover.srdf')
            .trajectory_execution(file_path='config/moveit_controllers.yaml')
            .planning_scene_monitor(publish_planning_scene=True,publish_geometry_updates=True,
                                    publish_state_updates=True,publish_transforms_updates=True)
            .planning_pipelines(pipelines=['ompl']).to_moveit_configs())
    xml=moveit.robot_description['robot_description']
    if 'mock_components/GenericSystem' not in xml:
        raise RuntimeError('Vendor description did not provide mock hardware')
    moveit.robot_description['robot_description']=scaled_urdf(xml,.9)
    description=moveit.robot_description
    nodes=[
        Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[description],
             output='screen',respawn=True,respawn_delay=2.),
        Node(package='moveit_ros_move_group',executable='move_group',output='screen',parameters=[moveit.to_dict()]),
        Node(package='controller_manager',executable='ros2_control_node',output='screen',
             parameters=[description,str(share/'config/ros2_controllers.yaml')],
             remappings=[('/controller_manager/robot_description','/robot_description')]),
        Node(package='rviz2',executable='rviz2',arguments=['-d',str(rviz_config(share))],
             parameters=[description,moveit.robot_description_semantic,moveit.robot_description_kinematics,
                         moveit.planning_pipelines,moveit.joint_limits]),
    ]
    for delay,name in enumerate(('joint_state_broadcaster','arm_controller'),start=5):
        nodes.append(TimerAction(period=float(delay),actions=[
            Node(package='controller_manager',executable='spawner',
                 arguments=[name,'-c','/controller_manager','--controller-manager-timeout','65'])
        ]))
    return LaunchDescription(nodes)
