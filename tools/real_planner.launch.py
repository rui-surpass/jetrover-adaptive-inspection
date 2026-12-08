"""Planning-only MoveIt using the physical session model; never starts mock controllers."""
from pathlib import Path
import subprocess
import sys


def generate_launch_description():
    import yaml
    import rclpy
    from rcl_interfaces.srv import GetParameters
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument
    from launch.conditions import IfCondition
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node
    root=Path(__file__).resolve().parents[1]
    sys.path.insert(0,str(root))
    from inspection.moveit_model import real_semantics
    from inspection.vendor_moveit import moveit_resources
    vendor = moveit_resources()
    cfg = root / 'config/real_moveit'
    discovery=subprocess.run(['ros2','node','list','--no-daemon','--spin-time','1.0'],capture_output=True,text=True,timeout=8)
    if discovery.returncode or '/move_group' in discovery.stdout.split():
        raise RuntimeError('无法确认规划实例唯一，或已有move_group；不重复启动')
    rclpy.init();node=rclpy.create_node('inspection_planner_bootstrap')
    try:
        client=node.create_client(GetParameters,'/robot_state_publisher/get_parameters')
        if not client.wait_for_service(timeout_sec=5):raise RuntimeError('本轮实体模型服务未就绪，查看启动终端和 driver.log')
        request=GetParameters.Request();request.names=['robot_description']
        future=client.call_async(request);rclpy.spin_until_future_complete(node,future,timeout_sec=5)
        if not future.done():raise TimeoutError('读取实体模型超时')
        response=future.result()
        if response is None or len(response.values)!=1 or response.values[0].type!=4:raise ValueError('实体模型参数无效')
        xml=response.values[0].string_value
        if 'mock_components/GenericSystem' in xml:raise ValueError('实体规划会话拒绝mock模型')
    finally:node.destroy_node();rclpy.shutdown()
    def load(name):return yaml.safe_load((cfg/name).read_text(encoding='utf-8'))
    ompl=load('ompl_planning.yaml')
    ompl.update(planning_plugin='ompl_interface/OMPLPlanner',
                request_adapters='default_planner_request_adapters/AddTimeOptimalParameterization default_planner_request_adapters/FixWorkspaceBounds default_planner_request_adapters/FixStartStateBounds default_planner_request_adapters/FixStartStateCollision default_planner_request_adapters/FixStartStatePathConstraints',
                start_state_max_bounds_error=.1)
    semantics=real_semantics(xml,vendor['srdf'].read_text(encoding='utf-8'))
    # This entry uses DLS in the workbench and supplies joint goals to MoveIt.
    parameters={'robot_description':xml,'robot_description_semantic':semantics,
        'robot_description_planning':yaml.safe_load(vendor['joint_limits'].read_text(encoding='utf-8')),
        'planning_pipelines':['ompl'],'default_planning_pipeline':'ompl','ompl':ompl,
        'allow_trajectory_execution':False,'use_sim_time':False,'publish_robot_description_semantic':True,
        'publish_planning_scene':True,'publish_geometry_updates':True,'publish_state_updates':True,'publish_transforms_updates':True}
    return LaunchDescription([
        DeclareLaunchArgument('rviz',default_value='false'),
        Node(package='moveit_ros_move_group',executable='move_group',name='move_group',parameters=[parameters],
             remappings=[('joint_states','/inspection/measured_joint_states')],output='screen'),
        Node(package='rviz2',executable='rviz2',name='inspection_real_rviz',parameters=[parameters],
             arguments=['-d',str(vendor['rviz'])],condition=IfCondition(LaunchConfiguration('rviz')),output='screen')
    ])
