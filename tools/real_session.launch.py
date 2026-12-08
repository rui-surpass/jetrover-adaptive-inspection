"""Dedicated physical driver + camera + measured feedback + TF. No automatic arm motion."""
from pathlib import Path
import os
import subprocess
import sys
import shutil


def generate_launch_description():
    from launch import LaunchDescription
    from launch.actions import ExecuteProcess,IncludeLaunchDescription,DeclareLaunchArgument,EmitEvent,OpaqueFunction
    from launch.events import Shutdown
    from launch.conditions import IfCondition
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch_ros.actions import Node
    from launch_ros.parameter_descriptions import ParameterValue
    from launch.substitutions import Command,LaunchConfiguration
    from ament_index_python.packages import get_package_share_directory
    result=subprocess.run(['ros2','node','list','--no-daemon','--spin-time','1.0'],capture_output=True,text=True,timeout=8)
    if result.returncode:raise RuntimeError('无法确认当前ROS节点，拒绝重复启动驱动')
    forbidden={'/ros_robot_controller','/servo_manager','/controller_manager','/arm_controller',
               '/robot_state_publisher','/depth_cam/depth_cam','/inspection_feedback_reader','/inspection_first_arm_test','/inspection_manual_arm'}
    conflicts=forbidden.intersection(result.stdout.split())
    if conflicts:raise RuntimeError('先退出厂家Arm并停止APP及其他测试会话；已有节点：'+str(sorted(conflicts)))
    if not Path('/dev/rrc').exists():raise RuntimeError('厂家控制串口/dev/rrc不存在；不尝试其他串口')
    if not shutil.which('fuser'):raise RuntimeError('缺少fuser，无法核对控制串口占用；请先补齐系统端口检查工具')
    owner=subprocess.run(['fuser','/dev/rrc'],capture_output=True,text=True,timeout=4)
    if owner.returncode!=1:
        raise RuntimeError('串口仍被占用或无法确认已释放：'+owner.stdout.strip()+' '+owner.stderr.strip())
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():continue
        try:
            cwd=(entry/'cwd').readlink()
            command=(entry/'cmdline').read_bytes()
            if cwd.name=='arm_pc' and b'main.py' in command:
                raise RuntimeError('厂家Arm仍在运行，请先退出其界面，避免串口冲突')
        except (OSError,PermissionError):pass
    root=Path(__file__).resolve().parents[1]
    description=Path(get_package_share_directory('jetrover_description'))/'urdf/jetrover.xacro'
    if not description.exists():description=Path.home()/'ros2_ws/src/simulations/jetrover_description/urdf/jetrover.xacro'
    if not description.exists():raise FileNotFoundError('厂家机器人xacro不存在')
    camera=Path(get_package_share_directory('peripherals'))/'launch/depth_camera.launch.py'
    if not camera.exists():camera=Path.home()/'ros2_ws/src/peripherals/launch/depth_camera.launch.py'
    if not camera.exists():raise FileNotFoundError('厂家相机启动文件不存在')
    if not os.environ.get('MACHINE_TYPE') or not os.environ.get('LIDAR_TYPE') or not os.environ.get('DEPTH_CAMERA_TYPE'):
        raise RuntimeError('先打开厂家原有ROS终端，保留实机环境变量')
    sys.path.insert(0,str(root))
    from inspection.feedback_reliability import read_lock
    from inspection.session_environment import require_camera_environment
    with read_lock(root/'runs/control_operation.lock',timeout=0.):pass
    def validate_camera(context):
        if IfCondition(LaunchConfiguration('camera')).evaluate(context):
            require_camera_environment(os.environ)
        return []
    with read_lock(root/'runs/servo_read.lock',timeout=0.):
        (root/'runs/feedback_fault.txt').unlink(missing_ok=True)
        (root/'runs/feedback_fault.json').unlink(missing_ok=True)
        (root/'runs/commission_fault.json').unlink(missing_ok=True)
        (root/'runs/control_activity.json').unlink(missing_ok=True)
    return LaunchDescription([
        DeclareLaunchArgument('feedback',default_value='false'),
        DeclareLaunchArgument('camera',default_value='true'),
        OpaqueFunction(function=validate_camera),
        ExecuteProcess(cmd=[sys.executable,str(root/'tools/guarded_robot_driver.py')],output='screen',
                       on_exit=[EmitEvent(event=Shutdown(reason='控制驱动已退出；结束本会话，禁止继续使用失效接口'))]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(camera)),condition=IfCondition(LaunchConfiguration('camera'))),
        ExecuteProcess(cmd=[sys.executable,str(root/'tools/measured_joint_states.py')],output='screen',condition=IfCondition(LaunchConfiguration('feedback'))),
        Node(package='robot_state_publisher',executable='robot_state_publisher',name='robot_state_publisher',
             parameters=[{'robot_description':ParameterValue(Command(['xacro ',str(description)]),value_type=str),
                          'use_sim_time':False}],remappings=[('joint_states','/inspection/measured_joint_states')],output='screen')
    ])
