"""Add the factory camera to a running session, without restarting the arm driver."""
import os
from pathlib import Path
import subprocess
import sys


def generate_launch_description():
    from launch import LaunchDescription
    from launch.actions import IncludeLaunchDescription
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from ament_index_python.packages import get_package_share_directory
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
    from inspection.session_environment import require_camera_environment
    require_camera_environment(os.environ)
    result=subprocess.run(['ros2','node','list','--no-daemon','--spin-time','1.0'],capture_output=True,text=True,timeout=8)
    if result.returncode:raise RuntimeError('无法确认相机是否已启动，拒绝重复启动')
    camera_nodes=[n for n in result.stdout.split() if n.startswith('/depth_cam/')]
    if camera_nodes:raise RuntimeError('已有相机节点，请保留现有相机会话，不重复启动：'+str(camera_nodes))
    camera=Path(get_package_share_directory('peripherals'))/'launch/depth_camera.launch.py'
    if not camera.is_file():raise FileNotFoundError('厂家相机启动文件不存在：'+str(camera))
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(str(camera)))])
