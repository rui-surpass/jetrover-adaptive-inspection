"""Bounded, read-only ROS discovery. Never starts drivers or submits commands."""
import importlib.util
import json
import os
import platform
import shutil
import subprocess
import sys
import time
from pathlib import Path


def run_command(args, timeout=6):
    started = time.monotonic()
    try:
        result = subprocess.run(args, capture_output=True, text=True, errors='replace',
                                timeout=timeout, check=False)
        return {'command': args, 'status': 'ok' if result.returncode == 0 else 'error',
                'returncode': result.returncode, 'stdout': result.stdout[-24000:],
                'stderr': result.stderr[-4000:], 'elapsed_s': round(time.monotonic()-started, 2)}
    except subprocess.TimeoutExpired:
        return {'command': args, 'status': 'timeout', 'timeout_s': timeout}
    except OSError as error:
        return {'command': args, 'status': 'error', 'error': str(error)}


def collect(root, runner=run_command, ros2_path=None):
    root = Path(root)
    config = json.loads((root/'config/workbench.json').read_text(encoding='utf-8'))
    camera = config['camera']
    modules = {}
    for name in ('numpy', 'PIL', 'tkinter', 'rclpy', 'cv_bridge', 'message_filters', 'tf2_ros'):
        try:
            modules[name] = importlib.util.find_spec(name) is not None
        except (ImportError, ValueError):
            modules[name] = False
    report = {
        'schema': 'inspection-field-probe-v1', 'created_unix': time.time(),
        'status': 'inventory_only_not_hardware_acceptance',
        'robot_motion_requested': False, 'hardware_feedback_verified': False,
        'system': {'platform': platform.platform(), 'architecture': platform.machine(),
                   'python': sys.executable, 'python_version': platform.python_version()},
        'environment': {key: os.environ.get(key) for key in
                        ('ROS_VERSION', 'ROS_DISTRO', 'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY',
                         'RMW_IMPLEMENTATION', 'MACHINE_TYPE', 'DEPTH_CAMERA_TYPE','need_compile','LIDAR_TYPE')},
        'modules_locatable_not_import_verified': modules,
        'configured_camera': camera, 'commands': {},
        'notes': [
            '此报告只盘点环境与ROS图，不启动设备、不更改配置、不发送运动指令。',
            '相机话题来自当前配置，是待核查候选，不会自动改成发现的其他话题。',
            '状态话题或轨迹action存在，不代表已经取得实测舵机反馈或完成实机验收。',
            '报告生成完成不代表实机已就绪；请检查每项状态与实际输出。',
        ],
    }
    missing = [name for name, found in modules.items() if not found]
    if missing:
        report['notes'].append('当前Python未找到以下模块：'+', '.join(missing)+'；先核对是否使用机器人原有ROS Python环境。')
    ros2 = ros2_path if ros2_path is not None else shutil.which('ros2')
    if not ros2:
        report['notes'].append('当前终端找不到ros2；使用机器人已有ROS终端或加载其实际环境后再运行。')
        return report
    queries = {
        'nodes': ['node', 'list'], 'topics': ['topic', 'list', '-t'],
        'services': ['service', 'list', '-t'], 'actions': ['action', 'list', '-t'],
    }
    topics = list(dict.fromkeys(camera[k] for k in ('rgb_topic', 'depth_topic', 'info_topic')))
    for i, topic in enumerate(topics):
        queries['camera_topic_'+str(i+1)] = ['topic', 'info', topic, '--verbose']
    for name, args in queries.items():
        report['commands'][name] = runner([ros2, *args], timeout=6)
    return report


def write_report(folder, report):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=False)
    (folder/'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    lines = ['JetRover 现场只读自检', '盘点完成，不代表实机验收通过。', '',
             json.dumps(report['system'], ensure_ascii=False, indent=2),
             json.dumps(report['environment'], ensure_ascii=False, indent=2),
             '模块可定位（未测试硬件）：'+json.dumps(report['modules_locatable_not_import_verified'], ensure_ascii=False)]
    lines += report['notes']
    for key, item in report['commands'].items():
        lines += ['', key+'：'+item['status'], ' '.join(item['command']),
                  item.get('stdout', ''), item.get('stderr', ''), item.get('error', '')]
    (folder/'report.txt').write_text('\n'.join(lines), encoding='utf-8')
    return folder
