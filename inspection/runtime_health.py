"""Linux process diagnostics. No signals, no hardware commands."""
from pathlib import Path
import os


def simulation_processes(proc_root='/proc'):
    groups={'planner':[],'viewer':[],'launcher':[]}
    for entry in Path(proc_root).glob('[0-9]*'):
        try:
            args=(entry/'cmdline').read_bytes().split(b'\0');args=[a.decode(errors='replace') for a in args if a]
            if not args:continue
            kind=None
            if Path(args[0]).name=='move_group':kind='planner'
            elif Path(args[0]).name=='rviz2':kind='viewer'
            elif 'hiwonder_moveit_config' in args and 'demo.launch.py' in args:kind='launcher'
            if kind:groups[kind].append({'pid':int(entry.name),'command':args})
        except (OSError,ValueError):pass
    return groups


def ensure_single_planner():
    processes=simulation_processes()
    if len(processes['planner'])>1:
        pids=', '.join(str(p['pid']) for p in processes['planner'])
        raise RuntimeError(f'检测到{len(processes["planner"])}个后台规划进程（PID {pids}），即使只看到一个RViz窗口也存在重复。请停止多余的启动终端，保留一套后重试。诊断已保存，本次未执行运动。')
    return processes
