#!/usr/bin/env python3
"""Package runs, active configuration and latest ROS launch logs for field review."""
import json
from pathlib import Path
import time
import uuid
import zipfile
ROOT=Path(__file__).resolve().parents[1]


def main():
    output=ROOT/('JetRover测试结果_'+time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]+'.zip')
    report={'note':'原始时间戳保留；时钟未校准时文件名不代表实际日历时间。','included':[],'missing':[]}
    sources=[('runs',ROOT/'runs'),('config',ROOT/'config')]
    rosroot=Path.home()/'.ros/log'
    latest=rosroot/'latest'
    if latest.exists() and latest.resolve().is_relative_to(rosroot.resolve()):sources.append(('latest_ros_launch',latest.resolve()))
    else:report['missing'].append('latest_ros_launch：请另保存A终端日志')
    with zipfile.ZipFile(output,'x',zipfile.ZIP_DEFLATED,strict_timestamps=False) as archive:
        for label,folder in sources:
            if not folder.exists():report['missing'].append(label);continue
            for path in sorted(folder.rglob('*')):
                if not path.is_file() or path.is_symlink() or path.suffix=='.zip' or path.name.endswith('.lock'):continue
                name=label+'/'+path.relative_to(folder).as_posix()
                archive.write(path,name);report['included'].append(name)
        archive.writestr('导出说明.json',json.dumps(report,ensure_ascii=False,indent=2))
    print('已保存：'+str(output.resolve()))
    print('请将这个ZIP下载回电脑；截图、照片和录像另行保留。')


if __name__=='__main__':main()
