#!/usr/bin/env python3
"""Read-only inventory, usable before the robot control interfaces are adapted."""
import argparse
import sys
import time
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from inspection.field_probe import collect, write_report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    out = args.out or ROOT/'runs/field_checks'/(time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6])
    print('正在盘点系统与ROS接口，不发送运动指令。每项查询最多等待6秒。', flush=True)
    report = collect(ROOT)
    write_report(out, report)
    print('只读盘点已保存：'+str(out.resolve()), flush=True)
    for note in report['notes']:
        print(note, flush=True)
    failed = [name for name, item in report['commands'].items() if item['status'] != 'ok']
    if failed:
        print('需要检查的查询：'+', '.join(failed), flush=True)
    return 2 if failed or not report['commands'] else 0


if __name__ == '__main__':
    raise SystemExit(main())
