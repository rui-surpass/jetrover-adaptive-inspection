#!/usr/bin/env python3
"""Three bounded, sequential physical reads. No motion, no retries after failure."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time
import uuid
ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path);args=parser.parse_args()
    out=args.out or ROOT/'runs/read_checks'/(time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6])
    out.mkdir(parents=True,exist_ok=False)
    report={'status':'not_completed','motion_requested':False,'reads':[]}
    for index in range(1,4):
        folder=out/('read_'+str(index));folder.mkdir()
        print('只读检查 %d/3，最长等待22秒；请保持A终端运行。'%index,flush=True)
        try:
            with (folder/'console.log').open('w',encoding='utf-8') as file:
                proc=subprocess.run([sys.executable,str(ROOT/'tools/robot_control.py'),'read','--out',str(folder)],stdout=file,stderr=subprocess.STDOUT,timeout=22)
            result=json.loads((folder/'result.json').read_text(encoding='utf-8'))
            report['reads'].append(result)
            if proc.returncode or result.get('status')!='measured':raise RuntimeError(result.get('error','读取未成功'))
            print('成功；响应耗时：'+str(result.get('read_timing',{}).get('response_wait_s','未记录'))+'秒',flush=True)
        except Exception as error:
            report.update(status='failed',failed_read=index,error=str(error))
            print('已停在第%d次：%s。保存A日志，不继续提交请求。'%(index,error),flush=True)
            break
        time.sleep(.5)
    else:report['status']='three_reads_completed_not_hardware_acceptance'
    (out/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    print('本轮记录：'+str(out.resolve()),flush=True)
    return 0 if report['status'].startswith('three_reads') else 2


if __name__=='__main__':raise SystemExit(main())
