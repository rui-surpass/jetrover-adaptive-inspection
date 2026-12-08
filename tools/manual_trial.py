"""GUI adapter for the same bounded CLI trial; never opens a serial port."""
import argparse
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from tools import commission_arm

def main():
    p=argparse.ArgumentParser();p.add_argument('--out',required=True,type=Path)
    args,rest=p.parse_known_args();args.out.mkdir(parents=True,exist_ok=True)
    trial=args.out/'trial';old=sys.argv
    try:
        commission_arm.PROGRESS_PATH=args.out/'progress.json'
        sys.argv=['commission_arm',*rest,'--out',str(trial)]
        code=commission_arm.main()
        report=json.loads((trial/'result.json').read_text(encoding='utf-8')) if (trial/'result.json').exists() else dict(getattr(commission_arm,'LAST_REPORT',{'status':'failed','error':'试验未建立，查看console.log'}))
        report['trial_result_file']=str(trial/'result.json')
        (args.out/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
        return code
    finally:sys.argv=old

if __name__=='__main__':raise SystemExit(main())
