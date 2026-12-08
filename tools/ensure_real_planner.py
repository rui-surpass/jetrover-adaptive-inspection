"""Ask the existing supervisor to add feedback/MoveIt; never starts another driver."""
import argparse,json,sys,time,uuid,subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from inspection.commission_checks import active_session
from inspection.test_session import atomic_json
from inspection.vendor_moveit import moveit_resources

def main():
    p=argparse.ArgumentParser();p.add_argument('--out',required=True,type=Path);args=p.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    try:
        folder=active_session(ROOT);request_id=uuid.uuid4().hex
        for package in ('moveit_ros_move_group','moveit_msgs'):
            check=subprocess.run(['ros2','pkg','prefix',package],capture_output=True,text=True,timeout=6)
            if check.returncode:raise RuntimeError('机器人缺少规划依赖 '+package+'；本轮不启动规划或额外扫描，先保存环境报告。')
        moveit_resources()
        atomic_json(folder/'adaptive_mode.request',{'request_id':request_id})
        deadline=time.monotonic()+50;reply=None
        while time.monotonic()<deadline:
            if (args.out/'cancel.request').exists():raise RuntimeError('已取消模式准备，已启动进程仍归统一会话管理')
            try:reply=json.loads((folder/'adaptive_mode.response').read_text(encoding='utf-8'))
            except (OSError,ValueError):reply=None
            if reply and reply.get('request_id')==request_id:break
            time.sleep(.2)
        if not reply or reply.get('request_id')!=request_id:raise TimeoutError('统一会话未响应模式请求')
        if reply.get('status')!='started':raise RuntimeError(reply.get('error','模式准备失败'))
        while time.monotonic()<deadline:
            active_session(ROOT)
            r=subprocess.run(['ros2','service','list'],capture_output=True,text=True,timeout=6)
            if r.returncode==0 and {'/compute_fk','/check_state_validity','/apply_planning_scene','/get_planning_scene','/plan_kinematic_path'}<=set(r.stdout.split()):break
            time.sleep(.5)
        else:raise TimeoutError('规划服务50秒内未就绪，查看本轮planner.log')
        with (args.out/'feedback_check.log').open('w',encoding='utf-8') as log:
            check=subprocess.run([sys.executable,str(ROOT/'tools/check_live_feedback.py'),'--observe-seconds','3'],stdout=log,stderr=subprocess.STDOUT,timeout=20)
        if check.returncode:
            lines=(args.out/'feedback_check.log').read_text(encoding='utf-8',errors='replace').splitlines()
            detail=next((line.split('RuntimeError: ',1)[1] for line in reversed(lines) if line.startswith('RuntimeError: ')),None)
            raise RuntimeError(detail or '真实反馈/TF尚未就绪，查看本任务feedback_check.log')
        result={'status':'adaptive_mode_ready','message':'规划服务和实测反馈已连接，不代表标定或运动验收通过'};code=0
    except Exception as e:result={'status':'failed','error':str(e)};code=2
    atomic_json(args.out/'result.json',result);print(json.dumps(result,ensure_ascii=False));return code

if __name__=='__main__':raise SystemExit(main())
