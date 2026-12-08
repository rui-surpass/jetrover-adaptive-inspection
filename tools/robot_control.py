#!/usr/bin/env python3
"""Physical feedback / single-step manual control. Opening this tool never moves the arm."""
import argparse
import json
from pathlib import Path
import sys
import time
from contextlib import nullcontext

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))


def confirm_stopped(arm):
    samples=[]
    try:
        time.sleep(.35)
        for _ in range(3):
            values=arm.read()
            samples.append({name:arm.mapping.to_pulse(name,value) for name,value in values.items()})
            time.sleep(.25)
    except Exception as error:
        return {'status':'stop_requested_rest_not_verified','message':'已请求停止，停稳状态未知：'+str(error),'samples':samples}
    stable=all(max(s[n] for s in samples)-min(s[n] for s in samples)<=2 for n in samples[0])
    return {'status':'stop_requested_rest_measured' if stable else 'stop_requested_rest_not_verified',
            'message':'已请求停止；三次完整读回显示位置稳定。' if stable else '已请求停止；关节读回仍在变化。',
            'samples':samples}


def run(args):
    import rclpy
    from inspection.robot_control import PhysicalArm
    config=json.loads((ROOT/'config/robot.json').read_text(encoding='utf-8'))
    node=None;arm=None
    rclpy.init()
    try:
        node=rclpy.create_node('inspection_stop_request' if args.operation=='stop' else 'inspection_manual_arm')
        def cancel():
            if (args.out/'cancel.request').exists():raise InterruptedError('已取消当前手动任务')
        def wait(future,timeout=8):
            deadline=time.monotonic()+timeout
            while not future.done() and time.monotonic()<deadline:
                cancel();rclpy.spin_until_future_complete(node,future,timeout_sec=.1)
            if not future.done():future.cancel();raise TimeoutError('舵机读取响应超时')
            result=future.result()
            if result is None:raise RuntimeError('空舵机响应')
            return result
        arm=PhysicalArm(node,config,wait,cancel,writable=args.operation!='read')
        # Let discovery progress before checking ownership / publishing.
        end=time.monotonic()+1
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
        if args.operation=='stop':
            arm.stop()
            return confirm_stopped(arm)
        with (arm.motion_scope('界面单步') if args.operation=='jog' else nullcontext()):
            state=arm.read()
            if args.operation=='read':return {'status':'measured','joints_rad':state,'feedback_source':config['read_service'],'read_timing':arm.last_read_timing}
            goal=arm.mapping.jog_goal(state,args.joint,args.delta_deg)
            actual=arm.move_verified(goal,expected_start=state)
            return {'status':'jog_completed','start':state,'goal':goal,'joints_rad':actual}
    finally:
        if arm:arm.close()
        if node:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation',choices=['read','jog','stop'])
    parser.add_argument('--joint',default='joint1');parser.add_argument('--delta-deg',type=float,default=1.)
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    try:result=run(args);code=0
    except Exception as error:result={'status':'failed','error':str(error)};code=2
    (args.out/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    print(json.dumps(result,ensure_ascii=False,indent=2))
    return code


if __name__=='__main__':raise SystemExit(main())
