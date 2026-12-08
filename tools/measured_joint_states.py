#!/usr/bin/env python3
"""Publish servo-read arm state for a dedicated physical TF / MoveIt session."""
import json
from pathlib import Path
import sys
import time
import os
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))


def run_sampler():
    import rclpy
    from sensor_msgs.msg import JointState
    from inspection.robot_control import PhysicalArm
    from inspection.feedback_reliability import ReadBusy
    from inspection.feedback_reliability import paced_wait
    rclpy.init();node=rclpy.create_node('inspection_feedback_reader')
    config=json.loads((ROOT/'config/robot.json').read_text(encoding='utf-8'))
    def wait(future,timeout=8):
        rclpy.spin_until_future_complete(node,future,timeout_sec=timeout)
        if not future.done():future.cancel();raise TimeoutError('真实反馈读取超时')
        return future.result()
    arm=PhysicalArm(node,config,wait)
    arm.read_lock_timeout_s=0.
    pub=node.create_publisher(JointState,'/inspection/measured_joint_states',5)
    log=(Path(os.environ['JETROVER_SESSION_DIR']) if os.environ.get('JETROVER_SESSION_DIR') else ROOT/'runs')/'feedback_diagnostics.jsonl'
    log.parent.mkdir(parents=True,exist_ok=True)
    slow_count=0
    exit_code=0
    interval=float(config.get('feedback_poll_interval_s',.2))
    if not .2<=interval<=2.:raise ValueError('反馈读取间隔必须为0.2—2秒；不允许无等待连续扫描')
    print('持续反馈：每轮结束后实际等待至少%.3f秒；前台验收持有控制权时暂停扫描。'%interval,flush=True)
    def pace():paced_wait(interval,lambda:rclpy.spin_once(node,timeout_sec=0.),rclpy.ok)
    try:
        while rclpy.ok():
            try:
                scan_started=time.monotonic()
                state=arm.read()
                # Reading servos is sequential, not simultaneous. Do not publish a stale scan.
                timing=arm.last_read_timing
                with log.open('a',encoding='utf-8') as file:file.write(json.dumps({'time':time.time(),'scan_started_monotonic':scan_started,'scan_finished_monotonic':time.monotonic(),'minimum_rest_s':interval,'timing':timing})+'\n')
                span=timing['response_wait_s']
                if span>.5:
                    slow_count+=1
                    node.get_logger().warning('读回响应 %.3fs，超出TF窗口；连接等待 %.3fs，排队 %.3fs；记录在runs/feedback_diagnostics.jsonl'%(span,timing['service_wait_s'],timing['lock_wait_s']))
                    if slow_count>=3:
                        node.get_logger().error('连续3轮响应过慢，已停止采样；不继续堆积请求。');exit_code=2;break
                    pace();continue
                slow_count=0
                message=JointState();message.header.stamp=node.get_clock().now().to_msg()
                message.name=list(state);message.position=[float(v) for v in state.values()]
                pub.publish(message)
            except ReadBusy:
                pace();continue
            except Exception as error:
                with log.open('a',encoding='utf-8') as file:file.write(json.dumps({'time':time.time(),'error':str(error),'timing':getattr(arm,'last_read_timing',{})},ensure_ascii=False)+'\n')
                node.get_logger().error('已停止持续读回：'+str(error)+'；请检查诊断日志。');exit_code=2;break
            pace()
    except KeyboardInterrupt:pass
    finally:
        arm.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    return exit_code


def main():
    from inspection.feedback_reliability import read_lock,ReadBusy
    try:
        # Lifetime lock: GUI/CLI read locks serialize requests, but cannot prevent
        # two independently started background samplers from doubling the traffic.
        with read_lock(ROOT/'runs/feedback_sampler.lock',timeout=0.):
            return run_sampler()
    except ReadBusy:
        print('已有本项目持续读回进程；请保留现有终端，不重复启动。',flush=True)
        return 2


if __name__=='__main__':raise SystemExit(main())
