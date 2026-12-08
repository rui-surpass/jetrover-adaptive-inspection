"""Require two complete, fresh measured JointState messages; no motion or reads."""
import json
import math
from pathlib import Path
import time
import argparse


def valid_state(msg,names,now):
    stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
    return (len(msg.name)==len(names)==len(msg.position) and set(msg.name)==set(names)
            and len(set(msg.name))==len(msg.name) and all(math.isfinite(v) for v in msg.position)
            and 0<=now-stamp<=.5)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--observe-seconds',type=float,default=0.)
    args=parser.parse_args()
    if not 0<=args.observe_seconds<=120:parser.error('观察时长必须为0—120秒')
    import rclpy
    from sensor_msgs.msg import JointState,Image
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from tf2_ros import Buffer,TransformListener
    import sys
    root=Path(__file__).resolve().parents[1];sys.path.insert(0,str(root))
    from inspection.ros_camera import transform_matrix
    from inspection.frame_feedback import select_frame_feedback
    names=json.loads((root/'config/robot.json').read_text(encoding='utf-8'))['joints']
    camera=json.loads((root/'config/workbench.json').read_text(encoding='utf-8'))['camera']
    rclpy.init();node=rclpy.create_node('inspection_check_live_feedback');seen=[];last_received=[None]
    images=[];history=[];last_paired=None;last_pair_error='尚无图像时刻TF'
    buffer=Buffer();listener=TransformListener(buffer,node)
    def receive(msg):
        if valid_state(msg,names,node.get_clock().now().nanoseconds*1e-9):
            stamp=(msg.header.stamp.sec,msg.header.stamp.nanosec)
            if not seen or stamp>seen[-1]:
                seen.append(stamp);last_received[0]=time.monotonic()
                history.append({'stamp':stamp[0]+stamp[1]*1e-9,'positions':dict(zip(msg.name,msg.position))})
                del history[:-12]
    sub=node.create_subscription(JointState,'/inspection/measured_joint_states',receive,qos_profile_sensor_data)
    def image(msg):
        images.append((msg.header,time.monotonic()));del images[:-30]
    rgb_sub=node.create_subscription(Image,camera['rgb_topic'],image,qos_profile_sensor_data)
    try:
        end=time.monotonic()+10+args.observe_seconds;ready_at=None;completed=False
        while rclpy.ok() and time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.1)
            while images:
                header,received=images[0]
                if time.monotonic()-received>.5:images.pop(0);continue
                stamp=header.stamp.sec+header.stamp.nanosec*1e-9
                if not stamp:
                    last_pair_error='彩色图像缺少有效时间戳';images.pop(0);continue
                pair,reason=select_frame_feedback(history,stamp)
                if pair is None:
                    last_pair_error=reason;images.pop(0);continue
                try:
                    tf=buffer.lookup_transform(camera['base_frame'],header.frame_id,Time.from_msg(header.stamp))
                    q=tf.transform.rotation;t=tf.transform.translation
                    transform_matrix([t.x,t.y,t.z],[q.x,q.y,q.z,q.w])
                    last_paired=received;images.pop(0)
                except Exception as error:last_pair_error=str(error);break
            if last_paired is not None and time.monotonic()-last_paired<=1.:
                if ready_at is None:ready_at=time.monotonic()
                if time.monotonic()-last_received[0]>1.:raise RuntimeError('观察中断：超过1秒未收到新的有效实测状态')
                if time.monotonic()-ready_at>=args.observe_seconds:completed=True;break
            else:ready_at=None
        if len(seen)<2:raise RuntimeError('未取得两帧完整、新鲜、时间递增的真实关节状态；查看feedback.log')
        if last_paired is None:raise RuntimeError('没有一帧图像同时取得同帧实测关节和TF：'+last_pair_error)
        if not completed:raise RuntimeError('没有完成规定的持续观察，不视为通过')
        span=(seen[-1][0]-seen[0][0])+(seen[-1][1]-seen[0][1])*1e-9
        rate=(len(seen)-1)/span
        if rate>5.5:raise RuntimeError('实测发布频率超过5.5Hz，拒绝进入运动：'+str(rate))
        print('实测状态%d帧，频率%.2fHz，持续观察%.1f秒；图像时刻TF链可查。'%(len(seen),rate,args.observe_seconds))
        print('这不代表方向、精度、停止或安装标定验收通过。')
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    return 0


if __name__=='__main__':raise SystemExit(main())
