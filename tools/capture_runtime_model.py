#!/usr/bin/env python3
"""Read-only runtime model and static TF capture. Does not access servo services."""
import argparse
import json
from pathlib import Path
import sys
import time
import shutil
import traceback

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--out',required=True,type=Path)
    parser.add_argument('--optical-frame',required=True);args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    report={'status':'failed','robot_motion_requested':False,'calibration_verified':False};node=None;context=None;executor=None
    try:
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
        from rclpy.time import Time
        from rcl_interfaces.srv import GetParameters
        from tf2_ros import Buffer,TransformListener
        from tf2_msgs.msg import TFMessage
        from sensor_msgs.msg import CameraInfo
        from rclpy.qos import qos_profile_sensor_data
        from inspection.ros_camera import transform_matrix
        from inspection.core import CameraChain
        context=Context();rclpy.init(context=context)
        node=rclpy.create_node('inspection_calibration_model_capture',context=context)
        executor=SingleThreadedExecutor(context=context);executor.add_node(node)
        buffer=Buffer(node=node);listener=TransformListener(buffer,node);static={};camera_info={};depth_to_color=[]
        camera_cfg=json.loads((ROOT/'config/workbench.json').read_text(encoding='utf-8'))['camera']
        def receive_info(label,msg):
            camera_info[label]={'frame_id':msg.header.frame_id,'width':msg.width,'height':msg.height,
                'K':list(msg.k),'D':list(msg.d),'P':list(msg.p),'R':list(msg.r),'distortion_model':msg.distortion_model}
        depth_info=camera_cfg['depth_topic'].rsplit('/',1)[0]+'/camera_info'
        ci_subscriptions=[node.create_subscription(CameraInfo,topic,lambda msg,key=label:receive_info(key,msg),qos_profile_sensor_data)
                          for label,topic in [('rgb',camera_cfg['info_topic']),('depth',depth_info)]]
        try:
            from orbbec_camera_msgs.msg import Extrinsics
            from rosidl_runtime_py.convert import message_to_ordereddict
            extrinsic_topic=camera_cfg['depth_topic'].split('/depth/')[0]+'/depth_to_color'
            def receive_extrinsics(msg):
                depth_to_color[:]=[message_to_ordereddict(msg)]
            extra_subscription=node.create_subscription(Extrinsics,extrinsic_topic,receive_extrinsics,
                QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
        except ImportError:report['extrinsics_topic_note']='厂家消息类型不可用；仍保留静态TF和运行模型，不推测参数'
        def receive(msg):
            for t in msg.transforms:
                q=t.transform.rotation;p=t.transform.translation
                static[(t.header.frame_id,t.child_frame_id)]={'parent':t.header.frame_id,'child':t.child_frame_id,
                    'translation':[p.x,p.y,p.z],'quaternion_xyzw':[q.x,q.y,q.z,q.w]}
        subscription=node.create_subscription(TFMessage,'/tf_static',receive,QoSProfile(depth=100,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
        client=node.create_client(GetParameters,'/robot_state_publisher/get_parameters')
        if not client.wait_for_service(timeout_sec=4):raise RuntimeError('实体robot_state_publisher参数服务未就绪')
        request=GetParameters.Request();request.names=['robot_description'];future=client.call_async(request)
        executor.spin_until_future_complete(future,timeout_sec=4)
        if not future.done() or future.result() is None:raise RuntimeError('读取运行URDF超时')
        values=future.result().values
        if len(values)!=1 or values[0].type!=4:raise RuntimeError('URDF参数类型错误')
        xml=values[0].string_value
        (args.out/'runtime.urdf').write_text(xml,encoding='utf-8')
        cfg=json.loads((ROOT/'config/real_planning.json').read_text(encoding='utf-8'))
        chain=CameraChain(xml,cfg['base_frame'],cfg['camera_frame'])
        report['camera_chain_joints']=chain.names
        deadline=time.monotonic()+5;matrix=None
        while time.monotonic()<deadline:
            executor.spin_once(timeout_sec=.05)
            try:
                tf=buffer.lookup_transform(cfg['camera_frame'],args.optical_frame,Time())
                q=tf.transform.rotation;p=tf.transform.translation
                matrix=transform_matrix([p.x,p.y,p.z],[q.x,q.y,q.z,q.w]).tolist()
            except Exception:pass
        (args.out/'tf_static.json').write_text(json.dumps(list(static.values()),indent=2),encoding='utf-8')
        (args.out/'driver_camera_info.json').write_text(json.dumps(camera_info,indent=2),encoding='utf-8')
        (args.out/'driver_depth_to_color.json').write_text(json.dumps(depth_to_color,indent=2),encoding='utf-8')
        report['camera_info_streams_captured']=list(camera_info)
        report['depth_to_color_topic_captured']=bool(depth_to_color)
        if matrix is None:raise RuntimeError('没有取得camera_frame到实际图像光学帧的TF')
        report.update(T_camera_frame_optical_nominal=matrix,camera_frame=cfg['camera_frame'],
                      optical_frame=args.optical_frame,static_transform_count=len(static),
                      note='名义模型候选，需实物安装核验；不自动写入配置或解锁运动。')
        # Preserve model inputs for offline reconstruction, including referenced meshes.
        from ament_index_python.packages import get_package_share_directory
        share=Path(get_package_share_directory('jetrover_description'));total=0;skipped=[]
        for p in share.rglob('*'):
            if not p.is_file():continue
            size=p.stat().st_size
            if size>20_000_000 or total+size>100_000_000:skipped.append(str(p.relative_to(share)));continue
            dest=args.out/'jetrover_description'/p.relative_to(share);dest.parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(p,dest);total+=size
        report.update(model_files_skipped=skipped,status='captured' if static and not skipped else 'incomplete')
    except Exception as e:
        report['error']=str(e)
        (args.out/'traceback.txt').write_text(traceback.format_exc(),encoding='utf-8')
    finally:
        if executor is not None:executor.shutdown(timeout_sec=2)
        if node is not None:node.destroy_node()
        if context is not None and context.ok():context.shutdown()
        (args.out/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(report,ensure_ascii=False,indent=2));return 0 if report['status']=='captured' else 2

if __name__=='__main__':raise SystemExit(main())
