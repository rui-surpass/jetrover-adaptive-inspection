#!/usr/bin/env python3
"""Read one close-timestamp RGB-D pair. No TF requirement, no robot commands."""
import argparse
import json
import sys
import time
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout',type=float,default=12.)
    parser.add_argument('--out',type=Path,help='本轮检查独立输出目录，不能覆盖旧记录')
    args = parser.parse_args()
    if not 1 <= args.timeout <= 60:
        parser.error('timeout must be between 1 and 60 seconds')
    out = args.out or ROOT/'runs/camera_tests'/(time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6])
    out.mkdir(parents=True,exist_ok=False)
    report = {'status':'NOT_COMPLETED','robot_motion_requested':False,
              'alignment_verified':False,'depth_scale_verified':False,'errors':[]}
    node = None
    rclpy = None
    initialized = False
    code = 2
    try:
        import numpy as np
        from PIL import Image as PilImage
        import rclpy
        from sensor_msgs.msg import Image,CameraInfo
        from rclpy.qos import qos_profile_sensor_data
        from cv_bridge import CvBridge
        from inspection.camera_checks import depth_summary,depth_preview
        cfg = json.loads((ROOT/'config/workbench.json').read_text(encoding='utf-8'))['camera']
        report['topics'] = {k:cfg[k] for k in ('rgb_topic','depth_topic','info_topic')}
        rclpy.init();initialized=True
        node=rclpy.create_node('inspection_camera_test_readonly')
        bridge=CvBridge();colors=[];depths=[];infos=[];pair=None
        def stamp(msg):return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        def receive(buffer,msg):
            buffer.append(msg)
            del buffer[:-8]
        subscriptions = [
            node.create_subscription(Image,cfg['rgb_topic'],lambda m:receive(colors,m),qos_profile_sensor_data),
            node.create_subscription(Image,cfg['depth_topic'],lambda m:receive(depths,m),qos_profile_sensor_data),
            node.create_subscription(CameraInfo,cfg['info_topic'],lambda m:receive(infos,m),qos_profile_sensor_data)]
        print('读取彩色、深度和内参，最多等待 %.0f 秒；不发送运动指令。'%args.timeout,flush=True)
        deadline=time.monotonic()+args.timeout
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
            candidates=[(abs(stamp(c)-stamp(d)),c,d) for c in colors for d in depths
                        if stamp(c)>0 and stamp(d)>0]
            if candidates:
                delta,c,d=min(candidates,key=lambda x:x[0])
                if delta<=.05:pair=(c,d,delta)
            if pair and infos:break
        report['messages_seen']={'rgb_buffered':len(colors),'depth_buffered':len(depths),'info_buffered':len(infos)}
        if not pair:
            # Preserve each available stream without falsely pairing their pixels.
            if colors:
                PilImage.fromarray(bridge.imgmsg_to_cv2(colors[-1],'rgb8')).save(out/'rgb_unpaired.png')
                report['last_rgb_stamp']=stamp(colors[-1])
            if depths:
                np.save(out/'depth_unpaired.npy',bridge.imgmsg_to_cv2(depths[-1],'passthrough'),allow_pickle=False)
                report['last_depth_stamp']=stamp(depths[-1])
            if not colors:reason='未收到彩色图像；检查厂家相机启动日志和彩色话题。'
            elif not depths:reason='彩色已收到，但未收到深度；这不是彩色相机完全打不开。检查深度流与相机日志。'
            else:reason='彩色与深度均收到，但未取得时间差不超过50毫秒的图像对；检查时间戳与同步。'
            raise ValueError(reason)
        color,depth_msg,delta=pair
        rgb=bridge.imgmsg_to_cv2(color,'rgb8').copy()
        if depth_msg.encoding not in ('16UC1','32FC1'):
            raise ValueError('不支持的深度编码：'+depth_msg.encoding)
        depth=bridge.imgmsg_to_cv2(depth_msg,'passthrough').copy()
        summary=depth_summary(depth)
        report.update(depth=summary,depth_encoding=depth_msg.encoding,
                      rgb_size=[color.width,color.height],pair_delta_s=delta,
                      rgb_stamp=stamp(color),depth_stamp=stamp(depth_msg),
                      rgb_frame=color.header.frame_id,depth_frame=depth_msg.header.frame_id,
                      dimensions_match=bool(depth.shape==rgb.shape[:2]))
        PilImage.fromarray(rgb).save(out/'rgb.png')
        np.save(out/'depth_raw.npy',depth,allow_pickle=False)
        PilImage.fromarray(depth_preview(depth)).save(out/'depth_preview.png')
        if infos:
            info=infos[-1]
            def finite_values(values):
                return [float(v) if np.isfinite(v) else None for v in values]
            report['camera_info']={'frame_id':info.header.frame_id,'width':info.width,'height':info.height,
                                   'K':finite_values(info.k),'P':finite_values(info.p),
                                   'R':finite_values(info.r),'D':finite_values(info.d),
                                   'distortion_model':info.distortion_model,'stamp':stamp(info)}
            intrinsics=np.array(info.k).reshape(3,3)
            info_ok=bool(info.header.frame_id==color.header.frame_id and
                         (info.width,info.height)==(color.width,color.height) and
                         np.isfinite(intrinsics).all() and intrinsics[0,0]>0 and intrinsics[1,1]>0)
        else:info_ok=False
        report['camera_info_basic_match']=info_ok
        if not summary['positive_finite_fraction']:
            report['status']='DEPTH_ALL_INVALID'
        elif not report['dimensions_match'] or not info_ok:
            report['status']='CAPTURED_NEEDS_INTERFACE_CHECK'
        else:
            report['status']='CAPTURE_OK_NOT_CALIBRATED';code=0
        report['note']='非零值不等于距离准确；同尺寸不等于已配准。预览图自动拉伸，仅用于显示。此步骤不核验TF或控制器。'
        print('结果：'+report['status'])
        print('深度编码：'+depth_msg.encoding)
        print('深度非零且有限像素：%.1f%%'%(100*summary['positive_finite_fraction']))
        print('深度原始值 最小/中位/最大：',summary['raw_min'],summary['raw_median'],summary['raw_max'])
        print('中心区域原始中位值：',summary['center_raw_median'])
        print('图像时间差：%.1f ms；同尺寸：%s；内参基本匹配：%s'%(delta*1000,report['dimensions_match'],info_ok))
        print(report['note'])
    except Exception as error:
        report['errors'].append(str(error))
        print('未通过：'+str(error),flush=True)
    finally:
        try:
            if node is not None:node.destroy_node()
            if initialized and rclpy.ok():rclpy.shutdown()
        except Exception as error:
            report['errors'].append('清理节点时异常：'+str(error))
        (out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
        print('报告与图像目录：'+str(out.resolve()),flush=True)
    return code


if __name__=='__main__':raise SystemExit(main())
