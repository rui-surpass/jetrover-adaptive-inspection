"""Read-only camera source. All ROS access stays in one worker thread."""
import queue
import threading
import time
from .frame_feedback import select_frame_feedback


class PreviewPolicy:
    """Show RGB when synchronized depth disappears; never reuse an older depth."""
    def __init__(self):
        self.last_pair=None
        self.last_preview=None

    def paired(self,now):self.last_pair=now

    def rgb_only_due(self,now):
        if self.last_pair is not None and now-self.last_pair<1.:return False
        if self.last_preview is not None and now-self.last_preview<.2:return False
        self.last_preview=now
        return True


def transform_matrix(translation, quaternion):
    """Reject invalid TF data rather than interpreting a zero quaternion as identity."""
    import numpy as np
    tr=np.asarray(translation,float);q=np.asarray(quaternion,float)
    if tr.shape!=(3,) or q.shape!=(4,) or not np.isfinite(tr).all() or not np.isfinite(q).all():
        raise ValueError('TF平移或四元数无效')
    length=np.linalg.norm(q)
    if not np.isclose(length,1.,atol=1e-3,rtol=0):
        raise ValueError('TF四元数不是有效单位四元数')
    x,y,z,w=q/length
    matrix=np.eye(4)
    matrix[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                  [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                  [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    matrix[:3,3]=tr
    return matrix


class RosCamera:
    def __init__(self,rgb_topic,depth_topic,info_topic,with_depth,base_frame=None):
        self.args=(rgb_topic,depth_topic,info_topic,with_depth)
        self.base_frame=base_frame
        self.frames=queue.Queue(maxsize=1)
        self.status=queue.Queue()
        self.stop_event=threading.Event()
        self.thread=threading.Thread(target=self.run,daemon=True)
        self.thread.start()

    def run(self):
        node=None
        context=None
        executor=None
        try:
            import rclpy
            import message_filters
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Image,CameraInfo,JointState
            from cv_bridge import CvBridge
            context=Context()
            rclpy.init(context=context)
            node=rclpy.create_node('inspection_roi_camera_readonly',context=context)
            executor=SingleThreadedExecutor(context=context)
            executor.add_node(node)
            rgb_topic,depth_topic,info_topic,with_depth=self.args
            bridge=CvBridge()
            tf_buffer=None
            if self.base_frame:
                from tf2_ros import Buffer,TransformListener
                tf_buffer=Buffer(node=node);tf_listener=TransformListener(tf_buffer,node)
            info=[None]
            pending=[]
            measured=[]
            last_frame=[time.monotonic()]
            preview=PreviewPolicy()
            def stamp(msg): return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            def joints(msg):
                import math
                if len(msg.name)==len(msg.position) and len(msg.name)==len(set(msg.name)) and msg.name and all(math.isfinite(v) for v in msg.position):
                    measured.append({'stamp':stamp(msg),'positions':dict(zip(msg.name,msg.position))})
                    del measured[:-12]
            node.create_subscription(JointState,'/inspection/measured_joint_states',joints,qos_profile_sensor_data)
            def camera_info(msg):
                info[0]={'K':list(msg.k),'P':list(msg.p),'R':list(msg.r),'D':list(msg.d),
                         'distortion_model':msg.distortion_model,'frame_id':msg.header.frame_id,
                         'width':msg.width,'height':msg.height,'stamp':stamp(msg)}
            node.create_subscription(CameraInfo,info_topic,camera_info,qos_profile_sensor_data)
            def frame(rgb,depth=None):
                try:
                    import numpy as np
                    image=bridge.imgmsg_to_cv2(rgb,'rgb8').copy()
                    dep=None
                    meta={'source':'ros_camera','rgb_topic':rgb_topic,'rgb_frame':rgb.header.frame_id,
                          'rgb_stamp':stamp(rgb),'camera_info':info[0], 'input_rectification':'unverified'}
                    if with_depth and depth is None:
                        meta.update(preview_only=True,depth_available=False,
                                    preview_reason='彩色预览正常，尚无同步深度；不能计算空间目标')
                    if depth is not None:
                        dep=bridge.imgmsg_to_cv2(depth,'passthrough').copy()
                        if dep.shape!=image.shape[:2] or depth.encoding not in ('16UC1','32FC1'):
                            raise ValueError('深度必须与彩色图同尺寸，编码为16UC1或32FC1；请核查话题。')
                        meta.update(depth_topic=depth_topic,depth_stamp=stamp(depth),depth_frame=depth.header.frame_id,
                                    depth_encoding=depth.encoding,pair_delta_s=abs(stamp(rgb)-stamp(depth)),
                                    depth_scale_m=None)
                    # Matching dimensions alone do not prove optical registration.
                    ci=info[0]
                    meta['camera_info_matches_rgb']=bool(ci and ci['frame_id']==rgb.header.frame_id and (ci['width'],ci['height'])==(image.shape[1],image.shape[0]))
                    pending.append((image,dep,meta,rgb.header.stamp,time.monotonic()))
                    del pending[:-30]
                    if depth is not None:preview.paired(time.monotonic())
                except Exception as error:
                    if self.status.empty(): self.status.put(str(error))
            def flush_pending():
                while pending:
                    image,dep,meta,header_stamp,received=pending[0]
                    if tf_buffer is not None:
                        try:
                            from rclpy.time import Time
                            tf=tf_buffer.lookup_transform(self.base_frame,meta['rgb_frame'],Time.from_msg(header_stamp))
                            q=tf.transform.rotation;tr=tf.transform.translation
                            matrix=transform_matrix([tr.x,tr.y,tr.z],[q.x,q.y,q.z,q.w])
                            meta.pop('tf_error',None)
                            meta.update(T_base_camera=matrix.tolist(),base_frame=self.base_frame,tf_requested_stamp=meta['rgb_stamp'])
                        except Exception as error:
                            if time.monotonic()-received<.4:return
                            meta['tf_error']=str(error)
                    if dep is not None and tf_buffer is not None:
                        pair,reason=select_frame_feedback(measured,meta['rgb_stamp'])
                        if pair:
                            sample,drift=pair
                            meta.update(measured_joint_state=sample.copy(),joint_pair_change_rad=drift,
                                        stationary_estimate_unverified=drift>=.006)
                        else:
                            meta['joint_feedback_issue']=reason
                    pending.pop(0)
                    item=(image,dep,meta,received)
                    try: self.frames.get_nowait()
                    except queue.Empty: pass
                    self.frames.put_nowait(item)
                    last_frame[0]=time.monotonic()
            if with_depth:
                color=message_filters.Subscriber(node,Image,rgb_topic,qos_profile=qos_profile_sensor_data)
                depth=message_filters.Subscriber(node,Image,depth_topic,qos_profile=qos_profile_sensor_data)
                def preview_rgb(rgb):
                    if preview.rgb_only_due(time.monotonic()):frame(rgb)
                color.registerCallback(preview_rgb)
                sync=message_filters.ApproximateTimeSynchronizer([color,depth],queue_size=10,slop=.05)
                sync.registerCallback(frame)
            else:
                node.create_subscription(Image,rgb_topic,frame,qos_profile_sensor_data)
            self.status.put('已订阅，等待相机图像；只读，不控制机械臂。')
            last_notice=time.monotonic()
            while not self.stop_event.is_set():
                executor.spin_once(timeout_sec=.05)
                flush_pending()
                now=time.monotonic()
                if now-last_frame[0]>5 and now-last_notice>5:
                    if self.status.empty():
                        self.status.put('超过5秒未收到可显示的彩色画面；检查相机驱动和彩色话题。可运行 bash start.sh doctor 保存接口信息。')
                    last_notice=now
                elif with_depth and (preview.last_pair is None or now-preview.last_pair>1.) and now-last_notice>5:
                    if self.status.empty():self.status.put('仅彩色预览：尚未收到同步深度。可以观察与保存图片，不能计算空间目标；运行 bash start.sh camera-test 查看分项结果。')
                    last_notice=now
        except Exception as error:
            self.status.put('相机连接失败：'+str(error))
        finally:
            if executor is not None: executor.shutdown(timeout_sec=1)
            if node is not None: node.destroy_node()
            if context is not None and context.ok(): context.shutdown()

    def stop(self):
        self.stop_event.set()
        self.thread.join(timeout=2)
