"""Read serialization and a bounded wrapper around the exported vendor SDK.

The original SDK file is not changed. After a malformed/missing response, the
wrapper refuses further reads until that driver process is restarted, so a late
reply cannot be accepted as the response to a later request.
"""
from contextlib import contextmanager
from pathlib import Path
import os
import queue
import struct
import time
import json


class ReadBusy(TimeoutError):pass


def read_fault(runtime):
    runtime=Path(runtime)
    path=runtime/'feedback_fault.json'
    if path.exists():
        try:
            data=json.loads(path.read_text(encoding='utf-8'))
            return '本轮读回已锁定：'+str(data.get('reason',data))+'；保留日志，结束本轮，不继续提交请求。'
        except (OSError,ValueError):return '读回故障文件不可读；拒绝继续请求。'
    if (runtime/'feedback_fault.txt').exists():return '前次RPC已超时；结束并重启独立会话后复查，不继续提交请求。'
    return None


def control_owner_pid(runtime):
    runtime=Path(runtime);path=runtime/'control_activity.json'
    try:activity=json.loads(path.read_text(encoding='utf-8'))
    except (OSError,ValueError):return None
    if not activity.get('active'):return None
    try:
        with read_lock(runtime/'control_operation.lock',timeout=0.):return None
    except ReadBusy:return activity['pid']


def control_is_active(runtime):
    return control_owner_pid(runtime) is not None


def paced_wait(seconds,spin=lambda:None,keep_running=lambda:True,clock=time.monotonic,sleep=time.sleep):
    """spin_once's timeout is NOT a rate limiter when callbacks are ready."""
    deadline=clock()+seconds
    while keep_running() and clock()<deadline:
        spin()
        remaining=deadline-clock()
        if remaining>0:sleep(min(.02,remaining))


@contextmanager
def control_lease(runtime,operation):
    """Pause background reads for the whole foreground motion/confirmation window."""
    runtime=Path(runtime)
    with read_lock(runtime/'control_operation.lock',timeout=3.):
        path=runtime/'control_activity.json'
        path.write_text(json.dumps({'active':True,'pid':os.getpid(),'operation':operation,'started_unix':time.time()}),encoding='utf-8')
        try:yield
        finally:path.write_text(json.dumps({'active':False,'pid':os.getpid(),'operation':operation,'ended_unix':time.time()}),encoding='utf-8')


@contextmanager
def read_lock(path,timeout=3.,check_cancel=lambda:None):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('a+b') as handle:
        if path.stat().st_size==0:handle.write(b'0');handle.flush()
        deadline=time.monotonic()+timeout
        acquired=False
        while not acquired:
            check_cancel()
            try:
                if os.name=='nt':
                    import msvcrt
                    handle.seek(0);msvcrt.locking(handle.fileno(),msvcrt.LK_NBLCK,1)
                else:
                    import fcntl
                    fcntl.flock(handle.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
                acquired=True
            except (BlockingIOError,PermissionError,OSError):
                if time.monotonic()>=deadline:raise ReadBusy('其他进程正在读取舵机，本轮未提交新请求')
                time.sleep(.03)
        try:yield
        finally:
            if os.name=='nt':
                import msvcrt
                handle.seek(0);msvcrt.locking(handle.fileno(),msvcrt.LK_UNLCK,1)
            else:
                import fcntl
                fcntl.flock(handle.fileno(),fcntl.LOCK_UN)


class BoundedReadMixin:
    inspection_packet_timeout_s=.5

    def latch_fault(self,reason):
        self.inspection_read_fault=reason
        path=getattr(self,'inspection_fault_path',None)
        if path:
            try:
                path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
                temp=path.with_suffix('.tmp')
                temp.write_text(json.dumps({'reason':reason,'unix':time.time(),'monotonic':time.monotonic(),'driver_pid':os.getpid()}),encoding='utf-8')
                temp.replace(path)
            except OSError as error:print('故障文件写入失败：'+str(error),flush=True)
        print('INSPECTION READ FAULT: '+reason+'; reads latched off until driver restart',flush=True)

    def bus_servo_read_and_unpack(self,servo_id,cmd,unpack):
        if getattr(self,'inspection_read_fault',None):return None
        if not self.servo_read_lock.acquire(timeout=.5):
            self.latch_fault('servo_read_lock_timeout')
            return None
        try:
            # No previous response should be pending in an exclusively owned driver.
            if not self.bus_servo_queue.empty():raise ValueError('unexpected_pending_reply')
            ids=getattr(self,'inspection_confirmed_ids',None)
            if ids is None:self.inspection_confirmed_ids=ids=set()
            # Position replies still validate the live servo ID and command on every scan.
            if cmd==0x12 and servo_id in ids:return [servo_id]
            self.buf_write(5,[cmd,servo_id])
            data=self.bus_servo_queue.get(timeout=self.inspection_packet_timeout_s)
            expected_size=struct.calcsize(unpack)
            if len(data)!=expected_size:
                raise ValueError(f'reply_length_mismatch: expected={expected_size}, received={len(data)}, header={data[:3].hex()}')
            actual_id,actual_cmd,success,*info=struct.unpack(unpack,data)
            if (actual_id,actual_cmd)!=(servo_id,cmd) or success!=0:
                raise ValueError(f'reply_id_command_or_status_mismatch: received_id={actual_id}, received_cmd={actual_cmd}, status={success}')
            if cmd==0x12 and servo_id!=254:
                if info!=[servo_id]:raise ValueError(f'reply_servo_identity_mismatch: reported_id={info}')
                ids.add(servo_id)
            return info
        except (queue.Empty,ValueError,struct.error,OSError) as error:
            self.latch_fault(f'id={servo_id},cmd={cmd}: '+(str(error) or 'reply_timeout'))
            return None
        finally:self.servo_read_lock.release()
