"""Driver callback receipts, not firmware acknowledgements. Factory files unchanged."""
import json
from pathlib import Path
import time
import threading
import os
import struct


def receipt_path(runtime):
    runtime=Path(runtime)
    try:
        folder=Path(json.loads((runtime/'active_session.json').read_text(encoding='utf-8'))['folder']).resolve()
        report=json.loads((folder/'session.json').read_text(encoding='utf-8'))
        age=time.time()-report.get('heartbeat_unix',report.get('updated_unix',0))
        if folder.is_relative_to((runtime/'sessions').resolve()) and report.get('status') in ('starting','ready_capture','closing') and 0<=age<=6:
            return folder/'command_receipts.jsonl'
    except (OSError,ValueError,KeyError):pass
    return runtime/'command_receipts.jsonl'


def telemetry_loop(node,okay,sleep=time.sleep):
    node.inspection_pub_thread=threading.current_thread()
    while node.running and okay():
        try:
            if getattr(node.board,'enable_recv',True):
                for name,publisher in (('button','button_pub'),('joy','joy_pub'),('imu','imu_pub'),('sbus','sbus_pub'),('battery','battery_pub')):
                    getattr(node,'pub_'+name+'_data')(getattr(node,publisher))
            sleep(.02)
        except Exception:
            if not node.running or not okay():return
            raise
    # ROS shutdown belongs to main(), never to this publisher thread.


def append_receipt(path,event,payload,error=None,**details):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    record={'event':event,'payload':payload,'unix':time.time(),'monotonic':time.monotonic()}
    record.update(details)
    if error:record['error']=str(error)
    with path.open('a',encoding='utf-8') as file:file.write(json.dumps(record,ensure_ascii=False)+'\n')


def await_receipt(path,payload,since,timeout=2.,clock=time.monotonic,sleep=time.sleep,start_offset=0):
    deadline=clock()+timeout;path=Path(path)
    while clock()<deadline:
        if path.exists():
            with path.open('rb') as file:
                file.seek(0,2);size=file.tell()
                if size<start_offset:raise RuntimeError('驱动回执日志被替换；不能确认本次命令')
                file.seek(max(start_offset,size-128000));text=file.read().decode('utf-8',errors='replace')
            for line in text.splitlines():
                try:record=json.loads(line)
                except ValueError:continue
                if record.get('monotonic',-1)<since or record.get('payload')!=payload:continue
                if record.get('event')=='command_error':raise RuntimeError('驱动处理位置命令失败：'+record.get('error','未知'))
                if record.get('event')=='driver_callback_returned':return record
        sleep(.02)
    raise TimeoutError('未取得本次命令的驱动处理回执；不会自动重复发送，也不能宣告舵机已执行。')


def position_packet(packet):
    raw=bytes(packet)
    if len(raw)<8 or raw[:3]!=b'\xaa\x55\x05' or raw[4]!=1:return None
    if len(raw)!=raw[3]+5 or len(raw)!=9+3*raw[7]:raise ValueError('位置帧长度错误')
    positions=[{'id':raw[8+3*i],'position':struct.unpack_from('<H',raw,9+3*i)[0]} for i in range(raw[7])]
    return {'duration_s':struct.unpack_from('<H',raw,5)[0]/1000.,'positions':positions}


def trace_serial_writes(board,journal):
    """Observe the factory SDK's original bytes; never re-encode or resend them."""
    original=board.port.write
    def write(packet):
        payload=position_packet(packet)
        if payload is None:return original(packet)
        expected=len(packet)
        try:
            count=original(packet)
            evidence={'expected_bytes':expected,'written_bytes':count,'packet_hex':bytes(packet).hex(),
                      'note':'主机串口write返回，不是控制板或舵机ACK。'}
            board.inspection_last_position_write={'payload':payload,**evidence}
            append_receipt(journal,'serial_position_write_returned',payload,serial_write=evidence)
            if count!=expected:raise IOError(f'串口位置帧只写入{count}/{expected}字节')
            return count
        except Exception as error:
            append_receipt(journal,'serial_position_write_error',payload,error);raise
    board.port.write=write


def wrap_vendor(vendor,root):
    from .feedback_reliability import BoundedReadMixin
    root=Path(root)
    # Driver startup may legitimately take >6s before the GUI heartbeat starts.
    # Its explicit supervisor environment fixes this session's journal location.
    journal=(Path(os.environ['JETROVER_SESSION_DIR'])/'command_receipts.jsonl'
             if os.environ.get('JETROVER_SESSION_DIR') else receipt_path(root/'runs'))
    class GuardedBoard(BoundedReadMixin,vendor.Board):
        inspection_fault_path=root/'runs/feedback_fault.json'
        def __init__(self,*args,**kwargs):
            super().__init__(*args,**kwargs)
            if hasattr(self,'port'):trace_serial_writes(self,journal)
        # Exported node/SDK use different names for these two read-only methods.
        def bus_servo_read_voltage(self,servo_id):return self.bus_servo_read_and_unpack(servo_id,0x07,'<BBbH')
        def bus_servo_read_torque(self,servo_id):return self.bus_servo_read_and_unpack(servo_id,0x0D,'<BBbb')
        def bus_servo_set_id(self,servo_id_now,servo_id_new):
            getattr(self,'inspection_confirmed_ids',set()).clear()
            return super().bus_servo_set_id(servo_id_now,servo_id_new)
    class TracedController(vendor.RosRobotController):
        def pub_callback(self):telemetry_loop(self,vendor.rclpy.ok)
        def set_bus_servo_position(self,msg):
            payload={'duration_s':float(msg.duration),'positions':[{'id':int(p.id),'position':int(p.position)} for p in msg.position]}
            try:
                self.board.inspection_last_position_write=None
                super().set_bus_servo_position(msg)
                evidence=getattr(self.board,'inspection_last_position_write',None)
                wire_expected=dict(payload,duration_s=int(payload['duration_s']*1000)/1000.)
                if not evidence or evidence.get('payload')!=wire_expected:
                    raise RuntimeError('厂家回调返回，但没有匹配的串口位置写入证据')
                append_receipt(journal,'driver_callback_returned',payload,serial_write=evidence)
            except Exception as error:
                append_receipt(journal,'command_error',payload,error);raise
    vendor.Board=GuardedBoard;vendor.RosRobotController=TracedController
