#!/usr/bin/env python3
"""Run the installed factory driver with bounded, reply-checked servo reads."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))


def main():
    from ros_robot_controller import ros_robot_controller_node as vendor
    import inspect,json,hashlib,os
    root=Path(__file__).resolve().parents[1]
    imported={}
    for name,obj in (('node',vendor.RosRobotController),('sdk',vendor.Board)):
        path=Path(inspect.getfile(obj));imported[name]={'path':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
    out=Path(os.environ['JETROVER_SESSION_DIR']) if os.environ.get('JETROVER_SESSION_DIR') else root/'runs'
    out.mkdir(parents=True,exist_ok=True)
    (out/'factory_imports.json').write_text(json.dumps(imported,ensure_ascii=False,indent=2),encoding='utf-8')
    from inspection.driver_trace import wrap_vendor
    wrap_vendor(vendor,Path(__file__).resolve().parents[1])
    print('Inspection driver: bounded servo reads, timeout/invalid reply latches reads off. Factory files unchanged.',flush=True)
    import rclpy
    from rclpy.executors import ExternalShutdownException
    node=vendor.RosRobotController('ros_robot_controller')
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        node.running=False
        worker=getattr(node,'inspection_pub_thread',None)
        if worker:worker.join(timeout=1.)
        try:node.board.set_motor_speed([[1,0],[2,0],[3,0],[4,0]])
        finally:
            node.destroy_node()
            if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
