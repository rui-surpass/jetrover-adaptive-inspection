"""Wait for the real read service without submitting a hardware read."""
def main():
    import rclpy
    from ros_robot_controller_msgs.srv import GetBusServoState
    import json
    from pathlib import Path
    rclpy.init();node=rclpy.create_node('inspection_wait_driver')
    try:
        config=json.loads((Path(__file__).resolve().parents[1]/'config/robot.json').read_text(encoding='utf-8'))
        client=node.create_client(GetBusServoState,config['read_service'])
        if not client.wait_for_service(timeout_sec=12):raise RuntimeError('12秒内真实读取服务未就绪；查看driver.log')
        print('真实读取服务已发现；尚未发送硬件读取请求。',flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    return 0


if __name__=='__main__':raise SystemExit(main())
