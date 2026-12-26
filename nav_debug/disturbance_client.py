"""Call only the Trigger service of the current simulation. No ROS context in HTTP threads."""
import json
import re
import sys

import rclpy
from std_srvs.srv import Trigger


def call(session):
    if not re.fullmatch(r'sim_[a-f0-9]{16}', session):
        raise ValueError('Invalid simulation session')
    rclpy.init(args=[])
    node = rclpy.create_node('nav_debug_disturbance_client')
    try:
        client = node.create_client(Trigger, '/nav_debug/disturb_' + session)
        if not client.wait_for_service(timeout_sec=3.):
            return dict(success=False, message='仿真定位扰动服务尚未就绪')
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=1.5)
        if not future.done():
            return dict(success=False, message='请求未收到回执，请检查实时状态')
        result = future.result()
        return dict(success=result.success, message=result.message)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    print(json.dumps(call(sys.argv[1])))
