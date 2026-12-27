#!/usr/bin/env python3
"""使用真实串口节点与 PTY 验证过洞请求及反馈，需要已构建 ROS 工作空间。"""
import importlib.util
import math
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import tempfile
import time
import tty

# 独立 DDS 域，避免接触正在运行的机器人或仿真。
os.environ['ROS_DOMAIN_ID'] = '187'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from srm27_minco_interfaces.msg import PassageHeading, PassageHeadingFeedback, PassageState
from tf2_msgs.msg import TFMessage

ROOT = Path(__file__).resolve().parents[4]
spec = importlib.util.spec_from_file_location('feedback_protocol', ROOT/'scripts/test/test_chassis_speed_feedback.py')
wire = importlib.util.module_from_spec(spec)
spec.loader.exec_module(wire)


def main():
    rclpy.init()
    node = rclpy.create_node('passage_wire_test', namespace='/passage_protocol_test')
    heading_pub = node.create_publisher(PassageHeading, 'passage/heading_request', 1)
    state_pub = node.create_publisher(PassageState, 'passage/state', 1)
    velocity_pub = node.create_publisher(Twist, 'cmd_vel_chassis', 1)
    tf_pub = node.create_publisher(TFMessage, 'tf', 10)
    feedback = []
    node.create_subscription(PassageHeadingFeedback, 'passage/heading_feedback', feedback.append, 10)
    master, slave = pty.openpty()
    # 节点打开串口前先关闭 PTY 回显，避免启动阶段写入的上行帧被当作下行帧。
    tty.setraw(slave)
    os.set_blocking(master, False)
    config = f'''/**:
  ros__parameters:
    device_name: {os.ttyname(slave)}
    baud_rate: 115200
    flow_control: none
    parity: none
    stop_bits: "1"
    publish_chassis_speed: false
'''
    frames, buffer = [], bytearray()
    request = PassageHeading(request_id=1, enabled=True, yaw=0.6, lower_gimbal=True)
    state = PassageState(phase=PassageState.PHASE_ALIGN, target_yaw=0.6)
    yaw = 0.1
    status = 1
    send_feedback = True
    send_tf = True
    send_request = True
    send_velocity = True

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            assert process.poll() is None, '串口节点提前退出'
            stamp = node.get_clock().now().to_msg()
            if send_request:
                request.stamp = stamp
                heading_pub.publish(request)
            state.stamp = stamp
            state_pub.publish(state)
            if send_velocity:
                velocity = Twist()
                velocity.linear.x = 0.4
                velocity.angular.z = 0.6
                velocity_pub.publish(velocity)
            if send_tf:
                transform = TransformStamped()
                transform.header.stamp = stamp
                transform.header.frame_id = 'map'
                transform.child_frame_id = 'base_link'
                transform.transform.rotation.z = math.sin(yaw/2)
                transform.transform.rotation.w = math.cos(yaw/2)
                tf_pub.publish(TFMessage(transforms=[transform]))
            if send_feedback:
                os.write(master, wire.build_frame(wire.PKT_CHASSIS_SPEED,
                         wire.build_chassis_speed(0.4, 0, 0, 0, 0, status)))
            try:
                buffer.extend(os.read(master, 65536))
            except BlockingIOError:
                pass
            while len(buffer) >= 24:
                if buffer[0] != 0xa5:
                    del buffer[0]
                    continue
                packet = bytes(buffer[:24])
                assert wire.crc8(packet[:4]) == packet[4], '下行 CRC8 错误'
                assert wire.crc16(packet[:-2]) == struct.unpack('<H', packet[-2:])[0], '下行 CRC16 错误'
                assert struct.unpack('<H', packet[1:3])[0] == 17
                frames.append(struct.unpack('<fffBf', packet[5:22]))
                del buffer[:24]
            rclpy.spin_once(node, timeout_sec=0.01)
            time.sleep(0.01)

    with tempfile.TemporaryDirectory(prefix='passage-serial-test-') as work:
        params = Path(work)/'params.yaml'
        params.write_text(config)
        log_path = Path(work)/'node.log'
        with log_path.open('w+') as log:
            process = subprocess.Popen([
                str(ROOT/'install/srm27_nav_protocol/lib/srm27_nav_protocol/srm27_nav_protocol_node'),
                '--ros-args', '--params-file', str(params), '-r', '__ns:=/passage_protocol_test',
                '-r', '/tf:=tf', '-r', '/tf_static:=tf_static'], stdout=log, stderr=log)
            try:
                pump(2.5)
                assert frames and frames[-1][2:] == (0.0, 2, 0.0), frames[-3:]
                status = 2
                pump(0.25)
                assert not feedback[-1].gimbal_lowered and not feedback[-1].aligned
                assert not any(f[3] == 1 for f in frames), '尚未低头完成，不得发送 ALIGN'
                status = 3
                pump(0.25)
                assert feedback[-1].gimbal_lowered and not feedback[-1].ready
                assert not feedback[-1].aligned and frames[-1][2:] == (0.0, 2, 0.0)
                print('PASS HOLD requests folding, status 3 confirms pose only until yaw is requested')
                request.align_yaw = True
                pump(0.25)
                assert frames and frames[-1][3] == 1, frames[-3:]
                assert abs(frames[-1][4]-0.5) < 0.001, frames[-1]
                assert frames[-1][2] == 0, '过洞 PID 不应再叠加普通 wz'
                assert feedback and not feedback[-1].aligned, '旧完成状态不能越过大角差检查'
                print('PASS existing heading request + namespaced TF -> signed yaw_delta, stale ready rejected')
                status = 1
                pump(0.25)
                assert frames[-1][3] == 1 and not feedback[-1].ready, '转向期间 BUSY 不得重置低头确认'
                request.yaw = -0.4
                pump(0.25)
                assert abs(frames[-1][4]+0.5) < 0.001, frames[-1]
                request.yaw = 0.6
                yaw = 0.6
                status = 1
                pump(0.25)
                assert not feedback[-1].ready
                status = 2
                pump(0.2)
                assert feedback[-1].aligned and not feedback[-1].gimbal_lowered and not feedback[-1].ready
                status = 3
                pump(0.2)
                assert feedback[-1].ready and feedback[-1].request_id == 1
                state.phase = PassageState.PHASE_TRAVERSE
                pump(0.25)
                assert frames[-1][3:] == (2, 0.0), frames[-1]
                print('PASS BUSY/ALIGNED/READY feedback with speed publication disabled, traverse -> HOLD')
                for sign in (-1, 1):
                    yaw = request.yaw + sign * math.radians(9.99)
                    status = 1
                    pump(0.25)
                    assert not feedback[-1].aligned and not feedback[-1].ready
                    assert frames[-1][3] == 1, '上位机容差内仍须等底盘到位'
                    status = 3
                    pump(0.25)
                    assert feedback[-1].ready and frames[-1][3:] == (2, 0.0), frames[-1]
                    yaw = request.yaw + sign * math.radians(10.01)
                    pump(0.25)
                    assert not feedback[-1].aligned and not feedback[-1].ready
                    assert frames[-1][3] == 1, '超出 10° 应恢复对齐'
                print('PASS +/-10° map yaw check gates both READY and HOLD without bypassing firmware')
                yaw = request.yaw
                pump(0.25)
                state.phase = PassageState.PHASE_ALIGN
                request.request_id += 1
                status = 2
                pump(0.25)
                assert frames[-1][2:] == (0.0, 2, 0.0) and not feedback[-1].aligned
                status = 3
                pump(0.25)
                assert frames[-1][3] == 1 and feedback[-1].ready
                send_feedback = False
                pump(0.35)
                assert frames[-1][2:] == (0.0, 2, 0.0), '反馈超时应撤回转向'
                status = 1
                send_feedback = True
                pump(0.25)
                assert frames[-1][2:] == (0.0, 2, 0.0)
                status = 3
                pump(0.25)
                assert frames[-1][3] == 1 and feedback[-1].ready
                print('PASS new request and feedback timeout both require a fresh HOLD confirmation')
                request.align_yaw = False
                pump(0.25)
                assert frames[-1][2:] == (0.0, 2, 0.0)
                assert feedback[-1].gimbal_lowered and not feedback[-1].ready
                send_feedback = False
                request.align_yaw = True
                pump(0.08)
                assert frames[-1][3] == 1 and not feedback[-1].ready, '保姿回报不能确认洞口方向'
                send_feedback = True
                pump(0.2)
                assert feedback[-1].ready
                request.lower_gimbal = False
                status = 2
                pump(0.25)
                assert frames[-1][2:] == (0.0, 2, 0.0) and not feedback[-1].ready
                request.lower_gimbal = True
                status = 3
                pump(0.25)
                assert frames[-1][3] == 1 and feedback[-1].ready
                print('PASS HOLD ready cannot grant entry, real hardware always requires fold feedback')
                send_request = False
                pump(0.3)
                assert frames[-1] == (0, 0, 0, 2, 0), frames[-1]
                assert not feedback[-1].ready
                send_request = True
                pump(0.2)
                send_tf = False
                pump(0.4)
                assert frames[-1] == (0, 0, 0, 2, 0), frames[-1]
                print('PASS stale request and stale TF -> zero movement, hold posture, readiness withdrawn')
                send_tf = True
                request.enabled = False
                pump(0.3)
                assert frames[-1][0] > 0 and frames[-1][2] > 0 and frames[-1][3:] == (0, 0.0), frames[-1]
                send_velocity = False
                pump(0.65)
                assert frames[-1] == (0, 0, 0, 0, 0), frames[-1]
                print('PASS release restores ordinary navigation, velocity watchdog still stops')
            except Exception:
                log.flush()
                print(log_path.read_text()[-8000:])
                raise
            finally:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                os.close(master)
                os.close(slave)
                node.destroy_node()
                rclpy.shutdown()


if __name__ == '__main__':
    main()
