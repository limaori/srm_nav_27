#!/usr/bin/env python3
"""Standard joint preview with mode-held joints protected from source commands."""

import argparse
import signal
import sys
import threading

import rclpy
from joint_state_publisher.joint_state_publisher import JointStatePublisher


class DongshaoJointStatePublisher(JointStatePublisher):
    def __init__(self):
        self.held_positions = {}
        super().__init__(None)
        self.held_positions = {
            name: float(parameter.value)
            for name, parameter in self.get_parameters_by_prefix('held_positions').items()
        }

    def _apply_holds(self, update_limits=False):
        for name, position in self.held_positions.items():
            if name in self.free_joints:
                joint = self.free_joints[name]
                joint['position'] = position
                if update_limits:
                    # The standard GUI omits joints with zero-width slider ranges.
                    joint.update(min=position, max=position, zero=position)

    def init_urdf(self, robot):
        super().init_urdf(robot)
        self._apply_holds(update_limits=True)

    def source_cb(self, message):
        super().source_cb(message)
        self._apply_holds()

    def timer_callback(self):
        self._apply_holds()
        super().timer_callback()


def main():
    rclpy.init()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gui', action='store_true')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    publisher = DongshaoJointStatePublisher()
    try:
        if args.gui:
            from joint_state_publisher_gui.joint_state_publisher_gui import JointStatePublisherGui
            from python_qt_binding.QtCore import QTimer
            from python_qt_binding.QtWidgets import QApplication

            app = QApplication(sys.argv)
            window = JointStatePublisherGui('Dongshao Joint State Publisher', publisher)
            worker = threading.Thread(target=window.loop)
            window.show()
            worker.start()
            # Let Python handle termination while Qt owns the main event loop.
            signal_timer = QTimer()
            signal_timer.timeout.connect(lambda: None)
            signal_timer.start(100)
            signal.signal(signal.SIGINT, lambda *_: app.quit())
            signal.signal(signal.SIGTERM, lambda *_: app.quit())
            try:
                return app.exec_()
            finally:
                window.running = False
                worker.join(timeout=2.)
        else:
            rclpy.spin(publisher)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        publisher.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
