#!/usr/bin/env python3
"""Publish fake bridge/controller data so the GUI can be exercised without the robot.

Run (same env as app.py):
    source /opt/ros/jazzy/setup.bash
    source ~/wirehawk/install/setup.bash
    ~/wirehawk/.venv-gui/bin/python3 src/gui/mock_publisher.py
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64MultiArray
from wirehawk_msgs.msg import MotorState


class Mock(Node):
    def __init__(self):
        super().__init__('mock_publisher')
        self.motor_pub = self.create_publisher(MotorState, 'state/motors', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/cdpr/current_pose', 10)
        self.diag_pub = self.create_publisher(Float64MultiArray, '/cdpr/diagnostic', 10)
        self.timer = self.create_timer(0.05, self.tick)  # 20 Hz
        self.t = 0.0

    def tick(self):
        self.t += 0.05
        base = [12.0, 11.0, 13.0, 14.0]

        m = MotorState()
        m.position = [b + 0.3 * math.sin(self.t * 0.7 + i) for i, b in enumerate(base)]
        m.target = list(base)
        m.torque = [int(120 + 40 * math.sin(self.t * 0.5 + i)) for i in range(4)]
        m.status_word = [5687] * 4  # operation-enabled
        m.error_code = [0] * 4
        m.raw_position = [int(-150000000 + 25000000 * i + 200000 * math.sin(self.t + i)) for i in range(4)]
        self.motor_pub.publish(m)

        p = PoseStamped()
        p.header.frame_id = 'world'
        p.pose.position.x = 1.0 + 0.1 * math.sin(self.t * 0.3)
        p.pose.position.y = -1.0 + 0.1 * math.cos(self.t * 0.4)
        p.pose.position.z = 1.2
        self.pose_pub.publish(p)

        d = Float64MultiArray()
        d.data = (
            [1.0, -1.0, 1.2]      # P_est
            + [1.0, -1.0, 1.2]    # target
            + [0.0] * 4           # L_integral
            + [0.0, 0.0, 0.0]     # position error
            + [1.0]               # fk_converged
            + [0.05] * 4          # tensions
            + base                # measured lengths
        )
        self.diag_pub.publish(d)


def main():
    rclpy.init()
    node = Mock()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
