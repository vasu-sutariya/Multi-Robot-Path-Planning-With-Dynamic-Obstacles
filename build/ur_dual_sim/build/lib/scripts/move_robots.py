#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math
import time
from ur_kinematics import URKinematics  # Adjust based on actual package

class RobotMover(Node):
    def __init__(self):
        super().__init__('robot_mover')

        # Publishers for UR10e and UR3 joint states
        self.ur10e_pub = self.create_publisher(JointState, '/ur10e/joint_states', 10)
        self.ur3_pub = self.create_publisher(JointState, '/ur3/joint_states', 10)

        # Joint names (based on Universal Robots convention)
        self.ur10e_joint_names = [
            'ur10e_shoulder_pan_joint',
            'ur10e_shoulder_lift_joint',
            'ur10e_elbow_joint',
            'ur10e_wrist_1_joint',
            'ur10e_wrist_2_joint',
            'ur10e_wrist_3_joint'
        ]
        self.ur3_joint_names = [
            'ur3_shoulder_pan_joint',
            'ur3_shoulder_lift_joint',
            'ur3_elbow_joint',
            'ur3_wrist_1_joint',
            'ur3_wrist_2_joint',
            'ur3_wrist_3_joint'
        ]

        # Timer to update joint states periodically
        self.timer = self.create_timer(0.1, self.timer_callback)  # 10 Hz
        self.start_time = time.time()

        self.get_logger().info('Robot Mover node started')

    def timer_callback(self):
        current_time = time.time() - self.start_time

        # UR10e: Oscillating shoulder_pan_joint
        ur10e_msg = JointState()
        ur10e_msg.header.stamp = self.get_clock().now().to_msg()
        ur10e_msg.name = self.ur10e_joint_names
        ur10e_msg.position = [
            math.sin(current_time),  # shoulder_pan oscillates
            -math.pi / 4,           # shoulder_lift
            math.pi / 4,            # elbow
            0.0,                    # wrist_1
            0.0,                    # wrist_2
            0.0                     # wrist_3
        ]
        self.ur10e_pub.publish(ur10e_msg)

        # UR3: Oscillating elbow_joint
        ur3_msg = JointState()
        ur3_msg.header.stamp = self.get_clock().now().to_msg()
        ur3_msg.name = self.ur3_joint_names
        ur3_msg.position = [
            0.0,                    # shoulder_pan
            -math.pi / 4,           # shoulder_lift
            math.sin(current_time),  # elbow oscillates
            0.0,                    # wrist_1
            0.0,                    # wrist_2
            0.0                     # wrist_3
        ]
        self.ur3_pub.publish(ur3_msg)

        self.get_logger().info('Published joint states for UR10e and UR3')

def main(args=None):
    rclpy.init(args=args)
    node = RobotMover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()