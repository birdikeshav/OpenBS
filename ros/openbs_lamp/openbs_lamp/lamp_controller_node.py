"""Lamp controller: finger angle in, linkage-checked motor angles out.

Subscribes:  /lamp/finger_angle (std_msgs/Float32, radians), from hand_tracker
             /lamp/hopping (std_msgs/Bool): finger input is ignored mid-hop
Publishes:   /lamp/motor_commands (sensor_msgs/JointState): names turntable/arm/head,
             positions in radians measured from the CAD pose (the convention of
             config/robot.yaml and the linkage viewer). Every pose passes
             LampKinematics.is_safe, so the four-bars can't be driven into toggle.

Nothing drives the servos from /lamp/motor_commands yet: the existing servo
drivers use other conventions (centre tick, or the start-up position).
"""

import math

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Float32

from lamp.behavior.point import pose_from_finger
from lamp.config import MOTORS, load_config
from lamp.kinematics import LampKinematics


def default_config():
    return f"{get_package_share_directory('openbs_lamp')}/config/robot.yaml"


class LampControllerNode(Node):

    def __init__(self):
        super().__init__('lamp_controller')
        path = self.declare_parameter('config', '').value or default_config()
        self.kin = LampKinematics(load_config(path))
        self.q = np.array(self.kin.config.neutral_pose, dtype=float)

        self.pub = self.create_publisher(JointState, '/lamp/motor_commands', 10)
        self.create_subscription(Float32, '/lamp/finger_angle', self.on_finger, 10)
        self.hopping = False
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, '/lamp/hopping', self.on_hopping, latched)
        self.get_logger().info(f'config {path}; publishing /lamp/motor_commands')

    def on_hopping(self, msg):
        self.hopping = bool(msg.data)

    def on_finger(self, msg):
        angle = float(msg.data)
        if self.hopping or not math.isfinite(angle):
            return
        q = pose_from_finger(angle, self.kin, self.q)
        if not self.kin.is_safe(q):          # pose_from_finger clamps, so this is a backstop
            self.get_logger().warn('unsafe pose skipped', throttle_duration_sec=2.0)
            return
        self.q = q
        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.name = list(MOTORS)
        out.position = [float(v) for v in q]
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = LampControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
