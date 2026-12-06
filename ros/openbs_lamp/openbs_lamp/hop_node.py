"""Hopper: owns the cam adapter and hops on request.

Services:    /lamp/hop, /lamp/hop_left, /lamp/hop_right (std_srvs/Trigger)
Publishes:   /lamp/motor_commands (sensor_msgs/JointState) during a hop: the
             arm crouches and launches in time with the cams (same convention
             as lamp_controller: turntable/arm/head, rad from the CAD pose)
             /lamp/hopping (std_msgs/Bool), latched; lamp_controller pauses while true
Subscribes:  /lamp/motor_commands, to know the pose to hop from and return to

Parameters:  config (robot.yaml path), cam_port (default hop.bus.port),
             sim (true = fake cams, for testing without the second adapter)
"""

import math

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from lamp.config import MOTORS, load_config
from lamp.drivers.servos import FakeCamBus, STS3215CamBus
from lamp.hop import HopError, Hopper, plan_hop
from lamp.kinematics import LampKinematics


class HopNode(Node):

    def __init__(self):
        super().__init__('hopper')
        default = f"{get_package_share_directory('openbs_lamp')}/config/robot.yaml"
        path = self.declare_parameter('config', '').value or default
        cfg = load_config(path)
        if cfg.hop is None:
            raise RuntimeError(f'{path} has no hop section')
        port = self.declare_parameter('cam_port', '').value or cfg.hop.bus.port
        sim = self.declare_parameter('sim', False).value

        self.kin = LampKinematics(cfg)
        self.pose = np.array(cfg.neutral_pose, dtype=float)
        self.cams = FakeCamBus(cfg.hop, safety=cfg.safety) if sim else STS3215CamBus(cfg.hop, cfg.safety, port=port)
        self.cams.set_torque(True)
        self.hopper = Hopper(self.cams, self.send_pose)
        self.busy = False

        self.cmd_pub = self.create_publisher(JointState, '/lamp/motor_commands', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.hopping_pub = self.create_publisher(Bool, '/lamp/hopping', latched)
        self.hopping_pub.publish(Bool(data=False))
        self.create_subscription(JointState, '/lamp/motor_commands', self.on_command, 10)
        for name, kind in (('hop', 'forward'), ('hop_left', 'left'), ('hop_right', 'right')):
            self.create_service(Trigger, f'/lamp/{name}', lambda req, res, k=kind: self.on_hop(k, res))
        self.get_logger().info(f"cams {list(self.cams.cams)} on {'fake bus' if sim else port}")

    def on_command(self, msg):
        if self.busy or list(msg.name) != list(MOTORS):
            return
        q = np.array(msg.position, dtype=float)
        if self.kin.is_safe(q):
            self.pose = q

    def send_pose(self, q):
        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.name = list(MOTORS)
        out.position = [float(v) for v in q]
        self.cmd_pub.publish(out)

    def on_hop(self, kind, res):
        if self.busy:
            res.success, res.message = False, 'already hopping'
            return res
        self.busy = True
        self.hopping_pub.publish(Bool(data=True))
        try:
            if not self.hopper.at_rest():
                self.hopper.home()
            result = self.hopper.run(plan_hop(self.kin, self.pose, kind))
            errs = ', '.join(f'{c} {math.degrees(e):+.1f} deg' for c, e in result.rest_error.items())
            res.success, res.message = True, f'{kind} hop {result.duration:.2f} s; rest error {errs}'
        except (HopError, IOError, ValueError) as e:
            self.cams.stop()
            res.success, res.message = False, str(e)
        finally:
            self.busy = False
            self.hopping_pub.publish(Bool(data=False))
        self.get_logger().info(res.message)
        return res

    def destroy_node(self):
        try:
            self.cams.stop()
            self.cams.set_torque(False)
            self.cams.close()
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = HopNode()
    except (IOError, RuntimeError, ImportError) as e:
        print(f'hopper: cannot start: {e}')
        rclpy.shutdown()
        return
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
