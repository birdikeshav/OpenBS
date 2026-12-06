"""Hand tracker: RealSense colour images in, index-finger angle out.

Subscribes:  image_topic (sensor_msgs/Image), default /camera/camera/color/image_raw,
             published by `ros2 launch realsense2_camera rs_launch.py`
Publishes:   /lamp/finger_angle (std_msgs/Float32), radians, 0 = pointing right
             in the image, +pi/2 = up; only when a hand is seen
             /lamp/hand_tracker/image (sensor_msgs/Image), annotated frames, only
             while something subscribes (e.g. rqt_image_view)
"""

import math

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32

from lamp.vision.hand_tracker import HandDetector


class HandTrackerNode(Node):

    def __init__(self):
        super().__init__('hand_tracker')
        topic = self.declare_parameter('image_topic', '/camera/camera/color/image_raw').value
        self.mirror = self.declare_parameter('mirror', False).value
        confidence = self.declare_parameter('min_confidence', 0.7).value

        self.bridge = CvBridge()
        self.detector = HandDetector(confidence)
        self.angle_pub = self.create_publisher(Float32, '/lamp/finger_angle', 10)
        self.debug_pub = self.create_publisher(Image, '/lamp/hand_tracker/image', 1)
        # Sensor-data QoS keeps only the newest frame, so a slow detector drops
        # frames instead of falling behind.
        self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)

        self.frames = self.hands = 0
        self.create_timer(5.0, self.report)
        self.get_logger().info(f'waiting for images on {topic}')

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        if self.mirror:
            frame = cv2.flip(frame, 1)
        reading = self.detector.detect(frame)
        self.frames += 1
        if reading is not None:
            self.hands += 1
            self.angle_pub.publish(Float32(data=float(reading.angle)))
        if self.debug_pub.get_subscription_count():
            out = self.bridge.cv2_to_imgmsg(self.detector.annotate(frame, reading), 'bgr8')
            out.header = msg.header
            self.debug_pub.publish(out)

    def report(self):
        if self.frames == 0:
            self.get_logger().warn('no images yet: is rs_launch.py running?')
        else:
            self.get_logger().info(
                f'{self.frames / 5.0:.1f} fps, hand in {self.hands} of {self.frames} frames')
        self.frames = self.hands = 0

    def destroy_node(self):
        self.detector.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HandTrackerNode()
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
