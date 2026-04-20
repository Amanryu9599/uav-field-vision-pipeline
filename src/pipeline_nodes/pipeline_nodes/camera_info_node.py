#!/usr/bin/env python3
"""
camera_info_node.py
Publishes sensor_msgs/CameraInfo at the same rate as incoming images.
Required by RTABMap which needs camera intrinsics as a ROS2 topic.

FIX: All k/d/r/p values must be explicit Python floats (not int).
     ROS2 CameraInfo asserts on type if you pass int instead of float.
"""
import rclpy, yaml
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from pathlib import Path

# Default Hero 13 intrinsics (5568x4872, standard lens)
DEFAULT_K = [2800.0, 0.0, 2784.0,
             0.0, 2800.0, 2436.0,
             0.0,    0.0,    1.0]
DEFAULT_D = [-0.27, 0.06, 0.0, 0.0, 0.0]

class CameraInfoNode(Node):
    def __init__(self):
        super().__init__('camera_info_node')
        self.declare_parameter('intrinsics_path',
            '/data/calibration/gopro_intrinsics.yaml')
        self.declare_parameter('image_width',  5568)
        self.declare_parameter('image_height', 4872)
        self.declare_parameter('frame_id', 'camera_rgb')

        w      = self.get_parameter('image_width').value
        h      = self.get_parameter('image_height').value
        fid    = self.get_parameter('frame_id').value
        ipath  = Path(self.get_parameter('intrinsics_path').value)

        # Load calibration or use defaults
        if ipath.exists():
            with open(ipath) as f:
                d = yaml.safe_load(f)
            K = [float(v) for v in d['camera_matrix']['data']]
            D = [float(v) for v in d['distortion_coefficients']['data']]
            self.get_logger().info('Loaded calibrated intrinsics')
        else:
            K = DEFAULT_K
            D = DEFAULT_D
            self.get_logger().warn(
                'No intrinsics file — using Hero 13 defaults')

        # Build CameraInfo message (reused for every frame)
        # CRITICAL: ALL values must be explicit Python float, not int
        self.ci          = CameraInfo()
        self.ci.width    = w
        self.ci.height   = h
        self.ci.distortion_model = 'plumb_bob'
        self.ci.k        = [float(v) for v in K]
        self.ci.d        = [float(v) for v in D]
        self.ci.r        = [1.0, 0.0, 0.0,
                            0.0, 1.0, 0.0,
                            0.0, 0.0, 1.0]
        self.ci.p        = [float(K[0]), 0.0, float(K[2]), 0.0,
                            0.0, float(K[4]), float(K[5]), 0.0,
                            0.0, 0.0, 1.0, 0.0]
        self.ci.header.frame_id = fid

        # Subscribe to RGB image — publish CameraInfo with same stamp
        self.create_subscription(
            Image, '/camera/rgb/geotagged', self._on_image, 10)
        self.pub = self.create_publisher(
            CameraInfo, '/camera/camera_info', 10)

        self.get_logger().info(
            f'camera_info_node ready — {w}x{h}  fx={K[0]:.1f}')

    def _on_image(self, msg):
        self.ci.header.stamp = msg.header.stamp
        self.pub.publish(self.ci)

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(CameraInfoNode())
    rclpy.shutdown()

if __name__ == '__main__': main()
