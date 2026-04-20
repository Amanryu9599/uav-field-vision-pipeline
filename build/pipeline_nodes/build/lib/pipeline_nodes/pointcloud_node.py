#!/usr/bin/env python3
"""
pointcloud_node.py
Subscribes to /depth/image (32FC1) and /camera/rgb/geotagged.
Back-projects depth pixels to 3D points using camera intrinsics.
Publishes:
  /pointcloud        — sensor_msgs/PointCloud2 for RViz2
  /pipeline/status   — JSON with point count
Stores latest point cloud as JSON accessible via dashboard API.
"""
import rclpy, json, threading, time
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import String, Header
from cv_bridge import CvBridge
import numpy as np, cv2, struct
from pathlib import Path

# Default GoPro Hero 13 intrinsics (use calibrated values when available)
# fx, fy = focal length in pixels, cx, cy = principal point
DEFAULT_FX = 2800.0   # approx for 5568px wide sensor
DEFAULT_FY = 2800.0
DEFAULT_CX = 2784.0   # image centre
DEFAULT_CY = 2436.0

MAX_POINTS   = 50000   # max points to accumulate (memory limit)
DOWNSAMPLE   = 8       # take every Nth pixel (speed vs density)

class PointCloudNode(Node):
    def __init__(self):
        super().__init__('pointcloud_node')

        # Load intrinsics if available
        self.declare_parameter('intrinsics_path',
            '/data/calibration/gopro_intrinsics.yaml')
        self.declare_parameter('max_depth', 20.0)   # metres
        self.declare_parameter('downsample', DOWNSAMPLE)

        intr_path = Path(self.get_parameter('intrinsics_path').value)
        self.max_d = self.get_parameter('max_depth').value
        self.ds    = self.get_parameter('downsample').value

        if intr_path.exists():
            import yaml
            with open(intr_path) as f:
                d = yaml.safe_load(f)
            K = d['camera_matrix']['data']
            self.fx, self.fy = K[0], K[4]
            self.cx, self.cy = K[2], K[5]
            self.get_logger().info(
                f'Intrinsics loaded: fx={self.fx:.1f} fy={self.fy:.1f}')
        else:
            self.fx, self.fy = DEFAULT_FX, DEFAULT_FY
            self.cx, self.cy = DEFAULT_CX, DEFAULT_CY
            self.get_logger().warn(
                'No intrinsics file — using defaults for Hero 13')

        self.bridge       = CvBridge()
        self.latest_depth = None
        self.latest_rgb   = None
        self.lock         = threading.Lock()

        # Accumulated point cloud — list of (x,y,z,r,g,b)
        self.points       = []
        self.frame_count  = 0

        # Subscribers
        self.create_subscription(
            Image, '/depth/image',          self._on_depth, 10)
        self.create_subscription(
            Image, '/camera/rgb/geotagged', self._on_rgb,   10)

        # Publishers
        self.pub_pc = self.create_publisher(
            PointCloud2, '/pointcloud', 5)
        self.pub_st = self.create_publisher(
            String, '/pipeline/status', 10)

        # Process timer — back-project depth every 3 seconds
        self.create_timer(3.0, self._process)

        # Save latest point cloud JSON for dashboard
        self.pc_json_path = Path('/data/latest_pointcloud.json')

        self.get_logger().info('pointcloud_node ready')

    def _on_depth(self, msg):
        with self.lock:
            self.latest_depth = msg

    def _on_rgb(self, msg):
        with self.lock:
            self.latest_rgb = msg

    def _process(self):
        with self.lock:
            depth_msg = self.latest_depth
            rgb_msg   = self.latest_rgb

        if depth_msg is None:
            return

        # Get depth map (normalised 0-1 relative depth)
        depth = self.bridge.imgmsg_to_cv2(depth_msg, '32FC1')
        h, w  = depth.shape

        # Get RGB colours if available
        if rgb_msg is not None:
            rgb = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
            rgb = cv2.resize(rgb, (w, h))
            has_rgb = True
        else:
            has_rgb = False

        # Back-project pixels to 3D
        # Scale intrinsics to match (possibly resized) depth image
        # depth_node resizes to 960x720
        scale_x = w / 5568.0
        scale_y = h / 4872.0
        fx = self.fx * scale_x
        fy = self.fy * scale_y
        cx = self.cx * scale_x
        cy = self.cy * scale_y

        new_points = []
        ys = range(0, h, self.ds)
        xs = range(0, w, self.ds)

        for y in ys:
            for x in xs:
                d = float(depth[y, x])
                if d < 0.01 or d > self.max_d:
                    continue
                # Back-project to 3D
                X = (x - cx) * d / fx
                Y = (y - cy) * d / fy
                Z = d
                # Get colour
                if has_rgb:
                    b, g, r = rgb[y, x]
                    new_points.append([X, Y, Z, int(r), int(g), int(b)])
                else:
                    # Colour by depth — use MAGMA colourmap values
                    v = int(d * 255 / self.max_d)
                    new_points.append([X, Y, Z, v, 0, 255-v])

        if not new_points:
            return

        # Accumulate — keep most recent MAX_POINTS
        self.points.extend(new_points)
        if len(self.points) > MAX_POINTS:
            self.points = self.points[-MAX_POINTS:]

        self.frame_count += 1
        self.get_logger().info(
            f'Frame {self.frame_count}: +{len(new_points)} pts '
            f'total={len(self.points)}')

        # Publish PointCloud2 for RViz2
        self._publish_pc2()

        # Save JSON for dashboard Three.js viewer
        self._save_json()

        self.pub_st.publish(String(data=json.dumps({
            'node':        'pointcloud_node',
            'frame':        self.frame_count,
            'total_points': len(self.points),
            'new_points':   len(new_points),
        })))

    def _publish_pc2(self):
        """Publish as ROS2 PointCloud2 message for RViz2."""
        if not self.points:
            return

        fields = [
            PointField(name='x', offset=0,  datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4,  datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8,  datatype=PointField.FLOAT32, count=1),
            PointField(name='r', offset=12, datatype=PointField.UINT8,   count=1),
            PointField(name='g', offset=13, datatype=PointField.UINT8,   count=1),
            PointField(name='b', offset=14, datatype=PointField.UINT8,   count=1),
        ]

        pts = np.array(self.points, dtype=np.float32)
        buf = []
        for p in self.points:
            buf.append(struct.pack('fffBBB',
                float(p[0]), float(p[1]), float(p[2]),
                int(p[3]), int(p[4]), int(p[5])))

        msg             = PointCloud2()
        msg.header      = Header()
        msg.header.stamp= self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_rgb'
        msg.height      = 1
        msg.width       = len(self.points)
        msg.fields      = fields
        msg.is_bigendian= False
        msg.point_step  = 15   # 3*float + 3*uint8
        msg.row_step    = msg.point_step * len(self.points)
        msg.data        = b''.join(buf)
        msg.is_dense    = True

        self.pub_pc.publish(msg)

    def _save_json(self):
        """Save downsampled point cloud as JSON for Three.js dashboard."""
        # Further downsample for web — max 5000 points for browser
        pts = self.points
        if len(pts) > 5000:
            step = len(pts) // 5000
            pts  = pts[::step]

        # Normalise positions for Three.js (-1 to 1 range)
        arr  = np.array(pts)
        xyz  = arr[:, :3]
        rgb  = arr[:, 3:].astype(int)

        # Centre and scale
        centre = xyz.mean(axis=0)
        xyz    = xyz - centre
        scale  = np.abs(xyz).max()
        if scale > 0:
            xyz = xyz / scale

        out = {
            'points': xyz.tolist(),
            'colors': rgb.tolist(),
            'count':  len(pts),
            'total':  len(self.points),
            'frame':  self.frame_count,
        }

        try:
            self.pc_json_path.write_text(json.dumps(out))
        except Exception as e:
            self.get_logger().warn(f'Failed to save pointcloud JSON: {e}')

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(PointCloudNode())
    rclpy.shutdown()

if __name__ == '__main__': main()
