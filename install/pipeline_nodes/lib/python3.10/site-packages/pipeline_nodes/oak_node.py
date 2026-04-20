#!/usr/bin/env python3
"""
oak_node.py — OAK-D S2 with DepthAI 3.5.0 correct API
Verified working pattern:
  - dai.Device() first, then dai.Pipeline(device)
  - Camera.build(socket) then requestOutput()
  - stereo.setOutputSize() must be multiple of 16
  - createOutputQueue() on Output objects
"""
import rclpy, json, time, threading, struct
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
from std_msgs.msg import String, Header
from cv_bridge import CvBridge
import cv2, numpy as np
import depthai as dai

class OAKNode(Node):
    def __init__(self):
        super().__init__('oak_node')
        self.declare_parameter('rgb_fps',          10.0)
        self.declare_parameter('depth_fps',        10.0)
        self.declare_parameter('max_depth_m',      20.0)
        self.declare_parameter('point_downsample',  4)

        self.rgb_fps   = self.get_parameter('rgb_fps').value
        self.depth_fps = self.get_parameter('depth_fps').value
        self.max_depth = self.get_parameter('max_depth_m').value
        self.ds        = self.get_parameter('point_downsample').value

        self.bridge      = CvBridge()
        self.frame_count = 0
        self.latest_rgb  = None
        self.fx = self.fy = self.cx = self.cy = None
        self.ci          = None
        self._running    = True
        self._lock       = threading.Lock()

        # Publishers
        self.pub_rgb   = self.create_publisher(Image,       '/oak/rgb',          10)
        self.pub_dep   = self.create_publisher(Image,       '/oak/depth',         10)
        self.pub_dep_c = self.create_publisher(Image,       '/oak/depth_colour',  10)
        self.pub_pts   = self.create_publisher(PointCloud2, '/oak/points',         5)
        self.pub_info  = self.create_publisher(CameraInfo,  '/oak/camera_info',   10)
        self.pub_st    = self.create_publisher(String,      '/pipeline/status',   10)

        threading.Thread(target=self._run_oak, daemon=True).start()
        self.get_logger().info('oak_node starting OAK-D S2...')

    def _run_oak(self):
        try:
            with dai.Device() as device:
                self.get_logger().info(
                    f'OAK-D S2: {device.getDeviceName()} '
                    f'USB:{device.getUsbSpeed()}')

                # Load calibration from device
                calib = device.readCalibration()
                intr  = calib.getCameraIntrinsics(
                    dai.CameraBoardSocket.CAM_A, 1280, 720)
                self.fx = intr[0][0]
                self.fy = intr[1][1]
                self.cx = intr[0][2]
                self.cy = intr[1][2]
                self.get_logger().info(
                    f'Calibration: fx={self.fx:.1f} fy={self.fy:.1f} '
                    f'cx={self.cx:.1f} cy={self.cy:.1f}')

                # Build CameraInfo
                self.ci = CameraInfo()
                self.ci.width  = 1280
                self.ci.height = 720
                self.ci.distortion_model = 'plumb_bob'
                self.ci.k = [float(self.fx), 0.0, float(self.cx),
                             0.0, float(self.fy), float(self.cy),
                             0.0, 0.0, 1.0]
                self.ci.d = [0.0, 0.0, 0.0, 0.0, 0.0]
                self.ci.r = [1.0,0.0,0.0, 0.0,1.0,0.0, 0.0,0.0,1.0]
                self.ci.p = [float(self.fx), 0.0, float(self.cx), 0.0,
                             0.0, float(self.fy), float(self.cy), 0.0,
                             0.0, 0.0, 1.0, 0.0]
                self.ci.header.frame_id = 'oak_rgb'

                with dai.Pipeline(device) as pipeline:

                    # RGB camera
                    cam_rgb = pipeline.create(dai.node.Camera)
                    cam_rgb.build(dai.CameraBoardSocket.CAM_A)
                    rgb_out = cam_rgb.requestOutput(
                        (1920, 1080),
                        type=dai.ImgFrame.Type.BGR888p,
                        fps=self.rgb_fps)

                    # Left mono
                    cam_l = pipeline.create(dai.node.Camera)
                    cam_l.build(dai.CameraBoardSocket.CAM_B)
                    left_out = cam_l.requestOutput(
                        (640, 400),
                        type=dai.ImgFrame.Type.GRAY8,
                        fps=self.depth_fps)

                    # Right mono
                    cam_r = pipeline.create(dai.node.Camera)
                    cam_r.build(dai.CameraBoardSocket.CAM_C)
                    right_out = cam_r.requestOutput(
                        (640, 400),
                        type=dai.ImgFrame.Type.GRAY8,
                        fps=self.depth_fps)

                    # Stereo depth
                    stereo = pipeline.create(dai.node.StereoDepth)
                    stereo.setDefaultProfilePreset(
                        dai.node.StereoDepth.PresetMode.FAST_ACCURACY)
                    stereo.setLeftRightCheck(True)
                    stereo.setSubpixel(True)
                    stereo.setDepthAlign(dai.CameraBoardSocket.CAM_A)
                    stereo.setOutputSize(1280, 720)
                    left_out.link(stereo.left)
                    right_out.link(stereo.right)

                    # Output queues
                    rgb_q   = rgb_out.createOutputQueue(
                        maxSize=2, blocking=False)
                    depth_q = stereo.depth.createOutputQueue(
                        maxSize=2, blocking=False)

                    pipeline.start()
                    self.get_logger().info('OAK-D pipeline streaming')

                    while rclpy.ok() and self._running:
                        stamp = self.get_clock().now().to_msg()

                        # ── RGB ──────────────────────────────────
                        r = rgb_q.tryGet()
                        if r is not None:
                            frame = r.getCvFrame()
                            with self._lock:
                                self.latest_rgb = frame.copy()

                            msg = self.bridge.cv2_to_imgmsg(frame,'bgr8')
                            msg.header.stamp    = stamp
                            msg.header.frame_id = 'oak_rgb'
                            self.pub_rgb.publish(msg)

                            self.ci.header.stamp = stamp
                            self.pub_info.publish(self.ci)

                        # ── Depth ────────────────────────────────
                        d = depth_q.tryGet()
                        if d is not None:
                            depth_mm = d.getCvFrame()
                            depth_m  = depth_mm.astype(
                                np.float32) / 1000.0
                            depth_m[depth_m > self.max_depth] = 0.0

                            # Metric depth 32FC1
                            md = self.bridge.cv2_to_imgmsg(
                                depth_m, '32FC1')
                            md.header.stamp    = stamp
                            md.header.frame_id = 'oak_rgb'
                            self.pub_dep.publish(md)

                            # MAGMA colourmap
                            valid = depth_m[depth_m > 0]
                            dmin  = float(valid.min()) \
                                    if valid.size else 0.0
                            norm  = np.clip(
                                (depth_m-dmin) /
                                (self.max_depth-dmin), 0, 1)
                            u8   = (norm*255).astype(np.uint8)
                            cmap = cv2.applyColorMap(
                                u8, cv2.COLORMAP_MAGMA)
                            mc = self.bridge.cv2_to_imgmsg(
                                cmap, 'bgr8')
                            mc.header.stamp    = stamp
                            mc.header.frame_id = 'oak_rgb'
                            self.pub_dep_c.publish(mc)

                            # Point cloud
                            with self._lock:
                                rgb = self.latest_rgb
                            if rgb is not None:
                                pc = self._make_pc(depth_m, rgb, stamp)
                                if pc is not None:
                                    self.pub_pts.publish(pc)

                            self.frame_count += 1
                            valid_pts = int((depth_m > 0).sum())

                            self.pub_st.publish(String(data=json.dumps({
                                'node':   'oak_node',
                                'frame':   self.frame_count,
                                'pts':     valid_pts,
                                'min_m':   round(float(dmin), 2),
                                'max_m':   round(
                                    float(valid.max())
                                    if valid.size else 0, 2),
                            })))

                        time.sleep(0.02)

        except Exception as e:
            self.get_logger().error(f'OAK-D fatal error: {e}')
            import traceback
            self.get_logger().error(traceback.format_exc())

    def _make_pc(self, depth_m, rgb, stamp):
        h, w  = depth_m.shape
        sx    = w / 1920.0
        sy    = h / 1080.0
        fx    = self.fx * sx
        fy    = self.fy * sy
        cx    = self.cx * sx
        cy    = self.cy * sy
        rgb_r = cv2.resize(rgb, (w, h))
        ds    = self.ds
        pts   = []

        for y in range(0, h, ds):
            for x in range(0, w, ds):
                d = float(depth_m[y, x])
                if d < 0.1 or d > self.max_depth:
                    continue
                X = (x - cx) * d / fx
                Y = (y - cy) * d / fy
                Z = d
                b, g, r = rgb_r[y, x]
                pts.append((X, Y, Z, int(r), int(g), int(b)))

        if not pts:
            return None

        fields = [
            PointField(name='x', offset=0,  datatype=7, count=1),
            PointField(name='y', offset=4,  datatype=7, count=1),
            PointField(name='z', offset=8,  datatype=7, count=1),
            PointField(name='r', offset=12, datatype=2, count=1),
            PointField(name='g', offset=13, datatype=2, count=1),
            PointField(name='b', offset=14, datatype=2, count=1),
        ]
        buf = b''.join(
            struct.pack('fffBBB',
                float(p[0]), float(p[1]), float(p[2]),
                p[3], p[4], p[5])
            for p in pts)

        pc              = PointCloud2()
        pc.header       = Header()
        pc.header.stamp = stamp
        pc.header.frame_id = 'oak_rgb'
        pc.height       = 1
        pc.width        = len(pts)
        pc.fields       = fields
        pc.is_bigendian = False
        pc.point_step   = 15
        pc.row_step     = 15 * len(pts)
        pc.data         = buf
        pc.is_dense     = True
        return pc

    def destroy_node(self):
        self._running = False
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = OAKNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__': main()
