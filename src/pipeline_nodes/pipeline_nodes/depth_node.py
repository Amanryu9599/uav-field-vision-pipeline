#!/usr/bin/env python3
"""
depth_node.py — Depth Anything V2 on CPU.
Running on CPU to avoid OOM when YOLO is also on CUDA.
At 0.2Hz capture rate CPU inference (~1-2s) is fast enough.
"""
import rclpy, json, time, sys
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2, numpy as np

INPUT_H = 518
INPUT_W = 518
MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
STD  = np.array([0.229, 0.224, 0.225], dtype=np.float32)

class DepthNode(Node):
    def __init__(self):
        super().__init__('depth_node')
        self.declare_parameter('model_path',
            '/data/calibration/models/depth_anything_v2_vits.pth')
        self.declare_parameter('model_dir',
            '/home/rmb/Depth-Anything-V2')
        self.declare_parameter('use_cuda', False)  # CPU by default

        model_path = self.get_parameter('model_path').value
        model_dir  = self.get_parameter('model_dir').value
        use_cuda   = self.get_parameter('use_cuda').value

        sys.path.insert(0, model_dir)
        import torch
        from depth_anything_v2.dpt import DepthAnythingV2

        # Use CPU to avoid OOM with YOLO also on GPU
        self.device = torch.device(
            'cuda' if (use_cuda and torch.cuda.is_available()) else 'cpu')
        self.get_logger().info(f'depth_node using device: {self.device}')

        self.model = DepthAnythingV2(
            encoder='vits', features=64,
            out_channels=[48, 96, 192, 384])
        self.model.load_state_dict(torch.load(
            model_path, map_location='cpu', weights_only=True))
        self.model = self.model.to(self.device).eval()
        self.torch = torch
        self.get_logger().info('Depth Anything V2 loaded')

        self.bridge       = CvBridge()
        self.last_t       = 0.0
        self.min_interval = 1.0  # max once per 3s on CPU

        self.sub    = self.create_subscription(
            Image, '/camera/rgb/clean',   self._on_frame, 10)
        self.pub_d  = self.create_publisher(Image,  '/depth/image',    10)
        self.pub_c  = self.create_publisher(Image,  '/depth/colourmap',10)
        self.pub_st = self.create_publisher(String, '/pipeline/status',10)
        self.get_logger().info('depth_node ready')

    def _on_frame(self, msg):
        now = time.time()
        if now - self.last_t < self.min_interval:
            return
        self.last_t = now

        img  = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        # Downsample large images before depth inference
        img  = cv2.resize(img, (960, 720))  # faster CPU inference
        h, w = img.shape[:2]

        # Resize to smaller input to speed up CPU inference
        rgb  = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        res  = cv2.resize(rgb, (INPUT_W, INPUT_H))
        inp  = (res.astype(np.float32) / 255.0 - MEAN) / STD
        tensor = self.torch.from_numpy(
            inp.transpose(2,0,1)[np.newaxis,...]).to(self.device)

        t0 = time.time()
        with self.torch.no_grad():
            depth = self.model(tensor)
        ms = int((time.time()-t0)*1000)
        self.get_logger().info(f'Depth inference: {ms}ms on {self.device}')

        depth = depth.squeeze().cpu().numpy()
        depth = cv2.resize(depth, (w, h))

        dmin, dmax = depth.min(), depth.max()
        norm = (depth - dmin) / max(dmax - dmin, 1e-6)

        md = self.bridge.cv2_to_imgmsg(norm.astype(np.float32), '32FC1')
        md.header = msg.header
        self.pub_d.publish(md)

        depth_u8  = (norm * 255).astype(np.uint8)
        colourmap = cv2.applyColorMap(depth_u8, cv2.COLORMAP_MAGMA)
        mc = self.bridge.cv2_to_imgmsg(colourmap, 'bgr8')
        mc.header = msg.header
        self.pub_c.publish(mc)

        self.pub_st.publish(String(data=json.dumps({
            'node':         'depth_node',
            'inference_ms': ms,
            'device':       str(self.device),
            'depth_min':    round(float(dmin), 3),
            'depth_max':    round(float(dmax), 3),
        })))

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(DepthNode())
    rclpy.shutdown()

if __name__ == '__main__': main()
