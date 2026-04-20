#!/usr/bin/env python3
"""
capture_node.py — GoPro Hero 13 WiFi API + FLIR V4L2 capture node.
GoPro: WiFi HTTP API at 10.5.5.9
FLIR:  V4L2 at /dev/video0
Stays PAUSED until /capture/trigger receives True.
"""
import rclpy, time, threading, json, signal
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu, NavSatFix
from std_msgs.msg import Bool, String
from cv_bridge import CvBridge
import cv2, numpy as np, requests
from pathlib import Path

class CaptureNode(Node):
    def __init__(self):
        super().__init__('capture_node')

        # ── Parameters ──────────────────────────────────────────
        self.declare_parameter('gopro_ip',      '10.5.5.9')
        self.declare_parameter('flir_device',   '/dev/video0')
        self.declare_parameter('raw_rgb_dir',   '/data/raw/rgb')
        self.declare_parameter('raw_thm_dir',   '/data/raw/thermal')
        self.declare_parameter('interval_s',    2.5)

        self.gopro_ip  = self.get_parameter('gopro_ip').value
        self.base_url  = f"http://{self.gopro_ip}"
        self.flir_dev  = self.get_parameter('flir_device').value
        self.raw_rgb   = Path(self.get_parameter('raw_rgb_dir').value)
        self.raw_thm   = Path(self.get_parameter('raw_thm_dir').value)
        self.interval  = self.get_parameter('interval_s').value
        self.raw_rgb.mkdir(parents=True, exist_ok=True)
        self.raw_thm.mkdir(parents=True, exist_ok=True)

        # ── State ────────────────────────────────────────────────
        self.capturing  = False
        self.frame_n    = 0
        self.known_files= set()
        self.bridge     = CvBridge()

        # ── Publishers ───────────────────────────────────────────
        self.pub_rgb = self.create_publisher(Image,     '/camera/rgb/raw',  10)
        self.pub_thm = self.create_publisher(Image,     '/thermal/raw',     10)
        self.pub_st  = self.create_publisher(String,    '/pipeline/status', 10)

        # ── Trigger subscriber ───────────────────────────────────
        self.create_subscription(
            Bool, '/capture/trigger', self._on_trigger, 10)

        # ── Init hardware ────────────────────────────────────────
        self._init_gopro()
        self._init_flir()

        # ── Capture thread ───────────────────────────────────────
        self._thread = threading.Thread(
            target=self._capture_loop, daemon=True)
        self._thread.start()

        self.get_logger().info(
            'capture_node ready — PAUSED (waiting for /capture/trigger)')

    # ── Trigger ─────────────────────────────────────────────────
    def _on_trigger(self, msg: Bool):
        self.capturing = msg.data
        self.get_logger().info(
            'Capture ' + ('STARTED' if msg.data else 'PAUSED'))

    # ── GoPro init ──────────────────────────────────────────────
    def _init_gopro(self):
        try:
            r = requests.get(
                f"{self.base_url}/gopro/camera/state", timeout=8)
            state = r.json()
            mode  = state.get('settings',{}).get('2')
            if mode != 1:
                self.get_logger().warn(
                    f'GoPro not in photo mode (mode={mode}) — '
                    'set manually to Photo on camera screen')
            else:
                self.get_logger().info('GoPro connected — photo mode OK')
            # Snapshot existing files so we only download new ones
            self.known_files = set(
                f['n'] for f in self._get_all_jpgs())
            self.get_logger().info(
                f'{len(self.known_files)} existing files on camera (skipping)')
        except Exception as e:
            self.get_logger().error(f'GoPro init failed: {e}')

    # ── FLIR init ────────────────────────────────────────────────
    def _init_flir(self):
        self.flir = cv2.VideoCapture(self.flir_dev, cv2.CAP_V4L2)
        self.flir.set(cv2.CAP_PROP_FRAME_WIDTH,  640)
        self.flir.set(cv2.CAP_PROP_FRAME_HEIGHT, 512)
        self.flir.set(cv2.CAP_PROP_FOURCC,
                      cv2.VideoWriter_fourcc(*'Y16 '))
        if self.flir.isOpened():
            self.get_logger().info('FLIR connected')
        else:
            self.get_logger().warn('FLIR not found — thermal disabled')
            self.flir = None

    # ── Helpers ──────────────────────────────────────────────────
    def _api_get(self, endpoint):
        try:
            r = requests.get(
                f"{self.base_url}{endpoint}", timeout=8)
            return r.json() if r.content else {}
        except Exception as e:
            self.get_logger().warn(f'API error {endpoint}: {e}')
            return {}

    def _get_all_jpgs(self):
        media = self._api_get('/gopro/media/list')
        files = media.get('media',[{}])[0].get('fs',[])
        return sorted(
            [f for f in files if f['n'].upper().endswith('.JPG')],
            key=lambda f: f.get('cre','0'))

    def _download(self, filename):
        url = f"{self.base_url}/videos/DCIM/100GOPRO/{filename}"
        with requests.get(url, stream=True, timeout=30) as r:
            buf = b''.join(r.iter_content(65536))
        arr = np.frombuffer(buf, np.uint8)
        return cv2.imdecode(arr, cv2.IMREAD_COLOR)

    # ── Main capture loop ────────────────────────────────────────
    def _capture_loop(self):
        while rclpy.ok():
            if not self.capturing:
                time.sleep(0.3)
                continue

            loop_start = time.time()
            stamp      = self.get_clock().now().to_msg()
            ts_ms      = int(time.time() * 1000)

            # ── GoPro: trigger + wait + download ────────────────
            self._api_get('/gopro/camera/shutter/start')
            time.sleep(0.4)
            self._api_get('/gopro/camera/shutter/stop')

            # Wait for new file (max 6s)
            new_file = None
            for _ in range(20):
                time.sleep(0.5)
                jpgs = self._get_all_jpgs()
                new  = [f for f in jpgs
                        if f['n'] not in self.known_files]
                if new:
                    new_file = new[-1]
                    self.known_files.add(new_file['n'])
                    break

            if new_file:
                fname = new_file['n']
                img   = self._download(fname)
                if img is not None:
                    # Save to disk
                    out = self.raw_rgb / f'{ts_ms}.jpg'
                    cv2.imwrite(str(out), img,
                                [cv2.IMWRITE_JPEG_QUALITY, 95])
                    # Publish
                    msg             = self.bridge.cv2_to_imgmsg(
                                        img, 'bgr8')
                    msg.header.stamp    = stamp
                    msg.header.frame_id = 'camera_rgb'
                    self.pub_rgb.publish(msg)
                    self.frame_n += 1
                    self.get_logger().info(
                        f'Frame {self.frame_n} | {fname} | '
                        f'{img.shape[1]}x{img.shape[0]}')
            else:
                self.get_logger().warn('No new file from GoPro')

            # ── FLIR: capture at same timestamp ─────────────────
            if self.flir:
                ret, frame = self.flir.read()
                if ret and frame is not None:
                    cv2.imwrite(
                        str(self.raw_thm / f'{ts_ms}.tiff'), frame)
                    thm_msg             = self.bridge.cv2_to_imgmsg(
                                            frame, '16UC1')
                    thm_msg.header.stamp    = stamp
                    thm_msg.header.frame_id = 'camera_thermal'
                    self.pub_thm.publish(thm_msg)

            # ── Status ──────────────────────────────────────────
            self.pub_st.publish(String(data=json.dumps({
                'node':      'capture_node',
                'frames':    self.frame_n,
                'capturing': self.capturing,
            })))

            # ── Wait for next interval ───────────────────────────
            remaining = self.interval - (time.time() - loop_start)
            if remaining > 0:
                time.sleep(remaining)

    def destroy_node(self):
        self.capturing = False
        if self.flir:
            self.flir.release()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = CaptureNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
