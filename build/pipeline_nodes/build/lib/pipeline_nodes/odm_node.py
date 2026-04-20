#!/usr/bin/env python3
import rclpy, subprocess, threading, shutil
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from pathlib import Path

class ODMNode(Node):
    def __init__(self):
        super().__init__('odm_node')
        self.declare_parameter('trigger_every', 15)
        self.declare_parameter('preview_dir',   '/data/odm_preview')
        self.trigger_n = self.get_parameter('trigger_every').value
        self.prev_dir  = Path(self.get_parameter('preview_dir').value)
        self.prev_dir.mkdir(parents=True, exist_ok=True)
        (self.prev_dir/'images').mkdir(exist_ok=True)
        self.count   = 0
        self.running = False

        self.sub    = self.create_subscription(
            Image, '/camera/rgb/clean', self._on_frame, 10)
        self.pub    = self.create_publisher(String, '/odm/preview_ready', 10)
        self.pub_st = self.create_publisher(String, '/pipeline/status',   10)
        self.get_logger().info(
            f'odm_node ready — triggers every {self.trigger_n} frames')

    def _on_frame(self, msg):
        self.count += 1
        if self.count % self.trigger_n == 0 and not self.running:
            threading.Thread(target=self._run_odm, daemon=True).start()

    def _run_odm(self):
        self.running = True
        self.get_logger().info(f'ODM preview starting at frame {self.count}')
        img_dir = self.prev_dir/'images'
        for f in img_dir.glob('*.jpg'): f.unlink()
        for src in sorted(
                Path('/data/preprocessed/rgb_clean').glob('*.jpg'))[-100:]:
            (img_dir/src.name).symlink_to(src)
        try:
            subprocess.run([
                'docker','run','--rm','--runtime','nvidia',
                '-v',f'{self.prev_dir}:/datasets/project',
                'opendronemap/odm:latest',
                '--project-path','/datasets',
                '--orthophoto-resolution','15',
                '--fast-orthophoto','--skip-3dmodel',
                '--max-concurrency','2',
            ], timeout=900, check=True, capture_output=True)
            src = self.prev_dir/'odm_orthophoto'/'odm_orthophoto.tif'
            dst = Path('/data/latest_preview.tif')
            if src.exists():
                shutil.copy2(str(src),str(dst))
                self.pub.publish(String(data=str(dst)))
                self.get_logger().info(f'ODM preview done: {dst}')
        except Exception as e:
            self.get_logger().error(f'ODM failed: {e}')
        finally:
            self.running = False

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(ODMNode())
    rclpy.shutdown()

if __name__ == '__main__': main()
