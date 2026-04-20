#!/usr/bin/env python3
import rclpy, bisect, subprocess, tempfile
from rclpy.node import Node
from sensor_msgs.msg import Image, NavSatFix
from cv_bridge import CvBridge
import cv2, numpy as np
from pathlib import Path

class GPSNode(Node):
    def __init__(self):
        super().__init__('gps_node')
        self.declare_parameter('out_dir', '/data/preprocessed/rgb')
        self.out_dir = Path(self.get_parameter('out_dir').value)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.bridge  = CvBridge()
        self.gps_t   = []
        self.gps_fix = []

        self.sub_img = self.create_subscription(
            Image,     '/camera/rgb/filtered', self._on_img, 10)
        self.sub_gps = self.create_subscription(
            NavSatFix, '/gopro/gps',           self._on_gps, 100)
        self.pub = self.create_publisher(
            Image,     '/camera/rgb/geotagged', 10)
        self.get_logger().info('gps_node ready')

    def _on_gps(self, msg):
        t = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
        i = bisect.bisect_left(self.gps_t, t)
        self.gps_t.insert(i, t)
        self.gps_fix.insert(i,(msg.latitude,msg.longitude,msg.altitude))
        if len(self.gps_t) > 1000:
            self.gps_t.pop(0); self.gps_fix.pop(0)

    def _interp(self, t):
        if not self.gps_t: return None
        i = bisect.bisect_left(self.gps_t, t)
        if i == 0:               return self.gps_fix[0]
        if i >= len(self.gps_t): return self.gps_fix[-1]
        t0,t1 = self.gps_t[i-1],self.gps_t[i]
        p0,p1 = self.gps_fix[i-1],self.gps_fix[i]
        f = (t-t0)/max(t1-t0,1)
        return tuple(p0[j]+(p1[j]-p0[j])*f for j in range(3))

    def _on_img(self, msg):
        t   = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
        gps = self._interp(t)
        img = self.bridge.imgmsg_to_cv2(msg,'bgr8')
        fname = self.out_dir / f'{t}.jpg'
        cv2.imwrite(str(fname), img, [cv2.IMWRITE_JPEG_QUALITY,95])
        if gps:
            lat,lon,alt = gps
            subprocess.run([
                'exiftool','-overwrite_original',
                f'-GPSLatitude={abs(lat)}',
                f'-GPSLatitudeRef={"N" if lat>=0 else "S"}',
                f'-GPSLongitude={abs(lon)}',
                f'-GPSLongitudeRef={"E" if lon>=0 else "W"}',
                f'-GPSAltitude={alt}','-GPSAltitudeRef=0',
                str(fname)], capture_output=True)
        else:
            self.get_logger().warn('No GPS fix yet')
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(GPSNode())
    rclpy.shutdown()

if __name__ == '__main__': main()
