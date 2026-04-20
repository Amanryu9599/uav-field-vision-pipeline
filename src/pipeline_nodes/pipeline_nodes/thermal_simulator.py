#!/usr/bin/env python3
"""
Thermal frame simulator — publishes synthetic 16-bit FLIR-like frames
on /thermal/raw at a configurable rate.
Use whenever FLIR hardware is not connected.

Usage:
  ros2 run pipeline_nodes thermal_simulator
  ros2 run pipeline_nodes thermal_simulator --ros-args -p rate_hz:=2.0
"""
import rclpy, numpy as np
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

# Planck constants for FLIR Vue Pro
# These generate realistic raw counts for -10°C to +60°C range
PLANCK_R1 = 17497.771
PLANCK_R2 = 0.012545258
PLANCK_B  = 1428.0
PLANCK_F  = 1.0
PLANCK_O  = -7340.0

def celsius_to_raw(temp_c: float) -> float:
    """Convert Celsius temperature to raw 16-bit FLIR count."""
    temp_k = temp_c + 273.15
    raw    = PLANCK_R1 / (PLANCK_R2 * (np.exp(PLANCK_B / temp_k) - PLANCK_F)) - PLANCK_O
    return np.clip(raw, 0, 65535)

def make_thermal_frame(width=640, height=512, scene_type='outdoor'):
    """
    Generate a realistic synthetic thermal frame.

    scene_type options:
      'outdoor'  — sky (cold) + ground (warm) + hot spot
      'indoor'   — room temperature with warm objects
      'drone'    — aerial view with heat sources below
    """
    frame = np.zeros((height, width), dtype=np.float32)

    if scene_type == 'outdoor':
        # Sky region — cold (~5°C)
        frame[:height//3, :]  = celsius_to_raw(5.0)
        # Ground region — warm (~25°C)
        frame[height//3:, :]  = celsius_to_raw(25.0)
        # Horizon gradient
        for i in range(height//3, height//3 + 40):
            t = (i - height//3) / 40.0
            frame[i, :] = celsius_to_raw(5.0 + t * 20.0)
        # Hot spot — vehicle/fire (~80°C)
        cx, cy, r = width//2, int(height*0.6), 30
        y, x = np.ogrid[:height, :width]
        mask = (x-cx)**2 + (y-cy)**2 <= r**2
        frame[mask] = celsius_to_raw(80.0)
        # Warm spot — person (~37°C)
        cx2, cy2, r2 = width//3, int(height*0.7), 15
        mask2 = (x-cx2)**2 + (y-cy2)**2 <= r2**2
        frame[mask2] = celsius_to_raw(37.0)

    elif scene_type == 'indoor':
        # Room temperature base (~22°C)
        frame[:, :] = celsius_to_raw(22.0)
        # Warm object — electronics (~45°C)
        frame[100:200, 100:250] = celsius_to_raw(45.0)
        # Human hand (~35°C)
        frame[300:380, 400:500] = celsius_to_raw(35.0)
        # Cold window (~10°C)
        frame[50:150, 500:580] = celsius_to_raw(10.0)

    elif scene_type == 'drone':
        # Aerial view — ground at ~20°C
        frame[:, :] = celsius_to_raw(20.0)
        # Roads (~28°C — absorb more heat)
        frame[200:230, :] = celsius_to_raw(28.0)
        frame[:, 300:320] = celsius_to_raw(28.0)
        # Vehicles (~55°C)
        for vx, vy in [(100,190), (350,190), (280,210)]:
            frame[vy:vy+20, vx:vx+40] = celsius_to_raw(55.0)
        # Building rooftops (~30°C)
        frame[50:150, 50:200]   = celsius_to_raw(30.0)
        frame[300:400, 400:550] = celsius_to_raw(30.0)

    # Add realistic sensor noise (~0.05°C equivalent)
    noise = np.random.normal(0, 8, frame.shape).astype(np.float32)
    frame = np.clip(frame + noise, 0, 65535)

    return frame.astype(np.uint16)

class ThermalSimulator(Node):
    def __init__(self):
        super().__init__('thermal_simulator')
        self.declare_parameter('rate_hz',   0.5)
        self.declare_parameter('scene_type','outdoor')
        self.declare_parameter('save_sample', True)
        self.declare_parameter('sample_path',
            '/data/calibration/thermal_sim_sample.tiff')

        rate       = self.get_parameter('rate_hz').value
        self.scene = self.get_parameter('scene_type').value
        save       = self.get_parameter('save_sample').value
        sample_p   = self.get_parameter('sample_path').value

        self.bridge = CvBridge()
        self.pub    = self.create_publisher(Image, '/thermal/raw', 10)
        self.frame_n= 0

        # Save one sample frame to disk for reference
        if save:
            import cv2
            sample = make_thermal_frame(scene_type=self.scene)
            cv2.imwrite(sample_p, sample)
            self.get_logger().info(f'Sample frame saved: {sample_p}')

        self.create_timer(1.0/rate, self._publish)
        self.get_logger().info(
            f'thermal_simulator ready — scene={self.scene} '
            f'rate={rate}Hz — publishing /thermal/raw')

    def _publish(self):
        frame = make_thermal_frame(scene_type=self.scene)
        msg   = self.bridge.cv2_to_imgmsg(frame, '16UC1')
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_thermal'
        self.pub.publish(msg)
        self.frame_n += 1

        # Log temperature stats every 5 frames
        if self.frame_n % 5 == 0:
            # Rough inverse of Planck to get temps
            raw    = frame.astype(np.float32)
            denom  = PLANCK_R2 * (raw + PLANCK_O)
            denom  = np.clip(denom, 1e-10, None)
            temp_c = PLANCK_B / np.log(PLANCK_R1/denom + PLANCK_F) - 273.15
            self.get_logger().info(
                f'Frame {self.frame_n} | '
                f'temp range: {temp_c.min():.1f}°C — {temp_c.max():.1f}°C')

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(ThermalSimulator())
    rclpy.shutdown()

if __name__ == '__main__': main()
