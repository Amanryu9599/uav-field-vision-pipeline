#!/usr/bin/env python3
"""
rtsp_server_node.py
Subscribes to /stream/composite and serves it as RTSP stream.
Uses nvv4l2h264enc (Jetson HW) if available, falls back to x264enc.
Stream URL: rtsp://192.168.144.10:8554/live
MK15 air unit can pull this as an IP camera source.
"""
import rclpy, threading, time
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2, numpy as np, subprocess, json

# Try importing GStreamer RTSP server
try:
    import gi
    gi.require_version('Gst', '1.0')
    gi.require_version('GstRtspServer', '1.0')
    from gi.repository import Gst, GstRtspServer, GLib
    GST_AVAILABLE = True
except Exception as e:
    GST_AVAILABLE = False
    print(f'GStreamer import failed: {e}')

class RTSPServerNode(Node):
    def __init__(self):
        super().__init__('rtsp_server_node')
        self.declare_parameter('port',    '8554')
        self.declare_parameter('path',    '/live')
        self.declare_parameter('width',   1920)
        self.declare_parameter('height',  1080)
        self.declare_parameter('fps',     1)
        self.declare_parameter('bitrate', 2000000)
        self.declare_parameter('use_hw',  True)

        self.port    = self.get_parameter('port').value
        self.path    = self.get_parameter('path').value
        self.width   = self.get_parameter('width').value
        self.height  = self.get_parameter('height').value
        self.fps     = self.get_parameter('fps').value
        self.bitrate = self.get_parameter('bitrate').value
        self.use_hw  = self.get_parameter('use_hw').value

        self.bridge      = CvBridge()
        self.latest_frame= None
        self.frame_lock  = threading.Lock()
        self.frame_count = 0

        # Subscribe to composite stream
        self.create_subscription(
            Image, '/stream/composite', self._on_frame, 5)

        # Also accept raw RGB if composite not available
        self.create_subscription(
            Image, '/camera/rgb/geotagged', self._on_raw, 5)

        self.pub_st = self.create_publisher(
            String, '/pipeline/status', 10)

        # Start RTSP server
        if GST_AVAILABLE:
            threading.Thread(
                target=self._start_gst_rtsp, daemon=True).start()
        else:
            self.get_logger().warn(
                'GStreamer not available — using ffmpeg RTSP fallback')
            threading.Thread(
                target=self._start_ffmpeg_rtsp, daemon=True).start()

        self.get_logger().info(
            f'rtsp_server_node ready — rtsp://192.168.144.10:{self.port}{self.path}')

    def _on_frame(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            frame = cv2.resize(frame, (self.width, self.height))
            with self.frame_lock:
                self.latest_frame = frame
                self.frame_count += 1
        except Exception as e:
            self.get_logger().warn(f'Frame convert error: {e}')

    def _on_raw(self, msg):
        # Only use raw if no composite available
        with self.frame_lock:
            if self.latest_frame is None:
                try:
                    frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
                    frame = cv2.resize(frame, (self.width, self.height))
                    self.latest_frame = frame
                except:
                    pass

    def _start_gst_rtsp(self):
        """GStreamer RTSP server using appsrc."""
        Gst.init(None)

        # Choose encoder
        if self.use_hw:
            try:
                result = subprocess.run(
                    ['gst-inspect-1.0', 'nvv4l2h264enc'],
                    capture_output=True, text=True)
                hw_ok = result.returncode == 0
            except:
                hw_ok = False
        else:
            hw_ok = False

        if hw_ok:
            encoder = (f'nvv4l2h264enc bitrate={self.bitrate} '
                      f'preset-level=1 insert-sps-pps=true')
            self.get_logger().info('Using Jetson HW encoder nvv4l2h264enc')
        else:
            encoder = (f'x264enc bitrate={self.bitrate//1000} '
                      f'tune=zerolatency speed-preset=ultrafast '
                      f'key-int-max=30')
            self.get_logger().info('Using x264enc SW encoder')

        pipeline_str = (
            f'appsrc name=source is-live=true block=false format=time '
            f'caps=video/x-raw,format=BGR,width={self.width},'
            f'height={self.height},framerate={self.fps}/1 ! '
            f'videoconvert ! video/x-raw,format=I420 ! '
            f'{encoder} ! '
            f'h264parse ! '
            f'rtspclientsink location=rtsp://0.0.0.0:{self.port}{self.path} '
            f'protocols=tcp+udp-mcast latency=0'
        )

        self.get_logger().info(f'GStreamer pipeline: {pipeline_str}')

        try:
            pipeline = Gst.parse_launch(pipeline_str)
            appsrc   = pipeline.get_by_name('source')
            pipeline.set_state(Gst.State.PLAYING)
            self.get_logger().info(
                f'RTSP stream active: rtsp://192.168.144.10:{self.port}{self.path}')

            pts = 0
            duration = int(1e9 / self.fps)

            while rclpy.ok():
                with self.frame_lock:
                    frame = self.latest_frame

                if frame is not None:
                    data   = frame.tobytes()
                    buf    = Gst.Buffer.new_wrapped(data)
                    buf.pts      = pts
                    buf.duration = duration
                    pts += duration
                    appsrc.emit('push-buffer', buf)

                time.sleep(1.0 / self.fps)

        except Exception as e:
            self.get_logger().error(f'GStreamer RTSP error: {e}')
            self.get_logger().info('Falling back to ffmpeg RTSP')
            self._start_ffmpeg_rtsp()

    def _start_ffmpeg_rtsp(self):
        """
        Fallback RTSP using ffmpeg + ffserver or mediamtx.
        Serves RTSP via pipe to ffmpeg.
        """
        self.get_logger().info('Starting ffmpeg RTSP server fallback')

        # Use mediamtx (formerly rtsp-simple-server) if available
        # Otherwise use ffmpeg pipe
        cmd = [
            'ffmpeg', '-re',
            '-f', 'rawvideo',
            '-pixel_format', 'bgr24',
            '-video_size', f'{self.width}x{self.height}',
            '-framerate', str(self.fps),
            '-i', 'pipe:0',
            '-c:v', 'libx264',
            '-preset', 'ultrafast',
            '-tune', 'zerolatency',
            '-b:v', str(self.bitrate),
            '-f', 'rtsp',
            '-rtsp_transport', 'tcp',
            f'rtsp://0.0.0.0:{self.port}{self.path}'
        ]

        try:
            proc = subprocess.Popen(
                cmd, stdin=subprocess.PIPE,
                stderr=subprocess.DEVNULL)

            self.get_logger().info(
                f'ffmpeg RTSP: rtsp://192.168.144.10:{self.port}{self.path}')

            while rclpy.ok():
                with self.frame_lock:
                    frame = self.latest_frame

                if frame is not None:
                    try:
                        proc.stdin.write(frame.tobytes())
                    except BrokenPipeError:
                        self.get_logger().warn('ffmpeg pipe broken — restarting')
                        proc = subprocess.Popen(
                            cmd, stdin=subprocess.PIPE,
                            stderr=subprocess.DEVNULL)

                time.sleep(1.0 / self.fps)

        except Exception as e:
            self.get_logger().error(f'ffmpeg RTSP error: {e}')

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(RTSPServerNode())
    rclpy.shutdown()

if __name__ == '__main__': main()
