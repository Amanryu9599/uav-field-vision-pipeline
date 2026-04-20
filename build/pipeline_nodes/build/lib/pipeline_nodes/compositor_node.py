#!/usr/bin/env python3
import rclpy, subprocess, json, threading, time
from rclpy.node import Node
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2, numpy as np
from pathlib import Path

class CompositorNode(Node):
    def __init__(self):
        super().__init__('compositor_node')
        self.declare_parameter('rtsp_port', 8554)
        self.declare_parameter('alpha_thm', 0.35)
        self.declare_parameter('alpha_dep', 0.25)

        self.bridge    = CvBridge()
        self.alpha_thm = self.get_parameter('alpha_thm').value
        self.alpha_dep = self.get_parameter('alpha_dep').value

        H_path = Path('/data/calibration/thermal_to_rgb_H.npy')
        self.H = np.load(str(H_path)) if H_path.exists() else None
        if self.H is None:
            self.get_logger().warn('No homography — thermal in corner')

        # Latest frames — no time sync, just use most recent
        self.latest_rgb  = None
        self.latest_thm  = None
        self.latest_dep  = None
        self.latest_dets = []
        self.lock        = threading.Lock()
        self.frame_count = 0

        # Independent subscribers
        self.create_subscription(
            Image, '/camera/rgb/geotagged', self._on_rgb, 10)
        self.create_subscription(
            Image, '/thermal/display',      self._on_thm, 10)
        self.create_subscription(
            Image, '/depth/colourmap',      self._on_dep, 10)
        self.create_subscription(
            Detection2DArray,'/detections/rgb', self._on_dets, 10)

        self.pub    = self.create_publisher(Image,  '/stream/composite', 5)
        self.pub_st = self.create_publisher(String, '/pipeline/status',  10)

        # Timer fires every 2s — composites whatever frames are available
        self.create_timer(2.0, self._compose)

        # RTSP
        self.gst_pipe = None
        port = self.get_parameter('rtsp_port').value
        threading.Thread(
            target=self._start_rtsp, args=(port,), daemon=True).start()

        self.get_logger().info('compositor_node ready — timer mode')

    def _on_rgb(self, msg):
        with self.lock: self.latest_rgb = msg

    def _on_thm(self, msg):
        with self.lock: self.latest_thm = msg

    def _on_dep(self, msg):
        with self.lock: self.latest_dep = msg

    def _on_dets(self, msg):
        self.latest_dets = msg.detections

    def _compose(self):
        with self.lock:
            rgb_msg = self.latest_rgb
            thm_msg = self.latest_thm
            dep_msg = self.latest_dep

        if rgb_msg is None:
            self.get_logger().info('Compositor: waiting for RGB...')
            return

        rgb  = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
        h, w = rgb.shape[:2]
        comp = rgb.copy()

        # Thermal — top-right corner (no homography needed for testing)
        if thm_msg is not None:
            thm = self.bridge.imgmsg_to_cv2(thm_msg, 'bgr8')
            if self.H is not None:
                thm_w = cv2.warpPerspective(thm, self.H, (w, h))
                mask  = (thm_w.sum(axis=2) > 0).astype(np.uint8)
                comp  = np.where(mask[:,:,np.newaxis],
                    cv2.addWeighted(comp,1-self.alpha_thm,
                                   thm_w,self.alpha_thm,0), comp)
            else:
                # Corner insert
                tw, th = w//4, h//4
                thm_s  = cv2.resize(thm, (tw, th))
                comp[0:th, w-tw:w] = cv2.addWeighted(
                    comp[0:th, w-tw:w], 0.3, thm_s, 0.7, 0)
                cv2.putText(comp,'THERMAL',(w-tw+4,16),
                    cv2.FONT_HERSHEY_SIMPLEX,0.4,(255,255,255),1)

        # Depth — bottom-right corner
        if dep_msg is not None:
            dep  = self.bridge.imgmsg_to_cv2(dep_msg, 'bgr8')
            dw, dh = w//4, h//4
            dep_s  = cv2.resize(dep, (dw, dh))
            comp[h-dh:h, w-dw:w] = cv2.addWeighted(
                comp[h-dh:h, w-dw:w], 0.3, dep_s, 0.7, 0)
            cv2.putText(comp,'DEPTH',(w-dw+4,h-dh+16),
                cv2.FONT_HERSHEY_SIMPLEX,0.4,(255,255,255),1)

        # YOLO boxes
        for d in self.latest_dets:
            cx = int(d.bbox.center.position.x)
            cy = int(d.bbox.center.position.y)
            bw = int(d.bbox.size_x/2)
            bh = int(d.bbox.size_y/2)
            cv2.rectangle(comp,(cx-bw,cy-bh),(cx+bw,cy+bh),(0,0,255),2)

        # Timestamp + frame counter
        self.frame_count += 1
        ts = time.strftime('%Y-%m-%d %H:%M:%S')
        cv2.putText(comp, f'{ts}  frame={self.frame_count}',
            (10,30), cv2.FONT_HERSHEY_SIMPLEX, 0.7,(255,255,255),2)

        # Status indicators
        indicators = []
        if thm_msg is None: indicators.append('THERMAL:waiting')
        if dep_msg is None:  indicators.append('DEPTH:processing')
        for i, txt in enumerate(indicators):
            cv2.putText(comp, txt, (10, 55+i*20),
                cv2.FONT_HERSHEY_SIMPLEX,0.5,(0,165,255),1)

        # Publish
        out        = self.bridge.cv2_to_imgmsg(comp, 'bgr8')
        out.header = rgb_msg.header
        self.pub.publish(out)
        self.get_logger().info(
            f'Composite frame {self.frame_count} published '
            f'(thm={"OK" if thm_msg else "wait"} '
            f'dep={"OK" if dep_msg else "wait"})')

        # RTSP pipe
        if self.gst_pipe:
            try: self.gst_pipe.stdin.write(comp.tobytes())
            except: pass

        self.pub_st.publish(String(data=json.dumps({
            'node':       'compositor_node',
            'frames':      self.frame_count,
            'has_thermal': thm_msg is not None,
            'has_depth':   dep_msg is not None,
        })))

    def _start_rtsp(self, port):
        cmd = (
            f'gst-launch-1.0 fdsrc ! '
            f'videoparse width=1920 height=1080 format=bgr framerate=1/1 ! '
            f'videoconvert ! video/x-raw,format=NV12 ! '
            f'nvv4l2h264enc bitrate=4000000 ! '
            f'rtspclientsink location=rtsp://0.0.0.0:{port}/live'
        )
        try:
            self.gst_pipe = subprocess.Popen(
                cmd, shell=True, stdin=subprocess.PIPE,
                stderr=subprocess.DEVNULL)
            self.get_logger().info(
                f'RTSP: rtsp://192.168.144.10:{port}/live')
        except Exception as e:
            self.get_logger().warn(f'RTSP unavailable: {e}')

    def destroy_node(self):
        if self.gst_pipe:
            try: self.gst_pipe.terminate()
            except: pass
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(CompositorNode())
    rclpy.shutdown()

if __name__ == '__main__': main()
