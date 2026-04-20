#!/usr/bin/env python3
import rclpy, json, shutil
from rclpy.node import Node
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray, Detection2D
from std_msgs.msg import String
from cv_bridge import CvBridge
from ultralytics import YOLO
from pathlib import Path
import cv2

MOVING_CLASSES = {0,1,2,3,5,7,14,15,16,17,18,19}

class YoloNode(Node):
    def __init__(self):
        super().__init__('yolo_node')
        self.declare_parameter('engine_path','/data/calibration/yolov8n_rgb.engine')
        self.declare_parameter('model_path', 'yolov8n.pt')
        self.declare_parameter('conf_thresh', 0.45)
        self.declare_parameter('clean_dir',  '/data/preprocessed/rgb_clean')
        self.declare_parameter('moving_dir', '/data/rejected/rgb_moving')
        self.declare_parameter('infer_width', 640)  # resize before inference

        eng  = Path(self.get_parameter('engine_path').value)
        mdl  = self.get_parameter('model_path').value
        self.conf        = self.get_parameter('conf_thresh').value
        self.clean       = Path(self.get_parameter('clean_dir').value)
        self.moving      = Path(self.get_parameter('moving_dir').value)
        self.infer_width = self.get_parameter('infer_width').value
        self.clean.mkdir(parents=True, exist_ok=True)
        self.moving.mkdir(parents=True, exist_ok=True)

        model_file = str(eng) if eng.exists() else mdl
        self.model  = YOLO(model_file)
        # Run on CPU — avoids OOM when depth_node also loaded
        # At 0.2Hz capture rate CPU inference is fast enough
        self.model.to('cpu')
        self.bridge = CvBridge()
        self.get_logger().info(f'YOLOv8 loaded on CPU: {model_file}')

        self.sub      = self.create_subscription(
            Image, '/camera/rgb/geotagged', self._on_frame, 10)
        self.pub_det  = self.create_publisher(
            Detection2DArray, '/detections/rgb', 10)
        self.pub_clean= self.create_publisher(
            Image, '/camera/rgb/clean', 10)
        self.pub_st   = self.create_publisher(String, '/pipeline/status', 10)
        self.get_logger().info('yolo_node ready')

    def _on_frame(self, msg):
        img      = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        h, w     = img.shape[:2]

        # Resize to infer_width for inference — prevents OOM on large images
        scale    = self.infer_width / w
        small    = cv2.resize(img, (self.infer_width, int(h * scale)))
        results  = self.model(small, conf=self.conf, verbose=False)

        arr        = Detection2DArray()
        arr.header = msg.header
        has_moving = False
        det_names  = []

        for r in results:
            for box in r.boxes:
                cls_id = int(box.cls[0])
                cls_nm = self.model.names[cls_id]
                if cls_id in MOVING_CLASSES:
                    has_moving = True
                det_names.append(cls_nm)

                # Scale coordinates back to original image size
                d = Detection2D()
                d.bbox.center.position.x = float(
                    (box.xyxy[0][0]+box.xyxy[0][2])/2 / scale)
                d.bbox.center.position.y = float(
                    (box.xyxy[0][1]+box.xyxy[0][3])/2 / scale)
                d.bbox.size_x = float(box.xyxy[0][2]-box.xyxy[0][0]) / scale
                d.bbox.size_y = float(box.xyxy[0][3]-box.xyxy[0][1]) / scale
                arr.detections.append(d)

        self.pub_det.publish(arr)

        # Route frames to clean or moving directories
        ts  = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
        src = list(Path('/data/preprocessed/rgb').glob(f'{ts}*.jpg'))
        if src:
            dst = self.clean if not has_moving else self.moving
            shutil.copy2(str(src[0]), str(dst/src[0].name))

        if not has_moving:
            self.pub_clean.publish(msg)
        else:
            self.get_logger().info(
                f'Moving objects detected: {det_names} — frame excluded')

        self.pub_st.publish(String(data=json.dumps({
            'node':       'yolo_node',
            'detections': len(arr.detections),
            'moving':     has_moving,
            'classes':    det_names,
        })))

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(YoloNode())
    rclpy.shutdown()

if __name__ == '__main__': main()
