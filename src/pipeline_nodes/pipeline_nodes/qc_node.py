#!/usr/bin/env python3
import rclpy, cv2, json
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from pathlib import Path
 
class QCNode(Node):
    def __init__(self):
        super().__init__('qc_node')
        self.declare_parameter('blur_thresh',   80.0)
        self.declare_parameter('dark_thresh',   30.0)
        self.declare_parameter('bright_thresh', 220.0)
        self.blur_t  = self.get_parameter('blur_thresh').value
        self.dark_t  = self.get_parameter('dark_thresh').value
        self.bright_t= self.get_parameter('bright_thresh').value
        self.bridge  = CvBridge()
        self.passed  = 0
        self.failed  = 0
        self.rej_dir = Path('/data/rejected/rgb')
 
        self.sub = self.create_subscription(Image,'/camera/rgb/raw',self._on_frame,10)
        self.pub = self.create_publisher(Image,  '/camera/rgb/filtered',10)
        self.pub_status = self.create_publisher(String,'/pipeline/status',10)
        self.get_logger().info('qc_node ready')
 
    def _on_frame(self, msg):
        img  = self.bridge.imgmsg_to_cv2(msg,'bgr8')
        grey = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        blur = cv2.Laplacian(grey,cv2.CV_64F).var()
        mean = float(grey.mean())
        ok   = blur>=self.blur_t and mean>=self.dark_t and mean<=self.bright_t
        if ok:
            self.passed += 1
            self.pub.publish(msg)
        else:
            self.failed += 1
            reason = 'blur' if blur<self.blur_t else ('dark' if mean<self.dark_t else 'bright')
            self.get_logger().info(f'Frame rejected: {reason} (blur={blur:.0f}, mean={mean:.0f})')
        total = self.passed + self.failed
        self.pub_status.publish(String(data=json.dumps({
            'node':'qc_node','passed':self.passed,'failed':self.failed,
            'pass_rate_pct':round(self.passed/max(total,1)*100,1),
            'last_blur':round(blur,1),'last_mean':round(mean,1)})))
 
def main(args=None):
    rclpy.init(args=args); n=QCNode()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: n.destroy_node(); rclpy.shutdown()
 
if __name__=='__main__': main()
