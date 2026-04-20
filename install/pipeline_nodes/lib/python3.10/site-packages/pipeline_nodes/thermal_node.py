#!/usr/bin/env python3
import rclpy, cv2, numpy as np
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from pathlib import Path
 
class ThermalNode(Node):
    def __init__(self):
        super().__init__('thermal_node')
        for name,default in [('planck_r1',17497.771),('planck_r2',0.012545258),
            ('planck_b',1428.0),('planck_f',1.0),('planck_o',-7340.0),
            ('ffc_path','/data/calibration/flir_ffc.tiff')]:
            self.declare_parameter(name, default)
        self.R1=self.get_parameter('planck_r1').value
        self.R2=self.get_parameter('planck_r2').value
        self.B =self.get_parameter('planck_b').value
        self.F =self.get_parameter('planck_f').value
        self.O =self.get_parameter('planck_o').value
        ffc_p  = Path(self.get_parameter('ffc_path').value)
        self.ffc = cv2.imread(str(ffc_p),cv2.IMREAD_ANYDEPTH).astype(np.float32) if ffc_p.exists() else None
        self.bridge = CvBridge()
        self.sub   = self.create_subscription(Image,'/thermal/raw',    self._on_frame,10)
        self.pub_c = self.create_publisher(   Image,'/thermal/celsius', 10)
        self.pub_d = self.create_publisher(   Image,'/thermal/display', 10)
        self.get_logger().info(f'thermal_node ready — FFC: {"loaded" if self.ffc is not None else "not found"}')
 
    def _on_frame(self, msg):
        raw = self.bridge.imgmsg_to_cv2(msg,'16UC1').astype(np.float32)
        if self.ffc is not None:
            raw = np.clip(raw - self.ffc + self.ffc.mean(), 1, 65535)
        denom  = np.clip(self.R2*(raw+self.O), 1e-10, None)
        temp_c = self.B / np.log(self.R1/denom + self.F) - 273.15
        mc = self.bridge.cv2_to_imgmsg(temp_c.astype(np.float32),'32FC1')
        mc.header = msg.header
        self.pub_c.publish(mc)
        t_min,t_max = temp_c.min(),temp_c.max()
        norm    = ((temp_c-t_min)/max(t_max-t_min,0.1)*255).astype(np.uint8)
        display = cv2.applyColorMap(norm, cv2.COLORMAP_INFERNO)
        md = self.bridge.cv2_to_imgmsg(display,'bgr8')
        md.header = msg.header
        self.pub_d.publish(md)
        self.get_logger().debug(f'Temp range: {t_min:.1f}-{t_max:.1f}C')
 
def main(args=None):
    rclpy.init(args=args); n=ThermalNode()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: n.destroy_node(); rclpy.shutdown()
 
if __name__=='__main__': main()
