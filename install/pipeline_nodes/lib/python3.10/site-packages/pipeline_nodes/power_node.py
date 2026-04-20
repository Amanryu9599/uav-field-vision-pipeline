#!/usr/bin/env python3
import rclpy, subprocess
from rclpy.node import Node
from std_msgs.msg import String

MODES = {0:'15W', 1:'7W', 2:'25W', 3:'MAXN_SUPER'}

class PowerNode(Node):
    def __init__(self):
        super().__init__('power_node')
        self.declare_parameter('mode_id', 0)
        mode = self.get_parameter('mode_id').value
        self._set_mode(mode)
        self.pub = self.create_publisher(String, '/power/mode', 10)
        self.create_timer(5.0, self._publish_mode)
        self.get_logger().info(
            f'power_node ready — mode: {MODES.get(mode,mode)}')

    def _set_mode(self, mode_id):
        try:
            subprocess.run(['sudo','nvpmodel','-m',str(mode_id)],check=True)
            subprocess.run(['sudo','jetson_clocks'], check=True)
            self.current_mode = MODES.get(mode_id, str(mode_id))
        except Exception as e:
            self.get_logger().warn(f'nvpmodel failed: {e}')
            self.current_mode = 'unknown'

    def _publish_mode(self):
        self.pub.publish(String(data=self.current_mode))

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(PowerNode())
    rclpy.shutdown()

if __name__ == '__main__': main()
