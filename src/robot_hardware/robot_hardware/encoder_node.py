import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
import serial


class EncoderNode(Node):
    def __init__(self):
        super().__init__('encoder_node')

        self.left_pub = self.create_publisher(Int32, '/left_wheel_ticks', 10)
        self.right_pub = self.create_publisher(Int32, '/right_wheel_ticks', 10)

        self.serial = serial.Serial('/dev/ttyUSB0', 9600)

        self.timer = self.create_timer(0.05, self.read_encoders)

    def read_encoders(self):
        line = self.serial.readline().decode().strip()

        try:
            left, right = line.split(',')

            l_msg = Int32
            r_msg = Int32

            l_msg.data = int(left)
            r_msg.data = int(right)

            self.left_pub.publish(l_msg)
            self.right_pub.publish(r_msg)

        except:
            pass

def main():
    rclpy.init()
    node = EncoderNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
    