import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32
import math


class DiffDrive(Node):

    def __init__(self):
        super().__init__('diff_drive')

        self.wheel_base = 0.40
        self.wheel_radius = 0.0625

        self.left_pub = self.create_publisher(Float32,'/left_wheel_rpm',10)
        self.right_pub = self.create_publisher(Float32,'/right_wheel_rpm',10)

        self.create_subscription(Twist,'/cmd_vel',self.cmd_cb,10)

    def cmd_cb(self,msg):

        v = msg.linear.x
        w = msg.angular.z

        v_left = v - (w*self.wheel_base/2)
        v_right = v + (w*self.wheel_base/2)

        rpm_left = (v_left/(2*math.pi*self.wheel_radius))*60
        rpm_right = (v_right/(2*math.pi*self.wheel_radius))*60

        l = Float32()
        r = Float32()

        l.data = rpm_left
        r.data = rpm_right

        self.left_pub.publish(l)
        self.right_pub.publish(r)


def main():
    rclpy.init()
    node = DiffDrive()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()