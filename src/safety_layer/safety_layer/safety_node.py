import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool

class SafetyNode(Node):
    def __init__(self):
        super().__init__('safety_node')

        self.threshold = 0.30
        self.emergency = False


        self.sub = self.create_subscription(
            Float32,
            '/ultrasonic/front_distance',
            self.ultrasonic_cb,
            10
        )

        self.pub = self.create_publisher(
            Bool,
            '/safety/emergency_stop',
            10
        )

        self.get_logger().info("Safety node started")


    def ultrasonic_cb(self, msg):
        new_state = msg.data < self.threshold
        out = Bool()
        out.data = self.emergency
        self.pub.publish(out)

        if self.emergency:
            self.get_logger().warn("EMERGENCY STOP TRIGGERED")
        else:
            self.get_logger().info("Emergency cleared")



def main(args=None):
    rclpy.init(args=args)
    node = SafetyNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()