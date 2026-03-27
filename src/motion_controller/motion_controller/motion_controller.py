import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

class MotionController(Node):
    def __init__(self):
        super().__init__('motion_controller')


        self.target = Twist()
        self.current = Twist()
        self.emergency = False

        self.max_speed = 0.6
        self.accel_limit = 0.05

        self.create_subscription(
            Twist,
            '/cmd_vel_raw',
            self.cmd_cb,
            10
        )

        self.create_subscription(
            Bool,
            '/safety/emergency_stop',
            self.safety_cb,
            10
        )

        self.pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.timer = self.create_timer(0.05, self.update)
        self.get_logger().info("Motion controller started")

    
    def cmd_cb(self, msg):
        self.target = msg

    def safety_cb(self, msg):
        self.emergency = msg.data

    def update(self):
        if self.emergency:   #persistent memory (last value)
            self.current = Twist()   #creates a zero velocity command
            self.pub.publish(self.current)
            return
        

        diff = self.target.linear.x - self.current.linear.x
        diff = max(min(diff, self.accel_limit), -self.accel_limit)

        self.current.linear.x += diff
        self.current.linear.x = max(
            min(self.current.linear.x, self.max_speed),
            -self.max_speed
        )

        self.pub.publish(self.current)


def main(args=None):
    rclpy.init(args=args)
    node = MotionController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main() 

