import rclpy
from rclpy.node import Node

from std_msgs.msg import Float32, Bool
from geometry_msgs.msg import Twist

class DecisionNode(Node):
    def __init__(self):
        super().__init__('decision_node')

        # Latest Sensor Values
        self.camera_detected = False
        self.lidar_distance = None
        self.emergency = False

        
        # Subscriptions
        self.create_subscription(
            Bool,
            '/camera/object_detected',
            self.camera_cb,
            10
        )

        self.create_subscription(
            Float32,
            '/lidar/front_distance',
            self.lidar_cb,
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
            '/cmd_vel_raw',
            10
        )

        # Decision Loop (10 Hz)
        self.timer = self.create_timer(0.1, self.decide)
        self.get_logger().info("Decision node started")


    # Callbacks
    def camera_cb(self, msg):
        self.camera_detected = msg.data

    def lidar_cb(self, msg):
        self.lidar_distance = msg.data

    def safety_cb(self, msg):
        self.emergency = msg.data


    # Decision logic

    def decide(self):
        cmd = Twist()

        # Emergency Stop
        if self.emergency:
            self.pub.publish(cmd)
            return
        
        # Lidar-based detection
        if self.lidar_distance is not None:
            if self.lidar_distance < 0.5:
                cmd.linear.x = 0.0
                self.get_logger().warn(
                    f"STOP (LIDAR {self.lidar_distance:.2f} m)"
                )

            elif self.lidar_distance < 1.5:
                cmd.linear.x = 0.1
                self.get_logger().info(
                    f"SLOW (LIDAR {self.lidar_distance:.2f} m)"
                )
            else:
                cmd.linear.x = 0.03
                self.get_logger().info("MOVE NORMAL (LIDAR clear)")
        
        #Camera-only case
        elif self.camera_detected:
            cmd.linear.x = 0.1
            self.get_logger().info(
                "CAMERA detected object - cautious slow"
            )
        
        else:cmd.linear.x = 0.3
        self.get_logger().info("CLEAR PATH")
        
        self.pub.publish(cmd)



def main(args=None):
    rclpy.init(args=args)
    node = DecisionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()