import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32
from geometry_msgs.msg import TransformStamped
import math
import tf2_ros

class OdometryNode(Node):
    def __init__(self):
        super().__init__('odometry_node')

        #Robot Parameters
        self.wheel_radius = 0.05
        self.wheel_base = 0.40
        self.ticks_per_rev = 1000

        #Robot Pose
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        #Encoder state
        self.left_ticks = 0
        self.right_ticks = 0
        self.prev_left_ticks = 0
        self.prev_right_ticks = 0

        self.create_subscription(Int32, '/left_wheel_ticks', self.left_cb, 10)
        self.create_subscription(Int32, '/right_wheel_ticks', self.right_cb, 10)

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        self.timer = self.create_timer(0.05, self.update_odometry)
        self.last_time = self.get_clock().now()
        
        self.get_logger().info("Odometry node started")

    
    def left_cb(self, msg):
        self.left_ticks=msg.data

    def right_cb(self, msg):
        self.right_ticks=msg.data

    def update_odometry(self):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds * 1e-9
        self.last_time = current_time

        #Tick Difference
        d_left = self.left_ticks - self.prev_left_ticks
        d_right = self.right_ticks - self.prev_right_ticks

        self.prev_left_ticks = self.left_ticks
        self.prev_right_ticks = self.right_ticks

        #Convert ticks to distance
        dist_left = (2 * math.pi * self.wheel_radius) * (d_left / self.ticks_per_rev)
        dist_right = (2 * math.pi * self.wheel_radius) * (d_right / self.ticks_per_rev)

        #Robot Movement
        d_center = (dist_left + dist_right) / 2.0
        d_theta = (dist_right - dist_left) / self.wheel_base

        #Pose Update
        self.x += d_center * math.cos(self.theta)
        self.y += d_center * math.sin(self.theta)
        self.theta += d_theta

        # Quaternion
        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        # Odometry message
        odom = Odometry()

        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_footprint"

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        # Velocity
        if dt > 0:
            odom.twist.twist.linear.x = d_center / dt
            odom.twist.twist.angular.z = d_theta / dt

        self.odom_pub.publish(odom)

        # TF transform
        t = TransformStamped()

        t.header.stamp = current_time.to_msg()
        t.header.frame_id = "odom"
        t.child_frame_id = "base_footprint"

        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0

        t.transform.rotation.z = qz
        t.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(t)


def main(args=None):

    rclpy.init(args=args)

    node = OdometryNode()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()




