import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32

class LidarNode(Node):
    def __init__(self):
        super().__init__('lidar_node')
        self.sub = self.create_subscription(LaserScan, '/scan', self.callback, 10)
        self.pub = self.create_publisher(Float32, 'lidar/front_distance', 10)


    def callback(self, scan):
        center_index = len(scan.ranges) // 2
        distance = scan.ranges[center_index]

        msg = Float32()
        msg.data = distance
        self.pub.publish(msg)

        self.get_logger().info(f"Lidar front distance: {distance:.2f} m")


def main():
    rclpy.init()
    node = LidarNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()