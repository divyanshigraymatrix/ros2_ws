import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, TransformStamped
from std_msgs.msg import Float32
from nav_msgs.msg import Odometry

import serial
import math
import time
import tf2_ros


class RMCSMotor:

    def __init__(self, port, slave_id):

        self.slave_id = slave_id

        self.ser = serial.Serial(
            port,
            9600,
            bytesize=8,
            parity='E',
            stopbits=1,
            timeout=0.1
        )


    def send(self, frame):
        self.ser.write(frame.encode())


    def calc_lrc(self, data_bytes):
        lrc = ((-sum(data_bytes)) & 0xFF)
        return lrc


    def build_cmd(self, register, value):

        slave = f"{self.slave_id:02X}"
        func = "06"

        reg = f"{register:04X}"
        val = f"{value & 0xFFFF:04X}"

        payload = bytes.fromhex(slave + func + reg + val)

        lrc = self.calc_lrc(payload)

        frame = f":{slave}{func}{reg}{val}{lrc:02X}\r\n"

        return frame


    def set_speed(self, rpm):

        frame = self.build_cmd(14, rpm)
        self.send(frame)


    def control(self, value):

        frame = self.build_cmd(2, value)
        self.send(frame)


    def stop(self):
        self.control(256)



class MotorDriver(Node):

    def __init__(self):

        super().__init__('motor_driver')


        # Serial motors
        self.left_motor = RMCSMotor('/dev/ttyUSB0', 1)
        self.right_motor = RMCSMotor('/dev/ttyUSB1', 2)
        self.torso_motor = RMCSMotor('/dev/serial0', 3)


        # Robot parameters
        self.wheel_base = 0.40
        self.wheel_radius = 0.0625
        self.max_wheel_rpm = 100
        self.max_torso_rpm = 30


        # Odometry state
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0


        self.prev_time = time.time()


        # ROS interfaces
        self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_cb,
            10
        )

        self.create_subscription(
            Float32,
            '/torso_cmd',
            self.torso_cb,
            10
        )

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)


        # Watchdog
        self.cmd_timeout = 0.5
        self.last_cmd_time = time.time()

        self.create_timer(0.05, self.watchdog_check)


        self.get_logger().info("Motor driver ready")


    def cmd_cb(self, msg):

        self.last_cmd_time = time.time()

        v = msg.linear.x
        w = msg.angular.z


        # Differential drive
        v_left = v - (w * self.wheel_base / 2.0)
        v_right = v + (w * self.wheel_base / 2.0)


        # Convert to RPM
        rpm_left = int((v_left / (2 * math.pi * self.wheel_radius)) * 60)
        rpm_right = int((v_right / (2 * math.pi * self.wheel_radius)) * 60)


        rpm_left = max(min(rpm_left, self.max_wheel_rpm), -self.max_wheel_rpm)
        rpm_right = max(min(rpm_right, self.max_wheel_rpm), -self.max_wheel_rpm)


        self.drive_motor(self.left_motor, rpm_left)
        self.drive_motor(self.right_motor, rpm_right)


    def torso_cb(self, msg):

        rpm = int(msg.data)

        rpm = max(min(rpm, self.max_torso_rpm), -self.max_torso_rpm)

        self.drive_motor(self.torso_motor, rpm)


    def drive_motor(self, motor, rpm):

        motor.set_speed(abs(rpm))

        if rpm > 0:
            motor.control(257)

        elif rpm < 0:
            motor.control(265)

        else:
            motor.stop()


    def watchdog_check(self):

        if time.time() - self.last_cmd_time > self.cmd_timeout:
            self.stop_all()


    def stop_all(self):

        self.left_motor.stop()
        self.right_motor.stop()
        self.torso_motor.stop()


    def publish_odometry(self, linear, angular):

        now = self.get_clock().now().to_msg()

        dt = time.time() - self.prev_time
        self.prev_time = time.time()

        self.theta += angular * dt

        self.x += linear * math.cos(self.theta) * dt
        self.y += linear * math.sin(self.theta) * dt


        odom = Odometry()

        odom.header.stamp = now
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y

        odom.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.theta / 2.0)

        self.odom_pub.publish(odom)


        t = TransformStamped()

        t.header.stamp = now
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"

        t.transform.translation.x = self.x
        t.transform.translation.y = self.y

        t.transform.rotation = odom.pose.pose.orientation

        self.tf_broadcaster.sendTransform(t)



def main(args=None):

    rclpy.init(args=args)

    node = MotorDriver()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()



if __name__ == '__main__':
    main()