import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from std_msgs.msg import Float32
from nav_msgs.msg import Odometry
import minimalmodbus
import serial
import math
import time
import tf2_ros

class MotorDriver(Node):
    def __init__(self):
        super().__init__('motor_driver')

        #Wheel velocity
        self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_cb,
            10
        )

        #Torso command
        self.create_subscription(
            Float32,
            '/torso_cmd',
            self.torso_cb,
            10
        )

        #Odometry
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)


        self.left_motor = minimalmodbus.Instrument('/dev/ttyUSB0', 1)
        self.right_motor = minimalmodbus.Instrument('/dev/ttyUSB1', 2)
        self.torso_motor = minimalmodbus.Instrument('/dev/serial0', 3)

            #Parameters
        self.wheel_base = 0.40 # distance between wheels in meters
        self.wheel_radius = 0.0625 
        self.ticks_per_rev = 2048

        self.max_wheel_rpm = 100
        self.max_torso_rpm = 30

        #Odometry State
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.prev_left_ticks = 0
        self.prev_right_ticks = 0
        self.prev_time = time.time()

        self.cmd_timeout = 0.5
        self.last_cmd_time = time.time()
        self.watchdog_timer = self.create_timer(
            0.05, #20Hz
            self.watchdog_check
        )
        self.create_timer(0.02, self.update_odometry)

        self.get_logger().info("Motor driver ready with watchdog)")


    def init_motor(self, port, slave_id):

        instrument = minimalmodbus.Instrument(port, slave_id)

        instrument.serial.baudrate = 9600
        instrument.serial.bytesize = 8
        instrument.serial.parity = serial.PARITY_NONE
        instrument.serial.stopbits = 1
        instrument.serial.timeout = 0.1

        instrument.mode = minimalmodbus.MODE_ASCII
        instrument.clear_buffers_before_each_transaction = True

        return instrument
    
    #Differential drive control

    def cmd_cb(self, msg):

        self.last_cmd_time = time.time()

        v = msg.linear.x
        w = msg.angular.z


        #Differential drive kinematics
        v_left = v - (w * self.wheel_base / 2.0)
        v_right = v + (w * self.wheel_base / 2.0)

        #Convert linear velocity to RPM
        rpm_left = int((v_left / (2 * math.pi * self.wheel_radius)) * 60)
        rpm_right = int((v_right / (2 * math.pi * self.wheel_radius)) * 60)

        rpm_left = max(min(rpm_left, self.max_wheel_rpm), -self.max_wheel_rpm)
        rpm_right = max(min(rpm_right, self.max_wheel_rpm), -self.max_wheel_rpm)

        self.current_left_rpm = rpm_left
        self.current_right_rpm = rpm_right

        self.set_speed(self.left_motor, rpm_left)
        self.set_speed(self.right_motor, rpm_right)


    def torso_cb(self, msg):

        rpm = int(msg.data)
        rpm = max(min(rpm, self.max_torso_rpm), -self.max_torso_rpm)

        self.set_speed(self.torso_motor, rpm)

    def watchdog_check(self):
        
        if time.time() - self.last_cmd_time > self.cmd_timeout:
            self.stop_all_motors()

    def stop_all_motors(self):

        try:
            self.set_speed(self.left_motor, 0)
            self.set_speed(self.right_motor, 0)
            self.set_speed(self.torso_motor, 0)
        except:
            pass

    #Encoder reading
    def read_encoder(self, motor):
        ENCODER_REGISTER = 0x2003 
        try:
            ticks = motor.read_long(ENCODER_REGISTER, functioncode=3, signed=True)
            return ticks
        except:
            return None
        
    #Odometry update
    def update_odometry(self):

        left_ticks = self.read_encoder(self.left_motor)
        right_ticks = self.read_encoder(self.right_motor)

        if left_ticks is None or right_ticks is None:
            return 
        
        current_time = time.time()
        dt = current_time - self.prev_time
        self.prev_time = current_time

        d_left = left_ticks - self.prev_left_ticks
        d_right = right_ticks - self.prev_right_ticks

        self.prev_left_ticks = left_ticks
        self.prev_right_ticks = right_ticks

        dist_left = (2 * math.pi * self.wheel_radius) * (d_left / self.ticks_per_rev)
        dist_right = (2 * math.pi * self.wheel_radius) * (d_right / self.ticks_per_rev)

        d_center = (dist_left + dist_right) / 2.0
        d_theta = (dist_right - dist_left) / self.wheel_base

        self.x += d_center * math.cos(self.theta)
        self.y += d_center * math.sin(self.theta)
        self.theta += d_theta

        self.publish_odometry(dt, d_center, d_theta)


    #Publish Odom + TF
    def publish_odometry(self, dt, linear, angular):
        odom = Odometry()
        now = self.get_clock().now().to_msg()

        odom.header.stamp = now
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y

        odom.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.theta / 2.0)

        odom.twist.twist.linear.x = linear / dt if dt > 0 else 0.0
        odom.twist.twist.angular.z = angular / dt if dt > 0 else 0.0

        self.odom_pub.publish(odom)

        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation = odom.pose.pose.orientation

        self.tf_broadcaster.sendTransform(t)


    def set_speed(self, motor, rpm):

        SPEED_REGISTER = 0x2000

        try:
            motor.write_register(SPEED_REGISTER, rpm, function=6, signed=True)
        except Exception as e:
            self.get_logger().error(f"Modbus error: {e}")


def main(args=None):
    rclpy.init()
    node = MotorDriver()
    rclpy.spin(node)
    rclpy.destroy_node()
    rclpy.shutdown()



if __name__ == '__main__':
    main() 