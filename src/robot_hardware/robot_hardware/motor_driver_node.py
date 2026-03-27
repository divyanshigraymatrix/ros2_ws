import rclpy
from rclpy.node import Node
import serial
from std_msgs.msg import Float32
import time

class MotorDriver(Node):

    def __init__(self):
        super().__init__('motor_driver')

        self.left_serial = serial.Serial('/dev/ttyUSB0', 9600, bytesize=8, parity='E', stopbits=1, timeout=0.1)
        self.right_serial = serial.Serial('/dev/ttyUSB1', 9600, bytesize=8, parity='E', stopbits=1, timeout=0.1)

        self.create_subscription(Float32, '/left_wheel_rpm', self.left_cb, 10)
        self.create_subscription(Float32, '/right_wheel_rpm', self.right_cb, 10)

        self.last_cmd_time = time.time()

        self.left_enabled = False
        self.right_enabled = False

        self.watchdog = self.create_timer(0.1, self.watchdog_check)

    def calc_lcr(self, data):

        total = 0
        for i in range(0, len(data), 2):
            total += int(data[i:i+2], 16)

        lrc = ((total ^ 0xFF) + 1) & 0xFF
        return lrc 

    def send_speed(self, ser, rpm):
        hex_speed = format(rpm,'04X')
        cmd = f"0706000E{hex_speed}"
        cmd += "00\r\n"

        ser.write(cmd.encode())

    def enable_motor(self, ser):
        ser.write(":070600020100F0\r\n".encode())

    def left_cb(self, msg):
        self.last_cmd_time = time.time()
        self.enable_motor(self.left_serial)
        self.send_speed(self.left_serial, int(msg.data))

    def right_cb(self, msg):
        self.last_cmd_time = time.time()
        self.enable_motor(self.right_serial)
        self.send_speed(self.right_serial, int(msg.data))

    def watchdog_check(self):
        if time.time() - self.last_cmd_time > 0.5:
            self.stop_motor(self.left_serial)
            self.stop_motor(self.right_serial)


def main():
    rclpy.init()
    node = MotorDriver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()