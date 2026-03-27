import rclpy
from rclpy.node import Node
from robot_messages.msg import ServoCommand
import time 
import board
import busio
from adafruit_pca9685 import PCA9685

class ServoDriver(Node):

    def __init__(self):
        super().__init__('servo_driver')

        #Initialize I2C
        i2c = busio.I2C(board.SCL, board.SDA)

        # We have 2 pca boards
        self.boards = {
            0: PCA9685(i2c, address=0x40),
            1: PCA9685(i2c, address=0x41)
        }

        for b in self.board.values():
            b.frequency = 50

        #Servo configuration
        self.servo_map = {
            "head_yaw": {
                "board": 0,
                "channel": 0,
                "type": "positional",
                "min_pwm": 500,
                "max_pwm": 2500
            },

            "right_elbow":{
                "board": 1,
                "channel": 0,
                "type": "positional",
                "min_pwm": 500,
                "max_pwm": 2500
            }
        }


        #Subscriber
        self.create_subscription(ServoCommand, '/servo_commands', self.callback, 10)

        self.get_logger().info("Servo driver ready")

    def set_pwm(self, board_id, channel, pulse_us):
        board = self.boards[board_id]
        duty = int(pulse_us / 20000 * 65535)
        board.channels[channel].duty_cycle = duty

    def angle_to_pwm(self, angle, config):
        min_pwm = config["min_pwm"]
        max_pwm = config["max_pwm"]

        angle = max(min(angle, 180), 0)
        return min_pwm + (angle / 180.0) * (max_pwm - min_pwm)
    
    def move_servo(self, name, value):
        if name not in self.servo_map:
            self.get_logger().warn(f"Unknown servo: {name}")
            return
            
        config = self.servo_map[name]

        if config["type"] == "positional":
            pwm = self.angle_to_pwm(value, config)

        elif config["type"] == "continuous":
            neutral = config["neutral"]
            rng = config["range"]
            pwm = neutral + value * rng 

        else:
            return
            
        self.set_pwm(config["board"], config["channel"], pwm)

    def execute_gesture(self, name):
        if name == "wave":
            for _ in range(3):
                self.move_servo("right_elbow", 30)
                time.sleep(0.3)
                self.move_servo("right_elbow", 70)
                time.sleep(0.3)

        elif name == "nod":
            self.move_servo("head_yaw", 80)
            time.sleep(0.3)
            self.move_servo("head_yaw", 100)

    
    def callback(self, msg):
        if msg.command_type == "position":
            if len(msg.names) != len(msg.positions):
                self.get_logger().error("Names and position mismatch")
                return
            
            for name, pos in zip(msg.names, msg.positions):
                self.move_servo(name, pos)

        elif msg.command_type == "gesture":
            if msg.names:
                self.execute_gesture(msg.names[0])



def main():
    rclpy.init()
    node = ServoDriver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
    



            

