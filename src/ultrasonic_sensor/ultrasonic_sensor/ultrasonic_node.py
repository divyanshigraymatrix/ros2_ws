import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
import lgpio
import time
import statistics

class UltrasonicNode(Node):
    def __init__(self):
        super().__init__('ultrasonic_node')

        self.h = lgpio.gpiochip_open(4)  # Pi 5 + Ubuntu

        self.sensors = [
            {"name": "front", "trig": 23, "echo": 24, "buffer": []},
            {"name": "left", "trig": 17, "echo": 27, "buffer": []},
            {"name": "right", "trig": 22, "echo": 10, "buffer": []},
            {"name": "back", "trig": 9, "echo":11, "buffer":[]}
        ]

        #Setup gpio
        for s in self.sensors:
            lgpio.gpio_claim_output(self.h, s["trig"])
            lgpio.gpio_claim_input(self.h, s["echo"])
            lgpio.gpio_write(self.h, s["trig"], 0)


        self.publishers = {}
        for s in self.sensors:
            topic = f'/ultrasonic/{s["name"]}'
            self.publishers[s["name"]] = self.create_publisher(Range, topic, 10)


        self.timer = self.create_timer(0.05, self.run_cycle)  # 20 Hz

        self.get_logger().info("4 Ultrasonic sensors node started")

        self.current_sensor = 0

    def run_cycle(self):
        sensor = self.sensors[self.current_sensor]
        distance = self.get_distance(sensor)

        if distance is not None:
            sensor["buffer"].append(distance)
            if len(sensor["buffer"]) > 5:
                sensor["buffer"].pop(0)

        filtered = statistics.median(sensor["buffer"]) if sensor["buffer"] else 0.0

        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f'ultrasonic_{sensor["name"]}'
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = 0.5
        msg.min_range = 0.02
        msg.max_range = 4.0
        msg.range = filtered

        self.publishers[sensor["name"]].publish(msg)

        #Move to next sensor
        self.current_sensor = (self.current_sensor + 1) % len(self.sensors)

    def get_distance(self, sensor):
        trig = sensor["trig"]
        echo = sensor["echo"]

        # trigger pulse
        lgpio.gpio_write(self.h, self.trig, 1)
        time.sleep(0.00001)
        lgpio.gpio_write(self.h, self.trig, 0)

        start = time.time()
        timeout = time.time() + 0.02  # 20ms

        # wait for echo HIGH
        while lgpio.gpio_read(self.h, self.echo) == 0:
            start = time.time()
            if start > timeout:
                self.get_logger().warn(f"{sensor['name']} Echo start timeout")
                return None

        end = time.time()
        timeout = end + 0.02  # another 20ms for pulse end

        # wait for echo LOW
        while lgpio.gpio_read(self.h, self.echo) == 1:
            end = time.time()
            if end > timeout:
                self.get_logger().warn(f"{sensor['name']}Echo end timeout")
                return None

        pulse_duration = end - start
        distance_cm = pulse_duration * 17150  # cm
        if 2 <= distance_cm <= 400:
            return distance_cm
        else:
            return None

    def destroy_node(self):
        lgpio.gpiochip_close(self.h)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = UltrasonicNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()