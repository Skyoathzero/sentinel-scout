import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class ServoCommander(Node):
    def __init__(self):
        super().__init__("servo_commander")

        self.declare_parameter("angle", 90)

        self.command_publisher = self.create_publisher(
            String,
            "/wemos/command",
            10,
        )

        self.timer = self.create_timer(1.0, self.send_servo)

    def send_servo(self):
        angle = self.get_parameter("angle").value

        if not 60 <= angle <= 120:
            self.get_logger().warning("Angle must be between 60 and 120")
            return

        command = String(data=f"SERVO {angle}")
        self.command_publisher.publish(command)
        self.get_logger().info(f"Published: {command.data}")


def main():
    rclpy.init()
    node = ServoCommander()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
