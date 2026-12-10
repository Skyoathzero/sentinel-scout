#!/usr/bin/env python3

import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import serial


class SerialBridge(Node):
    def __init__(self):
        super().__init__("wemos_serial_bridge")
        self.declare_parameter("port", "/dev/ttyS7")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("command_topic", "/wemos/command")
        self.declare_parameter("reply_topic", "/wemos/reply")
        self.declare_parameter("log_lines", True)
        self.declare_parameter("hold_in_reset_until_listened_to", False)
        port_name = self.get_parameter("port").value
        baudrate = self.get_parameter("baudrate").value
        self.log_lines = self.get_parameter("log_lines").value

        self.holding_board_in_reset = self.get_parameter("hold_in_reset_until_listened_to").value
        self.port = serial.Serial(baudrate=baudrate, timeout=0, write_timeout=0.2, exclusive=True)
        self.port.port = port_name
        if self.holding_board_in_reset:
            self.port.dtr = False
            self.port.rts = True
        self.port.open()
        self.pending = bytearray()
        self.replies = self.create_publisher(String, self.get_parameter("reply_topic").value, 50)
        self.commands = self.create_subscription(
            String, self.get_parameter("command_topic").value, self.send_command, 50
        )
        self.reader = self.create_timer(0.005, self.read_replies)
        self.get_logger().info(f"Listening on {port_name} at {baudrate} baud")

    def send_command(self, message):
        command = message.data
        valid_line = (
            1 <= len(command) <= 32
            and command.isascii()
            and command.isprintable()
        )
        if not valid_line:
            self.get_logger().warning("Use 1–32 printable ASCII characters without newlines")
            return

        self.port.write(command.encode("ascii") + b"\n")
        if self.log_lines:
            self.get_logger().info(f"TX: {command}")

    def release_board_once_someone_listens(self):
        if not self.holding_board_in_reset or self.replies.get_subscription_count() == 0:
            return
        self.port.reset_input_buffer()
        self.pending.clear()
        self.port.rts = False
        self.holding_board_in_reset = False
        self.get_logger().info("Released the board from reset; it boots now")

    def read_replies(self):
        self.release_board_once_someone_listens()
        self.pending.extend(self.port.read(256))
        while b"\n" in self.pending:
            line, _, remainder = self.pending.partition(b"\n")
            self.pending = bytearray(remainder)
            if len(line) > 128:
                raise serial.SerialException("Reply exceeded the 128-byte limit")
            try:
                text = line.rstrip(b"\r").decode("ascii")
            except UnicodeDecodeError:
                self.get_logger().warning("Discarded a non-ASCII serial line")
                continue
            if text:
                self.replies.publish(String(data=text))
                if self.log_lines:
                    self.get_logger().info(f"RX: {text}")

        if len(self.pending) > 128:
            raise serial.SerialException("No newline within the 128-byte limit")


def main():
    rclpy.init()
    node = None
    try:
        node = SerialBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except (serial.SerialException, OSError) as error:
        print(f"Serial bridge stopped: {error}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.port.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
