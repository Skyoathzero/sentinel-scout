#!/usr/bin/env python3
import collections
import fcntl
import json
import os
import struct
import sys
import termios
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray, String
from std_srvs.srv import Trigger

from sentinel_sim.mirror_core import LINE_STOP, MirrorCore

TICK_PERIOD_SECONDS = 0.005
STATE_PERIOD_SECONDS = 0.1
RESET_PULSE_SECONDS = 0.15
STOP_FLUSH_SECONDS = 0.1
LONGEST_REPLY_BYTES = 128
SERIAL_LINES_KEPT = 16
SENT = 'tx'
RECEIVED = 'rx'
READ_CHUNK_BYTES = 4096


def monotonic_ms():
    return int(time.monotonic() * 1000)


class ControllerPort:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        attributes = termios.tcgetattr(self.fd)
        attributes[0] = attributes[1] = attributes[3] = 0
        attributes[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attributes[4] = attributes[5] = termios.B115200
        attributes[6][termios.VMIN] = 0
        attributes[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attributes)
        self.pending = b''

    def set_control_lines(self, dtr, rts):
        for bit, asserted in ((termios.TIOCM_DTR, dtr), (termios.TIOCM_RTS, rts)):
            fcntl.ioctl(self.fd, termios.TIOCMBIS if asserted else termios.TIOCMBIC, struct.pack('I', bit))

    def restart_controller(self):
        self.set_control_lines(dtr=False, rts=True)
        time.sleep(RESET_PULSE_SECONDS)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.set_control_lines(dtr=False, rts=False)

    def write_line(self, line):
        os.write(self.fd, (line + '\n').encode('ascii'))

    def read_lines(self):
        try:
            self.pending += os.read(self.fd, READ_CHUNK_BYTES)
        except BlockingIOError:
            pass
        lines = []
        while b'\n' in self.pending:
            raw, self.pending = self.pending.split(b'\n', 1)
            text = raw.decode('ascii', 'replace').strip()
            if text:
                lines.append(text)
        if len(self.pending) > LONGEST_REPLY_BYTES:
            self.pending = b''
        return lines

    def close(self):
        os.close(self.fd)


class MotorMirror(Node):
    def __init__(self):
        super().__init__('sentinel_motor_mirror')
        self.declare_parameter('port', '')
        self.declare_parameter('standstill_duty', 23)
        self.declare_parameter('duty_per_mm_s', 1.08)
        self.declare_parameter('max_duty', 512)
        self.declare_parameter('speed_gain', 2.0)
        self.declare_parameter('min_speed_mm_s', 8.0)
        self.declare_parameter('wheel_circumference_mm', 204.2)
        self.declare_parameter('counts_per_turn', 937)
        self.declare_parameter('encoder_forward_sign', [-1, 1, -1, 1])
        value = lambda name: self.get_parameter(name).value
        assert value('port'), 'the mirror needs the ESP32 serial port (by path)'
        self.core = MirrorCore(
            value('standstill_duty'), value('duty_per_mm_s'), value('max_duty'), value('min_speed_mm_s'),
            value('wheel_circumference_mm') / float(value('counts_per_turn')),
            list(value('encoder_forward_sign')), value('speed_gain'), monotonic_ms())
        self.port = ControllerPort(value('port'))
        self.port.restart_controller()
        self.state_publisher = self.create_publisher(String, '/mirror/state', 10)
        self.create_subscription(Float32MultiArray, '/sim/wheel_speeds_mm_s', self.on_wheel_speeds, 10)
        self.create_subscription(Float32, '/mirror/speed_gain', lambda message: self.core.set_speed_gain(message.data), 10)
        self.create_service(Trigger, '/mirror/arm', self.on_arm)
        self.create_service(Trigger, '/mirror/stop', self.on_stop)
        self.create_timer(TICK_PERIOD_SECONDS, self.tick)
        self.create_timer(STATE_PERIOD_SECONDS, self.publish_state)
        self.reported_fault = None
        self.serial_lines = collections.deque(maxlen=SERIAL_LINES_KEPT)
        self.serial_line_count = 0
        self.get_logger().warning(
            'Motor mirror on %s: open-loop duty, ceiling %d of 1023. Disarmed until /mirror/arm is called.'
            % (value('port'), value('max_duty')))

    def on_wheel_speeds(self, message):
        if len(message.data) == 2:
            self.core.set_wheel_speeds(message.data[0], message.data[1], monotonic_ms())

    def on_arm(self, request, response):
        response.success, response.message = self.core.request_arm()
        self.get_logger().warning('Arm requested: %s' % response.message)
        return response

    def on_stop(self, request, response):
        self.core.request_stop()
        response.success, response.message = True, 'stop sent'
        self.get_logger().warning('Stop requested')
        return response

    def tick(self):
        now_ms = monotonic_ms()
        for text in self.port.read_lines():
            self.core.on_line(text, now_ms)
            self.remember(RECEIVED, text)
        line = self.core.next_line(now_ms)
        if line is not None:
            self.port.write_line(line)
            self.core.line_sent(now_ms)
            self.remember(SENT, line)
        if self.core.fault != self.reported_fault:
            self.reported_fault = self.core.fault
            if self.reported_fault:
                self.get_logger().error('Mirror fault: %s' % self.reported_fault)

    def remember(self, direction, text):
        self.serial_line_count += 1
        self.serial_lines.append([self.serial_line_count, direction, text[:LONGEST_REPLY_BYTES]])

    def publish_state(self):
        state = self.core.snapshot(monotonic_ms())
        state['serial'] = list(self.serial_lines)
        self.state_publisher.publish(String(data=json.dumps(state)))

    def stop_motors_and_close(self):
        try:
            self.port.write_line(LINE_STOP)
            time.sleep(STOP_FLUSH_SECONDS)
            self.port.write_line(LINE_STOP)
            time.sleep(STOP_FLUSH_SECONDS)
        except OSError:
            pass
        self.port.close()


def main():
    rclpy.init()
    node = None
    try:
        node = MotorMirror()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (AssertionError, ValueError, OSError) as error:
        print('Motor mirror stopped: %s' % error, file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.stop_motors_and_close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
