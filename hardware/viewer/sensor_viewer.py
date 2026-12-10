#!/usr/bin/env python3
import argparse
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))

SCAN_BINS = 360
STREAM_PERIOD_SECONDS = 0.1
SCAN_RATE_WINDOW_SECONDS = 3.0
IMU_RATE_WINDOW_SECONDS = 2.0
MILLIMETRES_PER_METRE = 1000


class ImuStore:
    def __init__(self, topic):
        self.topic = topic
        self.lock = threading.Lock()
        self.status = 'starting'
        self.error = None
        self.quaternion = None
        self.angular_velocity = None
        self.linear_acceleration = None
        self.frame_id = None
        self.received_at = None
        self.recent_times = []

    def store(self, message):
        now = time.monotonic()
        orientation = message.orientation
        with self.lock:
            self.status = 'receiving'
            self.quaternion = [round(value, 5) for value in (orientation.x, orientation.y, orientation.z, orientation.w)]
            self.angular_velocity = vector_or_none(message.angular_velocity, message.angular_velocity_covariance)
            self.linear_acceleration = vector_or_none(message.linear_acceleration, message.linear_acceleration_covariance)
            self.frame_id = message.header.frame_id
            self.received_at = now
            self.recent_times.append(now)
            self.recent_times = [moment for moment in self.recent_times if moment >= now - IMU_RATE_WINDOW_SECONDS]

    def fail(self, error):
        with self.lock:
            self.status = 'unavailable'
            self.error = str(error)

    def waiting(self):
        with self.lock:
            self.status = 'waiting for readings'

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            recent = [moment for moment in self.recent_times if moment >= now - IMU_RATE_WINDOW_SECONDS]
            return {
                'topic': self.topic,
                'status': self.status,
                'error': self.error,
                'frame_id': self.frame_id,
                'quaternion': self.quaternion,
                'angular_velocity': self.angular_velocity,
                'linear_acceleration': self.linear_acceleration,
                'age_ms': None if self.received_at is None else int((now - self.received_at) * 1000),
                'rate_hz': round(len(recent) / IMU_RATE_WINDOW_SECONDS, 1),
            }


def vector_or_none(vector, covariance):
    if covariance[0] < 0:
        return None
    return [round(value, 3) for value in (vector.x, vector.y, vector.z)]


class ScanStore:
    def __init__(self, topic):
        self.topic = topic
        self.lock = threading.Lock()
        self.status = 'starting'
        self.error = None
        self.sequence = 0
        self.ranges_mm = None
        self.points = 0
        self.range_max_m = None
        self.received_at = None
        self.recent_scan_times = []

    def store(self, message):
        nearest = [0] * SCAN_BINS
        points = 0
        angle = message.angle_min
        for distance in message.ranges:
            if math.isfinite(distance) and message.range_min <= distance <= message.range_max:
                slot = int(round(math.degrees(angle))) % SCAN_BINS
                millimetres = int(distance * MILLIMETRES_PER_METRE)
                if nearest[slot] == 0 or millimetres < nearest[slot]:
                    nearest[slot] = millimetres
                points += 1
            angle += message.angle_increment
        now = time.monotonic()
        with self.lock:
            self.status = 'receiving'
            self.sequence += 1
            self.ranges_mm = nearest
            self.points = points
            self.range_max_m = message.range_max
            self.received_at = now
            self.recent_scan_times.append(now)
            self.recent_scan_times = [moment for moment in self.recent_scan_times if moment >= now - SCAN_RATE_WINDOW_SECONDS]

    def fail(self, error):
        with self.lock:
            self.status = 'unavailable'
            self.error = str(error)

    def waiting(self):
        with self.lock:
            self.status = 'waiting for scans'

    def snapshot(self, include_ranges):
        now = time.monotonic()
        with self.lock:
            recent = [moment for moment in self.recent_scan_times if moment >= now - SCAN_RATE_WINDOW_SECONDS]
            state = {
                'topic': self.topic,
                'status': self.status,
                'error': self.error,
                'sequence': self.sequence,
                'points': self.points,
                'range_max_m': self.range_max_m,
                'age_ms': None if self.received_at is None else int((now - self.received_at) * 1000),
                'rate_hz': round(len(recent) / SCAN_RATE_WINDOW_SECONDS, 1),
            }
            if include_ranges:
                state['ranges_mm'] = self.ranges_mm
        return state


def run_subscribers(scans, imu):
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import Imu, LaserScan
    except ImportError as error:
        for store in (scans, imu):
            store.fail('ROS 2 is not available to this process: %s' % error)
        return
    try:
        rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
        node = Node('sentinel_sensor_viewer')
        node.create_subscription(LaserScan, scans.topic, scans.store, qos_profile_sensor_data)
        node.create_subscription(Imu, imu.topic, imu.store, qos_profile_sensor_data)
        scans.waiting()
        imu.waiting()
        rclpy.spin(node)
    except Exception as error:
        for store in (scans, imu):
            store.fail(error)


class ViewerState:
    def __init__(self, imu, scans):
        self.imu = imu
        self.scans = scans
        self.started_at = time.monotonic()

    def snapshot(self, last_scan_sequence):
        scan = self.scans.snapshot(include_ranges=False)
        if scan['sequence'] != last_scan_sequence:
            scan = self.scans.snapshot(include_ranges=True)
        return {
            'uptime_s': int(time.monotonic() - self.started_at),
            'imu': self.imu.snapshot(),
            'scan': scan,
        }


def make_handler(state, page_path):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *arguments):
            return

        def send_body(self, content_type, body):
            self.send_response(200)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ('/', '/index.html'):
                with open(page_path, 'rb') as page:
                    self.send_body('text/html; charset=utf-8', page.read())
            elif self.path == '/state':
                self.send_body('application/json', json.dumps(state.snapshot(None)).encode())
            elif self.path == '/events':
                self.stream_events()
            else:
                self.send_error(404)

        def stream_events(self):
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'close')
            self.end_headers()
            self.close_connection = True
            last_scan_sequence = None
            try:
                while True:
                    snapshot = state.snapshot(last_scan_sequence)
                    last_scan_sequence = snapshot['scan']['sequence']
                    self.wfile.write(b'data: ' + json.dumps(snapshot, separators=(',', ':')).encode() + b'\n\n')
                    self.wfile.flush()
                    time.sleep(STREAM_PERIOD_SECONDS)
            except (BrokenPipeError, ConnectionResetError, TimeoutError):
                return

    return Handler


def main():
    parser = argparse.ArgumentParser(description='Serve a live browser view of the LiDAR scan and the IMU orientation.')
    parser.add_argument('--host', default='127.0.0.1', help='address to listen on (loopback by default; reach it through an SSH tunnel)')
    parser.add_argument('--port', type=int, default=8765, help='port to listen on')
    parser.add_argument('--scan-topic', default='/scan', help='LaserScan topic to display')
    parser.add_argument('--imu-topic', default='/imu/data', help='Imu topic to display')
    arguments = parser.parse_args()

    imu = ImuStore(arguments.imu_topic)
    scans = ScanStore(arguments.scan_topic)
    threading.Thread(target=run_subscribers, args=(scans, imu), name='ros-subscribers', daemon=True).start()

    state = ViewerState(imu, scans)
    server = ThreadingHTTPServer((arguments.host, arguments.port), make_handler(state, os.path.join(HERE, 'viewer.html')))
    server.daemon_threads = True
    print('sensor viewer listening on http://%s:%d/' % (arguments.host, arguments.port), flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
