#!/usr/bin/env python3
import base64
import json
import math
import os
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from explore_lite_msgs.msg import ExploreStatus
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Path as PlannedPath
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

POSE_PERIOD_SECONDS = 0.1
HOLD_PERIOD_SECONDS = 0.2
BOARD_PERIOD_SECONDS = 1.0
STALE_SECONDS = 1.5
PLAN_STALE_SECONDS = 8.0
FRONTIER_STALE_SECONDS = 12.0
LONGEST_PLAN_POINTS = 120
LONGEST_FRONTIER_CELLS = 400
UNKNOWN_CELL = 255
FREE_BELOW = 25
OCCUPIED_ABOVE = 65
VIBRATION_WINDOW_SECONDS = 0.1
VIBRATION_HISTORY = 240
RESTING_ACCELERATION_WEIGHT = 0.04
IMU_RATE_WINDOW_SECONDS = 2.0
MILLIDEGREES_PER_DEGREE = 1000.0
BOARD_TEMPERATURE_FILE = '/sys/class/thermal/thermal_zone0/temp'
MANUAL_PERIOD_SECONDS = 0.05
MANUAL_COMMAND_STALE_SECONDS = 0.4
MANUAL_LINEAR_LIMIT_M_S = 0.15
MANUAL_ANGULAR_LIMIT_RAD_S = 1.0
LARGEST_SEED = 999999
LONGEST_REQUEST_BYTES = 512
RESTART_SCRIPT = '/home/orangepi/sentinel-scout-hardware/hardware/sim/run_on_pi.sh'
STATIC_FILES = {'/': ('viewer.html', 'text/html; charset=utf-8'), '/index.html': ('viewer.html', 'text/html; charset=utf-8'),
                '/system.css': ('system.css', 'text/css; charset=utf-8'), '/viewer.css': ('viewer.css', 'text/css; charset=utf-8'),
                '/viewer.js': ('viewer.js', 'text/javascript; charset=utf-8')}
CONTROL_ARM = 'arm'
CONTROL_STOP = 'stop'
CONTROL_EXPLORE = 'explore'
CONTROL_PAUSE = 'pause'
CONTROL_MANUAL = 'manual'
CONTROL_AUTONOMOUS = 'autonomous'
CONTROL_DRIVE = 'drive'
CONTROL_GAIN = 'gain'
CONTROL_RESTART = 'restart'
CONTROLS = (CONTROL_ARM, CONTROL_STOP, CONTROL_EXPLORE, CONTROL_PAUSE, CONTROL_MANUAL, CONTROL_AUTONOMOUS,
            CONTROL_DRIVE, CONTROL_GAIN, CONTROL_RESTART)


def limited(value, limit):
    number = float(value)
    if not math.isfinite(number):
        return 0.0
    return max(-limit, min(limit, number))
EXPLORE_STATUS_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)


def yaw_of(quaternion):
    return math.atan2(2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                      1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z))


def grid_payload(message):
    cells = bytes(UNKNOWN_CELL if value < 0 else value for value in message.data)
    info = message.info
    payload = json.dumps({
        'width': info.width, 'height': info.height, 'resolution': info.resolution,
        'origin': [info.origin.position.x, info.origin.position.y],
        'cells': base64.b64encode(cells).decode('ascii'),
    }).encode('utf-8')
    return cells, payload


class Viewer(Node):
    def __init__(self):
        super().__init__('sentinel_maze_viewer')
        self.declare_parameter('http_port', 8766)
        self.declare_parameter('hold_explorer_until_started', True)
        self.declare_parameter('mirror_enabled', False)
        self.mirror_enabled = self.get_parameter('mirror_enabled').value
        self.manual = False
        self.manual_command = (0.0, 0.0)
        self.manual_command_at = None
        self.restarting = False
        self.lock = threading.Lock()
        self.world_json = None
        self.sim = None
        self.sim_at = None
        self.mirror = None
        self.mirror_at = None
        self.map_payload = None
        self.map_version = 0
        self.map_summary = None
        self.costmap_payload = None
        self.costmap_version = 0
        self.plan = None
        self.plan_at = None
        self.frontiers = None
        self.frontiers_at = None
        self.estimate = None
        self.command = None
        self.command_at = None
        self.board = None
        self.imu_tilt_deg = None
        self.imu_times = []
        self.imu_window_started_at = None
        self.imu_window_peak = 0.0
        self.imu_resting_acceleration = None
        self.vibration = []
        self.exploring = not self.get_parameter('hold_explorer_until_started').value
        self.explore_started_at = time.monotonic() if self.exploring else None
        self.last_control = None
        self.complete = False
        self.complete_after_s = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/sim/world', self.on_world, latched)
        self.create_subscription(String, '/sim/state', self.on_sim, 10)
        self.create_subscription(String, '/mirror/state', self.on_mirror, 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_costmap, latched)
        self.create_subscription(PlannedPath, '/plan', self.on_plan, 10)
        self.create_subscription(MarkerArray, '/explore/frontiers', self.on_frontiers, 10)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_command, 10)
        self.create_subscription(ExploreStatus, '/explore/status', self.on_explore_status, EXPLORE_STATUS_QOS)
        self.create_subscription(Imu, '/robot/imu', self.on_robot_imu, qos_profile_sensor_data)
        self.resume_publisher = self.create_publisher(Bool, '/explore/resume', 10)
        self.drive_publisher = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.release_publisher = self.create_publisher(Bool, '/sim/released', 10)
        self.gain_publisher = self.create_publisher(Float32, '/mirror/speed_gain', 10)
        self.create_timer(MANUAL_PERIOD_SECONDS, self.drive_by_hand)
        self.arm_client = self.create_client(Trigger, '/mirror/arm')
        self.stop_client = self.create_client(Trigger, '/mirror/stop')
        self.create_timer(POSE_PERIOD_SECONDS, self.update_estimate)
        self.create_timer(HOLD_PERIOD_SECONDS, self.hold_explorer)
        self.create_timer(BOARD_PERIOD_SECONDS, self.read_board)

    def on_world(self, message):
        with self.lock:
            self.world_json = message.data

    def on_sim(self, message):
        state = json.loads(message.data)
        with self.lock:
            self.sim, self.sim_at = state, time.monotonic()

    def on_mirror(self, message):
        state = json.loads(message.data)
        with self.lock:
            self.mirror, self.mirror_at = state, time.monotonic()

    def on_command(self, message):
        with self.lock:
            self.command = [round(message.twist.linear.x, 3), round(message.twist.angular.z, 3)]
            self.command_at = time.monotonic()

    def on_explore_status(self, message):
        with self.lock:
            if message.status != ExploreStatus.EXPLORATION_COMPLETE or self.complete or not self.exploring:
                return
            self.complete = True
            self.complete_after_s = round(time.monotonic() - self.explore_started_at, 1)

    def on_map(self, message):
        cells, payload = grid_payload(message)
        free = sum(1 for value in cells if value < FREE_BELOW)
        occupied = sum(1 for value in cells if OCCUPIED_ABOVE < value != UNKNOWN_CELL)
        with self.lock:
            self.map_version += 1
            self.map_payload = payload
            self.map_summary = {
                'version': self.map_version, 'free_m2': round(free * message.info.resolution ** 2, 2),
                'occupied_cells': occupied, 'width': message.info.width, 'height': message.info.height}

    def on_costmap(self, message):
        _, payload = grid_payload(message)
        with self.lock:
            self.costmap_version += 1
            self.costmap_payload = payload

    def on_plan(self, message):
        stride = max(1, len(message.poses) // LONGEST_PLAN_POINTS)
        points = [[round(pose.pose.position.x, 3), round(pose.pose.position.y, 3)] for pose in message.poses[::stride]]
        if message.poses:
            last = message.poses[-1].pose.position
            points.append([round(last.x, 3), round(last.y, 3)])
        with self.lock:
            self.plan, self.plan_at = points, time.monotonic()

    def on_frontiers(self, message):
        cells, targets = [], []
        for marker in message.markers:
            if marker.action != Marker.ADD:
                continue
            if marker.type == Marker.POINTS:
                cells.extend([round(point.x, 2), round(point.y, 2)] for point in marker.points)
            elif marker.type == Marker.SPHERE:
                targets.append([round(marker.pose.position.x, 2), round(marker.pose.position.y, 2)])
        stride = max(1, len(cells) // LONGEST_FRONTIER_CELLS)
        with self.lock:
            self.frontiers = {'cells': cells[::stride], 'targets': targets}
            self.frontiers_at = time.monotonic()

    def on_robot_imu(self, message):
        now = time.monotonic()
        acceleration = (message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z)
        with self.lock:
            self.imu_times.append(now)
            self.imu_times = [moment for moment in self.imu_times if moment >= now - IMU_RATE_WINDOW_SECONDS]
            if not any(acceleration):
                return
            if self.imu_resting_acceleration is None:
                self.imu_resting_acceleration = list(acceleration)
            resting = self.imu_resting_acceleration
            shake = math.sqrt(sum((value - rest) ** 2 for value, rest in zip(acceleration, resting)))
            self.imu_resting_acceleration = [
                rest + RESTING_ACCELERATION_WEIGHT * (value - rest) for value, rest in zip(acceleration, resting)]
            self.imu_tilt_deg = [
                round(math.degrees(math.atan2(resting[1], resting[2])), 1),
                round(math.degrees(math.atan2(-resting[0], math.hypot(resting[1], resting[2]))), 1)]
            if self.imu_window_started_at is None:
                self.imu_window_started_at = now
            self.imu_window_peak = max(self.imu_window_peak, shake)
            if now - self.imu_window_started_at >= VIBRATION_WINDOW_SECONDS:
                self.vibration.append(round(self.imu_window_peak, 3))
                self.vibration = self.vibration[-VIBRATION_HISTORY:]
                self.imu_window_started_at, self.imu_window_peak = now, 0.0

    def read_board(self):
        try:
            temperature = int(Path(BOARD_TEMPERATURE_FILE).read_text()) / MILLIDEGREES_PER_DEGREE
        except (OSError, ValueError):
            temperature = None
        with self.lock:
            self.board = {'temperature_c': None if temperature is None else round(temperature, 1),
                          'load_1min': round(os.getloadavg()[0], 2), 'cores': os.cpu_count()}

    def update_estimate(self):
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_link', Time()).transform
        except TransformException:
            return
        with self.lock:
            self.estimate = [round(transform.translation.x, 3), round(transform.translation.y, 3),
                             round(yaw_of(transform.rotation), 4)]

    def hold_explorer(self):
        if not self.exploring:
            self.resume_publisher.publish(Bool(data=False))
        if self.exploring or self.manual:
            self.release_publisher.publish(Bool(data=True))

    def drive_by_hand(self):
        with self.lock:
            if not self.manual:
                return
            fresh = (self.manual_command_at is not None
                     and time.monotonic() - self.manual_command_at < MANUAL_COMMAND_STALE_SECONDS)
            linear, angular = self.manual_command if fresh else (0.0, 0.0)
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'base_link'
        message.twist.linear.x = linear
        message.twist.angular.z = angular
        self.drive_publisher.publish(message)

    def restart_run(self, seed):
        with self.lock:
            if self.restarting:
                return
            self.restarting = True
        subprocess.Popen(
            ['systemd-run', '--user', '--collect', '--unit=sentinel-maze-restart-%d' % int(time.time()),
             '/bin/bash', RESTART_SCRIPT, 'true' if self.mirror_enabled else 'false', str(seed)],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def control(self, name, request):
        if name == CONTROL_ARM:
            self.arm_client.call_async(Trigger.Request())
        elif name == CONTROL_STOP:
            self.stop_client.call_async(Trigger.Request())
        elif name == CONTROL_EXPLORE:
            with self.lock:
                self.manual = False
                self.exploring = True
                if self.explore_started_at is None:
                    self.explore_started_at = time.monotonic()
            self.resume_publisher.publish(Bool(data=True))
        elif name == CONTROL_PAUSE or (name == CONTROL_AUTONOMOUS and self.manual):
            with self.lock:
                self.manual = False
                self.exploring = False
            self.resume_publisher.publish(Bool(data=False))
        elif name == CONTROL_MANUAL:
            with self.lock:
                self.manual = True
                self.exploring = False
                self.manual_command_at = None
            self.resume_publisher.publish(Bool(data=False))
        elif name == CONTROL_DRIVE:
            command = (limited(request.get('linear', 0.0), MANUAL_LINEAR_LIMIT_M_S),
                       limited(request.get('angular', 0.0), MANUAL_ANGULAR_LIMIT_RAD_S))
            with self.lock:
                self.manual_command, self.manual_command_at = command, time.monotonic()
        elif name == CONTROL_GAIN:
            self.gain_publisher.publish(Float32(data=float(request.get('value', 1.0))))
        elif name == CONTROL_RESTART:
            seed = int(request.get('seed', 0))
            if not 0 <= seed <= LARGEST_SEED:
                raise ValueError('the seed must be 0 to %d' % LARGEST_SEED)
            self.restart_run(seed)
        with self.lock:
            self.last_control = name

    def robot_imu_snapshot(self, now):
        recent = [moment for moment in self.imu_times if moment >= now - IMU_RATE_WINDOW_SECONDS]
        if not recent:
            return None
        return {'rate_hz': round(len(recent) / IMU_RATE_WINDOW_SECONDS, 1), 'tilt_deg': self.imu_tilt_deg,
                'vibration_m_s2': self.vibration}

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            fresh = lambda moment, limit: moment is not None and now - moment < limit
            return {
                'sim': self.sim if fresh(self.sim_at, STALE_SECONDS) else None,
                'mirror': self.mirror if fresh(self.mirror_at, STALE_SECONDS) else None,
                'map': self.map_summary,
                'costmap_version': self.costmap_version,
                'plan': self.plan if fresh(self.plan_at, PLAN_STALE_SECONDS) else None,
                'frontiers': self.frontiers if fresh(self.frontiers_at, FRONTIER_STALE_SECONDS) else None,
                'estimate': self.estimate,
                'command': self.command if fresh(self.command_at, STALE_SECONDS) else None,
                'board': self.board,
                'robot_imu': self.robot_imu_snapshot(now),
                'exploring': self.exploring,
                'manual': self.manual,
                'mirror_enabled': self.mirror_enabled,
                'restarting': self.restarting,
                'exploring_s': self.complete_after_s if self.complete else (
                    None if self.explore_started_at is None else round(now - self.explore_started_at, 1)),
                'complete': self.complete,
                'last_control': self.last_control,
            }


def make_handler(viewer, web_directory):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *arguments):
            return

        def send_body(self, status, content_type, body):
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def send_stored(self, attribute):
            with viewer.lock:
                payload = getattr(viewer, attribute)
            if isinstance(payload, str):
                payload = payload.encode('utf-8')
            self.send_body(200 if payload else 503, 'application/json', payload or b'null')

        def do_GET(self):
            if self.path in STATIC_FILES:
                file_name, content_type = STATIC_FILES[self.path]
                self.send_body(200, content_type, (web_directory / file_name).read_bytes())
            elif self.path == '/state':
                self.send_body(200, 'application/json', json.dumps(viewer.snapshot()).encode('utf-8'))
            elif self.path == '/world':
                self.send_stored('world_json')
            elif self.path.startswith('/map'):
                self.send_stored('map_payload')
            elif self.path.startswith('/costmap'):
                self.send_stored('costmap_payload')
            else:
                self.send_body(404, 'text/plain', b'not found')

        def do_POST(self):
            name = self.path.rsplit('/', 1)[-1]
            if not self.path.startswith('/control/') or name not in CONTROLS:
                self.send_body(404, 'text/plain', b'not found')
                return
            try:
                length = int(self.headers.get('Content-Length') or 0)
                if length > LONGEST_REQUEST_BYTES:
                    raise ValueError('the request is too long')
                request = json.loads(self.rfile.read(length)) if length else {}
                if not isinstance(request, dict):
                    raise ValueError('the request must be a JSON object')
                viewer.control(name, request)
            except (ValueError, TypeError) as error:
                self.send_body(400, 'application/json', json.dumps({'ok': False, 'error': str(error)}).encode('utf-8'))
                return
            self.send_body(200, 'application/json', b'{"ok": true}')

    return Handler


def main():
    rclpy.init()
    node = None
    server = None
    try:
        node = Viewer()
        web_directory = Path(get_package_share_directory('sentinel_sim')) / 'web'
        server = ThreadingHTTPServer(('127.0.0.1', node.get_parameter('http_port').value), make_handler(node, web_directory))
        server.daemon_threads = True
        threading.Thread(target=server.serve_forever, daemon=True).start()
        node.get_logger().info('Viewer on http://127.0.0.1:%d/' % node.get_parameter('http_port').value)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except OSError as error:
        print('Maze viewer stopped: %s' % error, file=sys.stderr)
        return 1
    finally:
        if server is not None:
            server.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
