#!/usr/bin/env python3
import math
import sys

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from explore_lite_msgs.msg import ExploreStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import BatteryState, Imu, LaserScan
from slam_toolbox.srv import SaveMap
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from sentinel_description.mounts import load_mounts, mounts_block_autonomous_driving
from sentinel_mission import mission_core as core
from sentinel_mission.session_log import SessionLog

TICK_PERIOD_S = 0.1
SLOW_PERIOD_S = 1.0
BASE_STATUS_FRESH_S = 3.0
BATTERY_FRESH_S = 5.0
SCAN_FRESH_S = 1.5
IMU_FRESH_S = 1.0
ODOMETRY_FRESH_S = 1.0
POSE_FRESH_S = 2.0
NAVIGATION_STATE_FRESH_S = 3.0
GAS_FRESH_S = 3.0
TETHER_FRESH_S = 3.0
MANUAL_STATE = 'manual'
STATUS_INSTALLED = 'installed=true'
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def limits_from(node):
    defaults = core.Limits()
    values = {}
    for name, default in vars(defaults).items():
        node.declare_parameter('limits.' + name, default)
        values[name] = type(default)(node.get_parameter('limits.' + name).value)
    return core.Limits(**values)


def heading_between(start, end):
    return math.atan2(end[1] - start[1], end[0] - start[0])


class MissionNode(Node):
    def __init__(self):
        super().__init__('sentinel_mission')
        self.declare_parameter('sessions_directory', '~/sentinel-sessions')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('navigator_node', 'bt_navigator')
        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.mission = core.Mission(limits_from(self))
        self.session = None
        self.mounts_confirmed = not mounts_block_autonomous_driving(load_mounts())

        self.seen_at = {}
        self.base_status = {}
        self.battery_mv = None
        self.gas_installed = False
        self.gas_ppm = None
        self.tether_installed = False
        self.tether_out_m = None
        self.navigation_active = False
        self.explorer_complete = False
        self.explorer_paused = False
        self.exploring_since = None
        self.previous_state = core.IDLE
        self.route_result = None
        self.sent_route_id = None
        self.route_goal_handle = None
        self.was_holding = False
        self.manual_session = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(String, '/base/status', self.on_base_status, 10)
        self.create_subscription(BatteryState, '/battery', self.on_battery, 10)
        self.create_subscription(LaserScan, '/scan', lambda _: self.mark('scan'), qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data', lambda _: self.mark('imu'), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered', lambda _: self.mark('odometry'), 10)
        self.create_subscription(String, '/gas/status', self.on_gas_status, LATCHED)
        self.create_subscription(Float32, '/gas/ppm', self.on_gas_ppm, 10)
        self.create_subscription(String, '/tether/status', self.on_tether_status, LATCHED)
        self.create_subscription(Float32, '/tether/paid_out_estimate_m', self.on_tether_estimate, 10)
        self.create_subscription(ExploreStatus, '/explore/status', self.on_explore_status, LATCHED)

        self.explore_switch = self.create_publisher(Bool, '/explore/resume', 10)
        self.status = self.create_publisher(String, '/mission/status', 10)
        self.trail = self.create_publisher(Path, '/mission/trail', LATCHED)
        self.route_client = ActionClient(self, NavigateThroughPoses, '/navigate_through_poses')
        self.cancel_clients = [
            self.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal'),
            self.create_client(CancelGoal, '/navigate_through_poses/_action/cancel_goal'),
        ]
        self.navigator_state = self.create_client(GetState, '/%s/get_state' % self.get_parameter('navigator_node').value)
        self.map_saver = self.create_client(SaveMap, '/slam_toolbox/save_map')

        for name in core.COMMANDS:
            self.create_service(Trigger, '/mission/' + name, lambda request, response, name=name: self.on_command(name, response))
        self.create_service(Trigger, '/mission/save_map', self.on_save_map)
        self.create_service(Trigger, '/mission/manual_log_start', self.on_manual_log_start)
        self.create_service(Trigger, '/mission/manual_log_stop', self.on_manual_log_stop)
        self.create_timer(TICK_PERIOD_S, self.tick)
        self.create_timer(SLOW_PERIOD_S, self.slow_tick)
        self.get_logger().info('Mission ready and idle. It never arms the base: arm it yourself, then call /mission/start.')

    def now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def mark(self, name):
        self.seen_at[name] = self.now_s()

    def fresh(self, name, limit_s):
        seen = self.seen_at.get(name)
        return seen is not None and self.now_s() - seen <= limit_s

    def on_base_status(self, message):
        self.base_status = dict(word.split('=', 1) for word in message.data.split() if '=' in word)
        self.mark('base')

    def on_battery(self, message):
        if math.isfinite(message.voltage):
            self.battery_mv = int(round(message.voltage * 1000.0))
            self.mark('battery')

    def on_gas_status(self, message):
        self.gas_installed = STATUS_INSTALLED in message.data.split()

    def on_gas_ppm(self, message):
        if math.isfinite(message.data):
            self.gas_ppm = float(message.data)
            self.mark('gas')

    def on_tether_status(self, message):
        self.tether_installed = STATUS_INSTALLED in message.data.split()

    def on_tether_estimate(self, message):
        if math.isfinite(message.data):
            self.tether_out_m = float(message.data)
            self.mark('tether')

    def on_explore_status(self, message):
        self.explorer_paused = message.status == ExploreStatus.EXPLORATION_PAUSED
        if message.status == ExploreStatus.EXPLORATION_COMPLETE:
            self.explorer_complete = self.exploring_since is not None
        else:
            self.explorer_complete = False

    def pose_on_map(self):
        try:
            transform = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        stamp = Time.from_msg(transform.header.stamp)
        if (self.get_clock().now() - stamp).nanoseconds / 1e9 > POSE_FRESH_S:
            return None
        return (transform.transform.translation.x, transform.transform.translation.y)

    def inputs(self):
        base_fresh = self.fresh('base', BASE_STATUS_FRESH_S)
        return core.Inputs(
            now_ms=int(self.now_s() * 1000),
            base_ready=(base_fresh and self.base_status.get('link') == 'ready'
                        and self.base_status.get('firmware_identified') == 'True'),
            base_armed=base_fresh and self.base_status.get('drive') == 'armed',
            base_fault=base_fresh and self.base_status.get('fault', 'none') != 'none',
            battery_mv=self.battery_mv if self.fresh('battery', BATTERY_FRESH_S) else None,
            scan_fresh=self.fresh('scan', SCAN_FRESH_S),
            imu_fresh=self.fresh('imu', IMU_FRESH_S),
            odometry_fresh=self.fresh('odometry', ODOMETRY_FRESH_S),
            pose=self.pose_on_map(),
            navigation_active=self.navigation_active and self.fresh('navigation', NAVIGATION_STATE_FRESH_S),
            mounts_confirmed=self.mounts_confirmed,
            gas_installed=self.gas_installed,
            gas_ppm=self.gas_ppm if self.gas_installed and self.fresh('gas', GAS_FRESH_S) else None,
            tether_installed=self.tether_installed,
            tether_out_m=self.tether_out_m if self.tether_installed and self.fresh('tether', TETHER_FRESH_S) else None,
            explorer_complete=self.explorer_complete,
            route_result=self.route_result,
        )

    def tick(self):
        self.carry_out(self.mission.tick(self.inputs()))

    def on_command(self, name, response):
        before = self.mission.state
        self.carry_out(self.mission.command(name, self.inputs()))
        response.success = self.mission.state != before
        response.message = self.mission.status_line()
        self.note('%s: %s' % (name, response.message))
        return response

    def carry_out(self, outputs):
        state = self.mission.state
        if state == core.EXPLORE and self.previous_state == core.SELF_CHECK:
            self.open_session()
        if state == core.EXPLORE and self.previous_state != core.EXPLORE:
            self.exploring_since = self.now_s()
            self.explorer_complete = False
            self.explore_switch.publish(Bool(data=True))
        if state != core.EXPLORE:
            self.exploring_since = None
        self.previous_state = state
        if outputs.hold and not self.was_holding:
            self.cancel_all_goals()
            self.explore_switch.publish(Bool(data=False))
        self.was_holding = outputs.hold
        if outputs.explore and self.sent_route_id is not None:
            self.sent_route_id = None
        if outputs.route is not None and outputs.route.route_id != self.sent_route_id:
            self.send_route(outputs.route)
        if outputs.row is not None and self.session is not None:
            self.session.add_reading(outputs.row)
        if outputs.detection is not None:
            self.note('gas confirmed at x=%.2f y=%.2f, peak %.0f ppm over %d readings'
                      % (outputs.detection.x_m, outputs.detection.y_m, outputs.detection.peak_ppm, outputs.detection.samples))
            if self.session is not None:
                self.session.add_detection(outputs.detection)
        if outputs.save_map:
            self.note('mission ended in %s: %s' % (state, self.mission.reason))
            self.save_map()

    def on_manual_log_start(self, request, response):
        if self.mission.state != core.IDLE:
            response.success = False
            response.message = 'a mission is running: its own log is being written'
            return response
        self.open_session()
        self.manual_session = True
        response.success = True
        response.message = self.session.directory
        return response

    def on_manual_log_stop(self, request, response):
        response.success = self.manual_session
        response.message = self.session.directory if self.manual_session else 'no manual log is running'
        if self.manual_session:
            self.manual_session = False
            self.note('manual log stopped after %d rows' % self.session.reading_count)
            self.save_map()
        return response

    def log_manual_row(self):
        if self.mission.state != core.IDLE:
            self.manual_session = False
            return
        inputs = self.inputs()
        if inputs.pose is not None:
            self.session.add_reading(core.measured_row(inputs, self.mission.limits, MANUAL_STATE))

    def slow_tick(self):
        if self.manual_session:
            self.log_manual_row()
        if self.mission.state != core.EXPLORE:
            self.explore_switch.publish(Bool(data=False))
        elif self.explorer_paused:
            self.explore_switch.publish(Bool(data=True))
        if self.mission.state in core.HOLDING_STATES:
            self.cancel_all_goals()
        status = self.mission.status_line()
        if self.mission.failed_checks:
            status += ' failed_checks=' + '|'.join(check.replace(' ', '_') for check in self.mission.failed_checks)
        if self.session is not None:
            status += ' session=%s rows=%d' % (self.session.name, self.session.reading_count)
        self.status.publish(String(data=status))
        self.publish_trail()
        if self.navigator_state.service_is_ready():
            self.navigator_state.call_async(GetState.Request()).add_done_callback(self.on_navigator_state)

    def on_navigator_state(self, future):
        result = future.result()
        if result is not None:
            self.navigation_active = result.current_state.id == State.PRIMARY_STATE_ACTIVE
            self.mark('navigation')

    def publish_trail(self):
        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = self.get_clock().now().to_msg()
        still_laid_out = self.mission.trail
        if self.mission.state == core.RETURN:
            still_laid_out = self.mission.trail[:self.mission.return_index + 1]
        path.poses = [self.pose_at(point, 0.0) for point in still_laid_out]
        self.trail.publish(path)

    def pose_at(self, point, heading):
        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(point[0])
        pose.pose.position.y = float(point[1])
        pose.pose.orientation.z = math.sin(heading / 2.0)
        pose.pose.orientation.w = math.cos(heading / 2.0)
        return pose

    def send_route(self, route):
        if not self.route_client.server_is_ready():
            return
        self.sent_route_id = route.route_id
        goal = NavigateThroughPoses.Goal()
        goal.poses.header.frame_id = self.map_frame
        goal.poses.header.stamp = self.get_clock().now().to_msg()
        points = route.points
        for index, point in enumerate(points):
            if index + 1 < len(points):
                heading = heading_between(point, points[index + 1])
            elif index > 0:
                heading = heading_between(points[index - 1], point)
            else:
                heading = 0.0
            goal.poses.goals.append(self.pose_at(point, heading))
        route_id = route.route_id
        self.note('way home: trail points %d to %d' % (route.indices[0], route.indices[-1]))
        self.route_client.send_goal_async(goal).add_done_callback(
            lambda future: self.on_route_accepted(route_id, future))

    def on_route_accepted(self, route_id, future):
        handle = future.result()
        if handle is None or not handle.accepted:
            self.route_result = (route_id, core.ROUTE_FAILED)
            return
        self.route_goal_handle = handle
        handle.get_result_async().add_done_callback(lambda result: self.on_route_finished(route_id, result))

    def on_route_finished(self, route_id, future):
        finished = future.result()
        reached = finished is not None and finished.status == GoalStatus.STATUS_SUCCEEDED
        self.route_result = (route_id, core.ROUTE_REACHED if reached else core.ROUTE_FAILED)

    def cancel_all_goals(self):
        for client in self.cancel_clients:
            if client.service_is_ready():
                client.call_async(CancelGoal.Request())

    def open_session(self):
        if self.session is not None:
            self.session.close()
        self.session = SessionLog(self.get_parameter('sessions_directory').value)
        self.note('session started in %s' % self.session.directory)

    def note(self, text):
        self.get_logger().info(text)
        if self.session is not None:
            self.session.add_event(text)

    def on_save_map(self, request, response):
        response.success = self.save_map()
        response.message = self.session.directory if self.session is not None else 'no session yet: start a mission first'
        return response

    def save_map(self):
        if self.session is None or not self.map_saver.service_is_ready():
            return False
        request = SaveMap.Request()
        request.name.data = self.session.map_path_without_extension()
        self.map_saver.call_async(request).add_done_callback(self.on_map_saved)
        return True

    def on_map_saved(self, future):
        result = future.result()
        saved = result is not None and result.result == SaveMap.Response.RESULT_SUCCESS
        self.note('map saved' if saved else 'the map could not be saved')


def main():
    rclpy.init()
    node = None
    try:
        node = MissionNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if node.session is not None:
                node.session.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
