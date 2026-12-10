import math
from dataclasses import dataclass
from typing import Optional, Tuple

IDLE = 'idle'
SELF_CHECK = 'self_check'
EXPLORE = 'explore'
CONFIRM = 'confirm'
RETURN = 'return'
DONE = 'done'
FAULT = 'fault'
ACTIVE_STATES = (EXPLORE, CONFIRM, RETURN)
HOLDING_STATES = (IDLE, SELF_CHECK, CONFIRM, DONE, FAULT)

COMMAND_START = 'start'
COMMAND_ABORT = 'abort'
COMMAND_RESET = 'reset'
COMMAND_RETURN_HOME = 'return_home'
COMMANDS = (COMMAND_START, COMMAND_ABORT, COMMAND_RESET, COMMAND_RETURN_HOME)

ROUTE_REACHED = 'reached'
ROUTE_FAILED = 'failed'

TETHER_NOT_INSTALLED = 'not_installed'
TETHER_UNKNOWN = 'unknown'
TETHER_OK = 'ok'
TETHER_LIMIT = 'limit'


@dataclass(frozen=True)
class Limits:
    self_check_timeout_ms: int = 10000
    battery_min_mv: int = 9900
    battery_max_mv: int = 12900
    battery_return_mv: int = 10500
    gas_threshold_ppm: float = 1000.0
    confirm_dwell_ms: int = 5000
    confirm_min_samples: int = 5
    crumb_spacing_m: float = 0.25
    max_crumbs: int = 4000
    route_chunk: int = 12
    route_retries: int = 2
    tether_return_m: float = 9.0
    log_period_ms: int = 1000


@dataclass(frozen=True)
class Inputs:
    now_ms: int
    base_ready: bool = False
    base_armed: bool = False
    base_fault: bool = False
    battery_mv: Optional[int] = None
    scan_fresh: bool = False
    imu_fresh: bool = False
    odometry_fresh: bool = False
    pose: Optional[Tuple[float, float]] = None
    navigation_active: bool = False
    mounts_confirmed: bool = False
    gas_installed: bool = False
    gas_ppm: Optional[float] = None
    tether_installed: bool = False
    tether_out_m: Optional[float] = None
    explorer_complete: bool = False
    route_result: Optional[Tuple[int, str]] = None


@dataclass(frozen=True)
class Row:
    time_ms: int
    state: str
    x_m: float
    y_m: float
    battery_mv: Optional[int]
    gas_ppm: Optional[float]
    tether_status: str
    tether_out_m: Optional[float]


@dataclass(frozen=True)
class Detection:
    time_ms: int
    x_m: float
    y_m: float
    peak_ppm: float
    samples: int


@dataclass(frozen=True)
class Route:
    route_id: int
    indices: Tuple[int, ...]
    points: Tuple[Tuple[float, float], ...]


@dataclass(frozen=True)
class Outputs:
    explore: bool
    hold: bool
    route: Optional[Route]
    row: Optional[Row]
    detection: Optional[Detection]
    save_map: bool


def drive_safety_failures(inputs):
    failures = []
    if not inputs.base_ready:
        failures.append('base not ready')
    if not inputs.base_armed:
        failures.append('base not armed')
    if inputs.base_fault:
        failures.append('base reports a fault')
    if not inputs.scan_fresh:
        failures.append('no fresh LiDAR scan')
    if not inputs.imu_fresh:
        failures.append('no fresh IMU reading')
    if not inputs.odometry_fresh:
        failures.append('no fresh odometry')
    if inputs.pose is None:
        failures.append('pose on the map unknown')
    if not inputs.navigation_active:
        failures.append('navigation not active')
    return tuple(failures)


def self_check_failures(inputs, limits):
    failures = list(drive_safety_failures(inputs))
    if inputs.battery_mv is None:
        failures.append('no battery reading')
    elif not limits.battery_min_mv <= inputs.battery_mv <= limits.battery_max_mv:
        failures.append('battery reads %d mV, allowed %d to %d'
                        % (inputs.battery_mv, limits.battery_min_mv, limits.battery_max_mv))
    if not inputs.mounts_confirmed:
        failures.append('sensor mounts not confirmed')
    return tuple(failures)


def tether_status(inputs, limits):
    if not inputs.tether_installed:
        return TETHER_NOT_INSTALLED
    if inputs.tether_out_m is None:
        return TETHER_UNKNOWN
    return TETHER_LIMIT if inputs.tether_out_m >= limits.tether_return_m else TETHER_OK


def gas_reading(inputs):
    return inputs.gas_ppm if inputs.gas_installed else None


def measured_row(inputs, limits, state):
    return Row(inputs.now_ms, state, inputs.pose[0], inputs.pose[1], inputs.battery_mv,
               gas_reading(inputs), tether_status(inputs, limits),
               inputs.tether_out_m if inputs.tether_installed else None)


def distance_m(first, second):
    return math.hypot(first[0] - second[0], first[1] - second[1])


class Mission:
    def __init__(self, limits=None):
        self.limits = limits or Limits()
        self.state = IDLE
        self.reason = 'waiting for start'
        self.failed_checks = ()
        self.trail = []
        self.self_check_started_ms = 0
        self.confirm_started_ms = 0
        self.confirm_samples = 0
        self.confirm_peak_ppm = 0.0
        self.confirm_pose = None
        self.return_index = 0
        self.interrupted_return_index = None
        self.route_id = 0
        self.route_failures = 0
        self.last_row_ms = None

    def reason_to_go_home(self, inputs):
        status = tether_status(inputs, self.limits)
        if status == TETHER_UNKNOWN:
            return 'tether length unknown'
        if status == TETHER_LIMIT:
            return 'tether paid out to the limit'
        if inputs.battery_mv is None:
            return 'battery reading lost'
        if inputs.battery_mv < self.limits.battery_return_mv:
            return 'battery low'
        if inputs.gas_installed and inputs.gas_ppm is None:
            return 'gas reading lost'
        if inputs.explorer_complete:
            return 'nothing left to explore'
        if len(self.trail) >= self.limits.max_crumbs:
            return 'breadcrumb trail full'
        return None

    def record_crumb(self, pose):
        if len(self.trail) >= self.limits.max_crumbs:
            return
        if not self.trail or distance_m(self.trail[-1], pose) >= self.limits.crumb_spacing_m:
            self.trail.append((float(pose[0]), float(pose[1])))

    def begin_return(self, why):
        if self.interrupted_return_index is not None:
            self.return_index = self.interrupted_return_index
        else:
            self.return_index = len(self.trail) - 1
        self.interrupted_return_index = None
        self.state = RETURN
        self.reason = why
        self.route_id += 1
        self.route_failures = 0

    def fault(self, why):
        if self.state == RETURN:
            self.interrupted_return_index = self.return_index
        self.state = FAULT
        self.reason = why

    def route_end_index(self):
        return max(0, self.return_index - self.limits.route_chunk + 1)

    def present_route(self):
        indices = tuple(range(self.return_index, self.route_end_index() - 1, -1))
        return Route(self.route_id, indices, tuple(self.trail[index] for index in indices))

    def tick_self_check(self, inputs):
        failures = self_check_failures(inputs, self.limits)
        if not failures:
            self.state = EXPLORE
            self.reason = 'exploring'
            self.failed_checks = ()
            self.record_crumb(inputs.pose)
        elif inputs.now_ms - self.self_check_started_ms >= self.limits.self_check_timeout_ms:
            self.state = IDLE
            self.failed_checks = failures
            self.reason = 'self-check failed: ' + '; '.join(failures)

    def tick_explore(self, inputs):
        self.record_crumb(inputs.pose)
        why = self.reason_to_go_home(inputs)
        if why is not None:
            self.begin_return(why)
            return
        reading = gas_reading(inputs)
        if reading is not None and reading >= self.limits.gas_threshold_ppm:
            self.state = CONFIRM
            self.reason = 'confirming a gas reading'
            self.confirm_started_ms = inputs.now_ms
            self.confirm_samples = 1
            self.confirm_peak_ppm = reading
            self.confirm_pose = inputs.pose

    def tick_confirm(self, inputs):
        reading = gas_reading(inputs)
        why = self.reason_to_go_home(inputs)
        if reading is None or reading < self.limits.gas_threshold_ppm:
            if why is not None:
                self.begin_return(why)
            else:
                self.state = EXPLORE
                self.reason = 'gas reading not confirmed, exploring'
            return None
        self.confirm_samples += 1
        self.confirm_peak_ppm = max(self.confirm_peak_ppm, reading)
        dwell_over = inputs.now_ms - self.confirm_started_ms >= self.limits.confirm_dwell_ms
        if dwell_over and self.confirm_samples >= self.limits.confirm_min_samples:
            detection = Detection(inputs.now_ms, self.confirm_pose[0], self.confirm_pose[1],
                                  self.confirm_peak_ppm, self.confirm_samples)
            self.begin_return('gas confirmed')
            return detection
        if why is not None:
            self.begin_return(why)
        return None

    def tick_return(self, inputs):
        result = inputs.route_result
        if result is None or result[0] != self.route_id:
            return False
        if result[1] == ROUTE_REACHED:
            end_index = self.route_end_index()
            if end_index == 0:
                self.state = DONE
                self.reason = 'home reached'
                return True
            self.return_index = end_index - 1
            self.route_id += 1
            self.route_failures = 0
        elif result[1] == ROUTE_FAILED:
            self.route_failures += 1
            if self.route_failures > self.limits.route_retries:
                self.fault('the way home failed %d times in a row' % self.route_failures)
                return True
            self.route_id += 1
        return False

    def tick(self, inputs):
        detection = None
        save_map = False
        if self.state == SELF_CHECK:
            self.tick_self_check(inputs)
        elif self.state in ACTIVE_STATES:
            failures = drive_safety_failures(inputs)
            if failures:
                self.fault('; '.join(failures))
                save_map = True
            elif self.state == EXPLORE:
                self.tick_explore(inputs)
            elif self.state == CONFIRM:
                detection = self.tick_confirm(inputs)
            else:
                save_map = self.tick_return(inputs)
        return self.outputs(inputs, self.row_if_due(inputs), detection, save_map)

    def command(self, name, inputs):
        save_map = False
        if name == COMMAND_START:
            if self.state == IDLE:
                self.state = SELF_CHECK
                self.reason = 'self-check'
                self.failed_checks = ()
                self.self_check_started_ms = inputs.now_ms
        elif name == COMMAND_ABORT:
            if self.state in (SELF_CHECK,) + ACTIVE_STATES:
                save_map = self.state in ACTIVE_STATES
                self.fault('aborted by the operator')
        elif name == COMMAND_RESET:
            if self.state in (DONE, FAULT):
                self.state = IDLE
                self.reason = 'waiting for start'
                self.trail = []
                self.interrupted_return_index = None
        elif name == COMMAND_RETURN_HOME:
            if self.state in (EXPLORE, CONFIRM):
                self.begin_return('called home by the operator')
            elif self.state == FAULT and self.trail and not drive_safety_failures(inputs):
                self.begin_return('called home by the operator after a fault')
        else:
            raise ValueError('unknown mission command %r' % (name,))
        return self.outputs(inputs, None, None, save_map)

    def row_if_due(self, inputs):
        if self.state not in ACTIVE_STATES:
            return None
        if self.last_row_ms is not None and inputs.now_ms - self.last_row_ms < self.limits.log_period_ms:
            return None
        self.last_row_ms = inputs.now_ms
        return measured_row(inputs, self.limits, self.state)

    def outputs(self, inputs, row, detection, save_map):
        return Outputs(
            explore=self.state == EXPLORE,
            hold=self.state in HOLDING_STATES,
            route=self.present_route() if self.state == RETURN else None,
            row=row,
            detection=detection,
            save_map=save_map,
        )

    def status_line(self):
        return 'state=%s reason=%s crumbs=%d return_index=%d' % (
            self.state, self.reason.replace(' ', '_'), len(self.trail), self.return_index)
