#!/usr/bin/env python3
import argparse
import copy
import importlib.util
import math
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PACKAGE_DIR = os.path.join(HERE, '..', 'sentinel_mission')
FORBIDDEN_IN_NODE = ('base/arm', 'base/command', 'base/stop')
GOOD_BATTERY_MV = 11800
STEP_M = 0.3
SMALL_STEP_M = 0.1


class LawViolation(Exception):
    pass


def require(condition, law, message):
    if not condition:
        raise LawViolation('%s violated: %s' % (law, message))


def load_core(core_dir):
    spec = importlib.util.spec_from_file_location('mission_core_under_check', os.path.join(core_dir, 'mission_core.py'))
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def tick(name, dt_ms=100, move_m=0.0, result=None, **changes):
    return {'kind': 'tick', 'name': name, 'dt_ms': dt_ms, 'move_m': move_m, 'result': result, 'changes': changes}


def command(name, label=None, **changes):
    return {'kind': 'command', 'name': name, 'label': label or name, 'dt_ms': 0, 'move_m': 0.0, 'result': None,
            'changes': changes}


def build_alphabet(core):
    return [
        command(core.COMMAND_START),
        command(core.COMMAND_ABORT),
        command(core.COMMAND_RESET),
        command(core.COMMAND_RETURN_HOME),
        command(core.COMMAND_RETURN_HOME, label='return_home with the pose unknown', pose_unknown=True),
        tick('all good'),
        tick('all good, 600 ms later', dt_ms=600),
        tick('all good, 6 s later', dt_ms=6000),
        tick('moved 0.3 m', move_m=STEP_M),
        tick('moved 0.1 m', move_m=SMALL_STEP_M),
        tick('base not armed', base_armed=False),
        tick('base fault', base_fault=True),
        tick('base not ready', base_ready=False),
        tick('scan stale', scan_fresh=False),
        tick('pose unknown', pose_unknown=True),
        tick('navigation inactive', navigation_active=False),
        tick('battery reading missing', battery_mv=None),
        tick('battery off', battery_mv=787),
        tick('battery low', battery_mv=10200),
        tick('mounts unconfirmed', mounts_confirmed=False),
        tick('gas high', gas_installed=True, gas_ppm=1500.0),
        tick('gas higher, 3 s later', dt_ms=3000, gas_installed=True, gas_ppm=2400.0),
        tick('gas low', gas_installed=True, gas_ppm=200.0),
        tick('gas reading missing', gas_installed=True, gas_ppm=None),
        tick('gas number with no sensor installed', gas_installed=False, gas_ppm=5000.0),
        tick('gas high after moving 0.3 m', move_m=STEP_M, gas_installed=True, gas_ppm=1500.0),
        tick('tether short', tether_installed=True, tether_out_m=3.0),
        tick('tether at the limit', tether_installed=True, tether_out_m=9.5),
        tick('tether estimate missing', tether_installed=True, tether_out_m=None),
        tick('tether number with no tether installed', tether_installed=False, tether_out_m=4.0),
        tick('nothing left to explore', explorer_complete=True),
        tick('route reached', result='reached'),
        tick('route failed', result='failed'),
        tick('old route reached', result='stale'),
    ]


RANDOM_ONLY = [
    ('imu stale', {'imu_fresh': False}),
    ('odometry stale', {'odometry_fresh': False}),
    ('battery too high', {'battery_mv': 13400}),
    ('gas exactly at the threshold', {'gas_installed': True, 'gas_ppm': 1000.0}),
    ('tether exactly at the limit', {'tether_installed': True, 'tether_out_m': 9.0}),
]


class Shadow:
    def __init__(self):
        self.now_ms = 1000
        self.position = (0.0, 0.0)
        self.heading_step = 0
        self.trail = []
        self.self_check_started_ms = None
        self.confirm_entered_ms = None
        self.confirm_readings = []
        self.confirm_pose = None
        self.return_index = None
        self.interrupted_return_index = None
        self.route_failures = 0
        self.last_route = None
        self.last_row_ms = None
        self.gas_ever_installed = False

    def clone(self):
        other = copy.copy(self)
        other.trail = list(self.trail)
        other.confirm_readings = list(self.confirm_readings)
        return other


def clone_core(mission):
    other = copy.copy(mission)
    other.trail = list(mission.trail)
    return other


def inputs_for(core, mission, shadow, event):
    changes = dict(event['changes'])
    pose_unknown = changes.pop('pose_unknown', False)
    values = dict(base_ready=True, base_armed=True, base_fault=False, battery_mv=GOOD_BATTERY_MV, scan_fresh=True,
                  imu_fresh=True, odometry_fresh=True, pose=None if pose_unknown else shadow.position,
                  navigation_active=True, mounts_confirmed=True, gas_installed=False, gas_ppm=None,
                  tether_installed=False, tether_out_m=None, explorer_complete=False, route_result=None)
    values.update(changes)
    if event['result'] == 'stale':
        values['route_result'] = (mission.route_id - 1, core.ROUTE_REACHED)
    elif event['result'] is not None:
        values['route_result'] = (mission.route_id, event['result'])
    return core.Inputs(now_ms=shadow.now_ms, **values)


def drive_is_safe(inputs):
    return (inputs.base_ready and inputs.base_armed and not inputs.base_fault and inputs.scan_fresh
            and inputs.imu_fresh and inputs.odometry_fresh and inputs.pose is not None and inputs.navigation_active)


def self_check_passes(inputs, limits):
    return (drive_is_safe(inputs) and inputs.battery_mv is not None
            and limits.battery_min_mv <= inputs.battery_mv <= limits.battery_max_mv and inputs.mounts_confirmed)


def measured_gas(inputs):
    return inputs.gas_ppm if inputs.gas_installed else None


def expected_tether_status(core, inputs, limits):
    if not inputs.tether_installed:
        return core.TETHER_NOT_INSTALLED
    if inputs.tether_out_m is None:
        return core.TETHER_UNKNOWN
    return core.TETHER_LIMIT if inputs.tether_out_m >= limits.tether_return_m else core.TETHER_OK


def must_go_home(inputs, limits, trail_length):
    return ((inputs.tether_installed and (inputs.tether_out_m is None or inputs.tether_out_m >= limits.tether_return_m))
            or inputs.battery_mv is None or inputs.battery_mv < limits.battery_return_mv
            or (inputs.gas_installed and inputs.gas_ppm is None)
            or inputs.explorer_complete or trail_length >= limits.max_crumbs)


def apply_event(core, mission, shadow, event):
    limits = mission.limits
    shadow.now_ms += event['dt_ms']
    if event['move_m']:
        shadow.heading_step += 1
        angle = shadow.heading_step * 0.7
        shadow.position = (shadow.position[0] + event['move_m'] * math.cos(angle),
                           shadow.position[1] + event['move_m'] * math.sin(angle))
    inputs = inputs_for(core, mission, shadow, event)
    is_tick = event['kind'] == 'tick'
    before = mission.state
    return_index_before = mission.return_index
    route_id_before = mission.route_id
    route_before = shadow.last_route
    shadow.gas_ever_installed = shadow.gas_ever_installed or inputs.gas_installed

    out = mission.tick(inputs) if is_tick else mission.command(event['name'], inputs)
    after = mission.state
    safe = drive_is_safe(inputs)
    name = event['name']
    reading = measured_gas(inputs)
    qualifies = reading is not None and reading >= limits.gas_threshold_ppm

    if (is_tick and inputs.pose is not None and len(shadow.trail) < limits.max_crumbs
            and (before == core.EXPLORE or (before == core.SELF_CHECK and after == core.EXPLORE))
            and (before != core.EXPLORE or safe)):
        last = shadow.trail[-1] if shadow.trail else None
        if last is None or math.hypot(last[0] - inputs.pose[0], last[1] - inputs.pose[1]) >= limits.crumb_spacing_m:
            shadow.trail.append((float(inputs.pose[0]), float(inputs.pose[1])))
    if not is_tick and name == core.COMMAND_RESET and before in (core.DONE, core.FAULT):
        shadow.trail = []
        shadow.interrupted_return_index = None

    if before == core.IDLE and after != core.IDLE:
        require(not is_tick and name == core.COMMAND_START and after == core.SELF_CHECK, 'M1',
                'left IDLE to %s on %s' % (after, name))
    if not is_tick and name == core.COMMAND_START and before == core.IDLE:
        require(after == core.SELF_CHECK, 'M1', 'start in IDLE gave %s' % after)
        shadow.self_check_started_ms = inputs.now_ms

    if after == core.EXPLORE and before != core.EXPLORE:
        require(is_tick and before in (core.SELF_CHECK, core.CONFIRM), 'M2', 'EXPLORE entered from %s on %s' % (before, name))
        if before == core.SELF_CHECK:
            require(self_check_passes(inputs, limits), 'M2', 'EXPLORE entered although a check failed (%s)' % name)
    if is_tick and before == core.SELF_CHECK:
        waited = inputs.now_ms - shadow.self_check_started_ms
        if self_check_passes(inputs, limits):
            require(after == core.EXPLORE, 'M2', 'every check passed but the state is %s' % after)
        elif waited >= limits.self_check_timeout_ms:
            require(after == core.IDLE and mission.failed_checks, 'M2',
                    'self-check still %s %d ms after start, failed checks %r' % (after, waited, mission.failed_checks))
        else:
            require(after == core.SELF_CHECK, 'M2', 'self-check ended early in %s' % after)

    if before == core.DONE and after != core.DONE:
        require(not is_tick and name == core.COMMAND_RESET and after == core.IDLE, 'M11', 'DONE left to %s on %s' % (after, name))

    require(out.explore == (after == core.EXPLORE), 'M3', 'explore=%s in state %s' % (out.explore, after))
    require(out.hold == (after in (core.IDLE, core.SELF_CHECK, core.CONFIRM, core.DONE, core.FAULT)), 'M4',
            'hold=%s in state %s' % (out.hold, after))
    require((out.route is not None) == (after == core.RETURN), 'M4', 'route present=%s in state %s' % (out.route is not None, after))

    if after == core.CONFIRM and before != core.CONFIRM:
        require(is_tick and before == core.EXPLORE and qualifies, 'M5',
                'CONFIRM entered from %s on %s with gas reading %r' % (before, name, reading))
        shadow.confirm_entered_ms = inputs.now_ms
        shadow.confirm_readings = [reading]
        shadow.confirm_pose = inputs.pose
    if not shadow.gas_ever_installed:
        require(after != core.CONFIRM and out.detection is None, 'M5', 'gas activity with no sensor ever installed')

    if is_tick and before == core.CONFIRM and safe:
        if qualifies:
            shadow.confirm_readings.append(reading)
        else:
            require(out.detection is None and after != core.CONFIRM, 'M6',
                    'CONFIRM kept going or recorded with reading %r' % (reading,))
            expected = core.RETURN if must_go_home(inputs, limits, len(shadow.trail)) else core.EXPLORE
            require(after == expected, 'M6', 'unconfirmed reading led to %s, expected %s' % (after, expected))
    if out.detection is not None:
        require(is_tick and before == core.CONFIRM, 'M6', 'detection output in state %s on %s' % (before, name))
        dwell = inputs.now_ms - shadow.confirm_entered_ms
        require(dwell >= limits.confirm_dwell_ms, 'M6', 'detection after only %d ms' % dwell)
        require(len(shadow.confirm_readings) >= limits.confirm_min_samples, 'M6',
                'detection after only %d readings' % len(shadow.confirm_readings))
        require(out.detection.samples == len(shadow.confirm_readings), 'M6',
                'detection reports %d samples, %d were given' % (out.detection.samples, len(shadow.confirm_readings)))
        require(out.detection.peak_ppm == max(shadow.confirm_readings), 'M6',
                'detection peak %r, largest reading %r' % (out.detection.peak_ppm, max(shadow.confirm_readings)))
        require((out.detection.x_m, out.detection.y_m) == tuple(shadow.confirm_pose), 'M6', 'detection placed elsewhere')
        require(after == core.RETURN, 'M6', 'state %s after a detection' % after)

    require(mission.trail == shadow.trail, 'M7',
            'trail is %d points, the record says %d (after %s in %s)' % (len(mission.trail), len(shadow.trail), name, before))
    require(len(mission.trail) <= limits.max_crumbs, 'M7', 'trail holds %d points' % len(mission.trail))
    if after in (core.IDLE, core.SELF_CHECK):
        require(not mission.trail, 'M7', 'trail not empty in %s' % after)
    if after == core.RETURN:
        if before != core.RETURN:
            expected_start = (shadow.interrupted_return_index if shadow.interrupted_return_index is not None
                              else len(shadow.trail) - 1)
            require(mission.return_index == expected_start, 'M7',
                    'RETURN starts at index %d, expected %d' % (mission.return_index, expected_start))
            shadow.interrupted_return_index = None
            shadow.route_failures = 0
        else:
            require(mission.return_index <= return_index_before, 'M7',
                    'return index rose from %d to %d' % (return_index_before, mission.return_index))
        end_index = max(0, mission.return_index - limits.route_chunk + 1)
        expected_indices = tuple(range(mission.return_index, end_index - 1, -1))
        require(out.route.indices == expected_indices, 'M7', 'route %r, expected %r' % (out.route.indices, expected_indices))
        require(len(out.route.indices) <= limits.route_chunk, 'M7', 'route of %d points' % len(out.route.indices))
        require(out.route.points == tuple(shadow.trail[index] for index in expected_indices), 'M7',
                'route points are not the trail points')
    if before == core.RETURN and after == core.FAULT:
        shadow.interrupted_return_index = return_index_before
    if after == core.DONE and before != core.DONE:
        require(is_tick and before == core.RETURN and inputs.route_result == (route_id_before, core.ROUTE_REACHED)
                and route_before is not None and route_before.indices[-1] == 0, 'M7',
                'DONE entered from %s on %s' % (before, name))

    if is_tick and before in (core.EXPLORE, core.CONFIRM) and safe and must_go_home(inputs, limits, len(shadow.trail)):
        require(after == core.RETURN, 'M8', 'a reason to go home was ignored: state %s after %s' % (after, name))
    if not is_tick and name == core.COMMAND_RETURN_HOME and before in (core.EXPLORE, core.CONFIRM):
        require(after == core.RETURN, 'M8', 'return_home in %s gave %s' % (before, after))

    if is_tick and before in (core.EXPLORE, core.CONFIRM, core.RETURN) and not safe:
        require(after == core.FAULT, 'M9', 'unsafe inputs (%s) in %s gave %s' % (name, before, after))
    if before == core.FAULT and after != core.FAULT:
        by_reset = not is_tick and name == core.COMMAND_RESET and after == core.IDLE
        by_return = (not is_tick and name == core.COMMAND_RETURN_HOME and after == core.RETURN and safe
                     and bool(shadow.trail))
        require(by_reset or by_return, 'M9', 'FAULT left to %s on %s' % (after, event.get('label', name)))
    if not is_tick and name == core.COMMAND_RESET and before in (core.FAULT, core.DONE):
        require(after == core.IDLE, 'M9' if before == core.FAULT else 'M11', 'reset in %s gave %s' % (before, after))

    if not is_tick and name == core.COMMAND_ABORT:
        expected = core.FAULT if before in (core.SELF_CHECK, core.EXPLORE, core.CONFIRM, core.RETURN) else before
        require(after == expected, 'M10', 'abort in %s gave %s' % (before, after))

    if is_tick and before == core.RETURN and safe:
        result = inputs.route_result
        if result is None or result[0] != route_id_before:
            require(after == core.RETURN and mission.return_index == return_index_before
                    and mission.route_id == route_id_before, 'M11', 'a result for another route changed the mission')
        elif result[1] == core.ROUTE_FAILED:
            shadow.route_failures += 1
            if shadow.route_failures > limits.route_retries:
                require(after == core.FAULT, 'M11', '%d failures in a row and the state is %s' % (shadow.route_failures, after))
            else:
                require(after == core.RETURN and mission.return_index == return_index_before, 'M11',
                        'failure %d of the way home gave %s at index %d' % (shadow.route_failures, after, mission.return_index))
        else:
            shadow.route_failures = 0
            if route_before.indices[-1] > 0:
                require(after == core.RETURN and mission.return_index == route_before.indices[-1] - 1, 'M11',
                        'after reaching index %d the mission is %s at index %d'
                        % (route_before.indices[-1], after, mission.return_index))
            else:
                require(after == core.DONE, 'M11', 'home reached but the state is %s' % after)
    should_save = (after == core.DONE and before != core.DONE) or (
        after == core.FAULT and before in (core.EXPLORE, core.CONFIRM, core.RETURN))
    require(out.save_map == should_save, 'M11', 'save_map=%s going from %s to %s' % (out.save_map, before, after))

    if out.row is not None:
        require(is_tick and after in (core.EXPLORE, core.CONFIRM, core.RETURN), 'M12', 'row output in %s on %s' % (after, name))
        require(shadow.last_row_ms is None or inputs.now_ms - shadow.last_row_ms >= limits.log_period_ms, 'M12',
                'rows %d ms apart' % (inputs.now_ms - (shadow.last_row_ms or 0)))
        shadow.last_row_ms = inputs.now_ms
        require(out.row.gas_ppm == reading, 'M5', 'row carries gas %r, the reading was %r' % (out.row.gas_ppm, reading))
        expected_row = (inputs.now_ms, after, inputs.pose[0], inputs.pose[1], inputs.battery_mv,
                        expected_tether_status(core, inputs, limits),
                        inputs.tether_out_m if inputs.tether_installed else None)
        given_row = (out.row.time_ms, out.row.state, out.row.x_m, out.row.y_m, out.row.battery_mv,
                     out.row.tether_status, out.row.tether_out_m)
        require(given_row == expected_row, 'M12', 'row %r, inputs say %r' % (given_row, expected_row))

    shadow.last_route = out.route


def new_pair(core, limits):
    mission = core.Mission(limits)
    require(mission.state == core.IDLE and not mission.trail, 'M1', 'a new core is %s with %d trail points' % (mission.state, len(mission.trail)))
    return mission, Shadow()


def run_prefix(core, limits, alphabet, names):
    by_name = {event.get('label', event['name']): event for event in alphabet}
    mission, shadow = new_pair(core, limits)
    for name in names:
        apply_event(core, mission, shadow, by_name[name])
    return mission, shadow


def prefixes(core):
    walk = ['moved 0.3 m'] * 7
    return [
        ('from power-on', []),
        ('exploring', [core.COMMAND_START, 'all good', 'moved 0.3 m', 'moved 0.3 m']),
        ('confirming a gas reading', [core.COMMAND_START, 'all good', 'moved 0.3 m', 'gas high', 'gas high']),
        ('on the way home with a long trail', [core.COMMAND_START, 'all good'] + walk + [core.COMMAND_RETURN_HOME]),
        ('faulted on the way home', [core.COMMAND_START, 'all good'] + walk + [core.COMMAND_RETURN_HOME, 'route reached', 'scan stale']),
        ('on the way home after two failed tries', [core.COMMAND_START, 'all good'] + walk + [core.COMMAND_RETURN_HOME, 'route failed', 'route failed']),
    ]


def exhaustive(core, limits, alphabet, depth):
    checked = 0
    for label, names in prefixes(core):
        mission, shadow = run_prefix(core, limits, alphabet, names)
        stack = [(mission, shadow, 0, label)]
        while stack:
            mission, shadow, level, path = stack.pop()
            if level == depth:
                checked += 1
                continue
            for event in alphabet:
                next_mission, next_shadow = clone_core(mission), shadow.clone()
                try:
                    apply_event(core, next_mission, next_shadow, event)
                except LawViolation as violation:
                    raise LawViolation('%s [%s, then %s]' % (violation, path, event.get('label', event['name'])))
                stack.append((next_mission, next_shadow, level + 1,
                              path + ', ' + event.get('label', event['name']) if level < 3 else path))
    return checked


def random_runs(core, limits, alphabet, total_events, seed):
    rng = random.Random(seed)
    extra = [tick(name, **changes) for name, changes in RANDOM_ONLY]
    pool = alphabet + extra
    weights = [6 if event['name'] in ('all good', 'moved 0.3 m', 'gas high', 'route reached') else 1 for event in pool]
    done = 0
    while done < total_events:
        mission, shadow = new_pair(core, limits)
        history = []
        for _ in range(rng.randint(5, 120)):
            event = dict(rng.choices(pool, weights)[0])
            if event['kind'] == 'tick':
                event['dt_ms'] = rng.choice((20, 100, 100, 250, 1000, 2500, 7000))
            history.append(event.get('label', event['name']))
            try:
                apply_event(core, mission, shadow, event)
            except LawViolation as violation:
                raise LawViolation('%s [random run, seed %d, last events: %s]' % (violation, seed, ', '.join(history[-8:])))
            done += 1
    return done


def check_node_source(node_path):
    if not os.path.exists(node_path):
        return False
    source = open(node_path).read()
    for text in FORBIDDEN_IN_NODE:
        require(text not in source, 'M13', 'the mission node names %r' % text)
    return True


def main():
    parser = argparse.ArgumentParser(description='Checks the mission laws M1 to M13 on the real mission core.')
    parser.add_argument('--core-dir', default=PACKAGE_DIR)
    parser.add_argument('--depth', type=int, default=4)
    parser.add_argument('--random-events', type=int, default=1000000)
    parser.add_argument('--seed', type=int, default=20261203)
    arguments = parser.parse_args()

    core = load_core(arguments.core_dir)
    alphabet = build_alphabet(core)
    shipped = core.Limits()
    scaled = core.Limits(max_crumbs=6, route_chunk=3)
    started = time.monotonic()
    try:
        node_checked = check_node_source(os.path.join(arguments.core_dir, 'mission_node.py'))
        sequences = exhaustive(core, scaled, alphabet, arguments.depth)
        events = random_runs(core, scaled, alphabet, arguments.random_events // 2, arguments.seed)
        events += random_runs(core, shipped, alphabet, arguments.random_events // 2, arguments.seed + 1)
    except LawViolation as violation:
        print(violation, file=sys.stderr)
        return 1
    print('all mission laws hold: %d sequences of %d events from an alphabet of %d (from %d starting situations, '
          'trail limit 6 and route length 3 so that both are reached), %d random events (half with the shipped limits), '
          'node source %s, %.1f s'
          % (sequences, arguments.depth, len(alphabet), len(prefixes(core)), events,
             'checked' if node_checked else 'NOT FOUND', time.monotonic() - started))
    return 0


if __name__ == '__main__':
    sys.exit(main())
