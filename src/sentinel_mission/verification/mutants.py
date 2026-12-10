#!/usr/bin/env python3
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
PACKAGE_DIR = os.path.join(HERE, '..', 'sentinel_mission')
CORE = 'mission_core.py'
NODE = 'mission_node.py'
SOURCES = {name: open(os.path.join(PACKAGE_DIR, name)).read() for name in (CORE, NODE)}

MUTANTS = [
    ('M1', CORE, 'a new core starts in the self-check',
     "        self.state = IDLE\n        self.reason = 'waiting for start'\n        self.failed_checks = ()\n        self.trail = []",
     "        self.state = SELF_CHECK\n        self.reason = 'waiting for start'\n        self.failed_checks = ()\n        self.trail = []"),
    ('M1', CORE, 'good inputs start the mission without a start command',
     "        if self.state == SELF_CHECK:\n            self.tick_self_check(inputs)",
     "        if self.state in (IDLE, SELF_CHECK):\n            self.tick_self_check(inputs)"),
    ('M2', CORE, 'the battery range is not checked',
     "    elif not limits.battery_min_mv <= inputs.battery_mv <= limits.battery_max_mv:", "    elif False:"),
    ('M2', CORE, 'a missing battery reading passes the self-check',
     "    if inputs.battery_mv is None:\n        failures.append('no battery reading')", "    if inputs.battery_mv is None:\n        pass"),
    ('M2', CORE, 'unconfirmed sensor mounts pass the self-check',
     "    if not inputs.mounts_confirmed:", "    if False:"),
    ('M2', CORE, 'the self-check never times out',
     "        elif inputs.now_ms - self.self_check_started_ms >= self.limits.self_check_timeout_ms:", "        elif False:"),
    ('M3', CORE, 'the explorer keeps running while a gas reading is confirmed',
     "            explore=self.state == EXPLORE,", "            explore=self.state in (EXPLORE, CONFIRM),"),
    ('M4', CORE, 'navigation goals are not cancelled while confirming',
     "HOLDING_STATES = (IDLE, SELF_CHECK, CONFIRM, DONE, FAULT)", "HOLDING_STATES = (IDLE, SELF_CHECK, DONE, FAULT)"),
    ('M4', CORE, 'a route is still handed out after home is reached',
     "            route=self.present_route() if self.state == RETURN else None,",
     "            route=self.present_route() if self.state in (RETURN, DONE) else None,"),
    ('M5', CORE, 'a gas number is used although no sensor is installed',
     "    return inputs.gas_ppm if inputs.gas_installed else None", "    return inputs.gas_ppm"),
    ('M5', CORE, 'any gas reading starts a confirmation, whatever its level',
     "        if reading is not None and reading >= self.limits.gas_threshold_ppm:\n            self.state = CONFIRM",
     "        if reading is not None:\n            self.state = CONFIRM"),
    ('M5', CORE, 'the log writes 0 ppm when there is no reading',
     "               gas_reading(inputs), tether_status(inputs, limits),",
     "               gas_reading(inputs) or 0.0, tether_status(inputs, limits),"),
    ('M6', CORE, 'a detection is recorded without waiting',
     "        dwell_over = inputs.now_ms - self.confirm_started_ms >= self.limits.confirm_dwell_ms", "        dwell_over = True"),
    ('M6', CORE, 'a detection is recorded from too few readings',
     "        if dwell_over and self.confirm_samples >= self.limits.confirm_min_samples:", "        if dwell_over:"),
    ('M6', CORE, 'a reading below the threshold keeps the confirmation going',
     "        if reading is None or reading < self.limits.gas_threshold_ppm:\n            if why is not None:",
     "        if reading is None:\n            if why is not None:"),
    ('M6', CORE, 'the detection reports the last reading as its peak',
     "        self.confirm_peak_ppm = max(self.confirm_peak_ppm, reading)", "        self.confirm_peak_ppm = reading"),
    ('M6', CORE, 'the detection is placed where the robot is now, not where the reading began',
     "            detection = Detection(inputs.now_ms, self.confirm_pose[0], self.confirm_pose[1],",
     "            detection = Detection(inputs.now_ms, inputs.pose[0], inputs.pose[1],"),
    ('M7', CORE, 'breadcrumbs are dropped on the way home too',
     "            else:\n                save_map = self.tick_return(inputs)",
     "            else:\n                self.record_crumb(inputs.pose)\n                save_map = self.tick_return(inputs)"),
    ('M7', CORE, 'a breadcrumb is dropped at every tick',
     "        if not self.trail or distance_m(self.trail[-1], pose) >= self.limits.crumb_spacing_m:", "        if True:"),
    ('M7', CORE, 'the way home skips every other breadcrumb',
     "        indices = tuple(range(self.return_index, self.route_end_index() - 1, -1))",
     "        indices = tuple(range(self.return_index, self.route_end_index() - 1, -2))"),
    ('M7', CORE, 'the way home starts at home instead of at the far end',
     "            self.return_index = len(self.trail) - 1", "            self.return_index = 0"),
    ('M7', CORE, 'a way home resumed after a fault starts again from the far end',
     "        if self.state == RETURN:\n            self.interrupted_return_index = self.return_index", "        if False:\n            self.interrupted_return_index = self.return_index"),
    ('M7', CORE, 'the mission is done after the first stretch of the way home',
     "            if end_index == 0:", "            if True:"),
    ('M7', CORE, 'reset keeps the old trail',
     "                self.reason = 'waiting for start'\n                self.trail = []\n", "                self.reason = 'waiting for start'\n"),
    ('M8', CORE, 'the tether limit is ignored',
     "        if status == TETHER_LIMIT:\n            return 'tether paid out to the limit'\n", ""),
    ('M8', CORE, 'the tether may go a little past the limit',
     "    return TETHER_LIMIT if inputs.tether_out_m >= limits.tether_return_m else TETHER_OK",
     "    return TETHER_LIMIT if inputs.tether_out_m > limits.tether_return_m else TETHER_OK"),
    ('M8', CORE, 'a missing tether estimate is ignored',
     "        if status == TETHER_UNKNOWN:\n            return 'tether length unknown'\n", ""),
    ('M8', CORE, 'a low battery is ignored',
     "        if inputs.battery_mv < self.limits.battery_return_mv:\n            return 'battery low'\n", ""),
    ('M8', CORE, 'a lost gas reading is ignored',
     "        if inputs.gas_installed and inputs.gas_ppm is None:\n            return 'gas reading lost'\n", ""),
    ('M8', CORE, 'the explorer finishing is ignored',
     "        if inputs.explorer_complete:\n            return 'nothing left to explore'\n", ""),
    ('M8', CORE, 'a full trail does not send the robot home',
     "        if len(self.trail) >= self.limits.max_crumbs:\n            return 'breadcrumb trail full'\n", ""),
    ('M8', CORE, 'the operator cannot call the robot home while it confirms',
     "            if self.state in (EXPLORE, CONFIRM):\n                self.begin_return('called home by the operator')",
     "            if self.state == EXPLORE:\n                self.begin_return('called home by the operator')"),
    ('M9', CORE, 'faults are ignored on the way home',
     "            if failures:\n                self.fault('; '.join(failures))\n                save_map = True",
     "            if failures and self.state != RETURN:\n                self.fault('; '.join(failures))\n                save_map = True"),
    ('M9', CORE, 'a disarmed base is tolerated during the mission',
     "            if failures:\n                self.fault('; '.join(failures))\n                save_map = True",
     "            if failures and failures != ('base not armed',):\n                self.fault('; '.join(failures))\n                save_map = True"),
    ('M9', CORE, 'a fault clears by itself when the inputs are good again',
     "        if self.state == SELF_CHECK:\n            self.tick_self_check(inputs)",
     "        if self.state == FAULT and self.trail and not drive_safety_failures(inputs):\n            self.begin_return('recovered')\n        elif self.state == SELF_CHECK:\n            self.tick_self_check(inputs)"),
    ('M9', CORE, 'return_home leaves a fault although driving is not safe',
     "            elif self.state == FAULT and self.trail and not drive_safety_failures(inputs):", "            elif self.state == FAULT and self.trail:"),
    ('M9', CORE, 'return_home leaves a fault with no trail to follow',
     "            elif self.state == FAULT and self.trail and not drive_safety_failures(inputs):",
     "            elif self.state == FAULT and not drive_safety_failures(inputs):"),
    ('M10', CORE, 'abort is ignored on the way home',
     "            if self.state in (SELF_CHECK,) + ACTIVE_STATES:", "            if self.state in (SELF_CHECK, EXPLORE, CONFIRM):"),
    ('M10/M11', CORE, 'abort turns a finished mission into a fault',
     "            if self.state in (SELF_CHECK,) + ACTIVE_STATES:", "            if self.state in (SELF_CHECK, DONE) + ACTIVE_STATES:"),
    ('M11', CORE, 'the way home is retried without limit',
     "            if self.route_failures > self.limits.route_retries:", "            if False:"),
    ('M11', CORE, 'failures are counted across stretches that were reached',
     "            self.route_id += 1\n            self.route_failures = 0\n        elif result[1] == ROUTE_FAILED:",
     "            self.route_id += 1\n        elif result[1] == ROUTE_FAILED:"),
    ('M11', CORE, 'a finished mission can be started again without reset',
     "            if self.state == IDLE:\n                self.state = SELF_CHECK", "            if self.state in (IDLE, DONE):\n                self.state = SELF_CHECK"),
    ('M11', CORE, 'the map is not saved when home is reached',
     "                self.reason = 'home reached'\n                return True", "                self.reason = 'home reached'\n                return False"),
    ('M11/M7', CORE, 'a result for an old route counts',
     "        if result is None or result[0] != self.route_id:", "        if result is None:"),
    ('M12', CORE, 'a log row is written at every tick',
     "        if self.last_row_ms is not None and inputs.now_ms - self.last_row_ms < self.limits.log_period_ms:\n            return None\n", ""),
    ('M12', CORE, 'the log carries a tether length although no tether is installed',
     "               inputs.tether_out_m if inputs.tether_installed else None)", "               inputs.tether_out_m)"),
    ('M12', CORE, 'the log rounds the position to whole metres',
     "    return Row(inputs.now_ms, state, inputs.pose[0], inputs.pose[1], inputs.battery_mv,",
     "    return Row(inputs.now_ms, state, round(inputs.pose[0]), round(inputs.pose[1]), inputs.battery_mv,"),
    ('M13', NODE, 'the mission node gets a client for the arm service',
     "        self.map_saver = self.create_client(SaveMap, '/slam_toolbox/save_map')\n",
     "        self.map_saver = self.create_client(SaveMap, '/slam_toolbox/save_map')\n        self.arm = self.create_client(Trigger, '/base/arm')\n"),
    ('M13', NODE, 'the mission node can write to the base command topic',
     "        self.status = self.create_publisher(String, '/mission/status', 10)\n",
     "        self.status = self.create_publisher(String, '/mission/status', 10)\n        self.base = self.create_publisher(String, '/base/command', 10)\n"),
]


def main():
    all_rejected = True
    for laws, file_name, what, old, new in MUTANTS:
        assert SOURCES[file_name].count(old) == 1, 'mutant target not found exactly once: ' + what
        mutant_dir = tempfile.mkdtemp()
        for name, source in SOURCES.items():
            with open(os.path.join(mutant_dir, name), 'w') as handle:
                handle.write(source.replace(old, new) if name == file_name else source)
        run = subprocess.run(
            [sys.executable, os.path.join(HERE, 'check_laws.py'), '--core-dir', mutant_dir, '--depth', '3', '--random-events', '300000'],
            capture_output=True, text=True)
        shutil.rmtree(mutant_dir)
        first_line = (run.stderr.strip().splitlines() or ['(no message)'])[0]
        blamed = first_line.split(' violated')[0]
        if run.returncode == 0:
            print('%-6s SURVIVED   %s' % (laws, what))
            all_rejected = False
        elif blamed not in laws.split('/'):
            print('%-6s WRONG LAW  %-70s -> %s' % (laws, what, first_line[:120]))
            all_rejected = False
        else:
            print('%-6s rejected   %-70s -> %s' % (laws, what, first_line[:120]))
    print('ALL %d PLANTED BUGS REJECTED BY THEIR OWN LAW' % len(MUTANTS) if all_rejected else 'SOME PLANTED BUGS WERE NOT REJECTED BY THEIR LAW')
    return 0 if all_rejected else 1


if __name__ == '__main__':
    sys.exit(main())
