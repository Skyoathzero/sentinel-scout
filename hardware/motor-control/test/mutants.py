#!/usr/bin/env python3
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
CORE_SOURCE = open(os.path.join(HERE, '..', 'sentinel_motor', 'control_core.h')).read()
MUTANT_DEPTH = '3'
MUTANT_RANDOM_EVENTS = '200000'

PLANTED_BUGS = [
    ('L1', 'disarm leaves STBY high', [
        ('  c.mode = DISARMED;\n  c.stby = 0;', '  c.mode = DISARMED;\n  c.stby = 1;')]),
    ('L2', 'a V command arms a disarmed core', [
        ('    if (c.mode == DISARMED) { say(reply, rn, "ERR DISARMED"); return; }\n    if (c.mode == OPEN_LOOP || c.mode == BRAKING) { say(reply, rn, "ERR BUSY"); return; }\n    int32_t l, r, ms = 0;',
         '    if (c.mode == OPEN_LOOP || c.mode == BRAKING) { say(reply, rn, "ERR BUSY"); return; }\n    int32_t l, r, ms = 0;')]),
    ('L2', 'BRAKE is accepted while disarmed', [
        ('    if (c.mode == DISARMED) { say(reply, rn, "ERR DISARMED"); return; }\n    if (c.mode == BRAKING) { say(reply, rn, "ERR BUSY"); return; }',
         '    if (c.mode == BRAKING) { say(reply, rn, "ERR BUSY"); return; }')]),
    ('L3', 'the watchdog never fires', [
        ('  if (c.mode != DISARMED && (int32_t)(now_ms - c.deadline_ms) >= 0)',
         '  if (false && c.mode != DISARMED && (int32_t)(now_ms - c.deadline_ms) >= 0)')]),
    ('L3', 'RUN accepts any duration', [
        ('if (is_run && !parse_int(t[3], 1, (int32_t)MAX_RUN_MS, &ms))', 'if (is_run && !parse_int(t[3], 1, 999999, &ms))')]),
    ('L4', 'open loop drives with no direction set', [
        ('  c.dir[s] = d;\n  for (int i = WHEELS_PER_SIDE * s; i < WHEELS_PER_SIDE * (s + 1); ++i) {\n    const int32_t magnitude',
         '  c.dir[s] = 0; (void)d;\n  for (int i = WHEELS_PER_SIDE * s; i < WHEELS_PER_SIDE * (s + 1); ++i) {\n    const int32_t magnitude')]),
    ('L4', 'the closed-loop clamp and the final clamp are both missing', [
        ('    if (u > (float)PWM_MAX) { u = (float)PWM_MAX; if (e > 0.0f) integ = c.integ[i]; }\n', ''),
        ('  if (limited > (float)PWM_MAX) limited = (float)PWM_MAX;\n', '')]),
    ('L5', 'an out-of-range speed is accepted', [
        ('if (!parse_int(t[1], -MAX_SPEED_MM_S, MAX_SPEED_MM_S, &l) ||', 'if (!parse_int(t[1], -9999, 9999, &l) ||')]),
    ('L5', 'a rejected PWM line still changes the state', [
        ('tok_eq(t[0], "PWM")) {\n    if (c.mode == DISARMED) { say(reply, rn, "ERR DISARMED"); return; }\n    if (c.mode != ARMED_IDLE) { say(reply, rn, "ERR BUSY"); return; }',
         'tok_eq(t[0], "PWM")) {\n    if (c.mode == DISARMED) { say(reply, rn, "ERR DISARMED"); return; }\n    if (c.mode != ARMED_IDLE) { c.target[0] = 1.0f; say(reply, rn, "ERR BUSY"); return; }')]),
    ('L5', 'a rejected Q line still changes the state', [
        ('    if (!parse_int(t[1], 1, WHEEL_COUNT, &wheel)) { say(reply, rn, "ERR RANGE"); return; }\n    const int i = wheel - 1;',
         '    if (!parse_int(t[1], 1, WHEEL_COUNT, &wheel)) { c.telemetry = 1; say(reply, rn, "ERR RANGE"); return; }\n    const int i = wheel - 1;')]),
    ('L6', 'the ramp limiter is bypassed', [
        ('  if (diff > ramp_step) diff = ramp_step;\n  if (diff < -ramp_step) diff = -ramp_step;', '  (void)ramp_step;')]),
    ('L7', 'the stall guard never trips', [
        ('      if (c.stall_ms[i] >= STALL_MS) {', '      if (false && c.stall_ms[i] >= STALL_MS) {')]),
    ('L8', 'one quadrature table entry is wrong', [
        ('{0, -1, +1, 0, +1, 0, 0, -1, -1, 0, 0, +1, 0, +1, -1, 0}', '{0, -1, +1, 0, +1, 0, 0, -1, -1, 0, 0, -1, 0, +1, -1, 0}')]),
    ('L9', 'there is no settle window after ARM', [
        ('  if (c.mode == ARMED_IDLE || c.mode == BRAKING || settling_after_arm(c, now_ms)) {',
         '  if (c.mode == ARMED_IDLE || c.mode == BRAKING) {')]),
    ('L9', 'the settle window is 100 ms instead of 250 ms', [
        ('static const uint32_t ARM_SETTLE_MS = 250;', 'static const uint32_t ARM_SETTLE_MS = 100;')]),
    ('L9', 'open-loop duty jumps straight to the commanded value (version 1 behaviour)', [
        ('    c.duty[i] = risen_duty(c.duty[i], wanted, rise_step);', '    c.duty[i] = (uint16_t)wanted; (void)rise_step;')]),
    ('L9', 'closed-loop duty is not rise-limited', [
        ('    c.duty[i] = risen_duty(c.duty[i], u, rise_step);', '    c.duty[i] = (uint16_t)(u + 0.5f);')]),
    ('L9', 'duty rises twice as fast as allowed', [
        ('static const float DUTY_RISE_PER_S = 2046.0f;', 'static const float DUTY_RISE_PER_S = 4092.0f;')]),
    ('L9', 'a late tick takes a bigger step', [
        ('dt_ms < LONGEST_RISE_INTERVAL_MS ? dt_ms : LONGEST_RISE_INTERVAL_MS;', 'dt_ms;')]),
    ('L9', 'a V line raises a duty by itself', [
        ('    c.mode = VELOCITY;\n    c.target[0] = (float)l; c.target[1] = (float)r;',
         '    c.mode = VELOCITY;\n    if (c.dir[0] != 0) c.duty[0] = PWM_MAX;\n    c.target[0] = (float)l; c.target[1] = (float)r;')]),
    ('L9', 'a reversal keeps driving', [
        ('    if (d == 0 || reversing) { c.duty[i] = 0; c.integ[i] = 0; continue; }', '    if (d == 0) { c.duty[i] = 0; c.integ[i] = 0; continue; }')]),
    ('L10', 'phase B edges are not reported', [
        ('return (uint8_t)((prev ^ cur) & BOTH_PHASE_BITS); }', 'return (uint8_t)((prev ^ cur) & PHASE_A_BIT); }')]),
    ('L10', 'the two phases are swapped', [
        ('static const uint8_t PHASE_A_BIT = 2;\nstatic const uint8_t PHASE_B_BIT = 1;', 'static const uint8_t PHASE_A_BIT = 1;\nstatic const uint8_t PHASE_B_BIT = 2;')]),
    ('L11', 'the brake output stays on after disarming', [
        ('  c.stby = 0;\n  c.brake = 0;', '  c.stby = 0;')]),
    ('L11', 'the brake holds for 10 s instead of 0.5 s', [
        ('    c.deadline_ms = now_ms + BRAKE_HOLD_MS;', '    c.deadline_ms = now_ms + MAX_RUN_MS;')]),
    ('L11', 'BRAKE does not set the brake output', [
        ('    c.mode = BRAKING; c.brake = 1; c.timed_run = 1;', '    c.mode = BRAKING; c.timed_run = 1;')]),
    ('L11', 'BRAKE leaves the direction outputs set', [
        ('    release_all_drive(c);\n    c.mode = BRAKING;', '    for (int i = 0; i < WHEEL_COUNT; ++i) c.duty[i] = 0;\n    c.mode = BRAKING;')]),
    ('L12', 'M also drives the other wheel of the side', [
        ('    c.open_pct[wheel - 1] = (int16_t)pct;', '    c.open_pct[wheel - 1] = (int16_t)pct; c.open_pct[(wheel - 1) ^ 1] = (int16_t)pct;')]),
    ('L12', 'PWM drives the two wheels of a side unevenly', [
        ('    c.open_pct[0] = (int16_t)l; c.open_pct[1] = (int16_t)l;', '    c.open_pct[0] = (int16_t)l; c.open_pct[1] = (int16_t)(l / 2);')]),
    ('L12', 'open-loop duty uses the wrong scale', [
        ('(magnitude * (int32_t)PWM_MAX) / MAX_OPEN_LOOP_PERCENT);', '(magnitude * (int32_t)PWM_MAX) / 50);')]),
]


def planted(source, edits, description):
    for old, new in edits:
        assert source.count(old) == 1, 'planted bug target not found exactly once: %s' % description
        source = source.replace(old, new)
    return source


def first_violation(checker_output):
    lines = checker_output.strip().splitlines()
    return lines[0] if lines else '(no message)'


def main():
    every_bug_rejected_by_its_law = True
    for law, description, edits in PLANTED_BUGS:
        workdir = tempfile.mkdtemp()
        try:
            with open(os.path.join(workdir, 'control_core.h'), 'w') as mutated:
                mutated.write(planted(CORE_SOURCE, edits, description))
            checker = os.path.join(workdir, 'checker')
            build = subprocess.run(['c++', '-std=c++17', '-O2', '-I', workdir, os.path.join(HERE, 'test_core.cpp'), '-o', checker],
                                   capture_output=True, text=True)
            if build.returncode != 0:
                print('%-4s BUILD FAILED  %s\n%s' % (law, description, build.stderr[:400]))
                every_bug_rejected_by_its_law = False
                continue
            run = subprocess.run([checker, MUTANT_DEPTH, MUTANT_RANDOM_EVENTS], capture_output=True, text=True)
            message = first_violation(run.stderr)
            if run.returncode == 0:
                print('%-4s SURVIVED      %s' % (law, description))
                every_bug_rejected_by_its_law = False
            elif ('LAW %s VIOLATED' % law) not in message:
                print('%-4s WRONG LAW     %s -> %s' % (law, description, message[:150]))
                every_bug_rejected_by_its_law = False
            else:
                detail = message.split('): ', 1)[-1]
                print('%-4s rejected      %-62s -> %s' % (law, description, detail[:70]))
        finally:
            shutil.rmtree(workdir)
    print('ALL %d PLANTED BUGS REJECTED BY THEIR OWN LAW' % len(PLANTED_BUGS) if every_bug_rejected_by_its_law
          else 'SOME PLANTED BUGS WERE NOT REJECTED BY THEIR LAW')
    return 0 if every_bug_rejected_by_its_law else 1


if __name__ == '__main__':
    sys.exit(main())
