#!/usr/bin/env python3
import argparse
import fcntl
import glob
import os
import struct
import sys
import termios
import time

MAX_PERCENT = 55
DEFAULT_PERCENT = 30
READY_LINE = "READY sentinel_motor 2 (disarmed)"
BOOT_WAIT_S = 4.0
RESET_PULSE_S = 0.15
REPLY_WAIT_S = 0.25
SPIN_MS = 2500
CHECK_MS = 1500
CHUNK_MS = 5000
MOVED_COUNTS = 200
MOTORS = {"A": 1, "B": 2, "C": 3, "D": 4}
MOTOR_NAMES = {1: "A front left", 2: "B rear left", 3: "C front right", 4: "D rear right"}
PORT_PATTERNS = ("/dev/cu.usbserial-*", "/dev/cu.SLAB_USBtoUART*", "/dev/serial/by-path/*ehci1*1.3*", "/dev/ttyUSB0")
ARMED_COMMANDS = ("M ", "PWM ", "RUN ", "V ")


class ControllerLink:
    def __init__(self, port):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            os.close(self.fd)
            sys.exit("Another program is using %s. Close it (serial monitor, other test) and try again." % port)
        attributes = termios.tcgetattr(self.fd)
        attributes[0] = attributes[1] = attributes[3] = 0
        attributes[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attributes[4] = attributes[5] = termios.B115200
        attributes[6][termios.VMIN] = 0
        attributes[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attributes)
        self.pending = b""

    def set_control_lines(self, dtr, rts):
        for bit, asserted in ((termios.TIOCM_DTR, dtr), (termios.TIOCM_RTS, rts)):
            fcntl.ioctl(self.fd, termios.TIOCMBIS if asserted else termios.TIOCMBIC, struct.pack("I", bit))

    def restart_controller(self):
        self.set_control_lines(dtr=False, rts=True)
        time.sleep(RESET_PULSE_S)
        self.set_control_lines(dtr=False, rts=False)
        deadline = time.monotonic() + BOOT_WAIT_S
        while time.monotonic() < deadline:
            if READY_LINE in self.read_lines(0.2):
                return
        sys.exit("The ESP32 did not report READY. Is the USB cable in, and is the sentinel_motor firmware on it?")

    def read_lines(self, seconds):
        lines = []
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            try:
                chunk = os.read(self.fd, 4096)
            except BlockingIOError:
                chunk = b""
            if chunk:
                self.pending += chunk
            else:
                time.sleep(0.005)
            while b"\n" in self.pending:
                raw, self.pending = self.pending.split(b"\n", 1)
                text = raw.decode("ascii", "replace").strip()
                if text:
                    lines.append(text)
        return lines

    def send(self, command, wait=REPLY_WAIT_S):
        os.write(self.fd, (command + "\n").encode("ascii"))
        return self.read_lines(wait)

    def stop(self):
        try:
            return self.send("STOP", 0.3)
        except OSError:
            return []

    def close(self):
        os.close(self.fd)

    def encoder_counts(self):
        for _ in range(3):
            for line in self.send("E"):
                fields = line.split()
                if len(fields) == 5 and fields[0] == "E":
                    try:
                        return [int(value) for value in fields[1:]]
                    except ValueError:
                        pass
        return None

    def encoder_detail(self, motor):
        for _ in range(3):
            for line in self.send("Q %d" % motor):
                pairs = dict(item.split("=", 1) for item in line.split()[2:] if "=" in item)
                if {"a", "b", "bad"} <= pairs.keys():
                    return int(pairs["a"]), int(pairs["b"]), int(pairs["bad"])
        return None

    def run_one_motor(self, motor, signed_percent, duration_ms):
        self.send("Z")
        self.send("ARM", 0.1)
        started = self.send("M %d %d %d" % (motor, signed_percent, duration_ms), 0.15)
        if "OK M" not in started:
            return None, None, started
        events = self.read_lines(duration_ms / 1000 + 0.5)
        return self.encoder_counts(), self.encoder_detail(motor), events


def find_port():
    for pattern in PORT_PATTERNS:
        matches = sorted(glob.glob(pattern))
        if matches:
            return matches[0]
    sys.exit("No ESP32 serial port found. Plug the ESP32 in by USB, or pass --port.")


def motor_number(text):
    key = text.strip().upper()
    if key in MOTORS:
        return MOTORS[key]
    if key in ("1", "2", "3", "4"):
        return int(key)
    raise argparse.ArgumentTypeError("motor must be A, B, C or D")


def motor_list(text):
    if text.strip().upper() == "ALL":
        return [1, 2, 3, 4]
    return [motor_number(part) for part in text.split(",")]


def percent_value(text):
    value = int(text)
    if not 1 <= value <= MAX_PERCENT:
        raise argparse.ArgumentTypeError("power must be 1 to %d %%" % MAX_PERCENT)
    return value


def verdict(count, detail):
    if count is None or detail is None:
        return "NO REPLY from the ESP32"
    edges_a, edges_b, invalid_steps = detail
    if abs(count) < MOVED_COUNTS and edges_a == 0 and edges_b == 0:
        return "DEAD: no encoder pulses (wheel not turning, or plug/encoder loose)"
    if edges_a == 0 or edges_b == 0:
        return "HALF: one encoder wire silent (wire A=%d, wire B=%d)" % (edges_a, edges_b)
    if invalid_steps > 0:
        return "NOISY: %d out-of-order pulses (loose or noisy encoder wire)" % invalid_steps
    if abs(count) < MOVED_COUNTS:
        return "WEAK: only %d counts (wheel barely turning)" % count
    return "OK"


def print_result(label, motor, count, detail, events):
    print("  %-14s %-9s counts=%-7s wires A/B=%-11s -> %s%s" % (
        MOTOR_NAMES[motor], label, count,
        "%d/%d" % detail[:2] if detail else "-",
        verdict(count, detail),
        "" if events in ([], ["EVT DONE"]) else "  events=%s" % events))


def command_status(link, args):
    for command in ("PING", "S", "I", "E", "G"):
        print("%-4s -> %s" % (command, " | ".join(link.send(command))))


def command_spin(link, args):
    for motor in args.motors:
        print("%s at %d %%:" % (MOTOR_NAMES[motor], args.power))
        for label, signed in (("forward", args.power), ("backward", -args.power)):
            count, detail, events = link.run_one_motor(motor, signed, args.seconds_ms)
            print_result(label, motor, count[motor - 1] if count else None, detail, events)
            time.sleep(0.4)


def command_check(link, args):
    summary = {motor: [] for motor in args.motors}
    print("Checking %s, %d rounds at %d %%, %.1f s each:" % (
        ", ".join(MOTOR_NAMES[m] for m in args.motors), args.rounds, args.power, CHECK_MS / 1000))
    plan = [("round %d" % (r + 1), m, args.power) for r in range(args.rounds) for m in args.motors]
    plan += [("backward", m, -args.power) for m in args.motors]
    for label, motor, signed in plan:
        count, detail, events = link.run_one_motor(motor, signed, CHECK_MS)
        motor_count = count[motor - 1] if count else None
        print_result(label, motor, motor_count, detail, events)
        summary[motor].append(verdict(motor_count, detail))
        time.sleep(0.4)
    print("\nSummary:")
    for motor, verdicts in summary.items():
        good = sum(1 for v in verdicts if v == "OK")
        overall = "OK" if good == len(verdicts) else ("DEAD" if good == 0 else "INTERMITTENT (loose connection)")
        print("  %-14s %d of %d runs OK -> %s" % (MOTOR_NAMES[motor], good, len(verdicts), overall))


def command_all(link, args):
    print("All four motors at %d %% for %d s. Ctrl-C stops at once." % (args.power, args.seconds))
    link.send("Z")
    deadline = time.monotonic() + args.seconds
    while time.monotonic() < deadline:
        chunk_ms = int(min(CHUNK_MS, max(1, (deadline - time.monotonic()) * 1000)))
        link.send("ARM", 0.1)
        started = link.send("PWM %d %d %d" % (args.power, args.power, chunk_ms), 0.15)
        if "OK PWM" not in started:
            print("ESP32 refused the run: %s" % started)
            return
        events = link.read_lines(chunk_ms / 1000 + 0.3)
        print("  counts A B C D = %s  %s" % (link.encoder_counts(), events))
        if any(e.startswith("EVT ") and e != "EVT DONE" for e in events):
            print("Stopped by the ESP32: %s" % events)
            return


def command_hold(link, args):
    signed = args.power if args.direction == "forward" else -args.power
    print("%s held at %d %% %s for %d s so you can measure. Ctrl-C stops at once." % (
        MOTOR_NAMES[args.motor], args.power, args.direction, args.seconds))
    deadline = time.monotonic() + args.seconds
    while time.monotonic() < deadline:
        chunk_ms = int(min(CHUNK_MS, max(1, (deadline - time.monotonic()) * 1000)))
        link.send("ARM", 0.1)
        started = link.send("M %d %d %d" % (args.motor, signed, chunk_ms), 0.15)
        if "OK M" not in started:
            print("ESP32 refused the run: %s" % started)
            return
        settle_s = min(1.0, chunk_ms / 2000)
        events = link.read_lines(settle_s)
        pins_while_running = " ".join(link.send("I"))
        events += link.read_lines(chunk_ms / 1000 - settle_s - REPLY_WAIT_S + 0.3)
        remaining = max(0, int(deadline - time.monotonic()))
        print("  %3d s left  pins: %s  count=%s" % (remaining, pins_while_running, link.encoder_counts()))
        if any(e.startswith("EVT ") and e != "EVT DONE" for e in events):
            print("Stopped by the ESP32: %s" % events)
            return


def command_hand(link, args):
    motor = args.motor
    print("Motors stay off. Turn wheel %s by hand now (%d s). Board power must be on." % (MOTOR_NAMES[motor], args.seconds))
    link.send("Z")
    deadline = time.monotonic() + args.seconds
    while time.monotonic() < deadline:
        time.sleep(1.0)
        count = link.encoder_counts()
        detail = link.encoder_detail(motor)
        print("  count=%-7s wires A/B=%-11s out-of-order=%s" % (
            count[motor - 1] if count else None,
            "%d/%d" % detail[:2] if detail else "-", detail[2] if detail else "-"))


def command_shell(link, args):
    print("Type firmware commands (see README). ARM is sent for you before M, PWM, RUN and V.")
    print("Power above %d %% is refused. Type q to quit; motors stop on exit." % MAX_PERCENT)
    while True:
        try:
            line = input("motor> ").strip().upper()
        except EOFError:
            return
        if line in ("Q", "QUIT", "EXIT"):
            return
        if not line:
            continue
        if line.startswith(("M ", "PWM ")):
            numbers = line.split()[1:]
            powers = numbers[1:2] if line.startswith("M ") else numbers[0:2]
            try:
                if any(abs(int(p)) > MAX_PERCENT for p in powers):
                    print("refused: power above %d %%" % MAX_PERCENT)
                    continue
            except ValueError:
                pass
        if line.startswith(ARMED_COMMANDS):
            link.send("ARM", 0.1)
        for reply in link.send(line, 0.4):
            print(reply)


def build_parser():
    parser = argparse.ArgumentParser(
        prog="motor_cli.py",
        description="Test the Sentinel Scout motors through the ESP32 (sentinel_motor firmware). "
                    "Wheels off the ground. Power is capped at %d %%. Ctrl-C stops the motors." % MAX_PERCENT)
    parser.add_argument("--port", help="serial port (default: found automatically)")
    commands = parser.add_subparsers(dest="command", required=True)

    commands.add_parser("status", help="restart the ESP32 and show its state; motors stay off")

    spin = commands.add_parser("spin", help="spin motors one at a time, forward then backward")
    spin.add_argument("motors", type=motor_list, help="A, B, C, D, a list like A,C, or all")
    spin.add_argument("power", type=percent_value, nargs="?", default=DEFAULT_PERCENT, help="percent, default %d" % DEFAULT_PERCENT)
    spin.add_argument("--seconds", type=float, default=SPIN_MS / 1000, help="seconds per direction, max 5")

    check = commands.add_parser("check", help="spin each motor several times and say which ones are dead or loose")
    check.add_argument("motors", type=motor_list, nargs="?", default=[1, 2, 3, 4], help="default all")
    check.add_argument("--power", type=percent_value, default=DEFAULT_PERCENT)
    check.add_argument("--rounds", type=int, default=3)

    run_all = commands.add_parser("all", help="run all four motors together, forward")
    run_all.add_argument("power", type=percent_value, nargs="?", default=DEFAULT_PERCENT)
    run_all.add_argument("seconds", type=int, nargs="?", default=10)

    hold = commands.add_parser("hold", help="keep one motor running steadily so you can measure with a multimeter")
    hold.add_argument("motor", type=motor_number)
    hold.add_argument("power", type=percent_value, nargs="?", default=50)
    hold.add_argument("seconds", type=int, nargs="?", default=30)
    hold.add_argument("--direction", choices=("forward", "backward"), default="forward")

    hand = commands.add_parser("hand", help="motors off; read one encoder while you turn the wheel by hand")
    hand.add_argument("motor", type=motor_number)
    hand.add_argument("seconds", type=int, nargs="?", default=20)

    commands.add_parser("shell", help="type firmware commands yourself")
    return parser


def main():
    args = build_parser().parse_args()
    if getattr(args, "seconds", None) is not None and args.command == "spin":
        if not 0 < args.seconds <= 5:
            sys.exit("--seconds must be between 0 and 5")
        args.seconds_ms = int(args.seconds * 1000)
    port = args.port or find_port()
    link = ControllerLink(port)
    handlers = {"status": command_status, "spin": command_spin, "check": command_check,
                "all": command_all, "hold": command_hold, "hand": command_hand, "shell": command_shell}
    try:
        print("ESP32 on %s, restarting it..." % port)
        link.restart_controller()
        handlers[args.command](link, args)
    except KeyboardInterrupt:
        print("\nCtrl-C")
    finally:
        stopped = link.stop()
        print("Motors stopped (%s)." % (" ".join(stopped) or "no reply"))
        link.close()


if __name__ == "__main__":
    main()
