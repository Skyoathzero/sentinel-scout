import fcntl, os, re, struct, sys, termios, time
import argparse
parser = argparse.ArgumentParser(description="Polls the ESP32 motor controller and counts lost or corrupted replies. Sends only E, S and PING; never ARM.")
parser.add_argument("--port", required=True)
parser.add_argument("--seconds", type=float, default=60.0)
parser.add_argument("--polls-per-second", type=float, default=20.0)
arguments = parser.parse_args()
PORT = arguments.port
SECONDS = arguments.seconds
POLL_HZ = arguments.polls_per_second
TIOCMBIS, TIOCMBIC, DTR, RTS = 0x5416, 0x5417, 0x002, 0x004
fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
a = termios.tcgetattr(fd)
a[0] = 0; a[1] = 0; a[3] = 0
a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
a[4] = a[5] = termios.B115200
a[6][termios.VMIN] = 0; a[6][termios.VTIME] = 0
termios.tcsetattr(fd, termios.TCSANOW, a)
def bits(op, mask): fcntl.ioctl(fd, op, struct.pack('I', mask))
bits(TIOCMBIC, DTR); bits(TIOCMBIS, RTS); time.sleep(0.1)
termios.tcflush(fd, termios.TCIOFLUSH); bits(TIOCMBIC, RTS)
time.sleep(1.0)
try: os.read(fd, 65536)
except BlockingIOError: pass
GOOD = re.compile(rb'^(E -?\d+ -?\d+ -?\d+ -?\d+|PONG|S mode=\d vbat_mv=-?\d+ mq_mv=-?\d+)$')
buf = b''
good = 0
bad = []
sent = 0
start = time.monotonic()
next_poll = start
next_slow = start
DRAIN_SECONDS = 0.4


def take_lines(now):
    global buf, good
    while b'\n' in buf:
        line, buf = buf.split(b'\n', 1)
        line = line.rstrip(b'\r')
        if GOOD.match(line):
            good += 1
        else:
            bad.append((round(now - start, 2), line))


while time.monotonic() - start < SECONDS + DRAIN_SECONDS:
    now = time.monotonic()
    still_asking = now - start < SECONDS
    if still_asking and now >= next_poll:
        os.write(fd, b'E\n')
        sent += 1
        next_poll += 1.0 / POLL_HZ
    if still_asking and now >= next_slow:
        os.write(fd, b'PING\nS\n')
        sent += 2
        next_slow += 1.0
    try:
        chunk = os.read(fd, 4096)
    except BlockingIOError:
        chunk = b''
    if not chunk:
        time.sleep(0.002)
        continue
    buf += chunk
    take_lines(now)
print('sent=%d good_replies=%d bad_lines=%d missing=%d over %.0f s at %.0f Hz' % (sent, good, len(bad), sent - good - len(bad), SECONDS, POLL_HZ))
for t, line in bad[:14]:
    print('  t=%6.2f len=%3d %r' % (t, len(line), line[:70]))
os.close(fd)
