import fcntl
import glob
import os
import time

from sentinel_imu import bno08x_core as core

I2C_SLAVE_REQUEST = 0x0703
IMU_BUS_SOC_ADDRESS = '2510000'
CANDIDATE_ADDRESSES = (0x4B, 0x4A)


def resolve_imu_bus_path():
    marker = '/%s.twi/' % IMU_BUS_SOC_ADDRESS
    for device in sorted(glob.glob('/sys/bus/i2c/devices/i2c-*')):
        if marker in os.path.realpath(device) + '/':
            return '/dev/' + os.path.basename(device)
    raise FileNotFoundError('40-pin I2C0 bus (%s.twi) not present; run provision-i2c-imu.sh' % IMU_BUS_SOC_ADDRESS)


def monotonic_ms():
    return int(time.monotonic() * 1000)


class Bno08xPort:
    def __init__(self, requested_reports, bus_path=None):
        self.session = core.Bno08xSession(requested_reports)
        self.bus_path = bus_path or resolve_imu_bus_path()
        self.descriptor = os.open(self.bus_path, os.O_RDWR)
        try:
            fcntl.flock(self.descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            os.close(self.descriptor)
            raise OSError('another process is already reading the IMU on %s' % self.bus_path)
        self.address = self.find_address()

    def find_address(self):
        for address in CANDIDATE_ADDRESSES:
            try:
                fcntl.ioctl(self.descriptor, I2C_SLAVE_REQUEST, address)
                os.read(self.descriptor, core.HEADER_BYTES)
                return address
            except OSError:
                continue
        os.close(self.descriptor)
        raise OSError('no BNO08x answered at 0x4b or 0x4a on %s' % self.bus_path)

    def step(self):
        now_ms = monotonic_ms()
        frame = self.session.next_write(now_ms)
        if frame is not None:
            os.write(self.descriptor, frame)
            self.session.write_done(now_ms)
        header = os.read(self.descriptor, core.HEADER_BYTES)
        wanted = self.session.read_plan(header)
        if wanted == 0:
            return None
        transfer = os.read(self.descriptor, wanted)
        return self.session.on_transfer(transfer, monotonic_ms())

    def close(self):
        os.close(self.descriptor)
