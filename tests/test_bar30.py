"""Bar30 (MS5837-30BA) driver against a fake I2C bus, and the I2C depth path in MavVehicle."""
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from auv.bar30 import Bar30, Bar30Reader, compute_30ba, crc4   # noqa: E402

# Example from the MS5837-30BA datasheet: 3999.8 mbar, 19.81 C (after second-order correction)
DATASHEET_C = [0, 34982, 36352, 20328, 22354, 26646, 26146]
D1, D2 = 4958179, 6815414


def prom_with_crc(c):
    c = list(c)
    c[0] = (crc4(c) << 12) | (c[0] & 0x0FFF)
    return c


class FakeBus:
    def __init__(self, prom, d1=D1, d2=D2):
        self.prom, self.d1, self.d2, self.pending = prom, d1, d2, None

    def write_byte(self, addr, cmd):
        assert addr == 0x76
        if 0x40 <= cmd <= 0x4A:
            self.pending = self.d1
        elif 0x50 <= cmd <= 0x5A:
            self.pending = self.d2

    def read_word_data(self, addr, reg):
        w = self.prom[(reg - 0xA0) // 2]
        return ((w & 0xFF) << 8) | (w >> 8)       # SMBus returns little-endian

    def read_i2c_block_data(self, addr, reg, n):
        v = self.pending
        return [(v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF]


class TestBar30(unittest.TestCase):
    def test_datasheet_example(self):
        p, t = compute_30ba(DATASHEET_C, D1, D2)
        self.assertAlmostEqual(p, 3999.8, delta=0.1)
        self.assertAlmostEqual(t, 19.81, delta=0.01)

    def test_driver_reads_prom_and_converts(self):
        s = Bar30(smbus=FakeBus(prom_with_crc(DATASHEET_C)))
        s.init()
        p, t = s.read()
        self.assertAlmostEqual(p, 3999.8, delta=0.1)

    def test_bad_crc_rejected(self):
        prom = prom_with_crc(DATASHEET_C)
        prom[3] ^= 0x0100
        with self.assertRaises(RuntimeError):
            Bar30(smbus=FakeBus(prom)).init()

    def test_reader_thread(self):
        r = Bar30Reader(Bar30(smbus=FakeBus(prom_with_crc(DATASHEET_C))), log=lambda *_: None).start()
        try:
            end = time.monotonic() + 2
            while r.latest() is None and time.monotonic() < end:
                time.sleep(0.01)
            p, t, ts = r.latest()
            self.assertAlmostEqual(p, 3999.8, delta=0.1)
        finally:
            r.close()


class FakeReader:
    def __init__(self):
        self.sample = (1013.0, 20.0, 1.0)

    def latest(self):
        return self.sample


class TestI2CDepthPath(unittest.TestCase):
    def test_vehicle_uses_i2c_samples(self):
        try:
            from auv.vehicle import MavVehicle, G
            from auv.config import LinkCfg
        except ImportError:
            self.skipTest("pymavlink not installed")
        r = FakeReader()
        v = MavVehicle(LinkCfg(), 997.0, log=lambda *_: None, depth_mode="companion", depth_reader=r)
        v.surface_hpa = 1013.0
        r.sample = (1013.0 + 0.45 * 997 * G / 100, 20.0, 2.0)
        v._last_i2c_t = 0.0
        # poll() without a MAVLink link: feed the reader path directly
        sample = r.latest()
        v._on_pressure(sample[0], sample[2])
        self.assertAlmostEqual(v.state.depth, 0.45, places=3)
        self.assertEqual(v.state.depth_t, 2.0)


if __name__ == "__main__":
    unittest.main()
