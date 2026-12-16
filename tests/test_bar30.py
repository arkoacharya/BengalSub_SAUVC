"""Bar30 (MS5837-30BA) driver against a fake I2C bus, and the I2C depth path in MavVehicle."""
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from auv.bar30 import Bar30, Bar30Reader, compute_02ba, compute_30ba, crc4   # noqa: E402

# Example from the MS5837-30BA datasheet: 3999.8 mbar, 19.81 C (after second-order correction)
DATASHEET_C = [0, 34982, 36352, 20328, 22354, 26646, 26146]
D1, D2 = 4958179, 6815414
D1_SURFACE = 4510346          # same sensor, ~1013 hPa
# Example from the MS5837-02BA datasheet: 1100.02 mbar, 20.00 C
C_02BA = [0, 46372, 43981, 29059, 27842, 31553, 28165]
D1_02, D2_02 = 6465444, 8077636
QUIET = dict(log=lambda *_: None)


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

    def test_02ba_datasheet_example(self):
        p, t = compute_02ba(C_02BA, D1_02, D2_02)
        self.assertAlmostEqual(p, 1100.02, delta=0.05)
        self.assertAlmostEqual(t, 20.00, delta=0.01)

    def test_auto_detects_30ba(self):
        s = Bar30(smbus=FakeBus(prom_with_crc(DATASHEET_C), d1=D1_SURFACE), **QUIET)
        s.init()
        self.assertEqual(s.model, "30ba")
        self.assertAlmostEqual(s.read()[0], 1013.0, delta=0.1)

    def test_auto_detects_02ba(self):
        # C1 = 46372 here; the real sensor that showed C1 = 40667 is caught the same way
        s = Bar30(smbus=FakeBus(prom_with_crc(C_02BA), d1=D1_02, d2=D2_02), **QUIET)
        s.init()
        self.assertEqual(s.model, "02ba")
        self.assertAlmostEqual(s.read()[0], 1100.02, delta=0.05)

    def test_auto_refuses_when_neither_is_plausible(self):
        s = Bar30(smbus=FakeBus(prom_with_crc(DATASHEET_C)), **QUIET)   # 4000 hPa: 40 m deep
        with self.assertRaises(RuntimeError):
            s.init()

    def test_driver_reads_prom_and_converts(self):
        s = Bar30(smbus=FakeBus(prom_with_crc(DATASHEET_C)), model="30ba")
        s.init()
        p, t = s.read()
        self.assertAlmostEqual(p, 3999.8, delta=0.1)

    def test_bad_crc_rejected(self):
        prom = prom_with_crc(DATASHEET_C)
        prom[3] ^= 0x0100
        with self.assertRaises(RuntimeError):
            Bar30(smbus=FakeBus(prom), model="30ba").init()

    def test_reader_thread(self):
        r = Bar30Reader(Bar30(smbus=FakeBus(prom_with_crc(DATASHEET_C)), model="30ba"), **QUIET).start()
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



class FlakyBus(FakeBus):
    """Every call fails with ETIMEDOUT while `dead` is True (a stuck or noisy bus)."""
    def __init__(self, *a, dead=False, **k):
        super().__init__(*a, **k)
        self.dead, self.closed = dead, False

    def _check(self):
        if self.dead:
            raise TimeoutError(110, "Connection timed out")

    def write_byte(self, addr, cmd):
        self._check(); super().write_byte(addr, cmd)

    def read_word_data(self, addr, reg):
        self._check(); return super().read_word_data(addr, reg)

    def read_i2c_block_data(self, addr, reg, n):
        self._check(); return super().read_i2c_block_data(addr, reg, n)

    def close(self):
        self.closed = True


class TestBar30Recovery(unittest.TestCase):
    def setUp(self):
        self.prom = prom_with_crc(DATASHEET_C)

    def test_start_retries_with_a_fresh_bus(self):
        buses = [FlakyBus(self.prom, d1=D1_SURFACE, dead=True), FlakyBus(self.prom, d1=D1_SURFACE, dead=True),
                 FlakyBus(self.prom, d1=D1_SURFACE)]
        made = iter(buses)
        s = Bar30(bus_factory=lambda: next(made), **QUIET)
        s.init_with_retry(attempts=5, first_delay=0.001)
        self.assertEqual(s.model, "30ba")
        self.assertIs(s.bus, buses[2])
        self.assertTrue(buses[0].closed and buses[1].closed)

    def test_start_gives_up_with_advice(self):
        s = Bar30(bus_factory=lambda: FlakyBus(self.prom, dead=True), **QUIET)
        with self.assertRaises(RuntimeError) as ctx:
            s.init_with_retry(attempts=3, first_delay=0.001)
        self.assertIn("i2cdetect", str(ctx.exception))

    def test_reader_reconnects_mid_run(self):
        first = FlakyBus(self.prom, d1=D1_SURFACE)
        later = []

        def factory():
            later.append(FlakyBus(self.prom, d1=D1_SURFACE))
            return later[-1]
        s = Bar30(smbus=first, bus_factory=factory, model="30ba", **QUIET)
        r = Bar30Reader(s, **QUIET).start()
        time.sleep(0.1)
        first.dead = True                      # bus stuck mid-run
        t_dead = time.monotonic()
        time.sleep(0.6)
        r.close()
        self.assertGreaterEqual(r.reconnects, 1)
        self.assertGreater(r.latest()[2], t_dead)    # fresh samples after the reconnect


if __name__ == "__main__":
    unittest.main()
