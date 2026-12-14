"""Blue Robotics Bar30 (MS5837-30BA) read directly over the onboard computer's I2C.

Wiring (Bar30 cable -> 40-pin header, same on a Raspberry Pi and a Jetson):
    red   -> 3.3 V (pin 1)     black -> GND (pin 6)
    green -> SCL   (pin 5)     white -> SDA (pin 3)

The sensor answers at address 0x76. Find the bus with `i2cdetect -y -r <bus>`:
Raspberry Pi = 1; Jetson Nano = 1; Jetson Orin Nano / AGX Orin = 7; Xavier NX = 8.

A background thread reads the sensor continuously (about 45 Hz at OSR 4096) so
the 20 Hz control loop never waits on the I2C conversion time. The maths follows
the MS5837-30BA datasheet (first and second order compensation), as in Blue
Robotics' ms5837-python.
"""
from __future__ import annotations

import threading
import time

ADDR = 0x76
_RESET = 0x1E
_ADC_READ = 0x00
_PROM_READ = 0xA0
_CONVERT_D1 = 0x40   # + 2*osr
_CONVERT_D2 = 0x50   # + 2*osr
OSR_4096 = 4
# PROM C1 (pressure sensitivity) ranges, from Blue Robotics / ArduPilot model detection
_SENS_30BA = (26000, 37000)


def crc4(prom: list[int]) -> int:
    """CRC4 of the 7 PROM words, per the datasheet (CRC is the top 4 bits of word 0)."""
    n = [prom[0] & 0x0FFF] + list(prom[1:7]) + [0]
    rem = 0
    for i in range(16):
        rem ^= (n[i >> 1] & 0x00FF) if i % 2 else (n[i >> 1] >> 8)
        for _ in range(8):
            rem = ((rem << 1) ^ 0x3000) if rem & 0x8000 else (rem << 1)
    return (rem >> 12) & 0x000F


def compute_30ba(c: list[int], d1: int, d2: int) -> tuple[float, float]:
    """Raw ADC values -> (pressure hPa, temperature degC) for the 30BA."""
    dt = d2 - c[5] * 256
    sens = c[1] * 32768 + (c[3] * dt) / 256
    off = c[2] * 65536 + (c[4] * dt) / 128
    temp = 2000 + dt * c[6] / 8388608
    if temp < 2000:
        ti = 3 * dt * dt / 8589934592
        offi = 3 * (temp - 2000) ** 2 / 2
        sensi = 5 * (temp - 2000) ** 2 / 8
        if temp < -1500:
            offi += 7 * (temp + 1500) ** 2
            sensi += 4 * (temp + 1500) ** 2
    else:
        ti = 2 * dt * dt / 137438953472
        offi = (temp - 2000) ** 2 / 16
        sensi = 0
    off2, sens2 = off - offi, sens - sensi
    pressure_mbar = ((d1 * sens2) / 2097152 - off2) / 8192 / 10.0
    return pressure_mbar, (temp - ti) / 100.0


class Bar30:
    """Blocking driver. Use Bar30Reader in the control program."""

    def __init__(self, bus: int = 1, address: int = ADDR, osr: int = OSR_4096, smbus=None):
        if smbus is None:
            from smbus2 import SMBus   # imported here so the sim/tests run without it
            smbus = SMBus(bus)
        self.bus, self.addr, self.osr = smbus, address, osr
        self.prom: list[int] = []

    def init(self) -> None:
        self.bus.write_byte(self.addr, _RESET)
        time.sleep(0.01)
        prom = []
        for i in range(7):
            w = self.bus.read_word_data(self.addr, _PROM_READ + 2 * i)
            prom.append(((w & 0xFF) << 8) | (w >> 8))   # SMBus words are little-endian
        if (prom[0] >> 12) != crc4(prom):
            raise RuntimeError("Bar30 PROM CRC failed: check wiring / bus / address 0x76")
        if not _SENS_30BA[0] <= prom[1] <= _SENS_30BA[1]:
            raise RuntimeError(f"sensor at 0x{self.addr:02x} does not look like a Bar30 (MS5837-30BA); "
                               f"C1={prom[1]}. A Bar02 needs different maths.")
        self.prom = prom

    def _adc(self, cmd: int) -> int:
        self.bus.write_byte(self.addr, cmd + 2 * self.osr)
        time.sleep(2.5e-6 * 2 ** (8 + self.osr) + 0.0005)
        d = self.bus.read_i2c_block_data(self.addr, _ADC_READ, 3)
        return d[0] << 16 | d[1] << 8 | d[2]

    def read(self) -> tuple[float, float]:
        """One measurement: (pressure hPa, temperature degC)."""
        d1 = self._adc(_CONVERT_D1)
        d2 = self._adc(_CONVERT_D2)
        return compute_30ba(self.prom, d1, d2)


class Bar30Reader:
    """Reads the Bar30 in a daemon thread; latest() gives the newest sample."""

    def __init__(self, sensor: Bar30, log=print):
        self.sensor, self.log = sensor, log
        self._lock = threading.Lock()
        self._sample: tuple[float, float, float] | None = None   # (hPa, degC, monotonic t)
        self._stop = threading.Event()
        self.errors = 0
        self._thread = threading.Thread(target=self._run, name="bar30", daemon=True)

    def start(self) -> "Bar30Reader":
        self.sensor.init()
        self._thread.start()
        return self

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                p, t = self.sensor.read()
            except OSError as exc:      # I2C glitch: keep trying; the loop aborts if data goes stale
                self.errors += 1
                if self.errors in (1, 10, 100) or self.errors % 1000 == 0:
                    self.log(f"Bar30 I2C error #{self.errors}: {exc}")
                time.sleep(0.01)
                continue
            with self._lock:
                self._sample = (p, t, time.monotonic())

    def latest(self) -> tuple[float, float, float] | None:
        with self._lock:
            return self._sample

    def close(self) -> None:
        self._stop.set()
