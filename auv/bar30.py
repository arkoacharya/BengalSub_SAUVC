"""Blue Robotics Bar30 (MS5837-30BA) read directly over the onboard computer's I2C.

Wiring (Bar30 cable -> 40-pin header, same on a Raspberry Pi and a Jetson):
    red   -> 3.3 V (pin 1)     black -> GND (pin 6)
    green -> SCL   (pin 5)     white -> SDA (pin 3)

The sensor answers at address 0x76. Find the bus with `i2cdetect -y -r <bus>`:
Raspberry Pi = 1; Jetson Nano = 1; Jetson Orin Nano / AGX Orin = 7; Xavier NX = 8.

Model: the Bar30 has the MS5837-30BA inside, the Bar02 the MS5837-02BA; the
two need different maths. The PROM does not say reliably which one it is (the
usual sensitivity heuristic misreads some 30BA units), so at start-up we take one
reading, convert it both ways and keep the model that gives a believable
air/surface pressure (700-1300 hPa). The wrong maths is off by a large factor.
`model` = "30ba" or "02ba" forces it.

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
MODELS = ("auto", "30ba", "02ba")
_PLAUSIBLE_HPA = (700.0, 1300.0)    # at the surface or in air, anywhere a pool can be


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


def compute_02ba(c: list[int], d1: int, d2: int) -> tuple[float, float]:
    """Raw ADC values -> (pressure hPa, temperature degC) for the 02BA (Bar02)."""
    dt = d2 - c[5] * 256
    sens = c[1] * 65536 + (c[3] * dt) / 128
    off = c[2] * 131072 + (c[4] * dt) / 64
    temp = 2000 + dt * c[6] / 8388608
    ti = offi = sensi = 0.0
    if temp < 2000:
        ti = 11 * dt * dt / 34359738368
        offi = 31 * (temp - 2000) ** 2 / 8
        sensi = 63 * (temp - 2000) ** 2 / 32
    off2, sens2 = off - offi, sens - sensi
    pressure_mbar = ((d1 * sens2) / 2097152 - off2) / 32768 / 100.0
    return pressure_mbar, (temp - ti) / 100.0


_COMPUTE = {"30ba": compute_30ba, "02ba": compute_02ba}


class Bar30:
    """Blocking driver. Use Bar30Reader in the control program."""

    def __init__(self, bus: int = 1, address: int = ADDR, osr: int = OSR_4096, smbus=None,
                 model: str = "auto", log=print, bus_factory=None):
        if model not in MODELS:
            raise ValueError(f"model must be one of {MODELS}")
        if bus_factory is None and smbus is None:
            def bus_factory():
                from smbus2 import SMBus   # imported here so the sim/tests run without it
                return SMBus(bus)
        self._factory = bus_factory            # opens a fresh handle on the I2C bus
        self.busnum = bus
        self.bus = smbus if smbus is not None else bus_factory()
        self.addr, self.osr = address, osr
        self.model, self.log = model, log
        self.prom: list[int] = []

    def reopen(self) -> None:
        """Close and reopen the I2C bus handle (clears a handle left in a bad state)."""
        if self._factory is None:
            return
        try:
            close = getattr(self.bus, "close", None)
            if close:
                close()
        except OSError:
            pass
        self.bus = self._factory()

    def init_with_retry(self, attempts: int = 6, first_delay: float = 0.3) -> None:
        """init(), retried with the bus reopened in between. I2C noise from thruster
        wiring or a marginal contact often fails one attempt and passes the next."""
        last = None
        for i in range(attempts):
            try:
                if i:
                    self.reopen()
                self.init()
                if i:
                    self.log(f"Bar30 OK on attempt {i + 1}")
                return
            except (OSError, RuntimeError) as exc:
                last = exc
                self.log(f"Bar30 start attempt {i + 1}/{attempts} failed: {exc}")
                time.sleep(min(2.0, first_delay * (i + 1)))
        raise RuntimeError(
            f"Bar30 on /dev/i2c-{self.busnum} did not answer after {attempts} attempts ({last}). "
            "Power the whole vehicle off for 10 s, check the cable (short, away from thruster/ESC "
            f"wires, dry contacts), and that `sudo i2cdetect -y {self.busnum}` shows 76.")

    def init(self) -> None:
        self.bus.write_byte(self.addr, _RESET)
        time.sleep(0.01)
        prom = []
        for i in range(7):
            w = self.bus.read_word_data(self.addr, _PROM_READ + 2 * i)
            prom.append(((w & 0xFF) << 8) | (w >> 8))   # SMBus words are little-endian
        if (prom[0] >> 12) != crc4(prom):
            raise RuntimeError("Bar30 PROM CRC failed: check wiring / bus / address 0x76")
        self.prom = prom
        if self.model == "auto":
            self.model = self._detect_model()

    def _detect_model(self) -> str:
        d1, d2 = self._adc(_CONVERT_D1), self._adc(_CONVERT_D2)
        lo, hi = _PLAUSIBLE_HPA
        results = {m: f(self.prom, d1, d2)[0] for m, f in _COMPUTE.items()}
        ok = [m for m, p in results.items() if lo <= p <= hi]
        seen = ", ".join(f"{m.upper()} maths -> {p:.0f} hPa" for m, p in results.items())
        if len(ok) != 1:
            raise RuntimeError(f"cannot tell the sensor model ({seen}). Start it in air or at the surface, "
                               "or set depth.bar30_model in config.toml.")
        self.log(f"pressure sensor is an MS5837-{ok[0].upper()} ({seen}, C1={self.prom[1]})")
        return ok[0]

    def _adc(self, cmd: int) -> int:
        self.bus.write_byte(self.addr, cmd + 2 * self.osr)
        time.sleep(2.5e-6 * 2 ** (8 + self.osr) + 0.0005)
        d = self.bus.read_i2c_block_data(self.addr, _ADC_READ, 3)
        return d[0] << 16 | d[1] << 8 | d[2]

    def read(self) -> tuple[float, float]:
        """One measurement: (pressure hPa, temperature degC)."""
        d1 = self._adc(_CONVERT_D1)
        d2 = self._adc(_CONVERT_D2)
        return _COMPUTE[self.model](self.prom, d1, d2)


class Bar30Reader:
    """Reads the Bar30 in a daemon thread; latest() gives the newest sample."""

    def __init__(self, sensor: Bar30, log=print):
        self.sensor, self.log = sensor, log
        self._lock = threading.Lock()
        self._sample: tuple[float, float, float] | None = None   # (hPa, degC, monotonic t)
        self._stop = threading.Event()
        self.errors = 0
        self.reconnects = 0
        self._thread = threading.Thread(target=self._run, name="bar30", daemon=True)

    REINIT_AFTER = 5          # consecutive read errors before reopening the bus and resetting the sensor
    REINIT_EVERY_S = 0.3      # at most this often

    def start(self) -> "Bar30Reader":
        self.sensor.init_with_retry()
        self._thread.start()
        return self

    def _run(self) -> None:
        streak, last_reinit = 0, 0.0
        while not self._stop.is_set():
            try:
                p, t = self.sensor.read()
            except (OSError, RuntimeError) as exc:   # I2C glitch: the mission aborts if data stays stale > 1 s
                self.errors += 1
                streak += 1
                if self.errors in (1, 10, 100) or self.errors % 1000 == 0:
                    self.log(f"Bar30 I2C error #{self.errors}: {exc}")
                now = time.monotonic()
                if streak >= self.REINIT_AFTER and now - last_reinit >= self.REINIT_EVERY_S:
                    last_reinit = now
                    try:
                        self.sensor.reopen()
                        self.sensor.init()      # model is already known: only reset + PROM
                        self.reconnects += 1
                        self.log(f"Bar30 reconnected after {streak} failed reads (reconnect #{self.reconnects})")
                        streak = 0
                    except (OSError, RuntimeError) as exc2:
                        if self.reconnects == 0 or streak % 50 == 0:
                            self.log(f"Bar30 reconnect failed: {exc2}")
                time.sleep(0.01)
                continue
            streak = 0
            with self._lock:
                self._sample = (p, t, time.monotonic())

    def latest(self) -> tuple[float, float, float] | None:
        with self._lock:
            return self._sample

    def close(self) -> None:
        self._stop.set()
