"""Single-axis bench tests, for checking and tuning one controller at a time.

* HeadingTest: locks the heading at arming, drives slowly forward and holds the
  heading with the heading PID. Vertical command is neutral (z = 500), so the
  vertical thrusters only make ArduSub's small levelling corrections in
  STABILIZE, and stay off in MANUAL. Push the vehicle sideways: it should turn
  back to the locked heading.
* DepthTest: holds a target depth with the depth PID only (no forward, no
  yaw command). Push the vehicle deeper or lift it: it should return.

    COUNTDOWN -> ARM -> RUN (duration_s) -> DONE      any fault -> ABORT

Same safety as the mission: nothing arms before GO + countdown, kill file,
signals, heartbeat/attitude loss, external disarm, tilt, max depth and a hard
timeout. The depth test also aborts if the depth reading goes stale.
"""
from __future__ import annotations

import csv
import math
import os

from .config import Config
from .control import DepthController, HeadingController, tilt_fault, wrap180

FINISHED = ("DONE", "ABORT")


class BenchTest:
    kind = "?"

    def __init__(self, cfg: Config, vehicle, duration_s: float, flight_mode: str,
                 log=print, csv_path: str | None = None, print_hz: float = 2.0):
        self.cfg, self.v, self.log = cfg, vehicle, log
        self.duration_s, self.flight_mode = duration_s, flight_mode
        self.tilt_ref = None      # (roll, pitch) just before arming
        self.state, self.state_t = "COUNTDOWN", 0.0
        self.t0 = self.arm_t = self.last_t = None
        self.reason = ""
        self.stop_requested = False
        self._print_every, self._last_print = 1.0 / print_hz, -1e9
        self._csv = None
        if csv_path:
            os.makedirs(os.path.dirname(csv_path) or ".", exist_ok=True)
            self._csv_fh = open(csv_path, "w", newline="")
            self._csv = csv.writer(self._csv_fh)
            self._csv.writerow(["t", "state", "depth", "depth_sp", "heading", "heading_sp",
                                "fwd", "vert", "yaw", "roll", "pitch", "armed"])

    # --- hooks for the two tests ---
    def on_armed(self, now: float) -> None: ...
    def control(self, dt: float) -> tuple[float, float, float]:
        """Return (forward, vertical_down, yaw)."""
        raise NotImplementedError
    def status(self) -> str:
        raise NotImplementedError
    def setpoints(self) -> tuple[float, float]:
        return float("nan"), float("nan")
    needs_depth = False

    # ------------------------------------------------------------------
    def _enter(self, state: str, now: float) -> None:
        self.log(f"[{now - self.t0:6.1f}s] {self.state} -> {state}")
        self.state, self.state_t = state, now

    def abort(self, reason: str, now: float) -> None:
        if self.state in FINISHED:
            return
        self.reason = reason
        self.log(f"ABORT: {reason}")
        self._enter("ABORT", now)
        self.v.disarm()

    def _safety(self, now: float) -> str | None:
        c, s = self.cfg.safety, self.v.state
        if self.stop_requested:
            return "operator stop (signal)"
        if os.path.exists(c.kill_file):
            return f"kill file {c.kill_file} present"
        if self.state == "COUNTDOWN":
            return None
        if now - s.hb_t > c.heartbeat_timeout_s:
            return "lost Pixhawk heartbeat"
        if now - s.att_t > c.sensor_timeout_s:
            return "attitude stale"
        if self.needs_depth and now - s.depth_t > c.sensor_timeout_s:
            return "depth sensor stale"
        if self.arm_t is not None and not s.armed and now - self.arm_t > 1.0:
            return "vehicle disarmed (physical kill switch or autopilot failsafe)"
        if not math.isnan(s.depth) and s.depth > c.max_depth_m:
            return f"depth {s.depth:.2f} m beyond max {c.max_depth_m} m"
        tilt = tilt_fault(s.roll, s.pitch, self.tilt_ref, c.max_tilt_deg)
        if tilt:
            return tilt
        if self.arm_t is not None and now - self.arm_t > self.duration_s + 5.0:
            return "test timeout"
        return None

    def step(self, now: float) -> str:
        if self.t0 is None:
            self.t0 = self.state_t = self.last_t = now
            self.log(f"GO received. Arming in {self.cfg.mission.start_delay_s:.0f}s. "
                     f"Kill: Ctrl-C or `touch {self.cfg.safety.kill_file}`")
        if self.state in FINISHED:
            return self.state
        dt = max(1e-3, min(0.2, now - self.last_t))
        self.last_t = now
        fault = self._safety(now)
        if fault:
            self.abort(fault, now)
            return self.state

        if self.state == "COUNTDOWN":
            self.v.neutral()
            if now - self.state_t >= self.cfg.mission.start_delay_s:
                self.tilt_ref = (self.v.state.roll, self.v.state.pitch)
                self._enter("ARM", now)
            return self.state

        if self.state == "ARM":
            if not self.v.set_mode(self.flight_mode):
                self.abort(f"could not set mode {self.flight_mode}", now)
                return self.state
            if not self.v.arm(self.cfg.safety.arm_timeout_s):
                self.abort("arming refused by autopilot (check its pre-arm messages)", now)
                return self.state
            self.arm_t = now
            self.on_armed(now)
            self._enter("RUN", now)
            return self.state

        # RUN
        if now - self.state_t >= self.duration_s:
            self._enter("DONE", now)
            self.log("test complete; disarming")
            self.v.disarm()
            return self.state
        fwd, vert, yaw = self.control(dt)
        self.v.send_control(forward=fwd, vertical_down=vert, yaw=yaw)
        s = self.v.state
        if now - self._last_print >= self._print_every:
            self._last_print = now
            self.log(f"[{now - self.t0:6.1f}s] {self.status()}")
        if self._csv:
            dsp, hsp = self.setpoints()
            self._csv.writerow([f"{now - self.t0:.3f}", self.state, f"{s.depth:.3f}", f"{dsp:.3f}",
                                f"{s.heading:.1f}", f"{hsp:.1f}", f"{fwd:.2f}", f"{vert:.3f}",
                                f"{yaw:.3f}", f"{s.roll:.1f}", f"{s.pitch:.1f}", int(s.armed)])
        return self.state

    def close(self) -> None:
        if self._csv:
            self._csv_fh.close()


class HeadingTest(BenchTest):
    """Slow forward with heading hold; vertical command neutral."""
    kind = "heading"

    def __init__(self, cfg: Config, vehicle, forward_power: float = 0.2, **kw):
        super().__init__(cfg, vehicle, **kw)
        self.forward_power = forward_power
        self.heading = HeadingController(cfg.heading)
        self._yaw = 0.0

    def on_armed(self, now: float) -> None:
        self.heading.hold(self.v.state.heading)
        self.log(f"armed. heading locked at {self.heading.setpoint:.1f} deg, forward {self.forward_power:.2f}. "
                 "Push the vehicle sideways and watch it turn back.")

    def control(self, dt: float):
        s = self.v.state
        self._yaw = self.heading.update(s.heading, s.yaw_rate, dt)
        return self.forward_power, 0.0, self._yaw

    def setpoints(self):
        return float("nan"), self.heading.setpoint

    def status(self) -> str:
        s = self.v.state
        err = wrap180(self.heading.setpoint - s.heading)
        return (f"heading {s.heading:6.1f}  locked {self.heading.setpoint:6.1f}  error {err:+6.1f} deg  "
                f"yaw cmd {self._yaw:+.2f}  (+ = turning right)")


class DepthTest(BenchTest):
    """Depth hold only: no forward, no yaw command."""
    kind = "depth"
    needs_depth = True

    def __init__(self, cfg: Config, vehicle, target_m: float, **kw):
        super().__init__(cfg, vehicle, **kw)
        self.depth = DepthController(cfg.depth)
        self.depth.target = target_m
        self._vert = 0.0

    def on_armed(self, now: float) -> None:
        self.depth.reset(max(0.0, self.v.state.depth))
        self.log(f"armed. holding {self.depth.target:.2f} m (setpoint ramps at "
                 f"{self.cfg.depth.descent_rate_mps} m/s). Push it deeper or lift it and watch it return.")

    def control(self, dt: float):
        s = self.v.state
        self._vert = self.depth.update(s.depth, s.depth_rate, dt)
        return 0.0, self._vert, 0.0

    def setpoints(self):
        return self.depth.setpoint, float("nan")

    def status(self) -> str:
        s = self.v.state
        return (f"depth {s.depth:5.2f} m  setpoint {self.depth.setpoint:5.2f}  target {self.depth.target:4.2f}  "
                f"error {self.depth.setpoint - s.depth:+.2f}  vert cmd {self._vert:+.2f}  (+ = push down)")
