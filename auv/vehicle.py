"""MAVLink link to the Pixhawk (ArduSub), plus the shared vehicle state.

Depth sensor ([depth] source): "i2c" (default) reads the Bar30 on the
onboard computer's own I2C pins (auv/bar30.py); "mavlink" uses a Bar30 wired to
the Pixhawk, reported as SCALED_PRESSUREn.

Two ways to hold depth ([depth] mode):

* "companion" (default): ArduSub runs in STABILIZE; we compute depth from the
  Bar30 pressure and close the loop here with a PID, sent as MANUAL_CONTROL z.
* "autopilot": needs source "mavlink". ArduSub runs in ALT_HOLD and holds depth itself from
  the Bar30 at 400 Hz. We send the target with SET_POSITION_TARGET_GLOBAL_INT
  (only the alt field is used in ALT_HOLD) and read depth back from VFR_HUD.alt,
  which is in the same frame as that target. MANUAL_CONTROL z stays at 500
  (neutral), otherwise ArduSub treats it as pilot input and moves the target.

Heading ([heading] mode), always from the Pixhawk's ATTITUDE yaw: "companion"
(default) runs a PID here and sends MANUAL_CONTROL r; "autopilot" sends the heading target with
SET_ATTITUDE_TARGET, which ArduSub's ALT_HOLD holds itself. Forward/lateral are
always MANUAL_CONTROL.

One object owns the serial port. poll() drains every waiting message without
blocking and updates VehicleState; the mission loop reads the state and calls
send_control() every tick. No threads.
"""
from __future__ import annotations

import math
import struct
import time
from dataclasses import dataclass

from .config import LinkCfg

G = 9.80665


@dataclass
class VehicleState:
    depth: float = float("nan")      # m, positive down (from VFR_HUD or the Bar30, see depth mode)
    depth_rate: float = 0.0          # m/s, positive = going down (filtered)
    depth_t: float = 0.0             # time of last depth sample
    heading: float = float("nan")    # deg 0..360 from Pixhawk IMU/AHRS
    yaw_rate: float = 0.0            # deg/s, + = clockwise
    roll: float = 0.0                # deg
    pitch: float = 0.0               # deg
    att_t: float = 0.0
    hb_t: float = 0.0                # last Pixhawk heartbeat
    armed: bool = False
    mode: str = "?"
    pressure_hpa: float = float("nan")
    pressure_t: float = 0.0
    bar30_depth: float = float("nan")  # m, from raw Bar30 pressure; logged in both modes
    ap_alt: float = float("nan")     # VFR_HUD.alt, m (negative under water)
    ap_alt_t: float = 0.0
    servo: tuple = ()                # SERVO_OUTPUT_RAW: PWM us of outputs 1..16 (0 = not sent)
    servo_t: float = 0.0


def to_thrust_axes(forward: float, lateral: float, vertical_down: float, yaw: float):
    """Normalised commands -> MANUAL_CONTROL x, y, z, r.
    ArduSub: x/y/r are -1000..1000, z is 0..1000 with 500 = neutral and >500 = up."""
    c = lambda v: max(-1.0, min(1.0, v))
    return (int(round(1000 * c(forward))), int(round(1000 * c(lateral))),
            int(round(500 - 500 * c(vertical_down))), int(round(1000 * c(yaw))))


class MavVehicle:
    def __init__(self, cfg: LinkCfg, water_density: float, log=print, depth_mode: str = "companion",
                 depth_reader=None, tlog_path: str | None = None):
        from pymavlink import mavutil  # imported here so the sim/tests run without it
        self.mavutil = mavutil
        self.cfg = cfg
        self.rho = water_density
        self.depth_mode = depth_mode
        self.depth_reader = depth_reader        # Bar30Reader when the Bar30 is on our own I2C
        self.tlog_path = tlog_path              # record every MAVLink message here (MAVExplorer / QGC replay)
        self._tlog = None
        self._last_i2c_t = 0.0
        self.surface_alt: float | None = None   # VFR_HUD.alt at the surface (autopilot depth mode)
        self.log = log
        self.state = VehicleState()
        self.surface_hpa: float | None = None
        self._last_hb_sent = 0.0
        self._prev_depth: tuple[float, float] | None = None
        self.m = None
        self.pressure_msg = cfg.pressure_msg   # resolved by connect() when "auto"
        self.seen_pressure: dict[str, float] = {}  # every SCALED_PRESSURE* seen -> last hPa

    # ---------- connection ----------
    def connect(self, timeout: float = 15.0) -> None:
        mu = self.mavutil
        self.log(f"connecting to {self.cfg.url} ...")
        self.m = mu.mavlink_connection(self.cfg.url, baud=self.cfg.baud,
                                       source_system=self.cfg.source_system,
                                       source_component=self.cfg.source_component)
        if self.tlog_path:
            self._tlog = open(self.tlog_path, "wb")
        hb = self.m.wait_heartbeat(timeout=timeout)
        if hb is None:
            raise RuntimeError("no heartbeat from the Pixhawk; check cable/URL")
        # Lock onto the autopilot that sent this heartbeat (pymavlink may leave component 0).
        self.m.target_system, self.m.target_component = hb.get_srcSystem(), hb.get_srcComponent()
        if hb.type != mu.mavlink.MAV_TYPE_SUBMARINE:
            self.log(f"WARNING: autopilot reports MAV_TYPE {hb.type}, not SUBMARINE. Is ArduSub flashed?")
        self.log(f"heartbeat from system {self.m.target_system}, component {self.m.target_component}")
        self._request_streams()
        self._resolve_pressure_source()

    def _request_streams(self) -> None:
        mu = self.mavutil.mavlink
        ids = {"ATTITUDE": mu.MAVLINK_MSG_ID_ATTITUDE,
               "VFR_HUD": mu.MAVLINK_MSG_ID_VFR_HUD,
               "SCALED_PRESSURE": mu.MAVLINK_MSG_ID_SCALED_PRESSURE,
               "SCALED_PRESSURE2": mu.MAVLINK_MSG_ID_SCALED_PRESSURE2,
               "SCALED_PRESSURE3": mu.MAVLINK_MSG_ID_SCALED_PRESSURE3}
        for name, msg_id in ids.items():
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                         mu.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                         msg_id, 50_000, 0, 0, 0, 0, 0)  # 20 Hz
        # thruster PWM actually commanded by ArduSub, for the panel / logs
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     mu.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                     mu.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 200_000, 0, 0, 0, 0, 0)  # 5 Hz

    def _resolve_pressure_source(self, listen_s: float = 3.0) -> None:
        """Listen briefly, then pick (auto) or confirm (explicit) the Bar30 message."""
        end = time.monotonic() + listen_s
        while time.monotonic() < end:
            self.poll()
            time.sleep(0.02)
        seen = ", ".join(f"{k}={v:.1f} hPa" for k, v in sorted(self.seen_pressure.items())) or "none"
        self.log(f"pressure messages seen: {seen}")
        if self.depth_mode == "none":       # bench tests that do not use depth
            self.pressure_msg = None
            return
        if self.depth_reader is not None:
            self.pressure_msg = None        # MAVLink pressures are ignored
            sample = self.depth_reader.latest()
            if sample is None:
                raise RuntimeError("no reading from the Bar30 on I2C (check wiring and depth.i2c_bus)")
            if not 800.0 <= sample[0] <= 1200.0:
                raise RuntimeError(f"Bar30 (I2C) reads {sample[0]:.1f} hPa, not a surface pressure. "
                                   "Is the vehicle at the surface?")
            self.log(f"using the Bar30 on I2C as the depth source: {sample[0]:.1f} hPa, {sample[1]:.1f} C")
            return
        if self.depth_mode == "autopilot":
            # ArduSub holds depth from its own depth sensor; we only need VFR_HUD.
            # The Bar30 reading is still logged when we can find it.
            if self.state.ap_alt_t == 0.0:
                raise RuntimeError("no VFR_HUD from the autopilot; depth cannot be read")
            try:
                self._pick_pressure_msg()
            except RuntimeError as exc:
                self.pressure_msg = None
                self.log(f"note: Bar30 pressure not logged ({exc})")
            return
        self._pick_pressure_msg()

    def _pick_pressure_msg(self) -> None:
        if self.cfg.pressure_msg == "auto":
            if "SCALED_PRESSURE3" not in self.seen_pressure:
                raise RuntimeError(
                    "auto: no SCALED_PRESSURE3 (the Bar30 on a Pixhawk 6X). Check the Bar30 is detected "
                    "in QGC, update ArduSub (older 4.5.x did not send the 3rd baro), or run "
                    "tools/check_link.py --find-bar30 and set link.pressure_msg explicitly.")
            self.pressure_msg = "SCALED_PRESSURE3"
        elif self.cfg.pressure_msg not in self.seen_pressure:
            raise RuntimeError(f"{self.cfg.pressure_msg} is not being received; see tools/check_link.py")
        hpa = self.seen_pressure[self.pressure_msg]
        if not 800.0 <= hpa <= 1200.0:
            raise RuntimeError(f"{self.pressure_msg} reads {hpa:.1f} hPa, not a surface pressure. "
                               "Is it really the Bar30, and is the vehicle at the surface?")
        self.log(f"using {self.pressure_msg} as the Bar30 depth source")

    # ---------- receive ----------
    def poll(self) -> None:
        now = time.monotonic()
        while True:
            msg = self.m.recv_match(blocking=False)
            if msg is None:
                break
            if self._tlog is not None and msg.get_type() != "BAD_DATA":
                # .tlog format: 8-byte big-endian microseconds, then the raw MAVLink packet
                self._tlog.write(struct.pack(">Q", int(time.time() * 1e6) & ~3) + msg.get_msgbuf())
            self._handle(msg, now)
        if self.depth_reader is not None:
            sample = self.depth_reader.latest()
            if sample is not None and sample[2] != self._last_i2c_t:
                self._last_i2c_t = sample[2]
                self._on_pressure(sample[0], sample[2])
        if now - self._last_hb_sent >= 1.0:
            self.send_heartbeat()
            self._last_hb_sent = now
            self.flush_tlog()

    def flush_tlog(self) -> None:
        """The tlog is written with a buffer: push it to disk once a second."""
        fh = self._tlog
        if fh is not None:
            try:
                fh.flush()
            except (OSError, ValueError):
                pass

    def _handle(self, msg, now: float) -> None:
        t = msg.get_type()
        s = self.state
        if t == "HEARTBEAT" and msg.get_srcSystem() == self.m.target_system \
                and msg.get_srcComponent() == self.m.target_component:
            s.hb_t = now
            s.armed = bool(msg.base_mode & self.mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            s.mode = self.m.flightmode
        elif t == "ATTITUDE":
            s.heading = math.degrees(msg.yaw) % 360.0
            s.yaw_rate = math.degrees(msg.yawspeed)
            s.roll, s.pitch = math.degrees(msg.roll), math.degrees(msg.pitch)
            s.att_t = now
        elif t == "SERVO_OUTPUT_RAW" and getattr(msg, "port", 0) == 0:
            s.servo = tuple(getattr(msg, f"servo{i}_raw", 0) or 0 for i in range(1, 17))
            s.servo_t = now
        elif t == "VFR_HUD":
            s.ap_alt, s.ap_alt_t = msg.alt, now
            if self.depth_mode == "autopilot" and self.surface_alt is not None:
                s.depth, s.depth_t = self.surface_alt - msg.alt, now
                s.depth_rate = -msg.climb
        if t.startswith("SCALED_PRESSURE"):
            self.seen_pressure[t] = msg.press_abs
        if t == self.pressure_msg and self.depth_reader is None:
            self._on_pressure(msg.press_abs, now)

    def _on_pressure(self, hpa: float, now: float) -> None:
        """A new Bar30 pressure sample (from MAVLink or from our own I2C)."""
        s = self.state
        s.pressure_hpa, s.pressure_t = hpa, now
        if self.surface_hpa is None:
            return
        depth = (hpa - self.surface_hpa) * 100.0 / (self.rho * G)
        s.bar30_depth = depth
        if self.depth_mode != "companion":
            return
        if self._prev_depth is not None:
            d0, t0 = self._prev_depth
            if now - t0 > 1e-3:
                raw = (depth - d0) / (now - t0)
                s.depth_rate = 0.7 * s.depth_rate + 0.3 * raw  # light low-pass
        self._prev_depth = (depth, now)
        s.depth, s.depth_t = depth, now

    def calibrate_surface(self, seconds: float = 3.0) -> None:
        """Average the depth readings while the vehicle sits AT THE SURFACE.
        Depth is measured relative to this (both ArduSub's VFR_HUD altitude and
        the raw Bar30 pressure, so neither needs ArduSub's baro zero to be exact)."""
        alts, press = [], []
        last_alt_t = last_p_t = 0.0
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.poll()
            if self.state.ap_alt_t != last_alt_t:
                last_alt_t = self.state.ap_alt_t
                alts.append(self.state.ap_alt)
            if (self.pressure_msg or self.depth_reader) and self.state.pressure_t != last_p_t:
                last_p_t = self.state.pressure_t
                press.append(self.state.pressure_hpa)
            time.sleep(0.01)
        if len(press) >= 5:
            self.surface_hpa = sum(press) / len(press)
            src = "Bar30 on I2C" if self.depth_reader else self.pressure_msg
            self.log(f"surface pressure {self.surface_hpa:.1f} hPa ({src}, {len(press)} samples)")
        elif self.depth_mode == "companion":
            raise RuntimeError("too few Bar30 samples; check the depth sensor")
        if self.depth_mode == "autopilot":
            if len(alts) < 5:
                raise RuntimeError("too few VFR_HUD messages from the autopilot")
            self.surface_alt = sum(alts) / len(alts)
            self.log(f"surface: ArduSub altitude {self.surface_alt:+.2f} m ({len(alts)} samples)")
            if abs(self.surface_alt) > 0.5:
                self.log("WARNING: ArduSub reads more than 0.5 m at the surface. Its baro zero is off; "
                         "depth is still measured from here, but check the Bar30 in QGC.")

    # ---------- send ----------
    def send_heartbeat(self) -> None:
        mu = self.mavutil.mavlink
        self.m.mav.heartbeat_send(mu.MAV_TYPE_GCS, mu.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    def send_control(self, forward=0.0, lateral=0.0, vertical_down=0.0, yaw=0.0) -> None:
        x, y, z, r = to_thrust_axes(forward, lateral, vertical_down, yaw)
        self.m.mav.manual_control_send(self.m.target_system, x, y, z, r, 0)

    def send_depth_target(self, depth_m: float) -> None:
        """ALT_HOLD target. ArduSub uses only the alt field in ALT_HOLD (metres, up
        positive, in the EKF frame that VFR_HUD.alt reports), so we convert from
        our surface-relative depth."""
        mu = self.mavutil.mavlink
        alt = (self.surface_alt or 0.0) - depth_m
        mask = (mu.POSITION_TARGET_TYPEMASK_X_IGNORE | mu.POSITION_TARGET_TYPEMASK_Y_IGNORE
                | mu.POSITION_TARGET_TYPEMASK_VX_IGNORE | mu.POSITION_TARGET_TYPEMASK_VY_IGNORE
                | mu.POSITION_TARGET_TYPEMASK_VZ_IGNORE | mu.POSITION_TARGET_TYPEMASK_AX_IGNORE
                | mu.POSITION_TARGET_TYPEMASK_AY_IGNORE | mu.POSITION_TARGET_TYPEMASK_AZ_IGNORE
                | mu.POSITION_TARGET_TYPEMASK_YAW_IGNORE | mu.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)
        self.m.mav.set_position_target_global_int_send(
            0, self.m.target_system, self.m.target_component,
            mu.MAV_FRAME_GLOBAL_INT, mask, 0, 0, alt, 0, 0, 0, 0, 0, 0, 0, 0)

    def send_heading_target(self, heading_deg: float) -> None:
        """Heading target for ALT_HOLD: level roll/pitch, given yaw. ArduSub keeps
        using it for 5 s after the last message, then falls back to pilot input."""
        mu = self.mavutil.mavlink
        half = math.radians(heading_deg) / 2.0
        q = [math.cos(half), 0.0, 0.0, math.sin(half)]
        mask = (mu.ATTITUDE_TARGET_TYPEMASK_BODY_ROLL_RATE_IGNORE
                | mu.ATTITUDE_TARGET_TYPEMASK_BODY_PITCH_RATE_IGNORE
                | mu.ATTITUDE_TARGET_TYPEMASK_BODY_YAW_RATE_IGNORE
                | mu.ATTITUDE_TARGET_TYPEMASK_THROTTLE_IGNORE)
        self.m.mav.set_attitude_target_send(0, self.m.target_system, self.m.target_component,
                                            mask, q, 0, 0, 0, 0.5)

    def neutral(self) -> None:
        self.send_control(0, 0, 0, 0)

    def set_mode(self, name: str, timeout: float = 3.0) -> bool:
        mapping = self.m.mode_mapping() or {}
        if name not in mapping:
            raise RuntimeError(f"mode {name} not known; available: {sorted(mapping)}")
        self.m.set_mode(mapping[name])
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.poll()
            if self.state.mode == name:
                return True
            time.sleep(0.05)
        return False

    def _arm_cmd(self, arm: bool, force: bool = False) -> None:
        mu = self.mavutil.mavlink
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     mu.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                     1 if arm else 0, 21196 if force else 0, 0, 0, 0, 0, 0)

    def arm(self, timeout: float) -> bool:
        self._arm_cmd(True)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.neutral()
            self.poll()
            if self.state.armed:
                return True
            time.sleep(0.05)
        return False

    def disarm(self) -> None:
        """Neutral thrust, then force-disarm (repeated so one lost packet doesn't matter)."""
        for _ in range(3):
            try:
                self.neutral()
                self._arm_cmd(False, force=True)
            except Exception as exc:  # never let a send error stop the disarm attempts
                self.log(f"disarm send error: {exc}")
            time.sleep(0.05)
        self.flush_tlog()
