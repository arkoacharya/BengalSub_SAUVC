"""Timed qualification run as a small state machine.

    COUNTDOWN -> ARM -> DESCEND -> FORWARD1 -> STOP1 -> TURN -> FORWARD2 -> STOP2 -> SURFACE -> DONE
                                                                                 `-> HOLD ----`
                  any state, any safety fault ---------------------------------------------> ABORT

The heading is captured when the run is confirmed (GO / RUN), before the
countdown, and held from arming on: during the descent too. mission.end_action
picks the ending: "surface" comes back up to the start depth, "hold" keeps the
depth and heading with no forward thrust for mission.hold_s; both then disarm.

Depth hold and heading hold run in every state after ARM, without a gap. Each
state only changes the forward thrust, the heading setpoint or the depth target.
The return heading is calculated, not measured: base heading (locked at arming)
+/- turn_deg. STOP1 and STOP2 are short (fractions of a second) so the current
has little time to push the vehicle off line. TURN ends as soon as the heading
is inside the tolerance band and the vehicle is no longer spinning; an
overshoot is pulled back by the same heading loop before FORWARD2 starts, and
that loop keeps holding the calculated heading for the whole return leg.
SURFACE ramps the depth target back up to the depth at arming, then disarms. With the default
"autopilot" modes, ArduSub (ALT_HOLD) closes both loops and we send it the
ramped depth target and the heading target every tick; in "companion" mode the
PIDs in control.py close them here. ABORT cuts thrust
and disarms at once; the vehicle is positively buoyant and floats up.
"""
from __future__ import annotations

import csv
import os
import time

from .config import Config
from .control import DepthController, HeadingController, tilt_fault, wrap180

FINISHED = ("DONE", "ABORT")


class QualificationMission:
    def __init__(self, cfg: Config, vehicle, log=print, csv_path: str | None = None):
        self.cfg, self.v, self.log = cfg, vehicle, log
        self.depth = DepthController(cfg.depth)
        self.heading = HeadingController(cfg.heading)
        self.state = "COUNTDOWN"
        self.state_t = 0.0
        self.t0 = None            # mission start (GO)
        self.arm_t = None         # time we armed
        self.last_t = None
        self.reason = ""
        self.stop_requested = False   # set by the signal handler
        self.live = None              # LiveTuning: thrust values changed from the web panel mid-run
        self._live_n = 0
        self.base_heading = None
        self.return_heading = None    # base_heading +/- turn_deg, held on the return leg
        self.start_depth = 0.0        # depth at arming: SURFACE comes back up to it
        self.settle_since = None
        self.fwd = 0.0
        self.vert = 0.0           # last vertical command (+ = down), for the panel
        self.tilt_ref = None      # (roll, pitch) just before arming: tilt abort is measured from it
        self._csv = None
        if csv_path:
            os.makedirs(os.path.dirname(csv_path) or ".", exist_ok=True)
            self._csv_fh = open(csv_path, "w", newline="")
            self._csv_rows = 0
            self._csv = csv.writer(self._csv_fh)
            self._csv.writerow(["t", "state", "depth", "depth_sp", "bar30_depth", "heading",
                                "heading_sp", "fwd", "vert", "yaw", "roll", "pitch", "armed", "mode"])

    # ------------------------------------------------------------------
    def _enter(self, state: str, now: float) -> None:
        self.log(f"[{now - self.t0:6.1f}s] {self.state} -> {state}")
        self.state, self.state_t, self.settle_since = state, now, None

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
        if now - s.depth_t > c.sensor_timeout_s:
            return "depth sensor stale"
        if now - s.att_t > c.sensor_timeout_s:
            return "attitude stale"
        if self.arm_t is not None and not s.armed and now - self.arm_t > 1.0:
            return "vehicle disarmed (physical kill switch or autopilot failsafe)"
        if s.depth > c.max_depth_m:
            return f"depth {s.depth:.2f} m beyond max {c.max_depth_m} m"
        tilt = tilt_fault(s.roll, s.pitch, self.tilt_ref, c.max_tilt_deg)
        if tilt:
            return tilt
        if self.arm_t is not None and now - self.arm_t > self.cfg.mission.mission_timeout_s:
            return "mission timeout"
        return None

    def _finish(self, now: float, msg: str) -> str:
        self._enter("DONE", now)
        self.log(msg)
        self.fwd = self.vert = 0.0
        self.v.disarm()
        return self.state

    # ------------------------------------------------------------------
    def step(self, now: float) -> str:
        """Run one control tick. Returns the current state."""
        if self.t0 is None:
            self.t0 = self.state_t = self.last_t = now
            s0 = self.v.state
            if self.base_heading is not None:
                self.log(f"holding the heading captured at confirm: {self.base_heading:.1f} deg")
            elif s0.att_t and now - s0.att_t <= self.cfg.safety.sensor_timeout_s:
                self.base_heading = s0.heading
                self.log(f"heading captured at GO: {s0.heading:.1f} deg")
            self.log(f"GO received. Arming in {self.cfg.mission.start_delay_s:.0f}s. "
                     f"Kill: Ctrl-C or `touch {self.cfg.safety.kill_file}`")
        if self.state in FINISHED:
            return self.state
        dt = max(1e-3, min(0.2, now - self.last_t))
        self.last_t = now
        m, s = self.cfg.mission, self.v.state

        if self.live is not None:
            self._live_n += 1
            if self._live_n % 5 == 0:          # 4 times a second at 20 Hz
                try:
                    self.live.apply(self)
                except Exception as exc:       # tuning must never stop the run
                    self.log(f"live tune ignored: {exc!r}")

        fault = self._safety(now)
        if fault:
            self.abort(fault, now)
            return self.state

        elapsed = now - self.state_t

        if self.state == "COUNTDOWN":
            self.v.neutral()
            if elapsed >= m.start_delay_s:
                self.tilt_ref = (s.roll, s.pitch)
                self.log(f"start attitude: roll {s.roll:.1f}, pitch {s.pitch:.1f} deg")
                self._enter("ARM", now)
            return self.state

        if self.state == "ARM":
            if not self.v.set_mode(self.cfg.flight_mode):
                self.abort(f"could not set mode {self.cfg.flight_mode} "
                           "(ALT_HOLD needs a healthy depth sensor)", now)
                return self.state
            if not self.v.arm(self.cfg.safety.arm_timeout_s):
                self.abort("arming refused by autopilot (check its pre-arm messages)", now)
                return self.state
            self.arm_t = now
            if self.base_heading is None:      # no attitude at GO: take it now
                self.base_heading = s.heading
            self.heading.hold(self.base_heading)
            self.start_depth = max(0.0, s.depth)
            self.depth.reset(self.start_depth)
            if self.cfg.surface_run:
                self.log(f"armed. holding heading {self.base_heading:.1f} deg (now {s.heading:.1f}), surface run: no descent, "
                         "vertical thrusters neutral")
                self._enter("FORWARD1", now)
            else:
                self.log(f"armed. holding heading {self.base_heading:.1f} deg (now {s.heading:.1f}), target depth {self.depth.target:.2f} m")
                self._enter("DESCEND", now)
            return self.state

        # --- states with active depth + heading hold ---
        self.fwd = 0.0
        if self.state == "DESCEND":
            if self.depth.at_depth(s.depth):
                self.settle_since = self.settle_since or now
                if now - self.settle_since >= self.cfg.depth.settle_s:
                    self._enter("FORWARD1", now)
            else:
                self.settle_since = None
            if elapsed > m.descend_timeout_s and self.state == "DESCEND":
                self.abort("did not reach target depth in time", now)
                return self.state

        elif self.state == "FORWARD1":
            self.fwd = m.forward_power
            if elapsed >= m.forward1_s:
                self._enter("STOP1", now)

        elif self.state == "STOP1":
            if elapsed >= m.stop_s and m.turn_deg == 0:
                self.log("turn angle 0: no turn")
                self._enter("FORWARD2", now)
            elif elapsed >= m.stop_s:
                sign = 1.0 if m.turn_direction == "cw" else -1.0
                # The return heading is calculated from the heading locked at arming, not from
                # wherever the current pushed the bow during the run: hold() puts the setpoint
                # back on the base heading, then the sweep forces the turn direction.
                self.heading.hold(self.base_heading)
                self.return_heading = self.heading.turn_by(sign * m.turn_deg, m.turn_rate_dps)
                self.log(f"turning {m.turn_direction} to {self.return_heading:.1f} deg "
                         f"(base {self.base_heading:.1f} deg, now {s.heading:.1f} deg)")
                self.heading.turning = True
                self._enter("TURN", now)

        elif self.state == "TURN":
            # Done when inside the band AND not still spinning: a vehicle passing through the
            # band at speed would overshoot, so the heading loop pulls it back first.
            if (self.heading.at_goal(s.heading)
                    and abs(s.yaw_rate) <= m.turn_exit_rate_dps):
                self.settle_since = self.settle_since if self.settle_since is not None else now
                if now - self.settle_since >= m.turn_settle_s:
                    err = wrap180(self.return_heading - s.heading)
                    self.log(f"turn done in {elapsed:.1f}s, heading error {err:+.1f} deg")
                    # Integrator built while braking the turn would push the bow off the
                    # return heading; start the leg clean (it rebuilds for the current).
                    self.heading.pid.reset()
                    self.heading.turning = False
                    self._enter("FORWARD2", now)
            else:
                self.settle_since = None
            if self.state == "TURN" and elapsed > m.turn_timeout_s:
                # Don't abort: the turn is probably close. Log it and carry on with the run.
                err = wrap180(self.heading.setpoint - s.heading)
                # The heading loop keeps chasing the turn goal during FORWARD2.
                self.log(f"turn timeout, heading error {err:.1f} deg; continuing")
                self.heading.turning = False
                self._enter("FORWARD2", now)

        elif self.state == "FORWARD2":
            self.fwd = m.forward_power
            if elapsed >= m.forward2_s:
                self._enter("STOP2", now)

        elif self.state == "STOP2":
            if elapsed >= m.final_stop_s:
                if m.end_action == "hold":
                    self.log(f"run complete; holding depth and heading for {m.hold_s:.1f}s")
                    self._enter("HOLD", now)
                elif self.cfg.surface_run:
                    return self._finish(now, "run complete; disarming")
                else:
                    self.depth.surface(self.start_depth, m.surface_rate_mps)
                    self.log(f"run complete; coming up to the start depth {self.start_depth:.2f} m")
                    self._enter("SURFACE", now)

        elif self.state == "HOLD":
            if elapsed >= m.hold_s:
                return self._finish(now, f"held {m.hold_s:.1f}s; disarming")

        elif self.state == "SURFACE":
            if s.depth <= self.start_depth + m.surface_tolerance_m:
                return self._finish(now, f"back at {s.depth:.2f} m; disarming")
            if elapsed >= m.surface_timeout_s:
                return self._finish(now, f"surface timeout at {s.depth:.2f} m; "
                                         "disarming (vehicle floats up)")

        if self.cfg.surface_run:
            vert = 0.0     # surface run: vertical thrusters neutral, the vehicle floats
        elif self.cfg.depth.mode == "autopilot":
            vert = 0.0     # z neutral: ArduSub holds the target we send
            self.v.send_depth_target(self.depth.advance(s.depth, dt))
        else:
            vert = self.depth.update(s.depth, s.depth_rate, dt)
        if self.cfg.heading.mode == "autopilot":
            yaw = 0.0      # r neutral: ArduSub holds the heading target we send
            self.heading.advance(s.heading, dt)
            self.v.send_heading_target(self.heading.setpoint)
        else:
            yaw = self.heading.update(s.heading, s.yaw_rate, dt)
        self.vert = vert
        self.v.send_control(forward=self.fwd, vertical_down=vert, yaw=yaw)
        if self._csv:
            self._csv.writerow([f"{now - self.t0:.3f}", self.state, f"{s.depth:.3f}",
                                f"{self.depth.setpoint or 0.0:.3f}", f"{s.bar30_depth:.3f}",
                                f"{s.heading:.1f}", f"{self.heading.setpoint:.1f}",
                                f"{self.fwd:.2f}", f"{vert:.3f}", f"{yaw:.3f}",
                                f"{s.roll:.1f}", f"{s.pitch:.1f}", int(s.armed), s.mode])
            self._csv_rows += 1
            if self._csv_rows % 20 == 0:      # once a second: a cut-off run keeps its telemetry
                self._csv_fh.flush()
        return self.state

    def close(self) -> None:
        if self._csv and not self._csv_fh.closed:
            self._csv_fh.flush()
            try:
                os.fsync(self._csv_fh.fileno())
            except OSError:
                pass
            self._csv_fh.close()


def run_loop(mission: QualificationMission, vehicle, hz: float,
             clock=time.monotonic, sleep=time.sleep, on_tick=None) -> str:
    """Fixed-rate loop. Always leaves the vehicle disarmed, whatever happens.
    on_tick(mission), if given, is called after every step (e.g. to publish status)."""
    period = 1.0 / hz
    try:
        while True:
            t = clock()
            vehicle.poll()
            finished = mission.step(clock()) in FINISHED
            if on_tick:
                try:
                    on_tick(mission)
                except Exception:  # a status writer must never stop the control loop
                    pass
            if finished:
                break
            sleep(max(0.0, period - (clock() - t)))
    except BaseException as exc:  # includes KeyboardInterrupt
        mission.abort(f"exception: {exc!r}", clock())
        raise
    finally:
        vehicle.disarm()
        mission.close()
    return mission.state
