"""Depth and heading setpoints, plus the companion-side PID fallbacks.

Each controller has two halves:

* Setpoint shaping, used in every mode: the depth setpoint ramps toward the
  target at descent_rate_mps, and the heading setpoint sweeps through a turn
  at turn_rate_dps in a fixed direction.
* A PID, used only when that axis is in "companion" mode. In "autopilot" mode
  the setpoint is sent to ArduSub, which closes the loop itself at 400 Hz.

The PIDs output a normalised command in [-max_out, +max_out]:

* Depth: + means "push down". Depth is positive downward, in metres.
* Heading: + means "yaw right / clockwise". Heading is in degrees, 0..360.

The D term uses the *measured* rate (depth rate, gyro yaw rate), not the
derivative of the error, so a setpoint change never causes a kick.
"""
from __future__ import annotations

import math

from .config import DepthCfg, HeadingCfg


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def tilt_fault(roll: float, pitch: float, ref, limit_deg: float):
    """Tilt abort, measured from `ref` = (roll, pitch) captured just before arming, so a
    vehicle that naturally rests rolled (uneven buoyancy, no levelling in MANUAL) is not
    aborted for that. Returns a reason string or None."""
    r0, p0 = ref if ref is not None else (0.0, 0.0)
    if abs(wrap180(roll - r0)) > limit_deg or abs(wrap180(pitch - p0)) > limit_deg:
        return (f"tilt roll {roll:.0f} pitch {pitch:.0f}: more than {limit_deg:.0f} deg "
                f"from the start attitude ({r0:.0f}, {p0:.0f})")
    return None


def wrap180(deg: float) -> float:
    """Wrap an angle to (-180, 180]."""
    d = math.fmod(deg + 180.0, 360.0)
    if d <= 0:
        d += 360.0
    return d - 180.0


def wrap360(deg: float) -> float:
    return deg % 360.0


class PID:
    def __init__(self, kp: float, ki: float, kd: float, i_limit: float, max_out: float):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i_limit, self.max_out = i_limit, max_out
        self.integral = 0.0  # stored as output contribution (already multiplied by ki)

    def reset(self) -> None:
        self.integral = 0.0

    def update(self, error: float, rate: float, dt: float, bias: float = 0.0,
               max_out: float | None = None) -> float:
        """error = setpoint - measurement; rate = d(measurement)/dt.
        max_out, if given, replaces the output clamp for this tick."""
        lim = self.max_out if max_out is None else max_out
        p = self.kp * error
        d = -self.kd * rate
        unsat = bias + p + self.integral + d
        # Anti-windup: only integrate when not saturated, or when it would help unsaturate.
        if abs(unsat) < lim or (unsat > 0) != (error > 0):
            self.integral = clamp(self.integral + self.ki * error * dt, -self.i_limit, self.i_limit)
        return clamp(bias + p + self.integral + d, -lim, lim)


class DepthController:
    """Holds a target depth. The setpoint ramps toward the target at
    descent_rate_mps so the vehicle never dives at full thrust."""

    def __init__(self, cfg: DepthCfg):
        self.cfg = cfg
        self.pid = PID(cfg.kp, cfg.ki, cfg.kd, cfg.i_limit, cfg.max_out)
        self.target = cfg.target_m
        self.rate = cfg.descent_rate_mps    # setpoint ramp speed, m/s (surface() changes it)
        self.setpoint: float | None = None
        self.reached = False      # True once the vehicle first got within tolerance of the target

    def reset(self, current_depth: float) -> None:
        self.pid.reset()
        self.setpoint = current_depth
        self.reached = False

    def surface(self, depth: float, rate_mps: float) -> None:
        """End of the run: ramp the setpoint back up to `depth` (the start depth) at rate_mps."""
        self.target, self.rate, self.reached = depth, rate_mps, True

    def at_depth(self, depth: float) -> bool:
        return (self.setpoint is not None and abs(self.setpoint - self.target) < 1e-6
                and abs(depth - self.target) <= self.cfg.tolerance_m)

    def advance(self, depth: float, dt: float) -> float:
        """Move the ramped setpoint one tick toward the target. Returns the setpoint."""
        if self.setpoint is None:
            self.reset(depth)
        step = self.rate * dt
        self.setpoint += clamp(self.target - self.setpoint, -step, step)
        return self.setpoint

    def update(self, depth: float, depth_rate: float, dt: float) -> float:
        """Companion mode: advance the setpoint and return vertical thrust (+ = down).
        Until the vehicle first reaches the target band, descent_push is added on top of
        hover_bias, so a positively buoyant vehicle is driven down instead of waiting for
        the integrator to build up."""
        self.advance(depth, dt)
        if not self.reached and abs(depth - self.target) <= self.cfg.tolerance_m:
            self.reached = True
        bias = self.cfg.hover_bias
        if not self.reached and depth < self.target:
            bias += self.cfg.descent_push
        return self.pid.update(self.setpoint - depth, depth_rate, dt, bias=bias)


class HeadingController:
    """Keeps the vehicle pointed at a heading. turn_to() sweeps the setpoint
    at a fixed rate in a chosen direction, which forces the direction of a
    180 deg turn (a plain 180 deg step would be ambiguous)."""

    def __init__(self, cfg: HeadingCfg):
        self.cfg = cfg
        self.pid = PID(cfg.kp, cfg.ki, cfg.kd, cfg.i_limit, cfg.max_out)
        self.setpoint: float | None = None
        self._goal: float | None = None      # final heading of a sweep
        self._remaining = 0.0                # signed degrees left to sweep
        self._rate = 0.0
        self.turning = False                 # set by the mission during TURN: allows turn_max_out

    def hold(self, heading: float) -> None:
        self.setpoint = wrap360(heading)
        self._remaining = 0.0
        self._goal = self.setpoint

    def turn_by(self, degrees: float, rate_dps: float) -> float:
        """Start a sweep of `degrees` (+ = clockwise). Returns the goal heading."""
        if self.setpoint is None:
            raise RuntimeError("hold() a heading before turning")
        self._remaining = degrees
        self._rate = abs(rate_dps)
        self._goal = wrap360(self.setpoint + degrees)
        self.pid.reset()
        return self._goal

    @property
    def sweeping(self) -> bool:
        return abs(self._remaining) > 1e-6

    def error(self, heading: float) -> float:
        return wrap180(self.setpoint - heading)

    def at_goal(self, heading: float) -> bool:
        return (not self.sweeping and self._goal is not None
                and abs(wrap180(self._goal - heading)) <= self.cfg.tolerance_deg)

    def advance(self, heading: float, dt: float) -> float:
        """Move the sweep one tick. Returns the setpoint rate (deg/s).

        The sweep only advances while the vehicle keeps up (error < 45 deg), so the
        error can never pass 180 deg and flip the turn direction. This matters in
        autopilot mode too: ArduSub always turns the short way to a heading target.
        """
        if self.setpoint is None:
            self.hold(heading)
        sp_rate = 0.0
        if self.sweeping and abs(self.error(heading)) < 45.0:
            step = clamp(self._remaining, -self._rate * dt, self._rate * dt)
            self.setpoint = wrap360(self.setpoint + step)
            self._remaining -= step
            sp_rate = step / dt
        return sp_rate

    def update(self, heading: float, yaw_rate_dps: float, dt: float) -> float:
        """Companion mode: advance the sweep and return yaw command (+ = clockwise)."""
        sp_rate = self.advance(heading, dt)
        # D acts on (vehicle rate - setpoint rate); rate_ff feeds the sweep rate forward
        # so the vehicle turns at the sweep rate without needing a big lag error.
        lim = max(self.pid.max_out, self.cfg.turn_max_out) if self.turning else None
        return self.pid.update(self.error(heading), yaw_rate_dps - sp_rate, dt,
                               bias=self.cfg.rate_ff * sp_rate, max_out=lim)
