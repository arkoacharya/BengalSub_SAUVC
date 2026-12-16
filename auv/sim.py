"""A crude simulated vehicle with the same interface as MavVehicle.

Good enough to check the mission logic, safety paths and that the
controllers converge. In ALT_HOLD it also imitates ArduSub holding the depth
and heading targets it is sent (with its own crude PID). It is NOT a model of
your real AUV: gains tuned here
are only a starting point for the pool.
"""
from __future__ import annotations

import random

from .control import clamp, wrap180
from .vehicle import VehicleState


class SimClock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self) -> float:
        return self.t

    def sleep(self, s: float) -> None:
        self.t += max(s, 0.001)


class SimVehicle:
    def __init__(self, clock: SimClock, buoyancy=0.15, heave_gain=0.9, heave_drag=2.0,
                 yaw_rate_max=60.0, yaw_tau=0.4, yaw_disturbance=4.0, seed=1, log=print):
        self.clock, self.log = clock, log
        self.state = VehicleState(depth=0.02, heading=37.0)
        self.buoyancy, self.heave_gain, self.heave_drag = buoyancy, heave_gain, heave_drag
        self.yaw_rate_max, self.yaw_tau, self.yaw_dist = yaw_rate_max, yaw_tau, yaw_disturbance
        self.rng = random.Random(seed)
        self.cmd = (0.0, 0.0, 0.0, 0.0)
        self.vz = 0.0
        self.x = 0.0                 # distance travelled, m
        self.last = clock()
        self.alive = True            # set False to simulate losing the Pixhawk
        self.arm_ok = True
        self.disarm_calls = 0
        self.depth_target = None     # set by send_depth_target (ALT_HOLD)
        self.heading_target = None   # set by send_heading_target (ALT_HOLD)
        self._ap_i = 0.0             # "ArduSub" depth integrator
        self.sent_z = []             # vertical commands we were sent, for tests
        self.roll_offset = 0.0       # natural roll of the vehicle at rest, deg

    def connect(self, timeout: float = 0) -> None:
        pass

    def calibrate_surface(self, seconds: float = 0) -> float:
        return 1013.0

    def poll(self) -> None:
        now = self.clock()
        dt = now - self.last
        self.last = now
        s = self.state
        fwd, _, down, yaw = self.cmd if s.armed else (0.0, 0.0, 0.0, 0.0)
        if s.armed and s.mode == "ALT_HOLD":
            # pretend-ArduSub: pilot z/r must be neutral for the targets to be held
            if self.depth_target is not None and down == 0.0:
                err = self.depth_target - s.depth
                self._ap_i = clamp(self._ap_i + 0.4 * err * dt, -0.4, 0.4)
                down = clamp(2.5 * err - 1.5 * self.vz + self._ap_i, -1.0, 1.0)
            if self.heading_target is not None and yaw == 0.0:
                yaw = clamp(0.04 * wrap180(self.heading_target - s.heading) - 0.008 * s.yaw_rate, -1.0, 1.0)
        # heave: thrust down vs positive buoyancy and quadratic-ish drag
        az = self.heave_gain * down - self.buoyancy - self.heave_drag * self.vz * abs(self.vz) - 0.5 * self.vz
        self.vz += az * dt
        s.depth = max(0.0, s.depth + self.vz * dt)
        if s.depth == 0.0 and self.vz < 0:
            self.vz = 0.0
        s.depth_rate = self.vz
        # yaw: first-order response to command, plus a constant current that pushes the bow
        target_rate = yaw * self.yaw_rate_max + (self.yaw_dist if s.armed and fwd else 0.0)
        s.yaw_rate += (target_rate - s.yaw_rate) * min(1.0, dt / self.yaw_tau)
        s.heading = (s.heading + s.yaw_rate * dt) % 360.0
        self.x += fwd * 0.8 * dt
        s.roll = self.roll_offset + self.rng.gauss(0, 1)
        s.pitch = self.rng.gauss(0, 1)
        if self.alive:
            s.hb_t = s.depth_t = s.att_t = now

    def send_control(self, forward=0.0, lateral=0.0, vertical_down=0.0, yaw=0.0) -> None:
        self.cmd = (forward, lateral, vertical_down, yaw)
        self.sent_z.append(vertical_down)

    def send_depth_target(self, depth_m: float) -> None:
        self.depth_target = depth_m

    def send_heading_target(self, heading_deg: float) -> None:
        self.heading_target = heading_deg % 360.0

    def neutral(self) -> None:
        self.send_control()

    def set_mode(self, name: str, timeout: float = 0) -> bool:
        self.state.mode = name
        return True

    def arm(self, timeout: float) -> bool:
        self.state.armed = self.arm_ok
        return self.arm_ok

    def disarm(self) -> None:
        self.disarm_calls += 1
        self.cmd = (0.0, 0.0, 0.0, 0.0)
        self.state.armed = False
