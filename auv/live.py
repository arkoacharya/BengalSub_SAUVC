"""Live thrust tuning: the web panel's sliders write a small JSON file while a run
is going, and the mission picks the values up within a fraction of a second.

Only these can change mid-run (each clamped to its safe range):
    forward_power      mission.forward_power   0..1
    hover_bias         depth.hover_bias        -1..1
    descent_push       depth.descent_push      0..1
    depth_max_out      depth.max_out           0.05..1
    heading_max_out    heading.max_out         0.05..1
"""
from __future__ import annotations

import json
import os

LIMITS = {
    "forward_power": (0.0, 1.0),
    "hover_bias": (-1.0, 1.0),
    "descent_push": (0.0, 1.0),
    "depth_max_out": (0.05, 1.0),
    "heading_max_out": (0.05, 1.0),
}


def clean(values: dict) -> dict:
    """Validated subset of `values` (unknown keys dropped, numbers clamped). Raises ValueError on junk."""
    out = {}
    for k, v in values.items():
        if k not in LIMITS:
            continue
        x = float(v)
        if x != x:
            raise ValueError(f"{k}: not a number")
        lo, hi = LIMITS[k]
        out[k] = min(hi, max(lo, x))
    return out


def write(path: str, values: dict) -> dict:
    vals = clean(values)
    tmp = path + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(vals, fh)
    os.replace(tmp, path)
    return vals


class LiveTuning:
    def __init__(self, path: str, log=print):
        self.path, self.log = path, log
        self._mtime = None

    def poll(self) -> dict | None:
        """New values if the file changed since the last call, else None. Never raises."""
        try:
            mtime = os.stat(self.path).st_mtime_ns
        except OSError:
            return None
        if mtime == self._mtime:
            return None
        self._mtime = mtime
        try:
            with open(self.path) as fh:
                return clean(json.load(fh))
        except (OSError, ValueError, TypeError, AttributeError):
            return None

    def apply(self, mission) -> None:
        vals = self.poll()
        if not vals:
            return
        cfg = mission.cfg
        now = {"forward_power": cfg.mission.forward_power, "hover_bias": cfg.depth.hover_bias,
               "descent_push": cfg.depth.descent_push, "depth_max_out": mission.depth.pid.max_out,
               "heading_max_out": mission.heading.pid.max_out}
        changes = [f"{k} {now[k]:.2f} -> {v:.2f}" for k, v in vals.items() if abs(now[k] - v) > 1e-9]
        if not changes:
            return
        cfg.mission.forward_power = vals.get("forward_power", cfg.mission.forward_power)
        cfg.depth.hover_bias = vals.get("hover_bias", cfg.depth.hover_bias)
        cfg.depth.descent_push = vals.get("descent_push", cfg.depth.descent_push)
        mission.depth.pid.max_out = cfg.depth.max_out = vals.get("depth_max_out", cfg.depth.max_out)
        mission.heading.pid.max_out = cfg.heading.max_out = vals.get("heading_max_out", cfg.heading.max_out)
        self.log("live tune: " + ", ".join(changes))
