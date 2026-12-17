"""Load config.toml into typed dataclasses. Unknown keys are an error so typos are caught."""
from __future__ import annotations

import os
import sys
from dataclasses import dataclass, field, fields

if sys.version_info >= (3, 11):
    import tomllib
else:  # Jetson JetPack 5/6 ships Python 3.8/3.10: use the tomli backport
    import tomli as tomllib


PRESSURE_MSGS = ("SCALED_PRESSURE", "SCALED_PRESSURE2", "SCALED_PRESSURE3")
CONTROL_MODES = ("autopilot", "companion")
FLIGHT_MODES = ("STABILIZE", "MANUAL")
DEPTH_SOURCES = ("i2c", "mavlink")
END_ACTIONS = ("surface", "hold")


@dataclass
class LinkCfg:
    url: str = "/dev/ttyACM0"
    baud: int = 115200
    pressure_msg: str = "auto"
    source_system: int = 255
    source_component: int = 191


@dataclass
class DepthCfg:
    mode: str = "companion"
    source: str = "i2c"
    i2c_bus: int = 1
    bar30_model: str = "auto"
    water_density: float = 997.0
    target_m: float = 0.45
    descent_rate_mps: float = 0.15
    tolerance_m: float = 0.07
    settle_s: float = 2.0
    kp: float = 1.6
    ki: float = 0.25
    kd: float = 0.9
    i_limit: float = 0.4
    max_out: float = 1.0
    hover_bias: float = 0.5
    descent_push: float = 0.5


@dataclass
class HeadingCfg:
    mode: str = "companion"
    kp: float = 0.012
    ki: float = 0.003
    kd: float = 0.004
    rate_ff: float = 0.015
    i_limit: float = 0.15
    max_out: float = 0.5
    turn_max_out: float = 0.8
    tolerance_deg: float = 5.0


@dataclass
class MissionCfg:
    flight_mode: str = "STABILIZE"
    start_delay_s: float = 10.0
    descend_timeout_s: float = 25.0
    forward1_s: float = 15.0
    forward_power: float = 0.5
    stop_s: float = 0.2
    turn_deg: float = 180.0
    turn_direction: str = "cw"
    turn_rate_dps: float = 90.0
    turn_settle_s: float = 0.2
    turn_exit_rate_dps: float = 15.0
    turn_timeout_s: float = 20.0
    forward2_s: float = 15.0
    final_stop_s: float = 0.2
    surface_rate_mps: float = 0.3
    surface_tolerance_m: float = 0.08
    surface_timeout_s: float = 10.0
    end_action: str = "surface"
    hold_s: float = 10.0
    mission_timeout_s: float = 100.0


@dataclass
class SafetyCfg:
    kill_file: str = "/tmp/auv_kill"
    sensor_timeout_s: float = 1.0
    heartbeat_timeout_s: float = 3.0
    max_depth_m: float = 1.0
    max_tilt_deg: float = 45.0
    arm_timeout_s: float = 5.0
    loop_hz: float = 20.0


@dataclass
class Config:
    link: LinkCfg = field(default_factory=LinkCfg)
    depth: DepthCfg = field(default_factory=DepthCfg)
    heading: HeadingCfg = field(default_factory=HeadingCfg)
    mission: MissionCfg = field(default_factory=MissionCfg)
    safety: SafetyCfg = field(default_factory=SafetyCfg)

    @property
    def surface_run(self) -> bool:
        """depth.target_m = 0: stay at the surface. No descent, vertical thrusters neutral."""
        return self.depth.target_m == 0.0

    @property
    def flight_mode(self) -> str:
        """ArduSub mode for the run: ALT_HOLD when ArduSub holds depth, else mission.flight_mode
        (STABILIZE: ArduSub keeps roll/pitch level; MANUAL: no levelling, raw thrust)."""
        return "ALT_HOLD" if self.depth.mode == "autopilot" else self.mission.flight_mode

    def validate(self) -> None:
        d, m, s = self.depth, self.mission, self.safety
        for name, mode in (("depth", d.mode), ("heading", self.heading.mode)):
            if mode not in CONTROL_MODES:
                raise ValueError(f'{name}.mode must be one of {CONTROL_MODES}')
        if d.source not in DEPTH_SOURCES:
            raise ValueError(f"depth.source must be one of {DEPTH_SOURCES}")
        if d.bar30_model not in ("auto", "30ba", "02ba"):
            raise ValueError('depth.bar30_model must be "auto", "30ba" or "02ba"')
        if d.mode == "autopilot" and d.source != "mavlink":
            raise ValueError('depth.mode = "autopilot" (ALT_HOLD) needs the Bar30 on the Pixhawk: '
                             'set depth.source = "mavlink"')
        if self.heading.mode == "autopilot" and d.mode != "autopilot":
            raise ValueError('heading.mode = "autopilot" needs depth.mode = "autopilot": ArduSub '
                             'only takes a heading target (SET_ATTITUDE_TARGET) in ALT_HOLD')
        if d.target_m != 0.0 and not 0.1 <= d.target_m < s.max_depth_m:
            raise ValueError("depth.target_m must be 0 (surface run: no descent) "
                             "or from 0.1 to below safety.max_depth_m")
        if self.link.pressure_msg not in PRESSURE_MSGS + ("auto",):
            raise ValueError(f"link.pressure_msg must be auto or one of {PRESSURE_MSGS}")
        if not 0.0 < d.max_out <= 1.0:
            raise ValueError("depth.max_out must be within 0..1 (1 = full vertical thrust)")
        if not -1.0 <= d.hover_bias <= 1.0 or not 0.0 <= d.descent_push <= 1.0:
            raise ValueError("depth.hover_bias must be within -1..1 and depth.descent_push within 0..1")
        if not 950.0 <= d.water_density <= 1050.0:
            raise ValueError("depth.water_density must be 950..1050 kg/m^3 (fresh ~997, sea ~1025)")
        if m.flight_mode not in FLIGHT_MODES:
            raise ValueError(f"mission.flight_mode must be one of {FLIGHT_MODES}")
        if m.turn_direction not in ("cw", "ccw"):
            raise ValueError('mission.turn_direction must be "cw" or "ccw"')
        if not 0.0 <= m.forward_power <= 1.0:
            raise ValueError("mission.forward_power must be within 0..1")
        if not 0.0 < self.heading.turn_max_out <= 1.0:
            raise ValueError("heading.turn_max_out must be within 0..1")
        if m.stop_s < 0 or m.final_stop_s < 0 or m.turn_settle_s < 0:
            raise ValueError("mission stop / settle times must be 0 or more")
        if m.turn_exit_rate_dps <= 0 or m.surface_rate_mps <= 0 or m.surface_tolerance_m <= 0:
            raise ValueError("mission.turn_exit_rate_dps, surface_rate_mps and surface_tolerance_m must be > 0")
        if m.end_action not in END_ACTIONS:
            raise ValueError(f"mission.end_action must be one of {END_ACTIONS}")
        if m.hold_s < 0:
            raise ValueError("mission.hold_s must be 0 or more")
        end = m.hold_s if m.end_action == "hold" else m.surface_timeout_s
        if m.mission_timeout_s < m.forward1_s + m.forward2_s + end:
            raise ValueError(f"mission.mission_timeout_s ({m.mission_timeout_s:g} s, from arming) is too short "
                             f"for the legs plus the end ({m.forward1_s + m.forward2_s + end:g} s and more): raise it")
        legs = (m.start_delay_s + m.descend_timeout_s + m.forward1_s + m.stop_s
                + m.turn_timeout_s + m.forward2_s + m.final_stop_s + end)
        if m.mission_timeout_s < m.forward1_s + m.forward2_s:
            raise ValueError("mission.mission_timeout_s is shorter than the two forward legs")
        if m.mission_timeout_s > legs + 60:
            raise ValueError("mission.mission_timeout_s is far longer than the mission; lower it")


def _fill(dc_type, data: dict, section: str):
    known = {f.name: f for f in fields(dc_type)}
    unknown = set(data) - set(known)
    if unknown:
        raise ValueError(f"[{section}] unknown keys: {sorted(unknown)}")
    obj = dc_type()
    for k, v in data.items():
        default = getattr(obj, k)
        setattr(obj, k, type(default)(v) if not isinstance(default, str) else str(v))
    return obj


SECTIONS = {"link": LinkCfg, "depth": DepthCfg, "heading": HeadingCfg,
            "mission": MissionCfg, "safety": SafetyCfg}


def local_path(path: str) -> str:
    """config.local.toml next to config.toml: the web panel saves its values there.
    It is git-ignored, so `git pull` never conflicts with values set in the panel."""
    return os.path.join(os.path.dirname(os.path.abspath(path)), "config.local.toml")


def read_toml(path: str) -> dict:
    with open(path, "rb") as fh:
        return tomllib.load(fh)


def build(raw: dict, overrides: dict | None = None) -> Config:
    """Config from parsed TOML, with `overrides` ({section: {key: value}}) on top."""
    merged = {k: dict(v) for k, v in raw.items()}
    for sec, vals in (overrides or {}).items():
        merged.setdefault(sec, {}).update(vals)
    unknown = set(merged) - set(SECTIONS)
    if unknown:
        raise ValueError(f"unknown config sections: {sorted(unknown)}")
    cfg = Config()
    for name, typ in SECTIONS.items():
        setattr(cfg, name, _fill(typ, merged.get(name, {}), name))
    cfg.validate()
    return cfg


def load(path: str, overrides_path: str | None = None) -> Config:
    """Load config.toml. With overrides_path (and that file present), its values win."""
    overrides = None
    if overrides_path and os.path.exists(overrides_path):
        overrides = read_toml(overrides_path)
    return build(read_toml(path), overrides)


PANEL_HEADER = ("# Written by the web panel (panel.py). Values here override config.toml.\n"
                "# Delete this file (or press 'Reset to config.toml' in the panel) to go back.")


def write_overrides(path: str, overrides: dict, header: str = PANEL_HEADER) -> None:
    """Write {section: {key: value}} as a flat TOML file (atomically)."""
    lines = [header, ""]
    for sec in SECTIONS:
        vals = overrides.get(sec) or {}
        if not vals:
            continue
        lines.append(f"[{sec}]")
        for k, v in vals.items():
            if isinstance(v, bool):
                txt = "true" if v else "false"
            elif isinstance(v, (int, float)):
                txt = repr(v)
            else:
                txt = '"' + str(v).replace("\\", "\\\\").replace('"', '\\"') + '"'
            lines.append(f"{k} = {txt}")
        lines.append("")
    tmp = path + ".tmp"
    with open(tmp, "w") as fh:
        fh.write("\n".join(lines))
    os.replace(tmp, path)
