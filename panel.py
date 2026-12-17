#!/usr/bin/env python3
"""Web control panel for the AUV: set the mission values, RUN, watch, KILL.

Start it with ./panel.sh (it runs this inside tmux, so it survives the SSH
session dropping when the vehicle dives). Then open http://<pi-address>:8080
in a browser on the same network.

* Values you save in the panel go to config.local.toml (git-ignored). They
  override config.toml for the panel, run_mission.py and tools/bench_test.py.
* Two missions (MISSION 1 / MISSION 2) each keep their own values in
  missions/mission1.toml and missions/mission2.toml (git-ignored). Picking a
  mission copies its file to config.local.toml; SAVE writes both. Mission 1
  starts with end_action "surface", mission 2 with "hold".
* RUN starts run_mission.py --no-prompt as a separate process: it zeroes the
  depth at once (vehicle floating at the surface), counts down
  mission.start_delay_s, arms and runs.
* KILL creates the kill file and stops the run (SIGTERM, which aborts and
  disarms). If the run has not exited after 3 s it is killed and the panel
  force-disarms the Pixhawk itself. KILL only works while the network reaches
  the Pi: in the water, the mechanical kill switch is the kill.

Only the Python standard library is used here (no Flask etc.).
"""
from __future__ import annotations

import argparse
import collections
import getpass
import json
import os
import re
import shutil
import signal
import socket
import tempfile
import subprocess
import sys
import threading
import time
import zipfile
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)

from auv.config import build, local_path, read_toml, write_overrides  # noqa: E402

CONFIG = os.path.join(ROOT, "config.toml")
LOCAL = local_path(CONFIG)
LOG_DIR = os.path.join(ROOT, "logs")
# Live status (run -> panel) and thrust sliders (panel -> run). Kept in the repo folder, owned by
# the panel's user: a leftover /tmp file from another user (e.g. a sudo run) can't block them.
RUN_STATE_DIR = os.path.join(ROOT, ".panel_run")
STATUS_FILE = os.path.join(RUN_STATE_DIR, "status.json")
LIVE_FILE = os.path.join(RUN_STATE_DIR, "live.json")
STATE_FILE = os.path.join(ROOT, "panel_state.json")      # panel switches that survive a restart (git-ignored)
RUN_DIR = re.compile(r"\d{8}_\d{6}_[a-z_]+(_\d+)?")
HTML = os.path.join(ROOT, "web", "panel.html")
MISSIONS_DIR = os.path.join(ROOT, "missions")
MISSIONS = {1: {"end_action": "surface"}, 2: {"end_action": "hold"}}   # starting ending of each

# (group, section, key, label, help). Everything else stays as in config.toml.
PARAMS = [
    ("Mission", "mission", "forward1_s", "Forward leg 1", "s"),
    ("Mission", "mission", "forward2_s", "Forward leg 2 (after the turn)", "s"),
    ("Mission", "mission", "forward_power", "Forward power", "0..1"),
    ("Mission", "mission", "turn_deg", "Turn angle (0 = no turn)", "deg"),
    ("Mission", "mission", "turn_direction", "Turn direction", "cw = right"),
    ("Mission", "mission", "turn_rate_dps", "Turn rate", "deg/s"),
    ("Mission", "mission", "flight_mode", "ArduSub mode (MANUAL = no levelling)", ""),
    ("Mission", "depth", "target_m", "Target depth (0 = stay at the surface)", "m"),
    ("Mission", "mission", "end_action", "At the end: surface = come up, hold = stay at depth", ""),
    ("Mission", "mission", "hold_s", "Hold position at the end for (end_action = hold)", "s"),
    ("Mission", "mission", "start_delay_s", "Countdown after RUN, before arming", "s"),
    ("Mission", "mission", "stop_s", "Stop between leg 1 and the turn", "s"),
    ("Mission", "mission", "final_stop_s", "Stop after leg 2, before coming up", "s"),
    ("Timing and safety", "mission", "descend_timeout_s", "Abort if depth not reached in", "s"),
    ("Timing and safety", "depth", "settle_s", "Hold depth this long before going forward", "s"),
    ("Timing and safety", "mission", "turn_settle_s", "Inside the turn band this long before leg 2", "s"),
    ("Timing and safety", "mission", "turn_exit_rate_dps", "...and turning slower than", "deg/s"),
    ("Timing and safety", "mission", "turn_timeout_s", "Turn timeout (then carries on)", "s"),
    ("Timing and safety", "mission", "surface_rate_mps", "End: come up at", "m/s"),
    ("Timing and safety", "mission", "surface_tolerance_m", "End: disarm within this of the start depth", "m"),
    ("Timing and safety", "mission", "surface_timeout_s", "End: disarm anyway after", "s"),
    ("Timing and safety", "mission", "mission_timeout_s", "Mission timeout, from arming", "s"),
    ("Timing and safety", "safety", "max_depth_m", "Abort deeper than", "m"),
    ("Timing and safety", "safety", "max_tilt_deg", "Abort if roll/pitch moves more than (from start)", "deg"),
    ("Depth PID", "depth", "hover_bias", "Hover bias: constant push down", "0..1"),
    ("Depth PID", "depth", "descent_push", "Extra push down until depth reached", "0..1"),
    ("Depth PID", "depth", "max_out", "Max vertical thrust", "0..1"),
    ("Depth PID", "depth", "kp", "kp", "per m"),
    ("Depth PID", "depth", "ki", "ki", ""),
    ("Depth PID", "depth", "kd", "kd", "on depth rate"),
    ("Depth PID", "depth", "i_limit", "i_limit", ""),
    ("Depth PID", "depth", "descent_rate_mps", "Descent rate", "m/s"),
    ("Depth PID", "depth", "tolerance_m", "At-depth band", "m"),
    ("Pressure sensor", "depth", "water_density", "Water density", "kg/m3"),
    ("Pressure sensor", "depth", "bar30_model", "Bar30 model", "auto = detect"),
    ("Pressure sensor", "depth", "i2c_bus", "I2C bus", "/dev/i2c-N"),
    ("Heading PID", "heading", "kp", "kp", "per deg"),
    ("Heading PID", "heading", "ki", "ki", ""),
    ("Heading PID", "heading", "kd", "kd", "on yaw rate"),
    ("Heading PID", "heading", "rate_ff", "rate_ff", "per deg/s"),
    ("Heading PID", "heading", "i_limit", "i_limit", ""),
    ("Heading PID", "heading", "max_out", "max_out", "0..1"),
    ("Heading PID", "heading", "turn_max_out", "Yaw cap during the turn", "0..1"),
    ("Heading PID", "heading", "tolerance_deg", "Turn finished band", "deg"),
]
CHOICES = {("mission", "end_action"): ["surface", "hold"], ("mission", "turn_direction"): ["cw", "ccw"], ("mission", "flight_mode"): ["STABILIZE", "MANUAL"],
           ("depth", "bar30_model"): ["auto", "30ba", "02ba"]}
EDITABLE = {(s, k) for _, s, k, _, _ in PARAMS}


def say(text: str) -> None:
    """Print to the console, never raising: if the terminal is gone (SSH dropped
    without tmux) the panel and the run must carry on regardless."""
    try:
        print(text, flush=True)
    except (OSError, ValueError):
        pass


def console(msg: str) -> None:
    say(f"{datetime.now():%H:%M:%S}  {msg}")


# ----------------------------------------------------------------- parameters
def read_overrides() -> dict:
    return read_toml(LOCAL) if os.path.exists(LOCAL) else {}


def mission_path(n: int) -> str:
    return os.path.join(MISSIONS_DIR, f"mission{n}.toml")


def active_mission() -> int:
    n = load_state().get("mission", 1)
    return n if n in MISSIONS else 1


def ensure_missions() -> None:
    """First start: create both mission files from the values set so far, each with its ending."""
    os.makedirs(MISSIONS_DIR, exist_ok=True)
    current = read_overrides()
    for n, start in MISSIONS.items():
        if os.path.exists(mission_path(n)):
            continue
        ov = {s: dict(v) for s, v in current.items()}
        ov.setdefault("mission", {}).update(start)
        try:
            build(read_toml(CONFIG), ov)
        except ValueError:                       # e.g. a hold that needs a longer timeout
            ov = {"mission": dict(start)}
        write_overrides(mission_path(n), ov, header=f"# Mission {n}: values set in the web panel. "
                                                     "They override config.toml.")
    sync_local(active_mission())


def sync_local(n: int) -> None:
    """Make config.local.toml (what every tool reads) the values of mission n."""
    ov = read_toml(mission_path(n)) if os.path.exists(mission_path(n)) else {}
    if any(ov.values()):
        write_overrides(LOCAL, ov)
    elif os.path.exists(LOCAL):
        os.remove(LOCAL)


def select_mission(n: int) -> None:
    if n not in MISSIONS:
        raise ValueError(f"no mission {n}")
    ensure_missions()
    save_state(mission=n)
    sync_local(n)


def missions_view() -> list:
    out = []
    for n in MISSIONS:
        try:
            ov = read_toml(mission_path(n)) if os.path.exists(mission_path(n)) else {}
            m = build(read_toml(CONFIG), ov).mission
            end = f"holds {m.hold_s:g} s" if m.end_action == "hold" else "comes up"
        except Exception:
            end = "values invalid"
        out.append({"n": n, "label": f"Mission {n}", "end": end})
    return out


def params_view() -> dict:
    base_raw = read_toml(CONFIG)
    base = build(base_raw)
    overrides = read_overrides()
    try:
        cfg = build(base_raw, overrides)
        error = None
    except Exception as exc:  # a broken local file: show config.toml values and the error
        cfg, error = base, f"config.local.toml ignored: {exc}"
    groups: dict = {}
    for group, sec, key, label, unit in PARAMS:
        val = getattr(getattr(cfg, sec), key)
        groups.setdefault(group, []).append({
            "id": f"{sec}.{key}", "label": label, "unit": unit, "value": val,
            "base": getattr(getattr(base, sec), key),
            "type": "str" if isinstance(val, str) else ("int" if isinstance(val, int) else "float"),
            "choices": CHOICES.get((sec, key)),
        })
    return {"groups": [{"name": g, "params": p} for g, p in groups.items()], "error": error,
            "has_local": os.path.exists(LOCAL), "mission": active_mission(), "missions": missions_view()}


def save_params(values: dict) -> None:
    """values: {"section.key": value}. Keeps only values that differ from config.toml.
    Raises ValueError (nothing written) if the result is invalid."""
    base_raw = read_toml(CONFIG)
    base = build(base_raw)
    overrides = read_overrides()
    # drop stale keys the panel no longer edits
    overrides = {s: {k: v for k, v in vals.items() if (s, k) in EDITABLE} for s, vals in overrides.items()}
    for ident, raw in values.items():
        sec, _, key = ident.partition(".")
        if (sec, key) not in EDITABLE:
            raise ValueError(f"{ident} cannot be set from the panel")
        default = getattr(getattr(base, sec), key)
        try:
            if isinstance(default, str):
                val = str(raw).strip()
                if (sec, key) in CHOICES and val not in CHOICES[(sec, key)]:
                    raise ValueError
            elif isinstance(default, int):
                val = int(float(raw))
            else:
                val = float(raw)
                if val != val or val in (float("inf"), float("-inf")):
                    raise ValueError
        except (TypeError, ValueError):
            raise ValueError(f"{ident}: '{raw}' is not a valid value") from None
        if val == default:
            overrides.get(sec, {}).pop(key, None)
        else:
            overrides.setdefault(sec, {})[key] = val
    overrides = {s: v for s, v in overrides.items() if v}
    build(base_raw, overrides)          # validate the combination; raises ValueError
    n = active_mission()
    os.makedirs(MISSIONS_DIR, exist_ok=True)
    write_overrides(mission_path(n), overrides, header=f"# Mission {n}: values set in the web panel. "
                                                       "They override config.toml.")
    sync_local(n)


def reset_params() -> None:
    """Back to config.toml for the active mission, keeping its ending (end_action, hold_s)."""
    n = active_mission()
    keep = {k: v for k, v in read_overrides().get("mission", {}).items() if k in ("end_action", "hold_s")}
    ov = {"mission": keep} if keep else {}
    try:
        build(read_toml(CONFIG), ov)
    except ValueError:
        ov = {"mission": dict(MISSIONS[n])}
    os.makedirs(MISSIONS_DIR, exist_ok=True)
    write_overrides(mission_path(n), ov, header=f"# Mission {n}: values set in the web panel. "
                                                "They override config.toml.")
    sync_local(n)


def kill_file() -> str:
    try:
        return build(read_toml(CONFIG), read_overrides()).safety.kill_file
    except Exception:
        return build(read_toml(CONFIG)).safety.kill_file


# ----------------------------------------------------------------- the run
class Runner:
    def __init__(self):
        self.lock = threading.Lock()
        self.proc: subprocess.Popen | None = None
        self.sim = False
        self.kind = "mission"
        self.started = None
        self.exit_code = None
        self.killed = False
        self.disarm_done = threading.Event()
        self.lines: collections.deque = collections.deque(maxlen=400)
        self.console: list = []          # whole output of this run, saved as console.txt
        self.log_dir = None              # the run's folder under logs/

    def running(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def note(self, msg: str) -> None:
        line = f"{datetime.now():%H:%M:%S}  [panel] {msg}"
        self.lines.append(line)
        self.console.append(line)
        say(line)

    def start(self, sim: bool, kind: str = "mission") -> None:
        with self.lock:
            if self.running():
                raise RuntimeError("a run is already in progress")
            kf = kill_file()
            if os.path.exists(kf):
                os.remove(kf)
                self.note(f"removed old kill file {kf}")
            try:
                os.remove(STATUS_FILE)
            except FileNotFoundError:
                pass
            if kind == "thrust":
                cmd = [sys.executable, "-u", os.path.join(ROOT, "tools", "thrust_test.py"), "--no-prompt",
                       "--status-file", STATUS_FILE] + (["--sim"] if sim else [])
            elif kind == "bar30":
                cmd = [sys.executable, "-u", os.path.join(ROOT, "tools", "check_bar30.py"), "--config",
                       "--duration", "60", "--status-file", STATUS_FILE]
                sim = True                      # nothing to disarm
            else:
                try:
                    os.remove(LIVE_FILE)       # a new run starts from the saved values
                except FileNotFoundError:
                    pass
                cmd = [sys.executable, "-u", os.path.join(ROOT, "run_mission.py"), "--no-prompt",
                       "--status-file", STATUS_FILE, "--live-file", LIVE_FILE]
                if sim:
                    cmd += ["--sim", "--realtime"]
            self.lines.clear()
            self.console = []
            self.log_dir = None
            self.uses_pixhawk = kind in ("mission", "thrust") and not sim
            if self.uses_pixhawk:
                FORWARDER.pause()
            what = {"bar30": "Bar30 CHECK", "thrust": "THRUST TEST"}.get(kind, "RUN")
            what = ("SIM " if sim and kind != "bar30" else "") + what
            self.note(f"{what} pressed: starting " + " ".join(cmd[2:]))
            self.kind = kind
            env = dict(os.environ, PYTHONUNBUFFERED="1")
            # Own session: Ctrl-C in the panel console does not hit the run directly;
            # the panel stops it properly (see shutdown()).
            self.proc = subprocess.Popen(cmd, cwd=ROOT, env=env, stdout=subprocess.PIPE,
                                         stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                         start_new_session=True, text=True, bufsize=1)
            self.sim, self.started, self.exit_code, self.killed = sim, time.time(), None, False
            threading.Thread(target=self._pump, args=(self.proc,), daemon=True).start()

    def _pump(self, proc: subprocess.Popen) -> None:
        for line in proc.stdout:
            line = line.rstrip("\n")
            self.lines.append(line)
            self.console.append(line)
            say("  " + line)
            if self.log_dir is None:
                m = re.search(r"logs[/\\](\d{8}_\d{6}_[a-z_0-9]+)", line)
                if m:
                    self.log_dir = m.group(1)
        code = proc.wait()
        self.exit_code = code
        self.note(f"run exited with code {code}")
        if self.log_dir is None:
            try:
                with open(STATUS_FILE) as fh:
                    self.log_dir = json.load(fh).get("log_dir")
            except (OSError, ValueError):
                pass
        if self.log_dir and RUN_DIR.fullmatch(self.log_dir):
            try:
                with open(os.path.join(LOG_DIR, self.log_dir, "console.txt"), "w") as fh:
                    fh.write("\n".join(self.console) + "\n")
            except OSError as exc:
                self.note(f"could not save console.txt: {exc}")
        if getattr(self, "uses_pixhawk", False):
            if self.killed:
                self.disarm_done.wait(30)   # a force-disarm may still need the port
            FORWARDER.resume()
        if self.killed:
            kf = kill_file()
            if os.path.exists(kf):
                os.remove(kf)

    def kill(self, reason: str = "KILL pressed") -> str:
        kf = kill_file()
        open(kf, "w").close()            # also stops a run started from a terminal
        with self.lock:
            proc = self.proc
            if proc is None or proc.poll() is not None:
                self.note(f"{reason}: no panel run in progress; kill file {kf} created")
                return "no run in progress; kill file created"
            self.killed = True
            self.disarm_done = threading.Event()
            self.note(f"{reason}: kill file created, stopping run (pid {proc.pid})")
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        threading.Thread(target=self._ensure_dead, args=(proc,), daemon=True).start()
        return "stopping"

    def _ensure_dead(self, proc: subprocess.Popen) -> None:
        try:
            self._kill_and_disarm(proc)
        finally:
            self.disarm_done.set()

    def _kill_and_disarm(self, proc: subprocess.Popen) -> None:
        try:
            proc.wait(timeout=3.0)
            return
        except subprocess.TimeoutExpired:
            pass
        self.note("run did not exit within 3 s: killing it and force-disarming")
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        proc.wait()
        if not self.sim:
            self.disarm()

    def disarm(self) -> None:
        try:
            out = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "disarm.py")], cwd=ROOT,
                                 capture_output=True, text=True, timeout=15)
            for line in (out.stdout + out.stderr).strip().splitlines()[-5:]:
                self.note(line)
        except Exception as exc:
            self.note(f"disarm failed: {exc!r}")

    def shutdown(self) -> None:
        if self.running():
            self.kill("panel shutting down")
            try:
                self.proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                pass

    def view(self) -> dict:
        status = None
        try:
            with open(STATUS_FILE) as fh:
                status = json.load(fh)
        except (OSError, ValueError):
            pass
        return {"running": self.running(), "sim": self.sim, "kind": self.kind, "started": self.started,
                "exit_code": self.exit_code, "killed": self.killed,
                "status": status, "log": list(self.lines)[-150:]}


RUNNER = Runner()
FORWARDER = None   # Forwarder, created in main()
_ADDR = {"t": 0.0, "list": []}


def cached_addresses() -> list:
    """The Pi's IPv4 addresses (for the QGC hint), refreshed every 30 s: Wi-Fi may come up late."""
    if time.time() - _ADDR["t"] > 30:
        _ADDR.update(t=time.time(), list=addresses())
    return _ADDR["list"]


def hardware() -> dict:
    try:
        cfg = build(read_toml(CONFIG), read_overrides())
    except Exception:
        cfg = build(read_toml(CONFIG))
    url = cfg.link.url
    out = {"pixhawk": url, "pixhawk_ok": os.path.exists(url) if url.startswith("/dev/") else None}
    if cfg.depth.source == "i2c":
        dev = f"/dev/i2c-{cfg.depth.i2c_bus}"
        out.update(bar30=dev, bar30_ok=os.path.exists(dev))
    kf = cfg.safety.kill_file
    out.update(kill_file=kf, kill_file_present=os.path.exists(kf))
    return out


def recent_logs(n: int = 30) -> list:
    """Run folders (newest first): name, size, result. 'complete' = safe to download now."""
    try:
        names = os.listdir(LOG_DIR)
    except FileNotFoundError:
        return []
    active = None
    if RUNNER.running():
        active = RUNNER.log_dir
        if active is None:
            try:
                with open(STATUS_FILE) as fh:
                    active = json.load(fh).get("log_dir")
            except (OSError, ValueError):
                pass
    out = []
    for name in names:
        full = os.path.join(LOG_DIR, name)
        if not os.path.isdir(full) or not RUN_DIR.fullmatch(name):
            continue
        size, result = 0, None
        for f in os.listdir(full):
            try:
                size += os.path.getsize(os.path.join(full, f))
            except OSError:
                pass
        try:
            with open(os.path.join(full, "result.json")) as fh:
                result = json.load(fh)
        except (OSError, ValueError):
            pass
        out.append({"name": name, "size": size, "mtime": os.path.getmtime(full),
                    "result": (result or {}).get("result"), "reason": (result or {}).get("reason", ""),
                    "complete": name != active})
    out.sort(key=lambda e: e["name"], reverse=True)
    return out[:n]


_LOGS = {"t": 0.0, "running": None, "list": []}


def cached_logs() -> list:
    """recent_logs() at most every 3 s (or when a run starts/ends): the page polls twice a second."""
    now, running = time.time(), RUNNER.running()
    if now - _LOGS["t"] > 3 or running != _LOGS["running"]:
        _LOGS.update(t=now, running=running, list=recent_logs())
    return _LOGS["list"]


def zip_run(name: str):
    """Zip a run folder into a temporary file (not memory: a tlog can be large).
    The tlog is stored, not compressed, so the Pi spends no time on it while a run may be going."""
    tmp = tempfile.TemporaryFile()
    folder = os.path.join(LOG_DIR, name)
    with zipfile.ZipFile(tmp, "w") as z:
        for f in sorted(os.listdir(folder)):
            kind = zipfile.ZIP_STORED if f.endswith(".tlog") else zipfile.ZIP_DEFLATED
            z.write(os.path.join(folder, f), f"{name}/{f}", compress_type=kind, compresslevel=1)
    size = tmp.tell()
    tmp.seek(0)
    return tmp, size


def wifi() -> dict | None:
    """Wi-Fi link quality from /proc/net/wireless (None on Ethernet / no Wi-Fi)."""
    try:
        with open("/proc/net/wireless") as fh:
            lines = fh.read().splitlines()[2:]
    except OSError:
        return None
    for line in lines:
        parts = line.split()
        if len(parts) >= 4:
            try:
                return {"iface": parts[0].rstrip(":"), "dbm": float(parts[3].rstrip("."))}
            except ValueError:
                return None
    return None


# ----------------------------------------------------------------- MAVLink TCP forwarding
class Forwarder:
    """MAVLink over TCP for QGC / Mission Planner on the laptop:
    socat TCP-LISTEN:5760,reuseaddr,fork FILE:/dev/ttyACM0,raw,echo=0

    Only one program may use the Pixhawk's USB port at a time, so while the panel
    runs anything that talks to the Pixhawk (RUN, THRUST TEST) forwarding is paused
    and comes back by itself when that ends. Its on/off state survives a panel
    restart or reboot (panel_state.json). No sudo needed: the dialout group is enough."""

    PORT = 5760

    def __init__(self):
        self.lock = threading.Lock()
        self.enabled = bool(load_state().get("forwarding"))
        self.paused = False
        self.proc: subprocess.Popen | None = None
        self.error = ""
        self.started = None
        threading.Thread(target=self._watch, daemon=True).start()

    def device(self) -> str:
        try:
            return build(read_toml(CONFIG), read_overrides()).link.url
        except Exception:
            return build(read_toml(CONFIG)).link.url

    def running(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def set(self, on: bool) -> None:
        with self.lock:
            self.enabled = on
            save_state(forwarding=on)
        if on:
            self._start()
        else:
            self._stop()
        RUNNER.note(f"MAVLink TCP forwarding {'ON' if on else 'OFF'}")

    def pause(self) -> None:
        with self.lock:
            self.paused = True
        if self.running():
            RUNNER.note("MAVLink TCP forwarding paused: the run needs the Pixhawk port")
            self._stop()

    def resume(self) -> None:
        with self.lock:
            self.paused = False
        if self.enabled:
            self._start()
            RUNNER.note("MAVLink TCP forwarding back on")

    def _start(self) -> None:
        with self.lock:
            if self.running() or not self.enabled or self.paused:
                return
            exe = shutil.which("socat")
            dev = self.device()
            if not exe:
                self.error = "socat is not installed: sudo apt install -y socat (or run ./setup.sh)"
                return
            if not dev.startswith("/dev/"):
                self.error = f"link.url {dev} is not a serial device"
                return
            if not os.path.exists(dev):
                self.error = f"{dev} not found: Pixhawk not plugged in?"
                return
            self.error = ""
            self.proc = subprocess.Popen(
                [exe, f"TCP-LISTEN:{self.PORT},reuseaddr,fork", f"FILE:{dev},raw,echo=0"],
                stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                start_new_session=True, text=True)
            self.started = time.time()

    def _stop(self) -> None:
        with self.lock:
            proc, self.proc = self.proc, None
        if proc is None or proc.poll() is not None:
            return
        try:
            os.killpg(proc.pid, signal.SIGTERM)     # also ends the per-client children of fork
            proc.wait(timeout=3)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.wait()
        time.sleep(0.3)                             # let the kernel release the tty

    def _watch(self) -> None:
        """Start it at panel start if it was on, and restart it if it dies (Pixhawk replugged)."""
        while True:
            if self.enabled and not self.paused and not self.running():
                proc = self.proc
                if proc is not None and proc.poll() is not None:
                    err = (proc.stderr.read() or "").strip().splitlines()
                    self.error = f"socat exited: {err[-1] if err else proc.returncode}; retrying"
                    self.proc = None
                self._start()
            time.sleep(3)

    def view(self) -> dict:
        return {"enabled": self.enabled, "running": self.running(), "paused": self.paused,
                "port": self.PORT, "device": self.device(), "error": self.error}

    def shutdown(self) -> None:
        self._stop()


def load_state() -> dict:
    try:
        with open(STATE_FILE) as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return {}


def save_state(**kw) -> None:
    st = load_state()
    st.update(kw)
    tmp = STATE_FILE + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(st, fh)
    os.replace(tmp, STATE_FILE)


# ----------------------------------------------------------------- HTTP
class Handler(BaseHTTPRequestHandler):
    server_version = "AUVPanel/1"
    # Keep-alive: the page polls twice a second; reusing one TCP connection instead of
    # opening a new one each time rides out Wi-Fi hiccups much better.
    protocol_version = "HTTP/1.1"
    timeout = 30            # an idle keep-alive connection is closed after this

    def handle_one_request(self):
        try:
            super().handle_one_request()
        except (ConnectionError, TimeoutError, OSError):
            self.close_connection = True     # client went away: never a traceback, never a crash

    def log_message(self, fmt, *args):  # keep the console for run output
        pass

    def _send(self, code: int, body: bytes, ctype: str, extra: dict | None = None) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code: int = 200) -> None:
        self._send(code, json.dumps(obj).encode(), "application/json")

    def _body(self) -> dict:
        n = int(self.headers.get("Content-Length") or 0)
        if not n:
            return {}
        return json.loads(self.rfile.read(min(n, 100_000)) or b"{}")

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            with open(HTML, "rb") as fh:
                return self._send(200, fh.read(), "text/html; charset=utf-8")
        if path == "/api/state":
            run = RUNNER.view()
            key = f"{len(run['log'])}|{hash(run['log'][-1]) if run['log'] else 0}|{RUNNER.started}"
            if parse_qs(urlsplit(self.path).query).get("k", [""])[0] == key:
                run["log"] = None            # the page already has this console text
            run["log_key"] = key
            return self._json({"run": run, "hardware": hardware(), "logs": cached_logs(), "wifi": wifi(),
                               "forwarding": FORWARDER.view(), "addresses": cached_addresses(),
                               "host": {"hostname": socket.gethostname(), "user": getpass.getuser()}, "now": time.time()})
        if path == "/api/params":
            try:
                return self._json(params_view())
            except Exception as exc:
                return self._json({"error": f"config.toml: {exc}"}, 500)
        m = re.fullmatch(r"/logs/([\w\-]+)\.zip", path)
        if m and RUN_DIR.fullmatch(m.group(1)) and os.path.isdir(os.path.join(LOG_DIR, m.group(1))):
            fh, size = zip_run(m.group(1))
            with fh:
                self.send_response(200)
                self.send_header("Content-Type", "application/zip")
                self.send_header("Content-Length", str(size))
                self.send_header("Content-Disposition", f'attachment; filename="bengalsub_{m.group(1)}.zip"')
                self.end_headers()
                while True:
                    chunk = fh.read(65536)
                    if not chunk:
                        break
                    self.wfile.write(chunk)
            return
        self._send(404, b"not found", "text/plain")

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        try:
            body = self._body()
        except ValueError:
            return self._json({"error": "bad JSON"}, 400)
        try:
            if path == "/api/live":
                if not (RUNNER.running() and RUNNER.kind == "mission"):
                    raise RuntimeError("live tuning works during a run; otherwise just save the values")
                from auv import live
                return self._json({"ok": True, "live": live.write(LIVE_FILE, body.get("values") or {})})
            if path == "/api/forwarding":
                FORWARDER.set(bool(body.get("on")))
                return self._json({"ok": True, "forwarding": FORWARDER.view()})
            if path == "/api/kill":
                return self._json({"ok": True, "result": RUNNER.kill()})
            if path == "/api/params":
                save_params(body.get("values") or {})
                return self._json({"ok": True, "params": params_view()})
            if path == "/api/params/reset":
                if RUNNER.running():
                    raise RuntimeError("cannot change values during a run")
                reset_params()
                return self._json({"ok": True, "params": params_view()})
            if path == "/api/mission":
                if RUNNER.running():
                    raise RuntimeError("cannot switch missions during a run")
                select_mission(int(body.get("n", 0)))
                RUNNER.note(f"mission {active_mission()} selected")
                return self._json({"ok": True, "params": params_view()})
            if path == "/api/run":
                if RUNNER.running():
                    raise RuntimeError("a run is already in progress")
                if body.get("values"):
                    save_params(body["values"])
                RUNNER.start(sim=bool(body.get("sim")))
                return self._json({"ok": True})
            if path == "/api/thrust_test":
                if RUNNER.running():
                    raise RuntimeError("a run is in progress")
                if body.get("values"):
                    save_params(body["values"])
                RUNNER.start(sim=bool(body.get("sim")), kind="thrust")
                return self._json({"ok": True})
            if path == "/api/check_bar30":
                if RUNNER.running():
                    raise RuntimeError("a run is in progress")
                if body.get("values"):
                    save_params(body["values"])
                RUNNER.start(sim=True, kind="bar30")
                return self._json({"ok": True})
        except (ValueError, RuntimeError) as exc:
            return self._json({"error": str(exc)}, 400)
        self._json({"error": "not found"}, 404)


def addresses() -> list:
    try:
        out = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=2).stdout
        return [a for a in out.split() if ":" not in a]
    except Exception:
        return []


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--host", default="0.0.0.0")
    a = ap.parse_args()

    global FORWARDER
    build(read_toml(CONFIG))   # fail now, loudly, if config.toml itself is broken
    os.makedirs(RUN_STATE_DIR, exist_ok=True)
    try:
        ensure_missions()
    except Exception as exc:   # never stop the panel over the mission files
        console(f"mission files: {exc}")
    FORWARDER = Forwarder()
    os.makedirs(LOG_DIR, exist_ok=True)
    httpd = ThreadingHTTPServer((a.host, a.port), Handler)
    httpd.daemon_threads = True

    def on_term(_sig, _frm):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)   # a dropped SSH session must not stop a run

    console("AUV panel running. Open in a browser:")
    for ip in addresses() or ["<pi-address>"]:
        console(f"    http://{ip}:{a.port}")
    console("Run output appears below. Ctrl-b d leaves this running; Ctrl-C stops the panel.")
    try:
        httpd.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        console("panel stopping")
    finally:
        RUNNER.shutdown()
        FORWARDER.shutdown()
        httpd.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
