#!/usr/bin/env python3
"""Web control panel for the AUV: set the mission values, RUN, watch, KILL.

Start it with ./panel.sh (it runs this inside tmux, so it survives the SSH
session dropping when the vehicle dives). Then open http://<pi-address>:8080
in a browser on the same network.

* Values you save in the panel go to config.local.toml (git-ignored). They
  override config.toml for the panel, run_mission.py and tools/bench_test.py.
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
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)

from auv.config import build, local_path, read_toml, write_overrides  # noqa: E402

CONFIG = os.path.join(ROOT, "config.toml")
LOCAL = local_path(CONFIG)
LOG_DIR = os.path.join(ROOT, "logs")
STATUS_FILE = "/tmp/auv_panel_status.json"
HTML = os.path.join(ROOT, "web", "panel.html")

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
    ("Mission", "mission", "start_delay_s", "Countdown after RUN, before arming", "s"),
    ("Mission", "mission", "stop_s", "Stop between leg 1 and the turn", "s"),
    ("Timing and safety", "mission", "descend_timeout_s", "Abort if depth not reached in", "s"),
    ("Timing and safety", "depth", "settle_s", "Hold depth this long before going forward", "s"),
    ("Timing and safety", "mission", "turn_settle_s", "Settle after the turn", "s"),
    ("Timing and safety", "mission", "turn_timeout_s", "Turn timeout (then carries on)", "s"),
    ("Timing and safety", "mission", "final_stop_s", "Stop before disarming at the end", "s"),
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
    ("Heading PID", "heading", "tolerance_deg", "Turn finished band", "deg"),
]
CHOICES = {("mission", "turn_direction"): ["cw", "ccw"], ("mission", "flight_mode"): ["STABILIZE", "MANUAL"],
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
            "has_local": os.path.exists(LOCAL)}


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
    if overrides:
        write_overrides(LOCAL, overrides)
    elif os.path.exists(LOCAL):
        os.remove(LOCAL)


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
        self.lines: collections.deque = collections.deque(maxlen=400)

    def running(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def note(self, msg: str) -> None:
        line = f"{datetime.now():%H:%M:%S}  [panel] {msg}"
        self.lines.append(line)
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
                cmd = [sys.executable, "-u", os.path.join(ROOT, "run_mission.py"), "--no-prompt",
                       "--status-file", STATUS_FILE]
                if sim:
                    cmd += ["--sim", "--realtime"]
            self.lines.clear()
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
            say("  " + line)
        code = proc.wait()
        self.exit_code = code
        self.note(f"run exited with code {code}")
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
            self.note(f"{reason}: kill file created, stopping run (pid {proc.pid})")
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        threading.Thread(target=self._ensure_dead, args=(proc,), daemon=True).start()
        return "stopping"

    def _ensure_dead(self, proc: subprocess.Popen) -> None:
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


def recent_logs(n: int = 12) -> list:
    try:
        names = [f for f in os.listdir(LOG_DIR) if f.endswith((".csv", ".log"))]
    except FileNotFoundError:
        return []
    names.sort(key=lambda f: os.path.getmtime(os.path.join(LOG_DIR, f)), reverse=True)
    return names[:n]


# ----------------------------------------------------------------- HTTP
class Handler(BaseHTTPRequestHandler):
    server_version = "AUVPanel/1"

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
            return self._json({"run": RUNNER.view(), "hardware": hardware(), "logs": recent_logs(),
                               "now": time.time()})
        if path == "/api/params":
            try:
                return self._json(params_view())
            except Exception as exc:
                return self._json({"error": f"config.toml: {exc}"}, 500)
        m = re.fullmatch(r"/logs/([\w.\-]+\.(csv|log))", path)
        if m and os.path.isfile(os.path.join(LOG_DIR, m.group(1))):
            with open(os.path.join(LOG_DIR, m.group(1)), "rb") as fh:
                return self._send(200, fh.read(), "text/plain; charset=utf-8",
                                  {"Content-Disposition": f'attachment; filename="{m.group(1)}"'})
        self._send(404, b"not found", "text/plain")

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        try:
            body = self._body()
        except ValueError:
            return self._json({"error": "bad JSON"}, 400)
        try:
            if path == "/api/kill":
                return self._json({"ok": True, "result": RUNNER.kill()})
            if path == "/api/params":
                save_params(body.get("values") or {})
                return self._json({"ok": True, "params": params_view()})
            if path == "/api/params/reset":
                if RUNNER.running():
                    raise RuntimeError("cannot change values during a run")
                if os.path.exists(LOCAL):
                    os.remove(LOCAL)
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

    build(read_toml(CONFIG))   # fail now, loudly, if config.toml itself is broken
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
        httpd.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
