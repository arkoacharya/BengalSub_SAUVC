#!/usr/bin/env python3
"""Joystick panel: drive the AUV by hand from a browser. Surge, sway and yaw only.

Start it with ./joystick.sh (tmux session "auvjoy"), then open
http://<pi-address>:8090 on a laptop or phone on the same network.

* On-screen sticks (touch or mouse), the keyboard, or a USB / Bluetooth gamepad
  plugged into the laptop (browser Gamepad API).
* No depth: vertical thrust is always neutral (MANUAL_CONTROL z = 500). The Bar30
  is not read and there is NO depth limit in this mode. The vehicle floats or sinks
  only by its own buoyancy.
* What still stops it:
    - DISARM / KILL button (or Space, or gamepad B)
    - commands stop arriving from the browser: neutral after 0.5 s, disarm after 1.5 s
      (Wi-Fi drop, tab closed or hidden, laptop asleep)
    - the kill file (`touch /tmp/auv_kill`, or KILL in the 8080 panel)
    - the mechanical kill switch, as always
* The Pixhawk port is shared with the 8080 panel through a lock: CONNECT here takes
  it, RELEASE gives it back. While the joystick has it, RUN / THRUST TEST / MAVLink
  forwarding in the 8080 panel wait, and the other way round.

Only the Python standard library and pymavlink are used.
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import os
import queue
import signal
import socket
import subprocess
import sys
import threading
import time
from dataclasses import replace
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)

from auv.config import FLIGHT_MODES, build, local_path, read_toml  # noqa: E402
from auv.portlock import PortBusy, PortLock  # noqa: E402

CONFIG = os.path.join(ROOT, "config.toml")
HTML = os.path.join(ROOT, "web", "joystick.html")
OWNER = "the joystick panel (port 8090): press RELEASE there"

LOOP_HZ = 20.0
NEUTRAL_AFTER_S = 0.5     # no command from the browser this long -> thrusters neutral
DISARM_AFTER_S = 1.5      # ... this long -> disarm
DRIVER_HOLD_S = 2.0       # another browser can take over the sticks after this much silence
HB_TIMEOUT_S = 3.0


def say(text: str) -> None:
    try:
        print(text, flush=True)
    except (OSError, ValueError):
        pass


def clamp(v, lo=-1.0, hi=1.0) -> float:
    v = float(v)
    if v != v:
        raise ValueError("not a number")
    return max(lo, min(hi, v))


def load_cfg():
    raw = read_toml(CONFIG)
    try:
        lp = local_path(CONFIG)
        return build(raw, read_toml(lp) if os.path.exists(lp) else None)
    except Exception:
        return build(raw)


# ----------------------------------------------------------------- simulated vehicle
class SimVehicle:
    """Stands in for MavVehicle with --sim: heading follows the yaw command."""

    def __init__(self, log=print):
        from auv.vehicle import VehicleState
        self.log = log
        self.state = VehicleState(heading=90.0, mode="STABILIZE")
        self._t = time.monotonic()
        self._r = 0.0

    def connect(self, timeout: float = 0) -> None:
        self.log("SIM: pretend Pixhawk connected")

    def poll(self) -> None:
        now = time.monotonic()
        s = self.state
        dt, self._t = now - self._t, now
        s.yaw_rate = 0.8 * s.yaw_rate + 0.2 * (self._r * 60.0 if s.armed else 0.0)
        s.heading = (s.heading + s.yaw_rate * dt) % 360.0
        s.hb_t = s.att_t = now

    def send_control(self, forward=0.0, lateral=0.0, vertical_down=0.0, yaw=0.0) -> None:
        from auv.vehicle import to_thrust_axes
        x, y, z, r = to_thrust_axes(forward, lateral, vertical_down, yaw)
        self._r = r / 1000.0
        armed = self.state.armed
        pwm = lambda v: 1500 + int(400 * max(-1000, min(1000, v)) / 1000) if armed else 1500
        # roughly a vectored frame: 4 horizontal (outputs 3-6), 4 vertical at neutral (7-10)
        self.state.servo = (0, 0, pwm(x - y - r), pwm(x + y + r), pwm(-x - y + r), pwm(-x + y - r),
                            1500, 1500, 1500, 1500)
        self.state.servo_t = time.monotonic()

    def neutral(self) -> None:
        self.send_control()

    def set_mode(self, name: str, timeout: float = 0) -> bool:
        self.state.mode = name
        return True

    def arm(self, timeout: float) -> bool:
        self.state.armed = True
        return True

    def disarm(self) -> None:
        self.state.armed = False
        self.neutral()

    def close(self) -> None:
        pass


# ----------------------------------------------------------------- the controller
class Joystick:
    """Owns the Pixhawk link. One thread does all MAVLink I/O; HTTP handlers only
    set the stick values or queue a request and wait for its answer."""

    def __init__(self, sim: bool = False, url: str | None = None):
        self.sim, self.url = sim, url
        self.lock = threading.Lock()
        self.portlock = PortLock()
        self.v = None
        self.cmd = (0.0, 0.0, 0.0)          # surge, sway, yaw from the browser, -1..1
        self.cmd_t = 0.0
        self.driver = ""                    # browser id that sends the sticks
        self.gain, self.yaw_gain = 0.4, 0.4
        self.flight_mode = "STABILIZE"
        self.out = (0.0, 0.0, 0.0)          # what is sent after gains (0 when not armed / stale)
        self.note_text = ""
        self.lines: collections.deque = collections.deque(maxlen=200)
        self.requests: queue.Queue = queue.Queue()
        self.stop = threading.Event()
        self._last_disarm_try = 0.0
        self._hb_lost_noted = False
        self._errors = 0
        self.kill_file = "/tmp/auv_kill"
        try:
            cfg = load_cfg()
            self.kill_file = cfg.safety.kill_file
            if cfg.mission.flight_mode in FLIGHT_MODES:
                self.flight_mode = cfg.mission.flight_mode
        except Exception as exc:
            self.log(f"config.toml: {exc}")
        self.thread = threading.Thread(target=self._loop, daemon=True)

    def start(self) -> None:
        self.thread.start()

    def log(self, msg: str) -> None:
        line = f"{datetime.now():%H:%M:%S}  {msg}"
        self.lines.append(line)
        say(line)

    # ---------- called from HTTP threads ----------
    def set_cmd(self, surge, sway, yaw, driver: str = "") -> None:
        c = (clamp(surge), clamp(sway), clamp(yaw))
        now = time.monotonic()
        with self.lock:
            if driver and self.driver and driver != self.driver and now - self.cmd_t < DRIVER_HOLD_S:
                raise RuntimeError("another browser is driving; close it, or wait 2 s after it stops")
            self.driver = driver or self.driver
            self.cmd, self.cmd_t = c, now

    def settings(self, values: dict) -> None:
        with self.lock:
            if "gain" in values:
                self.gain = clamp(values["gain"], 0.05, 1.0)
            if "yaw_gain" in values:
                self.yaw_gain = clamp(values["yaw_gain"], 0.05, 1.0)
        if "flight_mode" in values and values["flight_mode"] != self.flight_mode:
            mode = str(values["flight_mode"])
            if mode not in FLIGHT_MODES:
                raise ValueError(f"mode must be one of {FLIGHT_MODES}")
            self.flight_mode = mode
            if self.v is not None:
                self.request("mode", timeout=5)

    def request(self, what: str, timeout: float = 15.0) -> str:
        done = threading.Event()
        box: list = [None, None]
        self.requests.put((what, done, box))
        if not done.wait(timeout):
            raise RuntimeError(f"{what}: no answer in {timeout:.0f} s")
        if box[1] is not None:
            raise RuntimeError(str(box[1]))
        return box[0] or "ok"

    def kill(self, reason: str) -> str:
        """Disarm now. Also usable when the control thread is busy: queues it first."""
        self.log(f"{reason}: disarming")
        with self.lock:
            self.cmd, self.cmd_t = (0.0, 0.0, 0.0), 0.0
        try:
            return self.request("disarm", timeout=5)
        except RuntimeError as exc:
            return str(exc)

    def view(self) -> dict:
        now = time.monotonic()
        v = self.v
        s = v.state if v is not None else None
        with self.lock:
            out = {"connected": v is not None, "sim": self.sim, "flight_mode": self.flight_mode,
                   "gain": self.gain, "yaw_gain": self.yaw_gain,
                   "cmd": list(self.cmd), "cmd_age": (now - self.cmd_t) if self.cmd_t else None,
                   "out": list(self.out), "note": self.note_text, "log": list(self.lines)[-60:],
                   "limits": {"neutral_after_s": NEUTRAL_AFTER_S, "disarm_after_s": DISARM_AFTER_S},
                   "kill_file": os.path.exists(self.kill_file)}
        if s is None:
            out["port_holder"] = self.portlock.holder()
            return out
        fin = lambda x: None if x != x else round(x, 2)
        out.update({"armed": s.armed, "mode": s.mode, "heading": fin(s.heading), "yaw_rate": fin(s.yaw_rate),
                    "roll": fin(s.roll), "pitch": fin(s.pitch),
                    "hb_age": round(now - s.hb_t, 2) if s.hb_t else None,
                    "att_age": round(now - s.att_t, 2) if s.att_t else None,
                    "servo": list(s.servo[2:10]) if s.servo and now - s.servo_t < 2 else []})
        return out

    # ---------- the control thread ----------
    def _loop(self) -> None:
        period = 1.0 / LOOP_HZ
        nxt = time.monotonic()
        while not self.stop.is_set():
            try:
                self._handle_requests()
                if self.v is not None:
                    self._tick()
                self._errors = 0
            except Exception as exc:          # never let the loop die with the vehicle armed
                self._errors += 1
                if self._errors <= 3:
                    self.log(f"control loop error: {exc!r}")
                self._safe_disarm()
                if self._errors >= 20:        # e.g. USB unplugged: give the port up, CONNECT again later
                    self.log("link keeps failing: releasing the Pixhawk port")
                    self._release()
                    self._errors = 0
                time.sleep(0.2)
            nxt += period
            delay = nxt - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                nxt = time.monotonic()
        self._release()

    def _handle_requests(self) -> None:
        while True:
            try:
                what, done, box = self.requests.get_nowait()
            except queue.Empty:
                return
            try:
                box[0] = getattr(self, "_do_" + what)()
            except Exception as exc:
                box[1] = exc
            finally:
                done.set()

    def _tick(self) -> None:
        v = self.v
        now = time.monotonic()
        v.poll()
        s = v.state
        with self.lock:
            cmd, age = self.cmd, (now - self.cmd_t) if self.cmd_t else 1e9
            gain, yaw_gain = self.gain, self.yaw_gain
        hb_age = now - s.hb_t if s.hb_t else 1e9
        if hb_age > HB_TIMEOUT_S and not self._hb_lost_noted:
            self._hb_lost_noted = True
            self.log(f"no heartbeat from the Pixhawk for {hb_age:.0f} s (cable?)")
        elif hb_age <= HB_TIMEOUT_S:
            self._hb_lost_noted = False
        if s.armed and os.path.exists(self.kill_file):
            self.log(f"kill file {self.kill_file} found: disarming")
            self._safe_disarm()
        elif s.armed and age > DISARM_AFTER_S:
            self.log(f"no stick commands for {min(age, 99):.1f} s: disarming")
            self._safe_disarm()
        if s.armed and age <= NEUTRAL_AFTER_S:
            out = (cmd[0] * gain, cmd[1] * gain, cmd[2] * yaw_gain)
            self.note_text = ""
        else:
            out = (0.0, 0.0, 0.0)
            if s.armed and age > NEUTRAL_AFTER_S:
                self.note_text = "commands stopped: thrusters neutral"
        self.out = out
        v.send_control(forward=out[0], lateral=out[1], vertical_down=0.0, yaw=out[2])

    def _safe_disarm(self) -> None:
        v = self.v
        if v is None:
            return
        now = time.monotonic()
        if now - self._last_disarm_try < 0.5:
            return
        self._last_disarm_try = now
        self.out = (0.0, 0.0, 0.0)
        v.disarm()

    def _do_connect(self) -> str:
        if self.v is not None:
            return "already connected"
        if not self.sim:
            self.portlock.acquire(OWNER)      # PortBusy names the holder
        try:
            if self.sim:
                v = SimVehicle(log=self.log)
            else:
                from auv.vehicle import MavVehicle
                link = load_cfg().link
                if self.url:
                    link = replace(link, url=self.url)
                if link.url.startswith("/dev/") and not os.path.exists(link.url):
                    raise RuntimeError(f"{link.url} not found: Pixhawk not plugged in?")
                # depth_mode "none": no Bar30, no pressure checks
                v = MavVehicle(link, 997.0, log=self.log, depth_mode="none")
            v.connect(timeout=8)
        except BaseException:
            self.portlock.release()
            raise
        self.v = v
        self.log("Pixhawk connected (joystick has the port)")
        return "connected"

    def _do_release(self) -> str:
        self._release()
        return "released"

    def _release(self) -> None:
        v, self.v = self.v, None
        if v is not None:
            try:
                if v.state.armed:
                    v.disarm()
                else:
                    v.neutral()
            except Exception as exc:
                self.log(f"release: {exc!r}")
            try:
                if getattr(v, "m", None) is not None:
                    v.m.close()
            except Exception:
                pass
            self.log("Pixhawk port released")
        self.portlock.release()

    def _do_mode(self) -> str:
        if self.v is None:
            return "saved"
        ok = self.v.set_mode(self.flight_mode, timeout=3)
        self.log(f"mode {self.flight_mode}: {'ok' if ok else 'NOT confirmed by the Pixhawk'}")
        if not ok:
            raise RuntimeError(f"Pixhawk did not switch to {self.flight_mode}")
        return self.flight_mode

    def _do_arm(self) -> str:
        v = self.v
        if v is None:
            raise RuntimeError("press CONNECT first")
        now = time.monotonic()
        with self.lock:
            cmd, age = self.cmd, (now - self.cmd_t) if self.cmd_t else 1e9
        if age > NEUTRAL_AFTER_S:
            raise RuntimeError("no stick commands arriving from this page: cannot arm")
        if max(abs(c) for c in cmd) > 0.1:
            raise RuntimeError("centre the sticks before arming")
        if os.path.exists(self.kill_file):
            os.remove(self.kill_file)
            self.log(f"removed old kill file {self.kill_file}")
        if v.state.mode != self.flight_mode and not v.set_mode(self.flight_mode, timeout=3):
            raise RuntimeError(f"Pixhawk did not switch to {self.flight_mode}")
        self.log(f"arming in {self.flight_mode} (depth safety OFF in joystick mode)")
        if not v.arm(timeout=5):
            raise RuntimeError("Pixhawk refused to arm (pre-arm check? see QGC messages)")
        self.log("ARMED")
        return "armed"

    def _do_disarm(self) -> str:
        if self.v is None:
            return "not connected"
        self._last_disarm_try = 0.0
        self._safe_disarm()
        self.v.poll()
        self.log("disarmed" if not self.v.state.armed else "disarm sent")
        return "disarmed"


JOY: Joystick | None = None


# ----------------------------------------------------------------- HTTP
class Handler(BaseHTTPRequestHandler):
    server_version = "AUVJoystick/1"
    protocol_version = "HTTP/1.1"      # keep-alive: 10 Hz stick posts reuse one connection
    timeout = 30

    def handle_one_request(self):
        try:
            super().handle_one_request()
        except (ConnectionError, TimeoutError, OSError):
            self.close_connection = True

    def log_message(self, fmt, *args):
        pass

    def _send(self, code: int, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code: int = 200) -> None:
        self._send(code, json.dumps(obj).encode(), "application/json")

    def _body(self) -> dict:
        n = int(self.headers.get("Content-Length") or 0)
        return json.loads(self.rfile.read(min(n, 10_000)) or b"{}") if n else {}

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            with open(HTML, "rb") as fh:
                return self._send(200, fh.read(), "text/html; charset=utf-8")
        if path == "/api/state":
            st = JOY.view()
            st["host"] = socket.gethostname()
            return self._json(st)
        self._send(404, b"not found", "text/plain")

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        try:
            body = self._body()
        except ValueError:
            return self._json({"error": "bad JSON"}, 400)
        try:
            if path == "/api/cmd":
                JOY.set_cmd(body.get("surge", 0), body.get("sway", 0), body.get("yaw", 0),
                            str(body.get("driver", ""))[:40])
                v = JOY.v
                return self._json({"ok": True, "armed": bool(v and v.state.armed), "out": JOY.out})
            if path in ("/api/kill", "/api/disarm"):
                return self._json({"ok": True, "result": JOY.kill(str(body.get("reason") or "DISARM pressed"))})
            if path == "/api/connect":
                return self._json({"ok": True, "result": JOY.request("connect")})
            if path == "/api/release":
                return self._json({"ok": True, "result": JOY.request("release")})
            if path == "/api/arm":
                return self._json({"ok": True, "result": JOY.request("arm")})
            if path == "/api/settings":
                JOY.settings(body)
                return self._json({"ok": True})
        except PortBusy as exc:
            return self._json({"error": str(exc)}, 409)
        except (ValueError, RuntimeError, TypeError) as exc:
            return self._json({"error": str(exc)}, 400)
        self._json({"error": "not found"}, 404)


def addresses() -> list:
    try:
        out = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=2).stdout
        return [a for a in out.split() if ":" not in a]
    except Exception:
        return []


def main() -> int:
    global JOY
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--sim", action="store_true", help="no Pixhawk: a pretend vehicle, to try the page")
    ap.add_argument("--url", help="MAVLink URL instead of link.url in config.toml")
    a = ap.parse_args()

    JOY = Joystick(sim=a.sim, url=a.url)
    JOY.start()
    httpd = ThreadingHTTPServer((a.host, a.port), Handler)
    httpd.daemon_threads = True

    def on_term(_sig, _frm):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)

    JOY.log("joystick panel running" + (" (SIM)" if a.sim else "") + ". Open in a browser:")
    for ip in addresses() or ["<pi-address>"]:
        JOY.log(f"    http://{ip}:{a.port}")
    try:
        httpd.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        JOY.log("joystick panel stopping")
    finally:
        JOY.stop.set()
        JOY.thread.join(timeout=5)     # the loop disarms and releases the port on its way out
        httpd.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
