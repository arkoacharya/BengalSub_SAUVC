"""One folder per run under logs/, written on the Pi first, so nothing depends on
the network (it drops as soon as the vehicle dives).

    logs/20261216_101500_run/        run.log          everything printed during the run
                                     telemetry.csv    20 Hz state, setpoints, commands
                                     mavlink.tlog     every MAVLink message from the Pixhawk
                                     config_used.toml the exact values this run used
                                     console.txt      panel only: the full console output
                                     result.json      written last: result + reason

Lines are flushed as they are written and the files fsync'ed at the end, so a run
cut short by a power loss keeps all but the last moment. The web panel lists these
folders and downloads each as a zip once the link is back.
"""
from __future__ import annotations

import json
import os
import time
from dataclasses import asdict
from datetime import datetime

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
LOG_ROOT = os.path.join(ROOT, "logs")


class RunLog:
    def __init__(self, kind: str, sim: bool = False, root: str = LOG_ROOT):
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.name = f"{stamp}_{kind}{'_sim' if sim else ''}"
        self.dir = os.path.join(root, self.name)
        n = 1
        while os.path.exists(self.dir):           # two runs in the same second
            n += 1
            self.dir = os.path.join(root, f"{self.name}_{n}")
        os.makedirs(self.dir)
        self.started = time.time()
        self._fh = open(self.path("run.log"), "w")

    def path(self, name: str) -> str:
        return os.path.join(self.dir, name)

    def log(self, msg: str) -> None:
        line = f"{datetime.now():%H:%M:%S.%f}"[:-3] + f"  {msg}"
        try:
            print(line, flush=True)
        except (OSError, ValueError):     # terminal gone: the file still gets it
            pass
        self._fh.write(line + "\n")
        self._fh.flush()

    def save_config(self, cfg) -> None:
        from .config import write_overrides
        write_overrides(self.path("config_used.toml"),
                        {name: asdict(getattr(cfg, name)) for name in ("link", "depth", "heading", "mission", "safety")},
                        header="# Every value this run used (config.toml + panel values).")

    def finish(self, result: str, reason: str = "", **extra) -> None:
        with open(self.path("result.json"), "w") as fh:
            json.dump(dict(result=result, reason=reason, started=self.started, ended=time.time(), **extra), fh)
            fh.flush()
            os.fsync(fh.fileno())
        self.close()

    def close(self) -> None:
        if self._fh.closed:
            return
        self._fh.flush()
        try:
            os.fsync(self._fh.fileno())
        except OSError:
            pass
        self._fh.close()
