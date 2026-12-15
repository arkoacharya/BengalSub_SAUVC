#!/usr/bin/env python3
"""Emergency: neutral thrust + force-disarm the Pixhawk, then exit.

The web panel runs this when a mission it killed does not exit on its own
(so nothing else holds the serial port). Also usable by hand:

    python3 tools/disarm.py
"""
from __future__ import annotations

import os
import sys
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)

from auv.config import load, local_path  # noqa: E402


def main() -> int:
    from pymavlink import mavutil
    path = os.path.join(ROOT, "config.toml")
    link = load(path, local_path(path)).link
    m = mavutil.mavlink_connection(link.url, baud=link.baud, source_system=link.source_system,
                                   source_component=link.source_component)
    hb = m.wait_heartbeat(timeout=5)
    if hb is None:
        print("disarm: no heartbeat from the Pixhawk")
        return 1
    m.target_system, m.target_component = hb.get_srcSystem(), hb.get_srcComponent()
    mu = mavutil.mavlink
    for _ in range(5):
        m.mav.manual_control_send(m.target_system, 0, 0, 500, 0, 0)
        m.mav.command_long_send(m.target_system, m.target_component, mu.MAV_CMD_COMPONENT_ARM_DISARM,
                                0, 0, 21196, 0, 0, 0, 0, 0)
        time.sleep(0.1)
    end = time.monotonic() + 2.0
    while time.monotonic() < end:
        msg = m.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
        if msg is not None and msg.get_srcSystem() == m.target_system and msg.type == hb.type:
            armed = bool(msg.base_mode & mu.MAV_MODE_FLAG_SAFETY_ARMED)
            print("disarm: Pixhawk reports", "STILL ARMED" if armed else "disarmed")
            return 1 if armed else 0
    print("disarm: sent, but no heartbeat to confirm")
    return 1


if __name__ == "__main__":
    sys.exit(main())
