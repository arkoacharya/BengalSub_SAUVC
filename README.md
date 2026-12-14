# BengalSub: SAUVC 2027 AUV software

Software for the BengalSub AUV: an onboard computer (Jetson or Raspberry Pi 4)
talks MAVLink to a Pixhawk 6X running **ArduSub** (Vectored6DOF frame) with a
Blue Robotics **Bar30** depth sensor on the Pixhawk's I2C.

Right now it runs the qualification / video run:

    surface -> descend to 0.45 m -> 15 s forward -> stop -> 180 deg clockwise turn -> 15 s forward -> stop -> disarm (floats up)

## How control is split

| Axis | Who holds it (default) | How we command it |
|---|---|---|
| Depth | **ArduSub ALT_HOLD**, 400 Hz on the Pixhawk, from the Bar30 | `SET_POSITION_TARGET_GLOBAL_INT` (alt field), ramped at `descent_rate_mps` |
| Heading ("straightening") | **ArduSub ALT_HOLD** attitude controller, from the Pixhawk's own heading | `SET_ATTITUDE_TARGET` (yaw), swept for the turn |
| Roll / pitch | ArduSub, kept level | (part of the same attitude target) |
| Forward / lateral | open loop | `MANUAL_CONTROL` x / y |

The onboard computer reads depth back from `VFR_HUD.alt` (the same frame as the
ALT_HOLD target) and heading from `ATTITUDE.yaw`, and uses them for the mission
steps, the safety aborts and the CSV log.

**Heading straightening:** at arming the current Pixhawk heading is locked and
held on both legs, so the vehicle drives straight even if one thruster is
stronger or the water pushes it. For the turn, the heading target sweeps
180 deg clockwise at `turn_rate_dps`, and the sweep waits if the vehicle falls
more than 45 deg behind. That fixes the turn direction, because ArduSub always
turns the short way to a heading it is given.

### What we checked in the ArduSub source (Sub-4.5 and master)
* In ALT_HOLD, `SET_POSITION_TARGET_GLOBAL_INT` with Z not ignored sets the
  depth target directly from `alt` (metres, up positive). Lat/lon are not used.
* In ALT_HOLD, `SET_ATTITUDE_TARGET` with the throttle-ignore bit is held as the
  roll/pitch/yaw target for 5 s after the last message (we send at 20 Hz).
* `MANUAL_CONTROL` z must stay at **500** in ALT_HOLD. Anything else is treated
  as pilot climb input and moves the depth target. The code always sends 500 in
  this mode.
* ArduSub only takes `MANUAL_CONTROL` from the GCS system id (`SYSID_MYGCS`,
  default 255). That is why we use `source_system = 255`.

### Fallback: companion PIDs
Each axis has a switch in `config.toml`:

```toml
[depth]
mode = "autopilot"   # or "companion": ArduSub STABILIZE + our depth PID on the Bar30 pressure
[heading]
mode = "autopilot"   # or "companion": our heading PID, sent as MANUAL_CONTROL yaw
```

Use the fallbacks only if ALT_HOLD misbehaves. `heading.mode = "autopilot"`
needs `depth.mode = "autopilot"`, because ArduSub only takes a heading target
in ALT_HOLD. In companion heading mode, ArduSub's joystick gain
(`JS_GAIN_DEFAULT`) and yaw dead zone shrink small corrections, so the gains
will need more tuning.

## Code layout

```
run_mission.py      operator flow: connect, zero depth, show plan, wait for "GO", run loop
auv/vehicle.py      MAVLink link: heartbeat, MANUAL_CONTROL, depth/heading targets,
                    ATTITUDE / VFR_HUD / Bar30 pressure in, arm/disarm, mode
auv/control.py      depth setpoint ramp, heading hold + directed turn sweep, companion PIDs
auv/mission.py      state machine, safety checks, CSV telemetry, run_loop() (always disarms on exit)
auv/sim.py          crude simulated vehicle (also imitates ALT_HOLD) for offline testing
auv/config.py       loads config.toml, rejects typos and unsafe combinations
config.toml         every number: depth, gains, durations, power, timeouts
tools/check_link.py bench check, never arms
tools/set_motor_outputs.py  moves thrusters to Pixhawk outputs 3-10 (writes params only with --apply)
tests/              offline tests (simulator + fake-ArduSub MAVLink loopback)
```

Plain pymavlink in one 20 Hz loop, no ROS. Each part maps 1:1 onto a ROS 2 node
later (link, depth, heading, mission) if vision needs it for the finals.

## One-time setup

### Pixhawk 6X (QGroundControl)
1. Flash the current stable **ArduSub**. Set the frame to **Vectored6DOF**
   (`FRAME_CONFIG`). In the motor test, with the vehicle in water, check every
   thruster spins the right way.
2. **Thrusters on outputs 3-10** (outputs 1-2 unused), see the next section.
3. Calibrate the accelerometers and compass.
4. Plug the Bar30 into I2C. In QGC, check a depth value is shown and that it
   rises when the sensor goes under water. ALT_HOLD will refuse to engage without
   a healthy depth sensor.
5. Parameters worth checking:
   * `SYSID_MYGCS` = 255, the default (renamed `MAV_GCS_SYSID` in the newest firmware). It must match our `source_system`.
   * `JS_GAIN_DEFAULT`: ArduSub multiplies every `MANUAL_CONTROL` axis by this
     gain. So `forward_power = 0.5` with gain 0.5 is about a quarter of full
     thrust. Measure the speed in the pool and set `forward_power` from that.
   * `FS_PILOT_INPUT` / `FS_PILOT_TIMEOUT`: if the program dies, MANUAL_CONTROL
     stops and ArduSub goes neutral. Keep this failsafe enabled.
   * Depth hold tuning (in water): `PSC_POSZ_P`, `PSC_VELZ_P`, `PSC_ACCZ_P`/`_I`.
     Heading: `ATC_ANG_YAW_P` and the `ATC_RAT_YAW_*` gains.
6. Heading: compasses near thrusters and batteries are often poor. If the
   heading jumps when the thrusters spin, try the run with the compass disabled.
   Gyro-only yaw drifts very little over one minute.

### Thruster outputs 3-10
ArduSub puts Motor 1-8 on outputs 1-8 by default. We leave outputs 1-2 free,
so thruster N (its number in ArduSub's Vectored6DOF frame diagram) plugs into
output N+2. On the Pixhawk 6X, outputs 1-8 are the **MAIN** pins and 9-16 the
**AUX** pins, so thrusters 7 and 8 go on **AUX 1 and AUX 2**.

| Parameter | Value | Meaning |
|---|---|---|
| `SERVO1_FUNCTION` | 0 | disabled |
| `SERVO2_FUNCTION` | 0 | disabled |
| `SERVO3_FUNCTION` | 33 | Motor1 (MAIN 3) |
| `SERVO4_FUNCTION` | 34 | Motor2 (MAIN 4) |
| `SERVO5_FUNCTION` | 35 | Motor3 (MAIN 5) |
| `SERVO6_FUNCTION` | 36 | Motor4 (MAIN 6) |
| `SERVO7_FUNCTION` | 37 | Motor5 (MAIN 7) |
| `SERVO8_FUNCTION` | 38 | Motor6 (MAIN 8) |
| `SERVO9_FUNCTION` | 39 | Motor7 (AUX 1) |
| `SERVO10_FUNCTION` | 40 | Motor8 (AUX 2) |
| `SERVO3..10_MIN / _MAX / _TRIM` | 1100 / 1900 / 1500 | Blue Robotics ESC range |

Set them in QGC (Vehicle Setup > Parameters, search `SERVO`) or from the
onboard computer, with the vehicle disarmed:

```bash
python3 tools/set_motor_outputs.py            # shows current vs wanted, writes nothing
python3 tools/set_motor_outputs.py --apply    # writes them and reads each one back
```

Then **reboot the Pixhawk** and, with the vehicle in water, run QGC's motor test
for each motor. Check two things: the right thruster spins, and it pushes the
way the frame diagram shows. If one pushes the wrong way, flip it with
`MOT_n_DIRECTION = -1` (n = motor number, not output number) instead of
rewiring.

Do not set `SERVO1/2_FUNCTION` to a motor later, or that motor will be driven
from two pins.

### Onboard computer (Jetson or Raspberry Pi 4)
Works on Python 3.8 or newer. That covers JetPack 5 (Ubuntu 20.04, Python
3.8), JetPack 6 (Ubuntu 22.04, Python 3.10) and Raspberry Pi OS Bookworm
(Python 3.11).

```bash
sudo apt install -y git python3-venv python3-pip tmux
sudo usermod -aG dialout $USER          # serial port access; log out and back in

# Ubuntu / Jetson only: ModemManager grabs /dev/ttyACM* and garbles MAVLink
sudo systemctl disable --now ModemManager

git clone https://github.com/arkoacharya/BengalSub_SAUVC.git ~/BengalSub_SAUVC
cd ~/BengalSub_SAUVC
python3 -m venv .venv && . .venv/bin/activate
pip install -U pip && pip install -r requirements.txt
# if pip tries to build lxml from source on the Jetson: sudo apt install -y libxml2-dev libxslt1-dev

python3 -m unittest discover -s tests -v    # offline tests, no hardware needed
python3 tests/mavlink_loopback.py           # MAVLink code vs a fake ArduSub
python3 run_mission.py --sim                # whole mission in the simulator
```

To update later: `cd ~/BengalSub_SAUVC && git pull`. Keep any local changes to
`config.toml` committed, or `git stash` them before pulling.

Connect the Pixhawk by USB. It shows up as `/dev/ttyACM0`; a name that never
changes is in `ls /dev/serial/by-id/`. To use TELEM2 instead, set
`url = "/dev/ttyTHS1"` (Jetson UART; `ttyTHS0` on some models) or `"/dev/serial0"` (Pi), set `baud = 921600`,
and match `SERIAL2_BAUD`. If you run BlueOS or mavlink-router, they own the port;
use a UDP endpoint such as `udpin:0.0.0.0:14550`.

### Bench check (no arming)
```bash
python3 tools/check_link.py               # live mode, heading, ArduSub depth, pressures
python3 tools/check_link.py --find-bar30  # names the SCALED_PRESSUREn message that is the Bar30
```
Rotate the vehicle by hand: the heading should follow (clockwise = increasing).
Dip the Bar30: "ArduSub depth" should rise.

## Running in the pool

The vehicle has no tether during the run, so your SSH session will drop. Run
inside `tmux` so the program keeps going:

```bash
ssh <user>@<onboard-computer>
cd ~/BengalSub_SAUVC && . .venv/bin/activate
tmux new -s run
python3 run_mission.py
#  -> vehicle floating at the surface: press Enter (zeros depth)
#  -> check the plan it prints (mode ALT_HOLD, depth/heading by autopilot), type GO
#  -> 10 s countdown: disconnect, hold the vehicle against the start wall, let go
# Ctrl-b d detaches; `tmux attach -t run` re-attaches after you reconnect.
```

Each run writes `logs/run_<time>.log` and `logs/run_<time>.csv` at 20 Hz:
depth, depth setpoint, raw Bar30 depth, heading, heading setpoint, commands and
mode. Open the CSV in a spreadsheet to tune.

### Suggested first pool session
1. Shorten the legs (`forward1_s = forward2_s = 3`, `forward_power = 0.3`).
   Check that ALT_HOLD reaches and holds 0.45 m, and that the heading stays
   locked.
2. If depth bounces, tune ArduSub's `PSC_*Z*` parameters. If the turn lags or
   overshoots, tune `ATC_ANG_YAW_P` or lower `turn_rate_dps`.
3. Measure how far the vehicle goes in 15 s at your `forward_power`. The gate
   is about 10 m out: the first leg must take the vehicle fully through it, and
   the turn must not hit the gate or the far wall.

## Safety

* **Never arms on its own.** Press Enter to zero depth, then type `GO`
  exactly. A `start_delay_s` countdown (10 s) follows with the thrusters disarmed.
* **Kill paths** (any one stops thrust and force-disarms):
  1. The physical kill switch (required by the rules; the real safety device).
  2. `Ctrl-C` in the terminal, or `kill <pid>` (SIGTERM).
  3. `touch /tmp/auv_kill` from any shell. The program refuses to start while this file exists.
* **Automatic aborts:** mission timeout (100 s from arming), Pixhawk heartbeat
  lost (3 s), depth or attitude data older than 1 s, depth beyond 1.0 m (the
  gate's bottom bar), roll or pitch beyond 45 deg, depth not reached within 25 s,
  the autopilot disarming (kill switch or failsafe), ALT_HOLD or arming refused,
  any exception.
* On abort and at the end: neutral thrust, then force-disarm (sent 3 times). The
  vehicle **must be positively buoyant** so it floats up when disarmed.

## Things still guessed (check them in the pool)
* `forward_power`, `turn_rate_dps` and every companion-mode gain are simulator
  values only.
* Depth: target 0.45 m (hull centre), abort at 1.0 m. If your hull is tall,
  change both in `config.toml`.
* `turn_direction = "cw"` follows the video rule. The qualification run itself
  only needs a U-turn.
