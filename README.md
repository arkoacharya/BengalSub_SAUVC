# BengalSub: SAUVC 2027 AUV software

Software for the BengalSub AUV. One **Raspberry Pi 4** runs everything:

* It reads the Blue Robotics **Bar30** depth sensor on its own I2C pins and
  holds depth with a PID.
* It holds heading ("straightening") with a PID on the **Pixhawk's heading**.
* It talks MAVLink over **USB** to a Pixhawk 6X running **ArduSub**
  (Vectored6DOF frame, STABILIZE mode) and sends only `MANUAL_CONTROL`
  movement commands.

Right now it runs the qualification / video run:

    surface -> descend to 0.45 m -> 15 s forward -> stop -> 180 deg clockwise turn -> 15 s forward -> stop -> disarm (floats up)

## How control is split

| Axis | Who holds it | Sensor | Command to ArduSub |
|---|---|---|---|
| Depth | PID on the Pi, 20 Hz | Bar30 on the Pi's I2C (about 45 Hz) | `MANUAL_CONTROL` z |
| Heading | PID on the Pi, 20 Hz | Pixhawk `ATTITUDE` yaw | `MANUAL_CONTROL` r |
| Roll / pitch | ArduSub STABILIZE keeps the vehicle level | Pixhawk IMU | none |
| Forward / lateral | open loop | none | `MANUAL_CONTROL` x / y |

**Depth:** depth = (P - P_surface) / (rho * g). P_surface is averaged for 3 s
right before the run, while the vehicle floats at the surface. The setpoint
ramps down at `descent_rate_mps`, so the vehicle eases to depth instead of
diving at full thrust. D acts on the measured depth rate. `hover_bias` is a
constant push down to cancel positive buoyancy; set it to roughly the average
`vert` in the telemetry once tuned.

**Heading straightening:** at arming the current Pixhawk heading is locked and
held on both legs, so the vehicle drives straight even if one thruster is
stronger or the water pushes it. For the turn, the heading setpoint sweeps
180 deg clockwise at `turn_rate_dps`, with `rate_ff` feeding the turn rate
forward. The sweep waits if the vehicle falls more than 45 deg behind, so the
turn can never flip direction.

The Bar30 driver (`auv/bar30.py`) reads the sensor in a background thread, so
the control loop never waits on I2C. If readings stop for more than 1 s, the
run aborts.

### Other modes (not used now)
`config.toml` can also use a Bar30 wired to the Pixhawk (`depth.source =
"mavlink"`), and ArduSub's own ALT_HOLD for depth and heading (`mode =
"autopilot"`). Those paths stay tested in case the wiring changes. The rest of
this README assumes the default: Bar30 on the Pi, PIDs on the Pi.

## Code layout

```
panel.py / panel.sh web panel (set values, RUN, KILL, live status) and its tmux launcher
web/panel.html      the panel page
joystick.py / .sh   manual joystick driving on port 8090 (surge, sway, yaw; no depth)
web/joystick.html   the joystick page
auv/portlock.py     lock so only one program at a time uses the Pixhawk USB port
setup.sh            one-time Pi setup
run_mission.py      operator flow: connect, zero depth, show plan, wait for "GO", run loop
auv/bar30.py        Bar30 (MS5837-30BA) I2C driver + background reader thread
auv/vehicle.py      MAVLink link: heartbeat, MANUAL_CONTROL, ATTITUDE in, arm/disarm, mode
auv/control.py      depth PID with ramped setpoint, heading PID with directed turn sweep
auv/mission.py      state machine, safety checks, CSV telemetry, run_loop() (always disarms on exit)
auv/sim.py          crude simulated vehicle for offline testing
auv/config.py       loads config.toml, rejects typos and unsafe combinations
config.toml         every number: depth, gains, durations, power, timeouts
tools/check_link.py        bench check of the Pixhawk link, never arms
tools/check_bar30.py       bench check of the Bar30 on I2C, no Pixhawk needed
tools/set_pixhawk_params.py  sets the ArduSub parameters below (writes only with --apply)
tools/bench_test.py        single-axis tests: heading hold or depth hold alone (auv/bench.py)
tools/disarm.py            emergency neutral + force-disarm
tests/              offline tests (simulator, Bar30 driver, fake-ArduSub MAVLink loopback)
```

Plain pymavlink in one 20 Hz loop, no ROS. Each part maps 1:1 onto a ROS 2 node
later (sensor, depth, heading, mission) if vision needs it for the finals.

## One-time setup

### Bar30 -> Raspberry Pi
| Bar30 wire | Pi header pin |
|---|---|
| red (+V) | pin 1 (3.3 V) |
| black (GND) | pin 6 (GND) |
| white (SDA) | pin 3 (GPIO2 / SDA1) |
| green (SCL) | pin 5 (GPIO3 / SCL1) |

I2C: on Ubuntu it is on by default (`dtparam=i2c_arm=on` in
`/boot/firmware/config.txt`). On Raspberry Pi OS, turn it on with
`sudo raspi-config` > Interface Options > I2C. Reboot, then check that `sudo apt install -y i2c-tools && i2cdetect -y 1` shows **76**.

### Pixhawk 6X (QGroundControl)
1. Flash the current stable **ArduSub**. Set the frame to **Vectored6DOF**.
2. **Thrusters on outputs 3-10** (outputs 1-2 unused), see below.
3. Calibrate the accelerometers and compass.
4. Set the control parameters. They let the Pi's PIDs reach the thrusters at
   full scale:

| Parameter | Value | Why |
|---|---|---|
| `JS_GAIN_DEFAULT` | 1.0 | ArduSub multiplies every MANUAL_CONTROL axis by this (default 0.5) |
| `RC3_DZ`, `RC4_DZ`, `RC5_DZ`, `RC6_DZ` | 0 | dead zones on throttle / yaw / forward / lateral (default 30-40 us) would swallow small PID corrections |
| `SYSID_MYGCS` | 255 | ArduSub only takes MANUAL_CONTROL from this system id; we send as 255 (newest firmware calls it `MAV_GCS_SYSID`) |

   `python3 tools/set_pixhawk_params.py --apply` sets these and the thruster
   outputs in one go, then reads each one back. Reboot the Pixhawk afterwards.
5. Keep ArduSub's pilot-input failsafe (`FS_PILOT_INPUT`) enabled. If the Pi
   program dies, MANUAL_CONTROL stops and ArduSub goes neutral.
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
python3 tools/set_pixhawk_params.py            # shows current vs wanted, writes nothing
python3 tools/set_pixhawk_params.py --apply    # writes them (and the control params) and reads each back
```

Then **reboot the Pixhawk** and, with the vehicle in water, run QGC's motor test
for each motor. Check two things: the right thruster spins, and it pushes the
way the frame diagram shows. If one pushes the wrong way, flip it with
`MOT_n_DIRECTION = -1` (n = motor number, not output number) instead of
rewiring.

Do not set `SERVO1/2_FUNCTION` to a motor later, or that motor will be driven
from two pins.

### Raspberry Pi
Ubuntu 22.04 / 24.04 for Raspberry Pi, or Raspberry Pi OS. Any Python from 3.8 works.

```bash
sudo apt install -y git python3-venv python3-pip tmux i2c-tools
sudo usermod -aG dialout $USER          # serial port access
getent group i2c && sudo usermod -aG i2c $USER   # I2C access (if the group exists)
# log out and back in (or reboot) so the groups apply

# Ubuntu only: ModemManager grabs /dev/ttyACM* and garbles MAVLink
sudo systemctl disable --now ModemManager

git clone https://github.com/arkoacharya/BengalSub_SAUVC.git ~/BengalSub_SAUVC
cd ~/BengalSub_SAUVC
python3 -m venv .venv && . .venv/bin/activate
pip install -U pip && pip install -r requirements.txt

python3 -m unittest discover -s tests -v    # offline tests, no hardware needed
python3 tests/mavlink_loopback.py           # MAVLink code vs a fake ArduSub
python3 run_mission.py --sim                # whole mission in the simulator
```

To update later: `cd ~/BengalSub_SAUVC && git pull`. If you changed
`config.toml` on the Pi, commit it or `git stash` it before pulling.

Connect the Pixhawk by USB. It shows up as `/dev/ttyACM0`. A name that never
changes is in `ls /dev/serial/by-id/`; put it in `config.toml` -> `[link] url`.

### Bench checks (nothing arms)
```bash
python3 tools/check_bar30.py              # Bar30 pressure / temperature / depth; dip it and watch depth
python3 tools/check_link.py               # Pixhawk: mode, heading, roll/pitch
python3 tools/set_pixhawk_params.py       # shows which parameters still need changing
```
Rotate the vehicle by hand: the heading should follow (clockwise = increasing).

## Single-axis tests (do these before the full run)

Check and tune one controller at a time. Both tests use the gains in
`config.toml`, so what you tune here is what the mission uses. Both have the
same safety as the mission: GO, then countdown, then kill file / Ctrl-C /
kill switch, plus a hard timeout. Each run writes a CSV to `logs/`.

**Heading straightening:**
```bash
python3 tools/bench_test.py heading                 # forward 0.2, vertical neutral, 60 s
python3 tools/bench_test.py heading --power 0       # hold heading in place
python3 tools/bench_test.py heading --mode MANUAL   # vertical thrusters fully off
```
At arming it locks the current heading and drives slowly forward. Push the
bow sideways: it should turn back and settle within a few degrees. The terminal
shows heading, locked heading, error and yaw command twice a second.
* In STABILIZE (the default, same as the mission) the vertical thrusters only
  make ArduSub's small levelling corrections.
* In MANUAL they stay off. Yaw behaves a little differently there (direct
  thrust instead of a rate command), so do the final tuning in STABILIZE.
* If it turns the wrong way, or oscillates, lower `[heading] kp` or add `kd`.

**Depth hold:**
```bash
python3 tools/bench_test.py depth --depth 0.3       # hold 0.3 m, vertical thrusters only, 60 s
```
Zero the depth at the surface (Enter), then type GO. It eases down to the
target and holds it with no forward and no yaw command. Push it deeper or lift
it: it should come back. It aborts if the depth passes `safety.max_depth_m`
(1.0 m) or the Bar30 stops reading.
* Raise `[depth] kp` until it bobs, back off about 40 %, add `kd`, then a
  little `ki`. Set `hover_bias` to the average `vert` once it holds.

Add `--sim` to either test to try it in the simulator first.

## Running in the pool: the web panel

One-time, on the Pi: `cd ~/BengalSub_SAUVC && ./setup.sh` (packages, serial/I2C
groups, ModemManager off, `.venv`, tests; it offers to start the panel at boot).

Then every time, after `ssh` into the Pi:

```bash
~/BengalSub_SAUVC/panel.sh
```

That is all. It creates the `.venv` and installs `requirements.txt` if they
are missing or changed, starts the panel inside tmux session `auv` (so the
panel and the run keep going when SSH drops as the vehicle dives), prints the
address, and shows the panel's console with the run output. Open
`http://<pi-address>:8080` on a laptop or phone on the same network:

* **Mission values**: legs, forward power, turn angle/direction/rate, target
  depth, countdown, timeouts, both PIDs. Saved to `config.local.toml`
  (git-ignored), which overrides `config.toml` here and for `run_mission.py` /
  `bench_test.py` in a terminal. **Reset to config.toml** deletes it.
* **RUN** (press twice to confirm): saves the values, zeroes the depth at once
  (vehicle floating at the surface, Bar30 just under water), counts down
  `start_delay_s`, arms and runs. Pressing RUN is the GO.
* **SIM RUN**: the same mission against the simulator in real time. Nothing arms.
* **ArduSub mode**: STABILIZE (ArduSub keeps roll/pitch level) or MANUAL (no
  levelling; the Pi's depth and heading PIDs still run). If STABILIZE fights a
  vehicle that naturally rests rolled, first do QGC's level calibration with the
  vehicle at that attitude. In MANUAL the yaw command is raw thrust, not a rate,
  so the heading gains may need retuning (`bench_test.py heading --mode MANUAL`).
  The tilt abort is measured from the attitude just before arming, so a natural
  roll does not trigger it.
* **Thrust card**: sliders (and GENTLE / NORMAL / MAX presets) for forward
  power, hover bias, extra push down, max vertical and max yaw, with a summary
  of what they add up to. Before a run they just edit the values. **During a
  run they are live**: the mission picks up a change within a quarter second
  and logs it (`live tune: ...` in run.log). Afterwards the changed values are
  still in the form (amber); KEEP THESE saves them.
* **Descent thrust** (Depth PID group): *Hover bias* is a constant push down
  (cancels buoyancy), *Extra push down until depth reached* is added on top
  until the vehicle first reaches the target, *Max vertical thrust* caps the
  total (1.0 = full). The status shows the live vertical command: if it sits
  at the max and the vehicle still won't sink, it needs more thrust or less
  buoyancy. Check `JS_GAIN_DEFAULT` = 1.0 on the Pixhawk, or every command is halved.
* **THRUST TEST** (press twice): arms, pushes straight down at *Max vertical
  thrust* for 5 s with no PID, shows depth and the PWM ArduSub outputs on
  outputs 3-10 (7-10 are the vertical thrusters), disarms, and says which it
  is: PWM about 400 us from 1500 = full thrust, so a vehicle that still floats
  is too buoyant or has a thruster pushing the wrong way; much less = ArduSub
  scales it down (run `tools/set_pixhawk_params.py`: JS_GAIN_DEFAULT,
  JS_GAIN_MAX, JS_THR_GAIN, RC3_MIN/MAX). Also `python3 tools/thrust_test.py`.
  The PWM boxes also update during a run.
* **Pressure sensor**: water density, Bar30 model, I2C bus. **CHECK BAR30**
  reads it for 60 s (zeroed at the start) and shows pressure and depth live;
  a run shows pressure and the surface zero too.
* **Surface run**: set *Target depth* to **0**. No descent; the vertical
  thrusters stay neutral and only heading hold and forward thrust run. Set
  *Turn angle* to 0 to skip the turn and *Forward leg 2* to 0 for a single
  straight leg.
* **KILL** (or Esc): kill file + stop; the run aborts and disarms. If it has
  not exited in 3 s the panel kills it and force-disarms the Pixhawk
  (`tools/disarm.py`). Works only while the network reaches the Pi: **in the
  water, the mechanical kill switch is the kill.**
* Live state, heading compass, depth gauge, thruster PWM and the console.
* The header shows the Pi's hostname and IP with a ready `ssh user@ip` command
  (click to copy), so you never need `.local` name resolution.
* **MAVLink over TCP** switch: runs `socat TCP-LISTEN:5760,reuseaddr,fork
  FILE:/dev/ttyACM0,raw,echo=0` for QGC on the laptop (QGC > Comm Links > TCP,
  the Pi's address, port 5760). Only one program can use the Pixhawk's USB
  port, so it pauses by itself while RUN or THRUST TEST uses the Pixhawk and
  comes back afterwards. It stays on across panel restarts and reboots
  (`panel_state.json`). No sudo needed (dialout group).
* **Run logs, saved on the Pi first**: every run, thrust test and bench test
  gets its own folder `logs/<time>_<kind>/` with `run.log`, `telemetry.csv`,
  `mavlink.tlog` (every MAVLink message, opens in MAVExplorer or QGC replay),
  `config_used.toml`, `console.txt` and `result.json`. Written and flushed on
  the Pi as the run goes, so a dropped link loses nothing. With
  **auto-download** on, the panel downloads each new finished run as a zip to
  the laptop as soon as it can reach the Pi again.

`panel.sh stop` stops the panel (a run in progress is killed and disarmed),
`panel.sh restart` after a `git pull`, `panel.sh autostart` / `noautostart`
to start it at boot. In the console, Ctrl-b d leaves it running. The panel has
no password: anyone on the same network can open it.

### Manual joystick driving (port 8090)
```bash
~/BengalSub_SAUVC/joystick.sh          # tmux session "auvjoy"; Ctrl-b d leaves it running
~/BengalSub_SAUVC/joystick.sh sim      # try the page with a pretend vehicle, no Pixhawk
~/BengalSub_SAUVC/joystick.sh stop     # disarms and gives the Pixhawk port back
```
Open `http://<pi-address>:8090`. **CONNECT** takes the Pixhawk port, **ARM**
arms (sticks must be centred), **DISARM / KILL** disarms, **RELEASE** gives
the port back to the 8080 panel. Drive with the on-screen sticks, the keyboard
(W/S surge, A/D sway, Q/E or arrows yaw, Space disarm) or a gamepad on the
laptop (left stick surge/sway, right stick yaw, B disarm). Power and yaw limit
sliders scale the sticks (default 0.4). ArduSub mode STABILIZE or MANUAL.

* **No depth here.** Vertical thrust is always neutral, the Bar30 is not read
  and there is no depth limit, tilt abort or timeout. The vehicle stays where
  its buoyancy puts it.
* Still on: thrusters neutral if the page's 10 Hz commands stop for 0.5 s,
  disarm after 1.5 s (Wi-Fi drop, tab hidden or closed); the kill file
  (KILL in the 8080 panel also stops the joystick); the mechanical kill switch.
  Only one browser drives at a time.
* Both panels can run together. While the joystick holds the port, RUN and
  THRUST TEST in the 8080 panel are refused and MAVLink forwarding waits; it
  starts again by itself after RELEASE.
* Gamepad not detected? Firefox (and maybe other browsers) only allow
  gamepads on https or localhost. Use Chrome, or an SSH tunnel:
  `ssh -L 8090:localhost:8090 <user>@<pi>` and open `http://localhost:8090`.

### Without the panel
```bash
cd ~/BengalSub_SAUVC && . .venv/bin/activate
tmux new -s run
python3 run_mission.py      # Enter zeroes depth, type GO; Ctrl-b d detaches
```

Each run writes `logs/run_<time>.log` and `logs/run_<time>.csv` at 20 Hz:
depth, depth setpoint, raw Bar30 depth, heading, heading setpoint, commands and
mode. Open the CSV in a spreadsheet to tune.

### Suggested first pool session
1. Shorten the legs (`forward1_s = forward2_s = 3`, `forward_power = 0.3`).
   Check the depth hold alone first, then that the heading stays locked.
2. Depth tuning (`[depth]` in `config.toml`): raise `kp` until it oscillates,
   back off about 40 %, add `kd` to damp, then a little `ki`. Set `hover_bias`.
3. Heading: same procedure with `[heading]`. Then tune `rate_ff` until the turn
   tracks the sweep without lagging, or lower `turn_rate_dps`.
4. Measure how far the vehicle goes in 15 s at your `forward_power`. The gate
   is about 10 m out: the first leg must take the vehicle fully through it, and
   the turn must not hit the gate or the far wall.

## Safety

* **Never arms on its own.** Press Enter to zero depth, then type `GO`
  exactly (or press RUN twice in the web panel). A `start_delay_s` countdown (10 s) follows with the thrusters disarmed.
* **Kill paths** (any one stops thrust and force-disarms):
  1. The physical kill switch (required by the rules; the real safety device).
  2. KILL in the web panel (while the network reaches the Pi), `Ctrl-C` in the terminal, or `kill <pid>` (SIGTERM).
  3. `touch /tmp/auv_kill` from any shell. The program refuses to start while this file exists.
* **Automatic aborts:** mission timeout (100 s from arming), Pixhawk heartbeat
  lost (3 s), depth or attitude data older than 1 s, depth beyond 1.0 m (the
  gate's bottom bar), roll or pitch moving more than 45 deg from the attitude at arming, depth not reached within 25 s,
  the autopilot disarming (kill switch or failsafe), mode change or arming refused,
  any exception.
* On abort and at the end: neutral thrust, then force-disarm (sent 3 times). The
  vehicle **must be positively buoyant** so it floats up when disarmed.

## Things still guessed (check them in the pool)
* `forward_power`, `turn_rate_dps`, `hover_bias` and every PID gain are
  simulator values only.
* Depth: target 0.45 m (hull centre), abort at 1.0 m. If your hull is tall,
  change both in `config.toml`.
* `turn_direction = "cw"` follows the video rule. The qualification run itself
  only needs a U-turn.
