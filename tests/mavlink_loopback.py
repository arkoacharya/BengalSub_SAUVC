"""Checks the real MAVLink code (MavVehicle) against a fake ArduSub over local UDP. No hardware needed.
Run: python3 tests/mavlink_loopback.py"""
import sys, time, math, threading
import os; sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from pymavlink import mavutil
mu = mavutil.mavlink
from auv.config import LinkCfg
from auv.vehicle import MavVehicle

ap = mavutil.mavlink_connection('udpout:127.0.0.1:14650', source_system=1, source_component=1)
st = {'armed': False, 'mode': 0, 'mc': [], 'stop': False, 'press': 1013.0, 'cmds': [], 'sp3': False,
      'alt': -0.03, 'pos_t': [], 'att_t': []}
def autopilot():
    t0 = time.time(); last = 0
    while not st['stop']:
        now = time.time()
        if now - last > 0.2:
            bm = mu.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mu.MAV_MODE_FLAG_SAFETY_ARMED if st['armed'] else 0)
            ap.mav.heartbeat_send(mu.MAV_TYPE_SUBMARINE, mu.MAV_AUTOPILOT_ARDUPILOTMEGA, bm, st['mode'], 4)
            last = now
        ap.mav.attitude_send(int((now-t0)*1000), 0.01, -0.02, math.radians(-90), 0, 0, 0.1)
        ap.mav.vfr_hud_send(0, 0, 0, 0, st['alt'], 0.0)              # alt: ArduSub depth, up positive
        ap.mav.scaled_pressure_send(int((now-t0)*1000), 1009.0, 0, 3100)    # internal baro 1
        ap.mav.scaled_pressure2_send(int((now-t0)*1000), 1010.0, 0, 3200)   # internal baro 2
        if st['sp3']:
            ap.mav.scaled_pressure3_send(int((now-t0)*1000), st['press'], 0, 2500)  # Bar30
        while True:
            m = ap.recv_match(blocking=False)
            if m is None: break
            t = m.get_type()
            if t == 'COMMAND_LONG':
                st['cmds'].append((m.command, m.param1, m.param2))
                if m.command == mu.MAV_CMD_COMPONENT_ARM_DISARM:
                    st['armed'] = m.param1 == 1
                elif m.command == mu.MAV_CMD_DO_SET_MODE:    # what pymavlink's set_mode sends
                    st['mode'] = int(m.param2)
            elif t == 'SET_MODE':
                st['mode'] = m.custom_mode
            elif t == 'MANUAL_CONTROL':
                st['mc'].append((m.x, m.y, m.z, m.r))
            elif t == 'SET_POSITION_TARGET_GLOBAL_INT':
                st['pos_t'].append((m.type_mask, m.coordinate_frame, m.alt))
            elif t == 'SET_ATTITUDE_TARGET':
                st['att_t'].append((m.type_mask, list(m.q)))
        time.sleep(0.02)
th = threading.Thread(target=autopilot, daemon=True); th.start()

# 1) companion depth mode must refuse to start when the Bar30 (SCALED_PRESSURE3) is missing
v = MavVehicle(LinkCfg(url='udpin:127.0.0.1:14650'), 997.0, log=print, depth_mode='companion')
try:
    v.connect(timeout=5); raise AssertionError('auto accepted an internal barometer')
except RuntimeError as e:
    print('refused as expected:', str(e)[:60], '...')
v.m.close()
# 2) with the Bar30 present, auto picks SCALED_PRESSURE3
st['sp3'] = True
import tempfile
tlog = os.path.join(tempfile.mkdtemp(), 'mavlink.tlog')
v = MavVehicle(LinkCfg(url='udpin:127.0.0.1:14650'), 997.0, log=print, depth_mode='companion', tlog_path=tlog)
v.connect(timeout=5)
assert v.pressure_msg == 'SCALED_PRESSURE3', v.pressure_msg
v.calibrate_surface(1.0)
st['press'] = 1013.0 + 0.45*997*9.80665/100   # 0.45 m down
time.sleep(0.3); v.poll()
print('depth', round(v.state.depth, 3), 'heading', round(v.state.heading,1), 'roll', round(v.state.roll,2), 'mode', v.state.mode)
assert abs(v.state.depth - 0.45) < 0.01 and abs(v.state.heading - 270) < 0.1
time.sleep(1.1); v.poll()
assert os.path.getsize(tlog) > 0, 'tlog empty'
from pymavlink import mavutil as _mu
_r = _mu.mavlink_connection(tlog)
_types = {m.get_type() for m in iter(lambda: _r.recv_match(), None)}
assert 'ATTITUDE' in _types, _types
print('tlog bytes', os.path.getsize(tlog), 'readable:', sorted(_types)[:4])
assert v.set_mode('STABILIZE'), 'mode'
assert v.arm(3), 'arm'
v.send_control(forward=0.5, vertical_down=0.2, yaw=-0.1); time.sleep(0.2); v.poll()
print('last manual_control', st['mc'][-1]); assert st['mc'][-1] == (500, 0, 400, -100)
v.disarm(); time.sleep(0.3); v.poll()
print('armed after disarm:', v.state.armed, 'force flag', st['cmds'][-1])
assert not v.state.armed and st['cmds'][-1][2] == 21196
assert any(c[0] == mu.MAV_CMD_SET_MESSAGE_INTERVAL for c in st['cmds'])
v.m.close()

# 3) autopilot (ALT_HOLD) mode: depth from VFR_HUD, targets via SET_POSITION_TARGET / SET_ATTITUDE_TARGET
st['press'] = 1013.0; st['alt'] = -0.03; st['armed'] = False
v = MavVehicle(LinkCfg(url='udpin:127.0.0.1:14650'), 997.0, log=print, depth_mode='autopilot')
v.connect(timeout=5)
v.calibrate_surface(1.0)
assert abs(v.surface_alt + 0.03) < 1e-3, v.surface_alt
st['alt'] = -0.03 - 0.40; time.sleep(0.3); v.poll()
print('autopilot depth', round(v.state.depth, 3), 'bar30', round(v.state.bar30_depth, 3))
assert abs(v.state.depth - 0.40) < 0.01
assert v.set_mode('ALT_HOLD'), 'ALT_HOLD'
assert v.arm(3)
v.send_depth_target(0.45); v.send_heading_target(90.0); v.send_control(forward=0.5)
time.sleep(0.3); v.poll()
mask, frame, alt = st['pos_t'][-1]
assert not mask & mu.POSITION_TARGET_TYPEMASK_Z_IGNORE and frame == mu.MAV_FRAME_GLOBAL_INT
assert abs(alt - (-0.03 - 0.45)) < 1e-4, alt
amask, q = st['att_t'][-1]
assert amask & mu.ATTITUDE_TARGET_TYPEMASK_THROTTLE_IGNORE and not amask & mu.ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE
yaw = math.degrees(2 * math.atan2(q[3], q[0]))
assert abs(yaw - 90) < 0.01, yaw
assert st['mc'][-1] == (500, 0, 500, 0), st['mc'][-1]   # z neutral in ALT_HOLD
v.disarm(); time.sleep(0.2); v.m.close()

# 4) Bar30 on the Pi's I2C (default): MAVLink pressures are ignored, even when the Pixhawk has none
st['sp3'] = False
class FakeReader:          # stands in for Bar30Reader: a fresh sample at every call
    press = 1013.0
    def latest(self): return (self.press, 20.0, time.monotonic())
r = FakeReader()
v = MavVehicle(LinkCfg(url='udpin:127.0.0.1:14650'), 997.0, log=print, depth_mode='companion', depth_reader=r)
v.connect(timeout=5)
assert v.pressure_msg is None
v.calibrate_surface(0.5)
r.press = 1013.0 + 0.45 * 997 * 9.80665 / 100
for _ in range(10):
    v.poll(); time.sleep(0.01)
print('i2c depth', round(v.state.depth, 3), 'rate', round(v.state.depth_rate, 2))
assert abs(v.state.depth - 0.45) < 0.005
v.m.close()

# 5) heading bench test: no depth sensor needed at all
v = MavVehicle(LinkCfg(url='udpin:127.0.0.1:14650'), 997.0, log=print, depth_mode='none')
v.connect(timeout=5)
assert v.pressure_msg is None and abs(v.state.heading - 270) < 0.1
st['stop'] = True; print('MAVLINK LOOPBACK OK')
