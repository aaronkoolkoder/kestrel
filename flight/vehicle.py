"""Pixhawk link over MAVLink (pymavlink). Shared by face_follow.py and turret.py.

This class NEVER arms, takes off or takes control. It only streams setpoints; PX4 obeys
them only after the pilot flips the RC mode switch to OFFBOARD (ArduPilot: GUIDED).
Flipping back to Position takes control back instantly. The one mode change it ever asks
for is Offboard -> Position, when the pilot moves the tilt or turn stick (see Sticks).

device examples:
  /dev/ttyACM0        Pixhawk on USB (bench test, props off)
  /dev/ttyAMA0        TELEM2 wired to Pi pins 8/10 (needs dtoverlay=disable-bt)
  udpin:0.0.0.0:14540 PX4 SITL on the same computer (simulator testing)

Keep-alive: if the script sends no setpoint for 0.3 s (e.g. stuck waiting for a stalled
camera), this sends "stop here" setpoints itself, so the drone hovers instead of carrying
on at the last speed or turn rate until PX4's Offboard-loss failsafe (~1-2 s).

Sticks (PX4, in Offboard, with COM_RC_OVERRIDE = 1 so PX4 itself ignores them there):
  * Throttle changes the height and tracking carries on: middle = hold, up = climb, down =
    descend, like Position mode. It does nothing until it has been in the middle once since
    Offboard began, and never goes below MIN_HEIGHT above the take-off point.
  * Tilt or turn stick pushed -> back to Position mode, and the pilot is flying until SwC
    is moved. (PX4 reports its mode once a second, so just after the switch this can take 1 s.)
  * If the stick readings stop, or PX4 ignores that request, setpoints stop too, so PX4
    drops to Position by itself (COM_OF_LOSS_T, about 1 s).
With COM_RC_OVERRIDE = 3 PX4 cancels Offboard on any stick, the throttle included.

Mode switch: the RC mode switch (channel 5, SwC) is written to /dev/shm/kestrel_swc
several times a second, so flight/modeswitch.py can run turret.py (middle) or
face_follow.py (down). See flight/modeswitch.py.
"""
import math
import os
import threading
import time
from collections import deque


class Vehicle:
    def __init__(self, device, baud):
        from pymavlink import mavutil
        self.mavutil = mavutil
        print(f"Connecting to Pixhawk on {device} @ {baud} ...", flush=True)
        self.m = mavutil.mavlink_connection(device, baud=baud, source_system=1, source_component=191)
        hb = self._wait_autopilot(timeout=10)
        if hb is None:
            raise SystemExit("No heartbeat from Pixhawk - check wiring/baud/params.")
        self.px4 = hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4
        print(f"Connected: {'PX4' if self.px4 else 'ArduPilot'} (system {self.m.target_system})", flush=True)
        self.mode, self.armed = "?", False
        self.position = None          # (north, east, down) in metres, from LOCAL_POSITION_NED
        self.position_time = 0.0
        self.heading = None           # radians, from ATTITUDE yaw
        self._headings = deque(maxlen=200)   # (time, heading deg): where it pointed when a frame was taken
        self._tilts = deque(maxlen=200)      # (time, roll deg, pitch deg)
        self.follow_mode = "OFFBOARD" if self.px4 else "GUIDED"
        self._send_lock = threading.Lock()
        self._last_sp = None          # ("vel",) or ("hold", n, e, d): what to repeat as "stop here"
        self._last_sp_time = 0.0
        self.swc = None               # RC channel 5 (mode switch) PWM, from RC_CHANNELS
        self._rc_time = 0.0
        self._init_sticks()
        threading.Thread(target=self._rx, daemon=True).start()
        threading.Thread(target=self._keepalive, daemon=True).start()

    def _init_sticks(self):
        self._climb = 0.0             # m/s down (+) or up (-) asked for with the throttle
        self._centred = False         # throttle has been in the middle since Offboard began
        self._pushed_at = None        # when the tilt/turn stick was pushed
        self._yield_at = None         # when the pilot took over; stays set until SwC moves
        self._yield_swc = 0
        self._asked_at = 0.0
        self._home_z = 0.0            # down (m) at the take-off point

    def _wait_autopilot(self, timeout):
        """First HEARTBEAT from the flight controller itself. PX4 can also pass on heartbeats
        from QGroundControl, gimbals or cameras; locking onto one of those would leave the
        script talking to the wrong system and never seeing OFFBOARD."""
        mav = self.mavutil.mavlink
        end = time.time() + timeout
        while time.time() < end:
            hb = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=max(0.1, end - time.time()))
            if hb and hb.autopilot != mav.MAV_AUTOPILOT_INVALID and hb.type not in (
                    mav.MAV_TYPE_GCS, mav.MAV_TYPE_GIMBAL, mav.MAV_TYPE_CAMERA, mav.MAV_TYPE_ONBOARD_CONTROLLER):
                self.m.target_system, self.m.target_component = hb.get_srcSystem(), hb.get_srcComponent()
                return hb
        return None

    def _rx(self):
        mav = self.mavutil.mavlink
        last_hb = last_rc_req = 0
        while True:
            if time.time() - last_hb > 1:  # companion heartbeat
                self.m.mav.heartbeat_send(mav.MAV_TYPE_ONBOARD_CONTROLLER, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                last_hb = time.time()
            if time.time() - self._rc_time > 3 and time.time() - last_rc_req > 3:
                # RC_CHANNELS (65) at 20 Hz: PX4 doesn't send it to an onboard link by default.
                self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                             mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0, 65, 50000, 0, 0, 0, 0, 0)
                last_rc_req = time.time()
            msg = self.m.recv_match(type=["HEARTBEAT", "LOCAL_POSITION_NED", "ATTITUDE", "RC_CHANNELS",
                                          "HOME_POSITION"],
                                    blocking=True, timeout=0.5)
            if msg is None or msg.get_srcSystem() != self.m.target_system:
                continue
            kind = msg.get_type()
            if kind == "HEARTBEAT" and msg.get_srcComponent() == self.m.target_component:
                self.mode = self.mavutil.mode_string_v10(msg)
                self.armed = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
            elif kind == "LOCAL_POSITION_NED":
                self.position = (msg.x, msg.y, msg.z)
                self.position_time = time.time()
            elif kind == "ATTITUDE":
                self._attitude(msg)
            elif kind == "RC_CHANNELS":
                self._rc_time = time.time()
                self.swc = msg.chan5_raw if msg.chancount >= 5 else 0   # 0 = no RC signal
                self._write_swc()
                if msg.chancount >= 4:
                    self._sticks(*[(c - 1500) / 500 for c in
                                   (msg.chan1_raw, msg.chan2_raw, msg.chan3_raw, msg.chan4_raw)])
            elif kind == "HOME_POSITION":
                self._home_z = msg.z

    THR_DEADZONE = 0.1       # throttle this close to the middle holds height (as MPC_HOLD_DZ)
    CLIMB, DESCEND = 1.0, 0.7            # m/s at full throttle stick
    MIN_HEIGHT = 1.0         # m above the take-off point: the throttle can't go lower
    TILT_PUSH, TURN_PUSH = 0.3, 0.5      # stick travel that hands control back; turning takes
                                         # more because it shares a stick with the throttle
    PUSH_TIME = 0.15         # s the push must last, so one bad reading can't do it
    RC_STALE = 1.5           # s without stick readings before giving control back

    def _sticks(self, roll, pitch, throttle, yaw):
        """New stick positions (-1..1) from the transmitter, about 20 times a second."""
        now = time.time()
        if self._yield_at is not None and abs((self.swc or 0) - self._yield_swc) > 200:
            self._yield_at = None
        if not self.in_control():
            self._climb, self._centred, self._pushed_at = 0.0, False, None
            return
        off = max(0.0, min(1.0, abs(throttle)) - self.THR_DEADZONE) / (1 - self.THR_DEADZONE)
        self._centred = self._centred or off == 0
        self._climb = 0.0 if not self._centred else -off * self.CLIMB if throttle > 0 else off * self.DESCEND
        if max(abs(roll), abs(pitch)) < self.TILT_PUSH and abs(yaw) < self.TURN_PUSH:
            self._pushed_at = None
        elif self._pushed_at is None:
            self._pushed_at = now
        if self._yield_at is None and self._pushed_at is not None and now - self._pushed_at >= self.PUSH_TIME:
            print("Sticks moved: giving control back to the pilot (Position mode)", flush=True)
            self._yield_at, self._yield_swc = now, self.swc or 0
        if self.px4 and self._yield_at is not None and now - self._asked_at > 0.2:
            self._asked_at = now
            with self._send_lock:
                self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                             self.mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
                                             1, 3, 0, 0, 0, 0, 0)       # custom mode 3 = POSCTL

    def climb_rate(self):
        """m/s down (+) or up (-) the pilot wants from the throttle; 0 = hold this height."""
        if not self.in_control() or time.time() - self._rc_time > 0.5:
            return 0.0
        if self._climb > 0 and self.position:        # slow down towards MIN_HEIGHT
            return min(self._climb, max(0.0, self._home_z - self.position[2] - self.MIN_HEIGHT))
        return self._climb

    def pilot_flying(self):
        """True as soon as the pilot takes over, before PX4 has reported the new mode."""
        return self._yield_at is not None or 0 < (self.swc or 0) < 1300

    def _let_go(self):
        """True when setpoints must stop so that PX4 leaves Offboard by itself."""
        now = time.time()
        if self._yield_at is not None:
            return now - self._yield_at > 0.5
        return self.in_control() and self._rc_time > 0 and now - self._rc_time > self.RC_STALE

    def _write_swc(self):
        try:
            with open("/dev/shm/kestrel_swc.tmp", "w") as f:
                f.write(f"{self.swc}\n")
            os.replace("/dev/shm/kestrel_swc.tmp", "/dev/shm/kestrel_swc")
        except OSError:
            pass                       # not on the Pi (e.g. simulator on Windows): nothing to do

    def _attitude(self, msg):
        self.heading = msg.yaw
        self._headings.append((time.time(), math.degrees(msg.yaw)))
        self._tilts.append((time.time(), math.degrees(msg.roll), math.degrees(msg.pitch)))

    def heading_deg(self, at=None):
        """Heading in degrees now, or at time `at` (time.time()) from the last few seconds."""
        if not self._headings:
            return 0.0
        if at is None:
            return self._headings[-1][1]
        for t, h in reversed(self._headings):
            if t <= at:
                return h
        return self._headings[0][1]

    def tilt_deg(self, at):
        """(roll, pitch) in degrees at time `at`, pitch nose up positive."""
        for t, r, p in reversed(self._tilts):
            if t <= at:
                return r, p
        return 0.0, 0.0

    def heights(self):
        """(drone, take-off point), metres up from the same level; the drone's is None if unknown."""
        return (-self.position[2] if self.in_control() and self.has_position() else None), -self._home_z

    KEEPALIVE = 0.3    # s without a setpoint before sending "stop here"

    def _keepalive(self):
        while True:
            time.sleep(0.1)
            sp = self._last_sp
            if sp is None or time.time() - self._last_sp_time < self.KEEPALIVE:
                continue
            if sp[0] == "hold":
                self.send_hold_and_yaw(*sp[1:], 0.0)
            else:
                self.send_velocity(0.0, 0.0, 0.0, 0.0)
            self._last_sp_time -= self.KEEPALIVE - 0.1     # repeat every 0.1 s while starved

    def in_control(self):
        """True when the pilot has handed control to the Pi (OFFBOARD / GUIDED)."""
        return self.follow_mode in str(self.mode).upper()

    def has_position(self, max_age=1.0):
        return self.position is not None and time.time() - self.position_time < max_age

    def send_velocity(self, vx, vy, vz, yaw_rate):
        """Body frame velocity (x forward, y right, z down, m/s) + yaw rate (rad/s)."""
        if self._let_go():
            return
        mask = 0b0000_0101_1100_0111  # use velocity + yaw rate
        with self._send_lock:
            self.m.mav.set_position_target_local_ned_send(
                0, self.m.target_system, self.m.target_component,
                self.mavutil.mavlink.MAV_FRAME_BODY_NED, mask,
                0, 0, 0, vx, vy, vz, 0, 0, 0, 0, yaw_rate)
            self._last_sp, self._last_sp_time = ("vel",), time.time()

    def send_hold_and_yaw(self, north, east, down, yaw_rate, vz=0.0):
        """Hold a fixed local position (metres, NED) and turn at yaw_rate (rad/s).
        vz: how fast `down` is being moved (m/s), so the drone keeps up with it."""
        if self._let_go():
            return
        mask = 0b0000_0101_1111_1000 if not vz else 0b0000_0101_1101_1000  # position (+ vz) + yaw rate
        with self._send_lock:
            self.m.mav.set_position_target_local_ned_send(
                0, self.m.target_system, self.m.target_component,
                self.mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
                north, east, down, 0, 0, vz, 0, 0, 0, 0, yaw_rate)
            self._last_sp, self._last_sp_time = ("hold", north, east, down), time.time()
