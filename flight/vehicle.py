"""Pixhawk link over MAVLink (pymavlink). Shared by face_follow.py and turret.py.

This class NEVER arms, takes off or changes flight mode. It only streams setpoints;
PX4 obeys them only after the pilot flips the RC mode switch to OFFBOARD
(ArduPilot: GUIDED). Flipping back to Position takes control back instantly.

device examples:
  /dev/ttyACM0        Pixhawk on USB (bench test, props off)
  /dev/ttyAMA0        TELEM2 wired to Pi pins 8/10 (needs dtoverlay=disable-bt)
  udpin:0.0.0.0:14540 PX4 SITL on the same computer (simulator testing)
"""
import threading
import time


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
        self.follow_mode = "OFFBOARD" if self.px4 else "GUIDED"
        threading.Thread(target=self._rx, daemon=True).start()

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
        last_hb = 0
        while True:
            if time.time() - last_hb > 1:  # companion heartbeat
                self.m.mav.heartbeat_send(mav.MAV_TYPE_ONBOARD_CONTROLLER, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                last_hb = time.time()
            msg = self.m.recv_match(type=["HEARTBEAT", "LOCAL_POSITION_NED", "ATTITUDE"],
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
                self.heading = msg.yaw

    def in_control(self):
        """True when the pilot has handed control to the Pi (OFFBOARD / GUIDED)."""
        return self.follow_mode in str(self.mode).upper()

    def has_position(self, max_age=1.0):
        return self.position is not None and time.time() - self.position_time < max_age

    def send_velocity(self, vx, vy, vz, yaw_rate):
        """Body frame velocity (x forward, y right, z down, m/s) + yaw rate (rad/s)."""
        mask = 0b0000_0101_1100_0111  # use velocity + yaw rate
        self.m.mav.set_position_target_local_ned_send(
            0, self.m.target_system, self.m.target_component,
            self.mavutil.mavlink.MAV_FRAME_BODY_NED, mask,
            0, 0, 0, vx, vy, vz, 0, 0, 0, 0, yaw_rate)

    def send_hold_and_yaw(self, north, east, down, yaw_rate):
        """Hold a fixed local position (metres, NED) and turn at yaw_rate (rad/s)."""
        mask = 0b0000_0101_1111_1000  # use position + yaw rate
        self.m.mav.set_position_target_local_ned_send(
            0, self.m.target_system, self.m.target_component,
            self.mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
            north, east, down, 0, 0, 0, 0, 0, 0, 0, yaw_rate)
