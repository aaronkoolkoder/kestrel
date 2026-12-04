"""MAVLink pass-through between PX4 SITL and Kestrel's turret.py, plus a virtual pilot.

  PX4 SITL  --udp 14540-->  [bridge]  --udp 14541-->  turret.py (--device udpin:127.0.0.1:14541)
            <--------------           <--------------

Every packet is forwarded unchanged both ways, so turret.py talks to PX4 exactly as it would
over TELEM2. The bridge also reads PX4's packets to know the drone's pose (for the virtual
camera) and can send pilot commands of its own (arm, take off, switch to Offboard, land),
standing in for the RC transmitter you would use on the real drone.
"""
import math
import socket
import threading
import time

from pymavlink.dialects.v20 import common as mavlink

PX4_MAIN_MODES = {1: "MANUAL", 2: "ALTCTL", 3: "POSCTL", 4: "AUTO", 5: "ACRO", 6: "OFFBOARD", 7: "STABILIZED"}
PX4_AUTO_SUB = {2: "TAKEOFF", 3: "LOITER", 4: "MISSION", 5: "RTL", 6: "LAND"}


class Bridge:
    def __init__(self, px4_port=14540, turret_port=14541, log=print):
        self.log = log
        self.px4_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.px4_sock.bind(("127.0.0.1", px4_port))
        self.px4_addr = None                       # learned from PX4's first packet
        self.turret_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.turret_sock.bind(("127.0.0.1", 0))
        self.turret_addr = ("127.0.0.1", turret_port)
        self.parser = mavlink.MAVLink(None)
        self.parser.robust_parsing = True
        self.out = mavlink.MAVLink(None, srcSystem=255, srcComponent=190)   # we are the "GCS / pilot"
        self.target_system = 1

        self.lock = threading.Lock()
        self.north = self.east = 0.0
        self.down = 0.0
        self.yaw = 0.0
        self.armed = False
        self.mode = "?"
        self.pose_time = 0.0
        self.last_hb = 0.0
        self.turret_seen = 0.0
        self.acks = {}
        self.statustext = []
        self.sensors_ok_since = None              # from SYS_STATUS: gyro/accel/mag/baro/GPS healthy
        threading.Thread(target=self._from_px4, daemon=True).start()
        threading.Thread(target=self._from_turret, daemon=True).start()
        threading.Thread(target=self._heartbeat, daemon=True).start()

    # ------------------------------------------------------------ forwarding
    def _from_px4(self):
        while True:
            data, addr = self.px4_sock.recvfrom(65535)
            self.px4_addr = addr
            self.turret_sock.sendto(data, self.turret_addr)   # nobody listening yet is fine
            for msg in self.parser.parse_buffer(data) or []:
                self._handle(msg)

    def _from_turret(self):
        while True:
            data, _ = self.turret_sock.recvfrom(65535)
            self.turret_seen = time.time()
            if self.px4_addr:
                self.px4_sock.sendto(data, self.px4_addr)

    def _handle(self, msg):
        kind = msg.get_type()
        with self.lock:
            if kind == "HEARTBEAT" and msg.get_srcComponent() == 1:
                self.target_system = msg.get_srcSystem()
                self.armed = bool(msg.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                main = (msg.custom_mode >> 16) & 0xFF
                sub = (msg.custom_mode >> 24) & 0xFF
                self.mode = PX4_MAIN_MODES.get(main, str(main))
                if main == 4:
                    self.mode = "AUTO." + PX4_AUTO_SUB.get(sub, str(sub))
                self.last_hb = time.time()
            elif kind == "LOCAL_POSITION_NED":
                self.north, self.east, self.down = msg.x, msg.y, msg.z
                self.pose_time = time.time()
            elif kind == "ATTITUDE":
                self.yaw = msg.yaw
            elif kind == "SYS_STATUS":
                need = (mavlink.MAV_SYS_STATUS_SENSOR_3D_GYRO | mavlink.MAV_SYS_STATUS_SENSOR_3D_ACCEL
                        | mavlink.MAV_SYS_STATUS_SENSOR_3D_MAG | mavlink.MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE
                        | mavlink.MAV_SYS_STATUS_SENSOR_GPS)
                ok = (msg.onboard_control_sensors_health & need) == need
                if not ok:
                    self.sensors_ok_since = None
                elif self.sensors_ok_since is None:
                    self.sensors_ok_since = time.time()
            elif kind == "COMMAND_ACK":
                self.acks[msg.command] = msg.result
            elif kind == "STATUSTEXT":
                self.statustext.append(msg.text)
                self.log(f"PX4: {msg.text}")

    def pose(self):
        with self.lock:
            return self.north, self.east, self.down, self.yaw

    def connected(self):
        return time.time() - self.last_hb < 2.0

    def sensors_settled(self, seconds=5.0):
        """All flight sensors healthy for `seconds` in a row (PX4 can glitch right after boot)."""
        return self.sensors_ok_since is not None and time.time() - self.sensors_ok_since > seconds

    def turret_connected(self):
        return time.time() - self.turret_seen < 2.0

    # ------------------------------------------------------------ pilot
    def _send(self, msg):
        if self.px4_addr:
            self.px4_sock.sendto(msg.pack(self.out), self.px4_addr)

    def _heartbeat(self):
        while True:
            self._send(mavlink.MAVLink_heartbeat_message(
                mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0, 3))
            time.sleep(1.0)

    def command(self, cmd, *params):
        p = list(params) + [0.0] * (7 - len(params))
        self.acks.pop(cmd, None)
        self._send(mavlink.MAVLink_command_long_message(self.target_system, 1, cmd, 0, *p))

    def set_param(self, name, value, int_type=True):
        ptype = mavlink.MAV_PARAM_TYPE_INT32 if int_type else mavlink.MAV_PARAM_TYPE_REAL32
        if int_type:  # MAVLink sends ints bit-cast inside the float field
            import struct
            value = struct.unpack("<f", struct.pack("<i", int(value)))[0]
        self._send(mavlink.MAVLink_param_set_message(self.target_system, 1, name.encode(), value, ptype))

    def set_mode(self, main, sub=0):
        self.command(mavlink.MAV_CMD_DO_SET_MODE, mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, main, sub)

    def wait(self, cond, timeout, what):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if cond():
                return True
            time.sleep(0.1)
        self.log(f"PILOT: timed out waiting for {what}")
        return False


class VirtualPilot:
    """Does what the human pilot does with the transmitter: arm, take off to a hover,
    then flip to OFFBOARD so the Pi (turret.py) takes over. Ctrl+C on the sim lands it."""

    PARAMS = [  # no RC in simulation; the real drone keeps its RC safety settings
        ("COM_RC_IN_MODE", 4, True),     # stick input disabled
        ("NAV_RCL_ACT", 0, True),        # no RC-loss failsafe (there is no RC)
        ("NAV_DLL_ACT", 0, True),        # no GCS-loss failsafe
        ("COM_OBL_RC_ACT", 0, True),     # Offboard lost -> Position (same as Kestrel's params)
        ("COM_OF_LOSS_T", 1.0, False),   # same as Kestrel's params
        ("MIS_TAKEOFF_ALT", 3.0, False), # hover height, metres
        ("COM_DISARM_PRFLT", -1.0, False),
    ]

    def __init__(self, bridge, log=print, takeoff_alt=3.0):
        self.b, self.log, self.alt = bridge, log, takeoff_alt
        self.state = "waiting for PX4"
        self.stop = threading.Event()

    def run(self):
        b = self.b
        if not b.wait(b.connected, 120, "PX4 heartbeat (is PX4 running?)"):
            return
        self.state = "setting params"
        for name, val, is_int in self.PARAMS:
            b.set_param(name, val if name != "MIS_TAKEOFF_ALT" else self.alt, is_int)
            time.sleep(0.1)
        time.sleep(1.0)

        self.state = "waiting for turret.py"
        self.log("PILOT: waiting for turret.py to connect (it streams setpoints Offboard needs)")
        if not b.wait(b.turret_connected, 600, "turret.py"):
            return

        self.state = "waiting for healthy sensors"
        if not b.wait(b.sensors_settled, 120, "PX4 sensors to be healthy for 5 s"):
            return

        self.state = "arming"
        while not self.stop.is_set() and not b.armed:
            b.command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            time.sleep(2.0)
            if not b.armed:
                self.log("PILOT: not armed yet (PX4 may still be getting a GPS fix) - retrying")
        self.log("PILOT: armed")

        self.state = "taking off"
        b.command(mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, float("nan"), float("nan"), float("nan"), float("nan"))
        if not b.wait(lambda: -b.pose()[2] > self.alt * 0.85, 60, "takeoff"):
            return
        time.sleep(3.0)   # settle into a hover, like a pilot would
        self.log(f"PILOT: hovering at {-b.pose()[2]:.1f} m")

        self.state = "switching to OFFBOARD"
        for _ in range(20):
            if b.mode == "OFFBOARD":
                break
            b.set_mode(6)
            time.sleep(0.5)
        if b.mode != "OFFBOARD":
            self.log("PILOT: PX4 refused OFFBOARD - is turret.py streaming setpoints?")
            return
        self.log("PILOT: switched to OFFBOARD - turret.py has control")
        self.state = "turret in control"

        # stay on the sticks: if Offboard drops out, say so (PX4 falls back to Position)
        while not self.stop.is_set():
            if b.mode != "OFFBOARD" and self.state == "turret in control":
                self.log(f"PILOT: left OFFBOARD -> {b.mode}")
                self.state = f"PX4 in {b.mode}"
            time.sleep(0.5)

    def land(self):
        self.stop.set()
        if self.b.connected() and self.b.armed:
            self.log("PILOT: landing")
            self.b.set_mode(4, 6)   # AUTO.LAND
