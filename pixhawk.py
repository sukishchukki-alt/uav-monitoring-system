"""
Pixhawk / MAVLink link (FR1, FR2, FR6)
======================================
* Reads flight data: position, GPS, battery, attitude, flight mode, arming.
* Tracks the autonomous mission: planned waypoints, current waypoint and the
  "waypoint reached" events that trigger inspections (FR1, FR3, FR4).
* Reports who is in control: autopilot (AUTO / RTL / LAND) or pilot via RC (FR2).
* Uploads a mission and starts it (AUTO + arm) - ONLY after the operator presses
  "Confirm launch" on the dashboard - and can command RTL.

The Raspberry Pi NEVER sends RC overrides. The pilot's FlySky mode switch always
overrides anything the Pi has commanded (FR2).
"""
import math
import queue
import threading
import time
from datetime import datetime

import config
import events

try:
    from pymavlink import mavutil
except ImportError:
    mavutil = None

# ---- MAVLink constants used (numeric so this file also works in demo mode) ----
MAV_MODE_FLAG_SAFETY_ARMED = 128
MAV_TYPE_GCS = 6
MAV_AUTOPILOT_INVALID = 8
MAV_DATA_STREAM_ALL = 0
MAV_CMD_REQUEST_MESSAGE = 512
MSG_ID_HOME_POSITION = 242
MAV_MISSION_ACCEPTED = 0
SENSOR_RC_RECEIVER = 0x10000
MAV_CMD_DO_SET_MODE = 176
MAV_CMD_MISSION_START = 300
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
FRAME_TO_INT = {0: 5, 3: 6, 10: 11}        # GLOBAL -> GLOBAL_INT, RELATIVE_ALT -> RELATIVE_ALT_INT
CMD_RESULTS = {1: "temporarily rejected", 2: "denied", 3: "unsupported", 4: "failed", 5: "in progress"}

CMD_NAMES = {16: "WAYPOINT", 17: "LOITER_UNLIM", 18: "LOITER_TURNS", 19: "LOITER_TIME",
             20: "RETURN_TO_LAUNCH", 21: "LAND", 22: "TAKEOFF", 82: "SPLINE_WAYPOINT",
             93: "DELAY", 177: "DO_JUMP", 178: "DO_CHANGE_SPEED", 183: "DO_SET_SERVO",
             201: "DO_SET_ROI", 206: "DO_SET_CAM_TRIGG_DIST"}
NAV_WITH_POSITION = {16, 17, 18, 19, 21, 22, 82}
INSPECTION_COMMANDS = {16, 19, 82}          # waypoint, loiter-time, spline waypoint

# ArduCopter flight modes (custom_mode number -> name), used when pymavlink is absent
COPTER_MODES = {0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER",
                6: "RTL", 7: "CIRCLE", 9: "LAND", 11: "DRIFT", 13: "SPORT", 14: "FLIP",
                15: "AUTOTUNE", 16: "POSHOLD", 17: "BRAKE", 18: "THROW", 21: "SMART_RTL",
                22: "FLOWHOLD", 23: "FOLLOW", 24: "ZIGZAG", 27: "AUTO_RTL"}
AUTONOMOUS_MODES = {"AUTO", "RTL", "SMART_RTL", "LAND", "GUIDED", "AUTO_RTL", "BRAKE"}
MODE_NUMBERS = {name: num for num, name in COPTER_MODES.items()}


def now_iso():
    return datetime.now().isoformat(timespec="seconds")


def distance_m(lat1, lon1, lat2, lon2):
    if None in (lat1, lon1, lat2, lon2):
        return None
    dy = (lat2 - lat1) * 111320.0
    dx = (lon2 - lon1) * 111320.0 * math.cos(math.radians((lat1 + lat2) / 2))
    return math.hypot(dx, dy)


def is_inspection_item(seq, command):
    if seq == 0:
        return False                          # item 0 = home position
    if config.INSPECTION_WAYPOINTS:
        return seq in config.INSPECTION_WAYPOINTS
    return command in INSPECTION_COMMANDS


class Pixhawk:
    def __init__(self, on_waypoint_reached=None, on_arm_change=None):
        self.on_waypoint_reached = on_waypoint_reached
        self.on_arm_change = on_arm_change
        self.lock = threading.Lock()
        self.conn = None
        self._download_requested = False
        self._last_reached = (None, 0.0)
        self._global_pos_valid = False
        self._last_msg_time = 0.0
        self._last_home_request = 0.0
        self.mission_items = []
        self.mission_loaded_at = None
        self.actions = queue.Queue()            # commands from the dashboard (operator confirmed)
        self.action_status = {"state": "idle", "kind": None, "message": "", "time": None}
        self.demo = None                        # DemoDrone in demo mode
        self.data = {
            "connected": False, "latitude": None, "longitude": None,
            "altitude": None, "relative_altitude": None,
            "battery_voltage": None, "battery_voltage_raw": None,
            "battery_voltage_smooth": None, "battery_current": None, "battery_remaining": None,
            "groundspeed": None, "heading": None, "roll": None, "pitch": None, "yaw": None,
            "flight_mode": "UNKNOWN", "gps_fix": 0, "satellites": 0,
            "system_status": None, "armed": False, "last_update": None,
            "home_latitude": None, "home_longitude": None, "home_altitude": None,
            "mission_seq": None, "mission_total": None, "last_reached_seq": None,
            "rc_connected": None, "rc_rssi": None, "rc_channels": 0,
        }

    # ------------------------------------------------------------------ public
    def snapshot(self):
        with self.lock:
            d = dict(self.data)
            items = list(self.mission_items)
        d["control"] = self.control_state(d)
        d["mission_phase"] = self.mission_phase(d, items)
        d["mission_loaded"] = bool(items)
        d["mission_item_count"] = len(items)
        d["inspection_point_count"] = sum(1 for i in items if i["inspection"])
        d["distance_to_home_m"] = distance_m(d["latitude"], d["longitude"],
                                             d["home_latitude"], d["home_longitude"])
        nxt = next((i for i in items if i["seq"] == d["mission_seq"]), None)
        d["next_waypoint"] = nxt
        d["distance_to_next_wp_m"] = (distance_m(d["latitude"], d["longitude"], nxt["lat"], nxt["lon"])
                                      if nxt and nxt.get("lat") is not None else None)
        return d

    def mission(self):
        with self.lock:
            return {"items": list(self.mission_items), "loaded_at": self.mission_loaded_at}

    def request_mission_download(self):
        self._download_requested = True

    # ------------------------------------------------------------ commands
    def run_action(self, kind, **kw):
        """kind: 'upload' (items), 'launch' (items), 'mode' (mode). Runs in the MAVLink thread."""
        if self.action_status["state"] == "running":
            return False, "Another command is still running"
        self.action_status = {"state": "running", "kind": kind, "message": "Starting...", "time": now_iso(),
                              "t": time.time()}
        if self.demo is not None:
            threading.Thread(target=self._exec_action, args=(kind, kw), daemon=True).start()
        else:
            self.actions.put((kind, kw))
        return True, "Command sent"

    def _status(self, state, message):
        self.action_status = dict(self.action_status, state=state, message=message, time=now_iso(),
                                  t=time.time())

    def _exec_action(self, kind, kw):
        try:
            if kind in ("upload", "launch"):
                items = kw["items"]
                self._status("running", f"Uploading mission ({len(items) - 1} items)...")
                self._upload(items)
                self._last_reached = (None, 0.0)
                with self.lock:
                    self.data["last_reached_seq"] = None
                self.set_mission_items([make_item(i["seq"], i["command"], i["lat"], i["lon"], i["alt"], i["p1"])
                                        for i in items])
                events.add(f"Mission uploaded to Pixhawk ({len(items) - 1} items)", "success")
                if kind == "upload":
                    self._status("done", "Mission uploaded. Pilot: arm and switch to AUTO.")
                    return
                self._status("running", "Switching to AUTO...")
                self._set_mode("AUTO")
                self._status("running", "Arming...")
                self._arm()
                self._mission_start()
                events.add("Mission LAUNCHED by operator (AUTO)", "autopilot")
                self._status("done", "Mission launched")
            elif kind == "mode":
                self._set_mode(kw["mode"])
                events.add(f"Operator commanded {kw['mode']}", "warning")
                self._status("done", f"Mode {kw['mode']} set")
        except Exception as e:
            events.add(f"Command failed: {e}", "danger")
            self._status("failed", str(e))

    # each of these works on the real Pixhawk or on the demo drone
    def _upload(self, items):
        if self.demo is not None:
            return self.demo.upload(items)
        c = self.conn
        if c is None:
            raise RuntimeError("Pixhawk not connected")
        c.mav.mission_count_send(c.target_system, c.target_component, len(items), 0)
        sent = set()
        while True:
            msg = self._wait_for({"MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"}, 5)
            if msg is None:
                raise RuntimeError("Pixhawk did not ask for mission items (timeout)")
            if msg.get_type() == "MISSION_ACK":
                if msg.type == MAV_MISSION_ACCEPTED and len(sent) == len(items):
                    return
                raise RuntimeError(f"Pixhawk rejected the mission (MAV_MISSION_RESULT {msg.type})")
            it = items[msg.seq]
            c.mav.mission_item_int_send(
                c.target_system, c.target_component, it["seq"], FRAME_TO_INT.get(it["frame"], 6),
                it["command"], 0, it["autocontinue"], it["p1"], it["p2"], it["p3"], it["p4"],
                int(round(it["lat"] * 1e7)), int(round(it["lon"] * 1e7)), float(it["alt"]), 0)
            sent.add(msg.seq)

    def _command(self, command, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0, what="command"):
        c = self.conn
        if c is None:
            raise RuntimeError("Pixhawk not connected")
        c.mav.command_long_send(c.target_system, c.target_component, command, 0, p1, p2, p3, p4, p5, p6, p7)
        deadline = time.time() + 6
        while time.time() < deadline:
            ack = self._wait_for({"COMMAND_ACK"}, deadline - time.time())
            if ack is None:
                break
            if ack.command == command:
                if ack.result in (0, 5):
                    return
                raise RuntimeError(f"{what} {CMD_RESULTS.get(ack.result, ack.result)} by Pixhawk "
                                   "(see the Pixhawk messages in the event log)")
        raise RuntimeError(f"No reply to {what}")

    def _set_mode(self, mode):
        if self.demo is not None:
            return self.demo.set_mode(mode)
        self._command(MAV_CMD_DO_SET_MODE, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MODE_NUMBERS[mode],
                      what=f"Mode {mode}")

    def _arm(self):
        if self.demo is not None:
            return self.demo.arm()
        self._command(MAV_CMD_COMPONENT_ARM_DISARM, 1, what="Arming")

    def _mission_start(self):
        if self.demo is not None:
            return self.demo.start_mission()
        try:
            self._command(MAV_CMD_MISSION_START, 0, 0, what="Mission start")
        except RuntimeError as e:          # with AUTO_OPTIONS=3 the mission already started
            print("[PIXHAWK] mission start:", e)

    def set_mission_items(self, items):
        with self.lock:
            self.mission_items = items
            self.mission_loaded_at = now_iso()
        n_insp = sum(1 for i in items if i["inspection"])
        events.add(f"Mission plan loaded: {len(items) - 1 if items else 0} items, "
                   f"{n_insp} inspection points", "autopilot")

    @staticmethod
    def control_state(d):
        if not d.get("connected"):
            return "NO LINK"
        if not d.get("armed"):
            return "DISARMED"
        return "AUTONOMOUS" if d.get("flight_mode") in AUTONOMOUS_MODES else "PILOT (RC)"

    @staticmethod
    def mission_phase(d, items):
        if not d.get("connected"):
            return "Pixhawk not connected"
        mode = d.get("flight_mode")
        if not d.get("armed"):
            return "On ground (disarmed)"
        if mode == "AUTO":
            total = len([i for i in items if i["seq"] > 0]) or d.get("mission_total") or "?"
            return f"Autonomous mission - item {d.get('mission_seq')} of {total}"
        if mode in ("RTL", "SMART_RTL", "AUTO_RTL"):
            return "Returning to launch"
        if mode == "LAND":
            return "Landing"
        if mode == "GUIDED":
            return "Guided by ground station"
        return f"Pilot in control ({mode})"

    # ----------------------------------------------------------- message handler
    def handle_message(self, msg):
        """Process one MAVLink message (real link or demo simulator)."""
        typ = msg.get_type()
        if typ == "BAD_DATA":
            return
        if typ == "HEARTBEAT" and (msg.type == MAV_TYPE_GCS or msg.autopilot == MAV_AUTOPILOT_INVALID):
            return                       # ignore Mission Planner / other GCS heartbeats

        self._last_msg_time = time.time()
        arm_changed = mode_changed = None
        reached = None
        with self.lock:
            d = self.data
            d["connected"] = True
            d["last_update"] = now_iso()

            if typ == "HEARTBEAT":
                mode = self._mode_name(msg)
                armed = bool(msg.base_mode & MAV_MODE_FLAG_SAFETY_ARMED)
                if mode != d["flight_mode"]:
                    mode_changed = (d["flight_mode"], mode)
                if armed != d["armed"]:
                    arm_changed = armed
                d["flight_mode"] = mode
                d["armed"] = armed
                d["system_status"] = int(msg.system_status)

            elif typ == "GLOBAL_POSITION_INT":
                if msg.lat != 0 or msg.lon != 0:       # 0,0 = no EKF origin yet
                    self._global_pos_valid = True
                    d["latitude"] = msg.lat / 1e7
                    d["longitude"] = msg.lon / 1e7
                    d["altitude"] = msg.alt / 1000.0
                d["relative_altitude"] = msg.relative_alt / 1000.0
                if msg.hdg != 65535:
                    d["heading"] = msg.hdg / 100.0

            elif typ == "GPS_RAW_INT":
                d["gps_fix"] = int(msg.fix_type)
                d["satellites"] = int(msg.satellites_visible) if msg.satellites_visible != 255 else 0
                if not self._global_pos_valid and msg.fix_type >= 2 and (msg.lat != 0 or msg.lon != 0):
                    d["latitude"] = msg.lat / 1e7
                    d["longitude"] = msg.lon / 1e7
                    d["altitude"] = msg.alt / 1000.0

            elif typ == "SYS_STATUS":
                if msg.voltage_battery not in (0, 65535):
                    raw_v = msg.voltage_battery / 1000.0
                    v = round(raw_v * config.BATTERY_VOLTAGE_CORRECTION, 2)
                    d["battery_voltage_raw"] = raw_v
                    d["battery_voltage"] = v
                    prev = d["battery_voltage_smooth"]
                    d["battery_voltage_smooth"] = v if prev is None else prev + config.BATTERY_SMOOTHING * (v - prev)
                if msg.current_battery != -1:
                    d["battery_current"] = msg.current_battery / 100.0
                if msg.battery_remaining != -1:
                    d["battery_remaining"] = int(msg.battery_remaining)
                present = getattr(msg, "onboard_control_sensors_present", 0)
                if present & SENSOR_RC_RECEIVER:
                    d["rc_connected"] = bool(msg.onboard_control_sensors_health & SENSOR_RC_RECEIVER)

            elif typ == "BATTERY_STATUS":
                if msg.current_battery != -1:
                    d["battery_current"] = msg.current_battery / 100.0
                if msg.battery_remaining != -1:
                    d["battery_remaining"] = int(msg.battery_remaining)

            elif typ == "VFR_HUD":
                d["groundspeed"] = float(msg.groundspeed)
                d["heading"] = float(msg.heading)

            elif typ == "ATTITUDE":
                d["roll"], d["pitch"], d["yaw"] = float(msg.roll), float(msg.pitch), float(msg.yaw)

            elif typ == "RC_CHANNELS":
                d["rc_channels"] = int(msg.chancount)
                d["rc_rssi"] = None if msg.rssi == 255 else int(msg.rssi)
                if d["rc_connected"] is None:          # no SYS_STATUS health bit available
                    d["rc_connected"] = msg.chancount > 0

            elif typ == "MISSION_CURRENT":
                d["mission_seq"] = int(msg.seq)
                total = getattr(msg, "total", None)
                if total not in (None, 0, 65535):
                    d["mission_total"] = int(total)

            elif typ == "MISSION_ITEM_REACHED":
                seq = int(msg.seq)
                last_seq, last_t = self._last_reached
                if d["armed"] and not (seq == last_seq and time.time() - last_t < 10):
                    self._last_reached = (seq, time.time())
                    d["last_reached_seq"] = seq
                    reached = seq

            elif typ == "HOME_POSITION":
                d["home_latitude"] = msg.latitude / 1e7
                d["home_longitude"] = msg.longitude / 1e7
                d["home_altitude"] = msg.altitude / 1000.0

        # ---- callbacks / events outside the lock ----
        if typ == "STATUSTEXT":
            text = msg.text.decode(errors="ignore") if isinstance(msg.text, bytes) else str(msg.text)
            text = text.strip("\x00 ").strip()
            if text:
                events.add(f"Pixhawk: {text}", "warning" if msg.severity <= 4 else "autopilot")
        if mode_changed:
            old, new = mode_changed
            if old != "UNKNOWN":
                if new in AUTONOMOUS_MODES and old not in AUTONOMOUS_MODES:
                    events.add(f"Autopilot in control: {new}", "autopilot")
                elif new not in AUTONOMOUS_MODES and old in AUTONOMOUS_MODES and self.data["armed"]:
                    events.add(f"Pilot took manual control (RC): {new}", "warning")
                else:
                    events.add(f"Flight mode: {old} -> {new}", "autopilot")
            if new == "AUTO" and not self.mission_items:
                self.request_mission_download()
        if arm_changed is not None:
            events.add("Drone ARMED" if arm_changed else "Drone DISARMED", "autopilot")
            if self.on_arm_change:
                self.on_arm_change(arm_changed)
        if reached is not None:
            item = next((i for i in self.mission_items if i["seq"] == reached), None)
            name = item["command_name"] if item else "item"
            events.add(f"Reached mission item #{reached} ({name})", "autopilot")
            if self.on_waypoint_reached:
                self.on_waypoint_reached(reached, item)

    def _mode_name(self, msg):
        if mavutil is not None:
            try:
                return mavutil.mode_string_v10(msg)
            except Exception:
                pass
        return COPTER_MODES.get(int(msg.custom_mode), f"MODE{msg.custom_mode}")

    # ------------------------------------------------------------ real link
    def start(self):
        threading.Thread(target=self._worker, daemon=True, name="pixhawk").start()

    def _worker(self):
        if mavutil is None:
            events.add("pymavlink is not installed - Pixhawk disabled", "danger")
            return
        while True:
            try:
                if self.conn is None:
                    print(f"[PIXHAWK] Connecting on {config.PIXHAWK_PORT} ...")
                    self.conn = mavutil.mavlink_connection(
                        config.PIXHAWK_PORT, baud=config.PIXHAWK_BAUD,
                        source_system=config.MAVLINK_SOURCE_SYSTEM,
                        source_component=config.MAVLINK_SOURCE_COMPONENT)
                    if self.conn.wait_heartbeat(timeout=10) is None:
                        raise RuntimeError("No heartbeat from Pixhawk within 10 s")
                    events.add(f"Pixhawk connected on {config.PIXHAWK_PORT}", "success")
                    self._request_streams()
                    self._global_pos_valid = False
                    self._last_msg_time = time.time()
                    self._download_requested = True        # fetch mission plan on connect

                while not self.actions.empty():
                    kind, kw = self.actions.get()
                    self._exec_action(kind, kw)

                if self._download_requested:
                    self._download_requested = False
                    self._download_mission()

                if (self.data["home_latitude"] is None and self.data["connected"]
                        and time.time() - self._last_home_request > 10):
                    self._last_home_request = time.time()
                    self._request_home()

                msg = self.conn.recv_match(blocking=True, timeout=1)
                if msg is None:
                    if time.time() - self._last_msg_time > config.PIXHAWK_STALE_SECONDS:
                        with self.lock:
                            if self.data["connected"]:
                                events.add("Pixhawk telemetry lost", "danger")
                            self.data["connected"] = False
                    continue
                self.handle_message(msg)
            except Exception as e:
                print("[PIXHAWK ERROR]", e)
                with self.lock:
                    self.data["connected"] = False
                try:
                    if self.conn:
                        self.conn.close()
                except Exception:
                    pass
                self.conn = None
                time.sleep(3)

    def _request_streams(self):
        c = self.conn
        c.mav.request_data_stream_send(c.target_system, c.target_component,
                                       MAV_DATA_STREAM_ALL, config.PIXHAWK_STREAM_RATE_HZ, 1)

    def _request_home(self):
        c = self.conn
        c.mav.command_long_send(c.target_system, c.target_component, MAV_CMD_REQUEST_MESSAGE, 0,
                                MSG_ID_HOME_POSITION, 0, 0, 0, 0, 0, 0)

    def _wait_for(self, types, timeout, seq=None):
        """Wait for a mission message while still processing normal telemetry."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            msg = self.conn.recv_match(blocking=True, timeout=0.3)
            if msg is None:
                continue
            if msg.get_type() in types and (seq is None or getattr(msg, "seq", None) == seq):
                return msg
            self.handle_message(msg)
        return None

    def _download_mission(self):
        """Standard MAVLink mission download: REQUEST_LIST -> COUNT -> REQUEST_INT x N -> ACK."""
        c = self.conn
        try:
            c.mav.mission_request_list_send(c.target_system, c.target_component, 0)
            count_msg = self._wait_for({"MISSION_COUNT"}, 5)
            if count_msg is None:
                events.add("Could not read mission plan from Pixhawk (no reply)", "warning")
                return
            items = []
            for seq in range(count_msg.count):
                msg = None
                for _attempt in range(3):
                    c.mav.mission_request_int_send(c.target_system, c.target_component, seq, 0)
                    msg = self._wait_for({"MISSION_ITEM_INT", "MISSION_ITEM"}, 1.5, seq=seq)
                    if msg:
                        break
                if msg is None:
                    events.add(f"Mission download stopped at item {seq}", "warning")
                    return
                items.append(self._parse_item(msg))
            c.mav.mission_ack_send(c.target_system, c.target_component, MAV_MISSION_ACCEPTED, 0)
            self.set_mission_items(items)
        except Exception as e:
            events.add(f"Mission download failed: {e}", "warning")

    @staticmethod
    def _parse_item(msg):
        is_int = msg.get_type() == "MISSION_ITEM_INT"
        lat = msg.x / 1e7 if is_int else float(msg.x)
        lon = msg.y / 1e7 if is_int else float(msg.y)
        return make_item(int(msg.seq), int(msg.command), lat, lon, float(msg.z), float(msg.param1))


def make_item(seq, command, lat, lon, alt, param1=0.0):
    has_pos = command in NAV_WITH_POSITION and not (lat == 0 and lon == 0)
    if seq == 0:
        has_pos = not (lat == 0 and lon == 0)
    return {
        "seq": seq, "command": command,
        "command_name": "HOME" if seq == 0 else CMD_NAMES.get(command, f"CMD {command}"),
        "lat": lat if has_pos else None, "lon": lon if has_pos else None, "alt": alt,
        "hold_s": param1 if command in (16, 19) else None,
        "inspection": is_inspection_item(seq, command),
    }
