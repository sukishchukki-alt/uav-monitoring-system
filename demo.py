"""
DEMO MODE - simulated drone (for testing the dashboard without hardware)
=======================================================================
Run:   DEMO_MODE=1 python3 app.py          (Windows: set DEMO_MODE=1 && python app.py)

The simulated drone sits on the ground at HOME. When the operator confirms a
mission on the dashboard it receives the uploaded waypoints, switches to AUTO,
arms, takes off, flies every waypoint (hovering for the waypoint's delay),
returns to launch and lands - sending the same MAVLink messages as a Pixhawk.
Operator "RTL now" works too. Ground sensor alarms come from
tools/ground_sensor_sim.py exactly like they would from the ESP32 nodes.
"""
import math
import os
import threading
import time
from types import SimpleNamespace

import config
import events

HOME = (13.07050, 74.99350)      # demo location (matches ground_sensors.json demo positions)
SPEED = 4.0                      # m/s
MODES = {"STABILIZE": 0, "AUTO": 3, "GUIDED": 4, "LOITER": 5, "RTL": 6, "LAND": 9}


def offset(lat, lon, north_m, east_m):
    return (lat + north_m / 111320.0,
            lon + east_m / (111320.0 * math.cos(math.radians(lat))))


def write_demo_corrosion_route():
    """Demo route along the 'pipelines' of the demo plant (only used in demo mode)."""
    from mission_plan import CMD_RTL, CMD_TAKEOFF, CMD_WAYPOINT, raw_item, write_waypoints
    path = os.path.join(config.MISSION_PLANS_DIR, "demo_corrosion_route.waypoints")
    if os.path.exists(path):
        return
    route = [(15, 0), (15, 70), (45, 70), (45, 10), (70, 10), (70, 60)]
    items = [raw_item(0, CMD_WAYPOINT, HOME[0], HOME[1], 0), raw_item(1, CMD_TAKEOFF, alt=8)]
    for n, e in route:
        lat, lon = offset(HOME[0], HOME[1], n, e)
        items.append(raw_item(len(items), CMD_WAYPOINT, lat, lon, 8.0))
    items.append(raw_item(len(items), CMD_RTL))
    write_waypoints(path, items)


class Msg(SimpleNamespace):
    def __init__(self, mtype, **kw):
        super().__init__(**kw)
        self._t = mtype

    def get_type(self):
        return self._t


class DemoDrone:
    def __init__(self, pixhawk):
        self.px = pixhawk
        pixhawk.demo = self
        self.lat, self.lon, self.alt = HOME[0], HOME[1], 0.0
        self.heading, self.speed = 0.0, 0.0
        self.mode, self.armed = "STABILIZE", False
        self.seq = 0
        self.volt_raw = 11.62                  # x1.077 correction -> ~12.5 V shown
        self.items = []
        self.flying = False

    def start(self):
        write_demo_corrosion_route()
        events.add("DEMO MODE: simulated Pixhawk, NH3 sensor and camera", "warning")
        threading.Thread(target=self._telemetry_loop, daemon=True, name="demo-telemetry").start()

    # ---------------------------------------------------------- commands from Pixhawk class
    def upload(self, items):
        if self.flying:
            raise RuntimeError("Cannot upload while flying")
        time.sleep(1.0)
        self.items = items

    def set_mode(self, mode):
        time.sleep(0.3)
        self.mode = mode

    def arm(self):
        time.sleep(0.5)
        if not self.items:
            raise RuntimeError("Arming denied: no mission")
        self.armed = True

    def start_mission(self):
        if not self.flying:
            self.flying = True
            threading.Thread(target=self._fly_mission, daemon=True, name="demo-flight").start()

    def pilot_launch(self):
        """'Upload only': the (simulated) pilot arms and switches to AUTO after a few seconds."""
        def run():
            time.sleep(5)
            events.add("DEMO pilot: arming and switching to AUTO", "info")
            self.mode, self.armed = "AUTO", True
            self.start_mission()
        threading.Thread(target=run, daemon=True).start()

    # ---------------------------------------------------------- telemetry
    def send(self, mtype, **kw):
        self.px.handle_message(Msg(mtype, **kw))

    def _telemetry_loop(self):
        t = 0
        sent_home = False
        while True:
            base = 1 | (128 if self.armed else 0)
            self.send("HEARTBEAT", type=2, autopilot=3, base_mode=base,
                      custom_mode=MODES[self.mode], system_status=4 if self.armed else 3)
            self.send("GLOBAL_POSITION_INT", lat=int(self.lat * 1e7), lon=int(self.lon * 1e7),
                      alt=int((25 + self.alt) * 1000), relative_alt=int(self.alt * 1000),
                      hdg=int(self.heading * 100))
            self.send("GPS_RAW_INT", fix_type=3, satellites_visible=11, lat=int(self.lat * 1e7),
                      lon=int(self.lon * 1e7), alt=int((25 + self.alt) * 1000))
            if self.armed:
                self.volt_raw = max(10.2, self.volt_raw - 0.0012)
            self.send("SYS_STATUS", voltage_battery=int(self.volt_raw * 1000), current_battery=-1,
                      battery_remaining=-1, onboard_control_sensors_present=0x10000,
                      onboard_control_sensors_health=0x10000)
            self.send("VFR_HUD", groundspeed=self.speed, heading=self.heading)
            self.send("ATTITUDE", roll=0.02 * math.sin(t), pitch=-0.03 if self.speed else 0.0,
                      yaw=math.radians(self.heading))
            self.send("RC_CHANNELS", chancount=6, rssi=255)
            self.send("MISSION_CURRENT", seq=self.seq, total=max(0, len(self.items) - 1))
            if not sent_home and t > 4:
                self.send("HOME_POSITION", latitude=int(HOME[0] * 1e7), longitude=int(HOME[1] * 1e7),
                          altitude=25000)
                sent_home = True
            t += 1
            time.sleep(0.5)

    # ---------------------------------------------------------- flight
    def _fly_to(self, lat, lon, alt):
        while True:
            if self.mode == "RTL" and (lat, lon) != HOME:
                return False                      # operator / pilot commanded RTL
            while self.mode in ("LOITER", "STABILIZE", "GUIDED") and self.armed:
                self.speed = 0.0                  # pilot took control: hold position
                time.sleep(0.25)
            dn = (lat - self.lat) * 111320.0
            de = (lon - self.lon) * 111320.0 * math.cos(math.radians(self.lat))
            d = math.hypot(dn, de)
            self.alt += (alt - self.alt) * 0.2
            if d < 0.6:
                self.lat, self.lon, self.speed = lat, lon, 0.0
                return True
            step = min(d, SPEED * 0.25)
            self.heading = (math.degrees(math.atan2(de, dn)) + 360) % 360
            self.lat, self.lon = offset(self.lat, self.lon, dn / d * step, de / d * step)
            self.speed = SPEED
            time.sleep(0.25)

    def _climb(self, target):
        while abs(self.alt - target) > 0.3:
            self.alt += 1.5 * 0.25 * (1 if target > self.alt else -1)
            time.sleep(0.25)
        self.alt = target

    def _fly_mission(self):
        try:
            for it in self.items[1:]:
                if self.mode == "RTL":
                    break
                self.seq = it["seq"]
                if it["command"] == 22:                       # TAKEOFF
                    self.send("STATUSTEXT", severity=6, text="Mission: 1 Takeoff")
                    self._climb(it["alt"] or 10)
                    self.send("MISSION_ITEM_REACHED", seq=it["seq"])
                elif it["command"] == 16 and not (it["lat"] == 0 and it["lon"] == 0):
                    self.send("STATUSTEXT", severity=6, text=f"Mission: {it['seq']} WP")
                    if not self._fly_to(it["lat"], it["lon"], it["alt"]):
                        break
                    self.send("MISSION_ITEM_REACHED", seq=it["seq"])
                    end = time.time() + (it["p1"] or 0)
                    while time.time() < end and self.mode == "AUTO":
                        time.sleep(0.25)
                elif it["command"] == 20:                     # RTL
                    break
            if self.mode != "RTL":
                self.mode = "RTL"
            self.send("STATUSTEXT", severity=6, text="Mission: RTL")
            self._fly_to(HOME[0], HOME[1], 15.0)
            self.mode = "LAND"
            self._climb(0.0)
            time.sleep(1)
        finally:
            self.armed = False
            self.mode = "STABILIZE"
            self.seq = 0
            self.speed = 0.0
            self.flying = False
            self.volt_raw = 11.62                             # fresh battery for next demo
