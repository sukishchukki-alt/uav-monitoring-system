"""
Mission manager - ground sensor alerts, mission plans, operator-confirmed launch
===============================================================================
GAS LEAK RESPONSE
    ESP32 ground sensor (or tools/ground_sensor_sim.py on a laptop) reports its NH3
    value -> value >= GROUND_ALARM_PPM -> LEAK ALERT on the dashboard -> operator
    clicks "Launch response mission" -> pre-flight checks -> operator confirms ->
    the waypoint plan for THAT sensor is uploaded to the Pixhawk -> AUTO + arm ->
    drone samples NH3 around the sensor -> 2D gas map -> RTL.

CORROSION INSPECTION (weekly / monthly)
    Operator clicks "Start corrosion inspection" -> checks -> confirm -> the plant
    route (mission_plans/corrosion_route.waypoints) is uploaded -> AUTO + arm ->
    camera pipe check + corrosion detection during the flight -> RTL.
"""
import threading
import time
from datetime import datetime

import battery
import config
import events
import mission_plan
from nh3_sensor import nh3_level


def now_iso():
    return datetime.now().isoformat(timespec="seconds")


class MissionManager:
    def __init__(self, store, pixhawk, sensor, camera, inspector):
        self.store, self.pixhawk, self.sensor = store, pixhawk, sensor
        self.camera, self.inspector = camera, inspector
        self.lock = threading.Lock()
        self.sensors = {}
        self.alerts = []
        self._alert_counter = 0
        self.reload_sensors()

    # ------------------------------------------------------------ ground sensors
    def reload_sensors(self):
        with self.lock:
            old = self.sensors
            self.sensors = {}
            for s in mission_plan.load_sensors():
                prev = old.get(s["id"], {})
                self.sensors[s["id"]] = dict(s, ppm=prev.get("ppm"), last_seen=prev.get("last_seen"),
                                             last_seen_t=prev.get("last_seen_t", 0))
        return list(self.sensors)

    def report(self, sensor_id, ppm):
        """Called by POST /api/ground-sensor/report (ESP32 node or laptop simulator)."""
        with self.lock:
            s = self.sensors.get(sensor_id)
            if s is None:
                raise KeyError(f"Unknown sensor '{sensor_id}' (add it to ground_sensors.json)")
            s.update(ppm=round(float(ppm), 2), last_seen=now_iso(), last_seen_t=time.time())
            alarm = s["ppm"] >= config.GROUND_ALARM_PPM
            # one alert per leak episode: no new alert until the sensor reads normal again
            open_alert = next((a for a in self.alerts if a["sensor_id"] == sensor_id
                               and a.get("episode_open")), None)
            new_alert = None
            back_to_normal = False
            if not alarm and open_alert is not None:
                open_alert["episode_open"] = False
                if open_alert["status"] == "active":
                    open_alert["status"] = "cleared"
                back_to_normal = True
            if alarm and open_alert is None:
                self._alert_counter += 1
                new_alert = {"id": self._alert_counter, "sensor_id": sensor_id, "sensor_name": s["name"],
                             "latitude": s["latitude"], "longitude": s["longitude"],
                             "ppm": s["ppm"], "max_ppm": s["ppm"], "time": now_iso(),
                             "status": "active", "mission_id": None, "episode_open": True}
                self.alerts.insert(0, new_alert)
            elif alarm and open_alert:
                open_alert["ppm"] = s["ppm"]
                open_alert["max_ppm"] = max(open_alert["max_ppm"], s["ppm"])
        if back_to_normal:
            events.add(f"Ground sensor {sensor_id} back to normal ({s['ppm']:.1f} ppm)", "success")
        if new_alert:
            events.add(f"LEAK ALERT from ground sensor {sensor_id} ({s['name']}): {s['ppm']:.1f} ppm - "
                       "operator confirmation needed to launch the drone", "danger")
        return {"sensor_id": sensor_id, "ppm": s["ppm"], "alarm": alarm,
                "alert_id": (new_alert or open_alert or {}).get("id")}

    def sensor_list(self):
        now = time.time()
        out = []
        with self.lock:
            for s in self.sensors.values():
                online = s["last_seen_t"] and now - s["last_seen_t"] <= config.GROUND_SENSOR_TIMEOUT_S
                state = "offline" if not online else ("alarm" if s["ppm"] >= config.GROUND_ALARM_PPM else "normal")
                alert = next((a for a in self.alerts if a["sensor_id"] == s["id"]
                              and a["status"] in ("active", "responding")), None)
                out.append({k: v for k, v in s.items() if k != "last_seen_t"} |
                           {"state": state, "alert": alert, "has_mission_file": bool(s.get("mission_file"))})
        return out

    def alert_list(self, limit=20):
        with self.lock:
            return [dict(a) for a in self.alerts[:limit]]

    def dismiss(self, alert_id):
        with self.lock:
            a = next((a for a in self.alerts if a["id"] == alert_id), None)
            if a is None:
                raise KeyError("alert not found")
            a["status"] = "dismissed"
        events.add(f"Alert #{alert_id} ({a['sensor_id']}) dismissed by operator", "info")

    def on_arm_change(self, armed):
        """When a gas-response flight lands, mark its alert as investigated."""
        if armed:
            return
        mid = self.store.meta.get("id")
        with self.lock:
            for a in self.alerts:
                if a["status"] == "responding" and a["mission_id"] == mid:
                    a["status"] = "investigated"
                    events.add(f"Alert #{a['id']} ({a['sensor_id']}) investigated - see the hazard map", "success")

    # ------------------------------------------------------------ plans + checks
    def _home(self, px):
        if px.get("home_latitude") is not None:
            return (px["home_latitude"], px["home_longitude"])
        if px.get("latitude") is not None:
            return (px["latitude"], px["longitude"])
        return None

    def prepare(self, kind, sensor_id=None):
        """Build the plan + pre-flight checks shown in the confirm dialog."""
        px = self.pixhawk.snapshot()
        home = self._home(px)
        sensor = None
        try:
            if kind == "gas_response":
                with self.lock:
                    sensor = dict(self.sensors[sensor_id])
                items, source = mission_plan.gas_plan(sensor, home)
            elif kind == "corrosion_survey":
                items, source = mission_plan.corrosion_plan()
            else:
                raise ValueError(f"Unknown mission type {kind}")
        except KeyError:
            return {"ok": False, "error": f"Unknown sensor {sensor_id}"}
        except (OSError, ValueError) as e:
            return {"ok": False, "error": str(e)}

        # first/home item = current home so the plan is drawn correctly
        if home:
            items[0]["lat"], items[0]["lon"] = home
        summary = mission_plan.summarize(items, home)
        checks = self.checks(kind, items, px, summary)
        launch_ok = all(c["ok"] for c in checks)
        upload_ok = all(c["ok"] for c in checks if c["required_for_upload"])
        return {"ok": True, "kind": kind, "sensor": {k: v for k, v in (sensor or {}).items() if k != "last_seen_t"} or None,
                "source": source, "summary": summary, "checks": checks,
                "can_launch": launch_ok, "can_upload": upload_ok,
                "plan": mission_plan.display_items(items), "_items": items}

    def checks(self, kind, items, px, summary):
        pct, _ = battery.from_snapshot(px)
        c = []

        def add(name, ok, detail, upload=False):
            c.append({"name": name, "ok": bool(ok), "detail": detail, "required_for_upload": upload})

        add("Pixhawk connected", px["connected"], "telemetry OK" if px["connected"] else "no MAVLink link", True)
        add("Drone on the ground (disarmed)", px["connected"] and not px["armed"],
            "disarmed" if not px["armed"] else "already ARMED / flying", True)
        busy = self.pixhawk.action_status["state"] == "running"
        add("No other command running", not busy, "ready" if not busy else "wait for the current command", True)
        far = summary.get("farthest_m")
        add("Mission is near the drone", far is not None and far <= config.LAUNCH_MAX_DISTANCE_M,
            f"farthest point {far} m from home (limit {config.LAUNCH_MAX_DISTANCE_M} m)" if far is not None
            else "no GPS / home position to compare", True)
        add(f"GPS {config.LAUNCH_MIN_GPS_FIX}D fix, >= {config.LAUNCH_MIN_SATELLITES} satellites",
            px["gps_fix"] >= config.LAUNCH_MIN_GPS_FIX and px["satellites"] >= config.LAUNCH_MIN_SATELLITES,
            f"fix {px['gps_fix']}, {px['satellites']} satellites")
        add(f"Battery >= {config.LAUNCH_MIN_BATTERY_PERCENT}%",
            pct is not None and pct >= config.LAUNCH_MIN_BATTERY_PERCENT,
            f"{pct}% ({px['battery_voltage']} V)" if pct is not None else "no battery data")
        add("RC transmitter connected (pilot can take over)", px["rc_connected"] is not False,
            "connected" if px["rc_connected"] else ("unknown" if px["rc_connected"] is None else "RC LOST"))
        if kind == "gas_response":
            add("NH3 sensor ready", self.sensor.ready(),
                f"{self.sensor.source}" + (f", warming up {self.sensor.warmup_remaining()} s"
                                           if self.sensor.warmup_remaining() else ""))
        else:
            add("Camera ready", self.camera.available, "OK" if self.camera.available else (self.camera.error or "no camera"))
            add("Corrosion model loaded", self.camera.yolo_available,
                "OK" if self.camera.yolo_available else "best.pt not found")
            c.append({"name": "Pipe check", "ok": True, "detail": self.camera.pipe_check_note(),
                      "required_for_upload": False, "info": True})
        return c

    # ------------------------------------------------------------ launch
    def launch(self, kind, sensor_id=None, upload_only=False, alert_id=None):
        plan = self.prepare(kind, sensor_id)
        if not plan["ok"]:
            return False, plan["error"]
        if upload_only and not plan["can_upload"]:
            return False, "Pre-flight checks failed: " + ", ".join(c["name"] for c in plan["checks"]
                                                               if not c["ok"] and c["required_for_upload"])
        if not upload_only and not plan["can_launch"]:
            return False, "Pre-flight checks failed: " + ", ".join(c["name"] for c in plan["checks"] if not c["ok"])

        items = plan["_items"]
        extra = {"plan_source": plan["source"], "plan_summary": plan["summary"],
                 "launch": "upload only (pilot launch)" if upload_only else "auto launch"}
        sensor = plan["sensor"]
        if kind == "gas_response":
            extra.update(sensor_id=sensor["id"], sensor_name=sensor["name"],
                         sensor_latitude=sensor["latitude"], sensor_longitude=sensor["longitude"],
                         alert_ppm=sensor.get("ppm"))
        self.store.start_new("operator", kind, extra)
        self.inspector.reset_stats()

        if kind == "gas_response":
            # the ground sensor's own reading is a fixed point on the gas map
            if sensor.get("ppm") is not None:
                lvl = nh3_level(sensor["ppm"])
                self.store.add_nh3({"timestamp": now_iso(), "latitude": sensor["latitude"],
                                    "longitude": sensor["longitude"], "altitude_rel_m": 0.0,
                                    "nh3": sensor["ppm"], "level": lvl, "kind": "ground_sensor",
                                    "source": f"ground sensor {sensor['id']}"})
            with self.lock:
                for a in self.alerts:
                    if a["sensor_id"] == sensor["id"] and a["status"] == "active" and (alert_id is None or a["id"] == alert_id):
                        a["status"], a["mission_id"] = "responding", self.store.meta["id"]

        ok, msg = self.pixhawk.run_action("upload" if upload_only else "launch", items=items)
        if not ok:
            return False, msg
        what = "Gas leak response" if kind == "gas_response" else "Corrosion inspection"
        events.add(f"{what} mission confirmed by operator"
                   + (f" for sensor {sensor['id']}" if sensor else "")
                   + (" - upload only, pilot will launch" if upload_only else " - launching"), "warning")
        if upload_only and self.pixhawk.demo is not None:
            self.pixhawk.demo.pilot_launch()
        return True, "Mission uploading" + ("" if upload_only else " and launching")

    def rtl(self):
        px = self.pixhawk.snapshot()
        if not px["connected"]:
            return False, "Pixhawk not connected"
        return self.pixhawk.run_action("mode", mode="RTL")
