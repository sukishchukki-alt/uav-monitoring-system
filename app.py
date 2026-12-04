"""
UAV Ammonia Leak Detection & Pipeline Corrosion Inspection - Flask backend
=========================================================================
Run on the Raspberry Pi:      python3 app.py
Test without the drone:       DEMO_MODE=1 python3 app.py
Then open  http://<pi-ip>:5000

Modules
  config.py        all settings (ports, calibration, thresholds, ...)
  missions.py      ground sensor alerts, mission plans, operator-confirmed launch
  mission_plan.py  Mission Planner .waypoints files, automatic gas sampling grid
  pixhawk.py       MAVLink: telemetry, mission upload, AUTO/arm/RTL, waypoint events
  nh3_sensor.py    MQ-137 + ADS1115 + calibration curve
  camera.py        Camera Module 3 + YOLOv8 pipe check + corrosion + geotagged photos
  inspection.py    gas sampling at waypoints, corrosion camera loop, manual inspection
  mission_store.py mission folders, CSV/JSON logs, flagged locations, pipe log
  hazard_map.py    2D hazard zone grid + GeoJSON export
  battery.py       battery % from voltage
  app.py           this file: REST API for the dashboard
"""
import json
import time

from flask import Flask, Response, abort, jsonify, render_template, request, send_file

import battery
import config
import events
import hazard_map
import mission_plan
from camera import Camera
from missions import MissionManager
from inspection import Inspector
from mission_store import MissionStore
from nh3_sensor import NH3Sensor
from pixhawk import Pixhawk

app = Flask(__name__)

# ---------------------------------------------------------------- components
store = MissionStore()
store.resume_or_new()
pixhawk = Pixhawk()
sensor = NH3Sensor(gps_getter=lambda: pixhawk.snapshot())
camera = Camera()
inspector = Inspector(store, pixhawk, sensor, camera)
manager = MissionManager(store, pixhawk, sensor, camera, inspector)
# demo / simulated NH3: ground sensors that report gas act as leak sources
sensor.sim.sources = lambda: [(s["latitude"], s["longitude"], s["ppm"]) for s in manager.sensor_list()
                              if s["state"] != "offline"]
pixhawk.on_waypoint_reached = inspector.on_waypoint_reached


def _on_arm_change(armed):
    inspector.on_arm_change(armed)
    manager.on_arm_change(armed)


pixhawk.on_arm_change = _on_arm_change


def mission_arg():
    m = request.args.get("mission")
    return None if m in (None, "", "current") else m


# ---------------------------------------------------------------- pages
@app.route("/")
def index():
    return render_template("index.html", alarm_ppm=config.NH3_ALARM_PPM,
                           danger_ppm=config.NH3_DANGER_PPM, cell_m=config.HAZARD_CELL_M,
                           ground_alarm_ppm=config.GROUND_ALARM_PPM, demo=config.DEMO_MODE)


# ---------------------------------------------------------------- live data
@app.route("/api/sensor-data")
def sensor_data():
    px = pixhawk.snapshot()
    cam = dict(inspector.camera_status)
    nh3 = dict(inspector.latest_nh3)
    cur = store.data()

    battery_pct, battery_est = battery.from_snapshot(px)

    insp = cur["inspections"]
    done_wps = sorted({i["waypoint"] for i in insp if i.get("waypoint") is not None})
    return jsonify({
        # NH3 (FR3)
        "nh3": nh3.get("ppm"), "nh3_status": nh3.get("level", "unknown"),
        "nh3_timestamp": nh3.get("timestamp"), "nh3_source": sensor.source,
        "nh3_simulated": sensor.simulated, "nh3_warmup_remaining": sensor.warmup_remaining(),
        "nh3_error": sensor.error, "nh3_adc_volts": nh3.get("adc_volts"),
        "nh3_sensor_volts": nh3.get("sensor_volts"), "nh3_rs_ohms": nh3.get("rs_ohms"),
        "nh3_ratio": nh3.get("ratio"),
        "nh3_alarm_ppm": config.NH3_ALARM_PPM, "nh3_danger_ppm": config.NH3_DANGER_PPM,
        # Flight / mission (FR1, FR2)
        "telemetry_connected": px["connected"], "connected": px["connected"],
        "drone_status": "Connected" if px["connected"] else "Disconnected",
        "flight_mode": px["flight_mode"], "armed": px["armed"], "control": px["control"],
        "mission_phase": px["mission_phase"], "mission_seq": px["mission_seq"],
        "mission_total": px["mission_total"], "mission_loaded": px["mission_loaded"],
        "last_reached_seq": px["last_reached_seq"],
        "mission_item_count": px["mission_item_count"],
        "inspection_point_count": px["inspection_point_count"],
        "next_waypoint": px["next_waypoint"], "distance_to_next_wp_m": px["distance_to_next_wp_m"],
        "distance_to_home_m": px["distance_to_home_m"],
        "home_latitude": px["home_latitude"], "home_longitude": px["home_longitude"],
        "rc_connected": px["rc_connected"], "rc_rssi": px["rc_rssi"],
        # Position
        "latitude": px["latitude"], "longitude": px["longitude"], "altitude": px["altitude"],
        "relative_altitude": px["relative_altitude"], "groundspeed": px["groundspeed"],
        "heading": px["heading"], "gps_fix": px["gps_fix"], "satellites": px["satellites"],
        "roll": px["roll"], "pitch": px["pitch"], "yaw": px["yaw"], "last_update": px["last_update"],
        # Battery
        "battery": battery_pct, "battery_percentage": battery_pct, "battery_estimated": battery_est,
        "battery_level": battery.level(battery_pct), "battery_voltage": px["battery_voltage"],
        "battery_voltage_raw": px["battery_voltage_raw"], "battery_current": px["battery_current"],
        # Camera / corrosion (FR4, FR5)
        "camera_connected": cam["camera_connected"], "camera_error": cam["error"],
        "corrosion_detected": cam["corrosion_detected"], "corrosion_image": cam["latest_image"],
        "corrosion_class": cam["latest_class"], "corrosion_confidence": cam["latest_confidence"],
        "corrosion_detection_count": len(cur["corrosion"]), "corrosion_detections": cam["detections"],
        "corrosion_timestamp": cam["timestamp"], "camera_last_capture": cam["last_capture"],
        "yolo_available": camera.yolo_available,
        # Inspections / flags (FR7, FR8)
        "inspection_running": inspector.status(), "inspection_count": len(insp),
        "inspected_waypoints": done_wps, "flag_count": len(cur["flags"]),
        "nh3_reading_count": len(cur["nh3"]),
        "mission_id": cur["meta"]["id"], "mission_name": cur["meta"]["name"],
        "mission_type": cur["meta"].get("mission_type", "manual"),
        "mission_sensor": cur["meta"].get("sensor_id"),
        "command_status": dict(pixhawk.action_status,
                               age_s=round(time.time() - pixhawk.action_status.get("t", 0))),
        "camera_active": cam.get("active"), "camera_stats": cam.get("stats"),
        "camera_last_result": cam.get("last_result"), "pipe_check": cam.get("pipe_check"),
        "pipe_check_note": cam.get("pipe_check_note"),
        "pipe_checks": len(cur["pipe_checks"]),
        "ground_sensors": manager.sensor_list(), "alerts": manager.alert_list(10),
        "ground_alarm_ppm": config.GROUND_ALARM_PPM,
        "demo_mode": config.DEMO_MODE,
        "events": events.recent(15),
    })


@app.route("/api/map-data")
def map_data():
    """Everything the 2D hazard zone map needs (FR9). ?mission=<id>&v=<version>"""
    try:
        data = store.data(mission_arg())
    except FileNotFoundError:
        abort(404)
    version = str(data["version"])
    if request.args.get("v") == version:
        return jsonify({"unchanged": True, "version": version})
    grid = hazard_map.build(data["nh3"], data["meta"].get("origin"))
    plan = pixhawk.mission() if data["current"] else {"items": [], "loaded_at": None}
    px = pixhawk.snapshot()
    return jsonify({
        "version": version, "mission": data["meta"], "current": data["current"],
        "nh3_points": [{"lat": p["latitude"], "lon": p["longitude"], "ppm": p["nh3"],
                        "level": p["level"], "kind": p.get("kind"), "time": p["timestamp"]}
                       for p in data["nh3"] if p.get("latitude") is not None],
        "hazard_cells": grid["cells"], "hazard_summary": grid["summary"],
        "flags": data["flags"], "corrosion": data["corrosion"],
        "inspections": data["inspections"], "plan": plan["items"],
        "pipe_checks": [p for p in data["pipe_checks"] if p.get("latitude") is not None],
        "ground_sensors": manager.sensor_list(),
        "home": [px["home_latitude"], px["home_longitude"]] if px["home_latitude"] is not None else None,
        "alarm_ppm": config.NH3_ALARM_PPM, "danger_ppm": config.NH3_DANGER_PPM,
        "nh3_simulated": sensor.simulated,
    })


@app.route("/api/inspections")
def inspections_api():
    try:
        data = store.data(mission_arg())
    except FileNotFoundError:
        abort(404)
    return jsonify({"inspections": data["inspections"], "count": len(data["inspections"])})


@app.route("/api/flags")
def flags_api():
    try:
        data = store.data(mission_arg())
    except FileNotFoundError:
        abort(404)
    return jsonify({"flags": data["flags"], "count": len(data["flags"]),
                    "alarm_ppm": config.NH3_ALARM_PPM})


@app.route("/api/corrosion-history")
def corrosion_history_api():
    try:
        data = store.data(mission_arg())
    except FileNotFoundError:
        abort(404)
    evs = list(reversed(data["corrosion"]))
    return jsonify({"events": evs, "count": len(evs)})


@app.route("/api/nh3-history")
def nh3_history_api():
    data = store.data(mission_arg())
    return jsonify({"points": data["nh3"], "count": len(data["nh3"])})


@app.route("/api/events")
def events_api():
    return jsonify({"events": events.recent(50)})


@app.route("/api/camera-detection")
def camera_detection():
    return jsonify(inspector.camera_status)


@app.route("/api/status")
def status():
    px = pixhawk.snapshot()
    cur = store.data()
    return jsonify({"backend": True, "demo_mode": config.DEMO_MODE, "yolo": camera.yolo_available,
                    "pixhawk": px["connected"], "camera": inspector.camera_status["camera_connected"],
                    "camera_error": inspector.camera_status["error"],
                    "nh3_source": sensor.source, "nh3_error": sensor.error,
                    "gps_fix": px["gps_fix"], "satellites": px["satellites"],
                    "flight_mode": px["flight_mode"], "armed": px["armed"], "control": px["control"],
                    "mission_loaded": px["mission_loaded"], "mission_id": cur["meta"]["id"],
                    "nh3_points": len(cur["nh3"]), "inspections": len(cur["inspections"]),
                    "corrosion_events": len(cur["corrosion"]), "flags": len(cur["flags"])})


# ---------------------------------------------------------------- actions
@app.route("/api/inspect", methods=["POST"])
def inspect_now():
    """Manual inspection at the current position (e.g. during manual RC flight)."""
    ok, msg = inspector.trigger("manual")
    return jsonify({"success": ok, "message": msg}), (200 if ok else 409)


@app.route("/api/mission/new", methods=["POST"])
def new_mission():
    mid = store.start_new("operator", "manual")
    inspector.reset_stats()
    return jsonify({"success": True, "mission_id": mid})


@app.route("/api/mission/load-plan", methods=["POST"])
def load_plan():
    pixhawk.request_mission_download()
    if config.DEMO_MODE and pixhawk.demo is not None and pixhawk.demo.items:
        pixhawk.set_mission_items(mission_plan.display_items(pixhawk.demo.items))
    return jsonify({"success": True, "message": "Reading mission plan from Pixhawk..."})


@app.route("/api/missions")
def missions_api():
    return jsonify({"missions": store.list_missions()})


# ---------------------------------------------------------------- ground sensors + missions
@app.route("/api/ground-sensor/report", methods=["POST"])
def ground_sensor_report():
    """ESP32 node / laptop simulator:  POST {"sensor_id": "S1", "ppm": 12.5}"""
    body = request.get_json(silent=True) or request.form
    try:
        result = manager.report(str(body.get("sensor_id", "")).strip(), float(body.get("ppm")))
    except KeyError as e:
        return jsonify({"success": False, "error": str(e).strip("'\"")}), 404
    except (TypeError, ValueError):
        return jsonify({"success": False, "error": "send JSON {sensor_id, ppm}"}), 400
    return jsonify(dict(success=True, **result))


@app.route("/api/ground-sensors")
def ground_sensors():
    return jsonify({"sensors": manager.sensor_list(), "alerts": manager.alert_list(),
                    "alarm_ppm": config.GROUND_ALARM_PPM})


@app.route("/api/ground-sensors/reload", methods=["POST"])
def ground_sensors_reload():
    ids = manager.reload_sensors()
    events.add(f"Ground sensor list reloaded: {', '.join(ids) or 'none'}", "info")
    return jsonify({"success": True, "sensors": ids})


@app.route("/api/alerts/<int:alert_id>/dismiss", methods=["POST"])
def dismiss_alert(alert_id):
    try:
        manager.dismiss(alert_id)
    except KeyError:
        abort(404)
    return jsonify({"success": True})


@app.route("/api/mission/prepare")
def mission_prepare():
    """Plan + pre-flight checks for the confirm dialog. ?type=gas_response&sensor=S1"""
    plan = manager.prepare(request.args.get("type"), request.args.get("sensor"))
    plan.pop("_items", None)
    return jsonify(plan)


@app.route("/api/mission/launch", methods=["POST"])
def mission_launch():
    """Operator confirmed. JSON {type, sensor_id, upload_only, alert_id}"""
    body = request.get_json(silent=True) or {}
    ok, msg = manager.launch(body.get("type"), body.get("sensor_id"),
                             bool(body.get("upload_only")), body.get("alert_id"))
    return jsonify({"success": ok, "message": msg}), (200 if ok else 400)


@app.route("/api/mission/rtl", methods=["POST"])
def mission_rtl():
    ok, msg = manager.rtl()
    return jsonify({"success": ok, "message": msg}), (200 if ok else 400)


# ---------------------------------------------------------------- downloads
@app.route("/api/mission/<mission_id>/download.zip")
def download_zip(mission_id):
    try:
        buf, name = store.export_zip(None if mission_id == "current" else mission_id)
    except FileNotFoundError:
        abort(404)
    return send_file(buf, mimetype="application/zip", as_attachment=True, download_name=name)


@app.route("/api/mission/<mission_id>/hazard_map.geojson")
def download_geojson(mission_id):
    try:
        data = store.data(None if mission_id == "current" else mission_id)
    except FileNotFoundError:
        abort(404)
    grid = hazard_map.build(data["nh3"], data["meta"].get("origin"))
    body = json.dumps(hazard_map.to_geojson(data, grid), indent=1)
    return Response(body, mimetype="application/geo+json", headers={
        "Content-Disposition": f"attachment; filename=hazard_map_{data['meta']['id']}.geojson"})


@app.route("/api/mission/<mission_id>/summary")
def mission_summary(mission_id):
    try:
        data = store.data(None if mission_id == "current" else mission_id)
    except FileNotFoundError:
        abort(404)
    return jsonify(store.summary(data))


# ---------------------------------------------------------------- startup
def start():
    if config.DEMO_MODE:
        from demo import DemoDrone
        DemoDrone(pixhawk).start()
    else:
        pixhawk.start()
    inspector.start()


if __name__ == "__main__":
    start()
    app.run(host=config.HOST, port=config.PORT, debug=False, use_reloader=False, threaded=True)
