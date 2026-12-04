"""
Mission data storage (FR6, FR7, FR8)
====================================
Every mission has its own folder:  static/missions/<mission id>/

    mission.json        start time, reason, grid origin
    nh3_log.csv         every NH3 reading with GPS + time
    inspections.csv     one row per inspection point (NH3 + photo + corrosion)
    inspections.jsonl   same, full detail
    corrosion.jsonl     every corrosion detection with GPS + time + image
    flags.json          flagged locations (NH3 >= alarm threshold)
    pipe_log.csv        corrosion missions: every pipe photo checked (GPS, time, result)
    images/             geotagged photos (corrosion found / manual inspections)
"""
import csv
import io
import json
import os
import threading
import time
import zipfile
from datetime import datetime

import config
import events
import hazard_map
from nh3_sensor import is_alarm, nh3_level
from pixhawk import distance_m

NH3_FIELDS = ["timestamp", "latitude", "longitude", "altitude_rel_m", "nh3_ppm", "level",
              "alarm", "kind", "source", "gps_fix", "satellites", "adc_volts", "rs_ohms", "ratio",
              "inspection_id"]
PIPE_FIELDS = ["timestamp", "latitude", "longitude", "altitude_rel_m", "result", "pipes",
               "corrosion_class", "corrosion_confidence", "image"]
INSPECTION_FIELDS = ["id", "timestamp", "trigger", "waypoint", "latitude", "longitude",
                     "altitude_rel_m", "gps_fix", "satellites", "nh3_ppm", "nh3_min", "nh3_max",
                     "nh3_level", "nh3_alarm", "nh3_source", "corrosion", "corrosion_class",
                     "corrosion_confidence", "detections", "image", "image_raw", "note"]


def now_iso():
    return datetime.now().isoformat(timespec="seconds")


def _append_csv(path, fields, row):
    new = not os.path.exists(path)
    with open(path, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        if new:
            w.writeheader()
        w.writerow(row)


def _append_jsonl(path, obj):
    with open(path, "a", encoding="utf-8") as f:
        f.write(json.dumps(obj) + "\n")


def _read_jsonl(path):
    out = []
    if os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if line:
                    try:
                        out.append(json.loads(line))
                    except json.JSONDecodeError:
                        pass
    return out


def _num(v):
    try:
        return float(v) if v not in (None, "", "None") else None
    except ValueError:
        return None


class MissionStore:
    def __init__(self, base_dir=None):
        self.base = base_dir or config.MISSIONS_DIR
        os.makedirs(self.base, exist_ok=True)
        self.lock = threading.RLock()
        self.version = 0
        self.meta = None
        self.nh3, self.inspections, self.corrosion, self.flags = [], [], [], []
        self.pipe_checks = []

    # ------------------------------------------------------------- missions
    def path(self, mission_id=None, *parts):
        return os.path.join(self.base, mission_id or self.meta["id"], *parts)

    def image_dir(self):
        return self.path(None, "images")

    def image_url(self, filename, mission_id=None):
        return f"/static/missions/{mission_id or self.meta['id']}/images/{filename}"

    TYPE_NAMES = {"gas_response": "Gas leak response", "corrosion_survey": "Corrosion inspection",
                  "manual": "Manual flight"}

    def start_new(self, reason="manual", mission_type="manual", extra=None):
        with self.lock:
            mid = datetime.now().strftime("%Y%m%d_%H%M%S")
            if self.meta and self.meta["id"] == mid:
                mid += "b"
            os.makedirs(os.path.join(self.base, mid, "images"), exist_ok=True)
            title = self.TYPE_NAMES.get(mission_type, "Mission")
            if extra and extra.get("sensor_id"):
                title += f" - {extra['sensor_id']}"
            self.meta = {"id": mid, "name": f"{title} - " + datetime.now().strftime("%d %b %Y %H:%M"),
                         "started": now_iso(), "reason": reason, "mission_type": mission_type,
                         "flights": 0, "origin": None}
            if extra:
                self.meta.update(extra)
            self._save_meta()
            self.nh3, self.inspections, self.corrosion, self.flags = [], [], [], []
            self.pipe_checks = []
            self.version += 1
        events.add(f"New mission: {self.meta['name']} ({mid})", "success")
        return mid

    def mission_type(self):
        return (self.meta or {}).get("mission_type", "manual")

    def update_meta(self, **kw):
        with self.lock:
            self.meta.update(kw)
            self._save_meta()
            self.version += 1

    def resume_or_new(self):
        """After a restart, continue the latest mission if it is recent."""
        missions = self.list_missions()
        if missions:
            latest = missions[0]
            age_min = (time.time() - latest["modified"]) / 60
            if age_min <= config.RESUME_MISSION_MINUTES:
                with self.lock:
                    data = self.load(latest["id"])
                    self.meta = data["meta"]
                    self.nh3, self.inspections = data["nh3"], data["inspections"]
                    self.corrosion, self.flags = data["corrosion"], data["flags"]
                    self.pipe_checks = data["pipe_checks"]
                    self.version += 1
                events.add(f"Resumed mission {latest['id']}", "info")
                return latest["id"]
        return self.start_new("startup")

    def _save_meta(self):
        with open(self.path(None, "mission.json"), "w", encoding="utf-8") as f:
            json.dump(self.meta, f, indent=2)

    def is_empty(self):
        with self.lock:
            return not (self.nh3 or self.inspections or self.corrosion or self.pipe_checks)

    # ------------------------------------------------------------- records
    def _ensure_origin(self, lat, lon):
        if self.meta.get("origin") is None and lat is not None and lon is not None:
            self.meta["origin"] = hazard_map.grid_origin(lat, lon)
            self._save_meta()

    def add_nh3(self, p):
        """p: timestamp, latitude, longitude, altitude_rel_m, nh3, level, kind, source, ..."""
        with self.lock:
            p["alarm"] = is_alarm(p.get("nh3"))
            self.nh3.append(p)
            self._ensure_origin(p.get("latitude"), p.get("longitude"))
            row = dict(p, nh3_ppm=p.get("nh3"))
            _append_csv(self.path(None, "nh3_log.csv"), NH3_FIELDS, row)
            if p["alarm"] and p.get("latitude") is not None:
                self._update_flags(p)
            self.version += 1

    def _update_flags(self, p):
        """FR8: merge alarm readings that are close together into one flagged location."""
        near = None
        for f in self.flags:
            d = distance_m(f["latitude"], f["longitude"], p["latitude"], p["longitude"])
            if d is not None and d <= config.FLAG_MERGE_RADIUS_M:
                near = f
                break
        if near is None:
            near = {"id": len(self.flags) + 1, "latitude": p["latitude"], "longitude": p["longitude"],
                    "max_ppm": p["nh3"], "level": nh3_level(p["nh3"]), "count": 1,
                    "first_seen": p["timestamp"], "last_seen": p["timestamp"],
                    "from_inspection": p.get("kind") == "inspection"}
            self.flags.append(near)
            events.add(f"NH3 ALARM - location flagged #{near['id']}: {p['nh3']:.1f} ppm "
                       f"at {p['latitude']:.6f}, {p['longitude']:.6f}", "danger")
        else:
            near["count"] += 1
            near["last_seen"] = p["timestamp"]
            near["from_inspection"] = near["from_inspection"] or p.get("kind") == "inspection"
            if p["nh3"] > near["max_ppm"]:
                near.update(max_ppm=p["nh3"], level=nh3_level(p["nh3"]),
                            latitude=p["latitude"], longitude=p["longitude"])
        with open(self.path(None, "flags.json"), "w", encoding="utf-8") as fh:
            json.dump(self.flags, fh, indent=2)

    def add_inspection(self, rec):
        with self.lock:
            self.inspections.append(rec)
            self._ensure_origin(rec.get("latitude"), rec.get("longitude"))
            _append_jsonl(self.path(None, "inspections.jsonl"), rec)
            _append_csv(self.path(None, "inspections.csv"), INSPECTION_FIELDS,
                        dict(rec, detections=len(rec.get("detections") or [])))
            self.version += 1

    def add_pipe_check(self, rec):
        """Corrosion mission: one row per photo that showed a pipe (coverage map)."""
        with self.lock:
            self.pipe_checks.append(rec)
            self._ensure_origin(rec.get("latitude"), rec.get("longitude"))
            _append_csv(self.path(None, "pipe_log.csv"), PIPE_FIELDS, rec)
            self.version += 1

    def add_corrosion(self, ev):
        with self.lock:
            self.corrosion.append(ev)
            _append_jsonl(self.path(None, "corrosion.jsonl"), ev)
            self.version += 1

    # ------------------------------------------------------------- reading
    def data(self, mission_id=None):
        """Current mission (from memory) or an older mission (from disk)."""
        with self.lock:
            if mission_id in (None, "", "current") or (self.meta and mission_id == self.meta["id"]):
                return {"meta": dict(self.meta), "nh3": list(self.nh3),
                        "inspections": list(self.inspections), "corrosion": list(self.corrosion),
                        "flags": [dict(f) for f in self.flags], "pipe_checks": list(self.pipe_checks),
                        "version": self.version, "current": True}
        d = self.load(mission_id)
        d["version"] = f"{mission_id}"
        d["current"] = False
        return d

    def load(self, mission_id):
        if not mission_id or "/" in mission_id or "\\" in mission_id or ".." in mission_id:
            raise FileNotFoundError(mission_id)
        folder = os.path.join(self.base, mission_id)
        if not os.path.isdir(folder):
            raise FileNotFoundError(mission_id)
        meta = {"id": mission_id, "name": mission_id, "origin": None}
        if os.path.exists(os.path.join(folder, "mission.json")):
            with open(os.path.join(folder, "mission.json"), encoding="utf-8") as f:
                meta = json.load(f)
        nh3 = []
        csv_path = os.path.join(folder, "nh3_log.csv")
        if os.path.exists(csv_path):
            with open(csv_path, newline="", encoding="utf-8") as f:
                for r in csv.DictReader(f):
                    nh3.append({"timestamp": r["timestamp"], "latitude": _num(r["latitude"]),
                                "longitude": _num(r["longitude"]),
                                "altitude_rel_m": _num(r["altitude_rel_m"]), "nh3": _num(r["nh3_ppm"]),
                                "level": r["level"], "alarm": r["alarm"] == "True", "kind": r["kind"],
                                "source": r["source"]})
        flags = []
        if os.path.exists(os.path.join(folder, "flags.json")):
            with open(os.path.join(folder, "flags.json"), encoding="utf-8") as f:
                flags = json.load(f)
        pipes = []
        pipe_path = os.path.join(folder, "pipe_log.csv")
        if os.path.exists(pipe_path):
            with open(pipe_path, newline="", encoding="utf-8") as f:
                for r in csv.DictReader(f):
                    pipes.append({"timestamp": r["timestamp"], "latitude": _num(r["latitude"]),
                                  "longitude": _num(r["longitude"]), "result": r["result"],
                                  "corrosion_class": r.get("corrosion_class") or None})
        return {"meta": meta, "nh3": nh3, "pipe_checks": pipes,
                "inspections": _read_jsonl(os.path.join(folder, "inspections.jsonl")),
                "corrosion": _read_jsonl(os.path.join(folder, "corrosion.jsonl")),
                "flags": flags}

    def list_missions(self):
        out = []
        for name in os.listdir(self.base):
            folder = os.path.join(self.base, name)
            if not os.path.isdir(folder):
                continue
            meta_path = os.path.join(folder, "mission.json")
            meta = {}
            if os.path.exists(meta_path):
                try:
                    with open(meta_path, encoding="utf-8") as f:
                        meta = json.load(f)
                except (OSError, json.JSONDecodeError):
                    pass
            has_data = any(os.path.exists(os.path.join(folder, f))
                           for f in ("nh3_log.csv", "inspections.jsonl", "corrosion.jsonl", "pipe_log.csv"))
            is_current = bool(self.meta and self.meta["id"] == name)
            if not has_data and not is_current:
                continue                      # hide empty missions from the list
            files = [os.path.join(folder, x) for x in os.listdir(folder)]
            modified = max([os.path.getmtime(x) for x in files] + [os.path.getmtime(folder)])
            out.append({"id": name, "name": meta.get("name", name), "started": meta.get("started"),
                        "mission_type": meta.get("mission_type", "manual"),
                        "reason": meta.get("reason"), "modified": modified,
                        "current": is_current})
        out.sort(key=lambda m: m["id"], reverse=True)
        return out

    # ------------------------------------------------------------- export
    def hazard(self, mission_id=None, data=None):
        data = data or self.data(mission_id)
        return hazard_map.build(data["nh3"], data["meta"].get("origin"))

    def export_zip(self, mission_id=None):
        data = self.data(mission_id)
        mid = data["meta"]["id"]
        folder = os.path.join(self.base, mid)
        grid = hazard_map.build(data["nh3"], data["meta"].get("origin"))
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
            for root, _dirs, files in os.walk(folder):
                for fn in files:
                    full = os.path.join(root, fn)
                    z.write(full, os.path.join(mid, os.path.relpath(full, folder)))
            z.writestr(f"{mid}/hazard_map.geojson",
                       json.dumps(hazard_map.to_geojson(data, grid), indent=1))
            z.writestr(f"{mid}/summary.json", json.dumps(self.summary(data, grid), indent=2))
        buf.seek(0)
        return buf, f"uav_mission_{mid}.zip"

    @staticmethod
    def summary(data, grid=None):
        grid = grid or hazard_map.build(data["nh3"], data["meta"].get("origin"))
        ins = data["inspections"]
        pipes = data.get("pipe_checks", [])
        return {"mission": data["meta"].get("id"), "name": data["meta"].get("name"),
                "mission_type": data["meta"].get("mission_type", "manual"),
                "ground_sensor": data["meta"].get("sensor_id"),
                "started": data["meta"].get("started"),
                "pipe_photos_checked": len(pipes),
                "pipe_photos_with_corrosion": sum(1 for p in pipes if p.get("result") == "corrosion"),
                "nh3_readings": len(data["nh3"]), "inspection_points": len(ins),
                "inspections_with_corrosion": sum(1 for i in ins if i.get("corrosion")),
                "corrosion_detections": len(data["corrosion"]),
                "flagged_locations": len(data["flags"]),
                "alarm_threshold_ppm": config.NH3_ALARM_PPM,
                "danger_threshold_ppm": config.NH3_DANGER_PPM,
                "hazard_map": grid["summary"]}
