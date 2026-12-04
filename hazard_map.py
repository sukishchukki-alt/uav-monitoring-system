"""
2D hazard zone map (FR9)
========================
The surveyed area is split into square cells (config.HAZARD_CELL_M metres).
Each cell gets the HIGHEST NH3 value measured inside it and is classed as:

    SAFE     (green)  max < NH3_ALARM_PPM
    CAUTION  (amber)  NH3_ALARM_PPM <= max < NH3_DANGER_PPM   -> hazardous
    DANGER   (red)    max >= NH3_DANGER_PPM                    -> hazardous

Cells without any measurement are NOT drawn, so unsurveyed ground is never
shown as safe. Corrosion detections and flagged locations are added as
point layers on the same map.
"""
import math

import config
from nh3_sensor import nh3_level

M_PER_DEG_LAT = 111320.0


def _m_per_deg_lon(lat0):
    return M_PER_DEG_LAT * math.cos(math.radians(lat0))


def grid_origin(lat, lon):
    """Fixed grid origin (rounded down to 0.001 deg) so cells never move."""
    return [math.floor(lat * 1000) / 1000.0, math.floor(lon * 1000) / 1000.0]


def build(points, origin, cell_m=None):
    cell_m = cell_m or config.HAZARD_CELL_M
    empty_summary = {"cells": 0, "safe": 0, "caution": 0, "danger": 0,
                     "surveyed_area_m2": 0, "hazardous_area_m2": 0,
                     "max_ppm": None, "max_location": None, "cell_m": cell_m}
    pts = [p for p in points if p.get("latitude") is not None and p.get("longitude") is not None
           and p.get("nh3") is not None]
    if not pts:
        return {"cells": [], "summary": empty_summary, "cell_m": cell_m}
    if not origin:
        origin = grid_origin(pts[0]["latitude"], pts[0]["longitude"])
    lat0, lon0 = origin
    mlon = _m_per_deg_lon(lat0)
    dlat = cell_m / M_PER_DEG_LAT
    dlon = cell_m / mlon

    cells = {}
    for p in pts:
        i = math.floor((p["latitude"] - lat0) * M_PER_DEG_LAT / cell_m)
        j = math.floor((p["longitude"] - lon0) * mlon / cell_m)
        c = cells.setdefault((i, j), {"max": -1.0, "sum": 0.0, "n": 0, "last": None})
        c["max"] = max(c["max"], p["nh3"])
        c["sum"] += p["nh3"]
        c["n"] += 1
        c["last"] = p.get("timestamp")

    out = []
    counts = {"safe": 0, "caution": 0, "danger": 0}
    best = None
    for (i, j), c in cells.items():
        level = nh3_level(c["max"])
        counts[level] = counts.get(level, 0) + 1
        s, w = lat0 + i * dlat, lon0 + j * dlon
        cell = {"bounds": [[s, w], [s + dlat, w + dlon]],
                "center": [s + dlat / 2, w + dlon / 2],
                "max_ppm": round(c["max"], 2), "mean_ppm": round(c["sum"] / c["n"], 2),
                "readings": c["n"], "level": level, "hazardous": level in ("caution", "danger"),
                "last_reading": c["last"]}
        out.append(cell)
        if best is None or cell["max_ppm"] > best["max_ppm"]:
            best = cell

    area = cell_m * cell_m
    summary = {"cells": len(out), "safe": counts["safe"], "caution": counts["caution"],
               "danger": counts["danger"], "surveyed_area_m2": round(len(out) * area),
               "hazardous_area_m2": round((counts["caution"] + counts["danger"]) * area),
               "max_ppm": best["max_ppm"], "max_location": best["center"], "cell_m": cell_m}
    return {"cells": out, "summary": summary, "cell_m": cell_m}


def to_geojson(mission_data, grid):
    """GeoJSON (opens in QGIS / Google Earth / geojson.io). Coordinates are [lon, lat]."""
    feats = []
    for c in grid["cells"]:
        (s, w), (n, e) = c["bounds"]
        feats.append({"type": "Feature",
                      "geometry": {"type": "Polygon",
                                   "coordinates": [[[w, s], [e, s], [e, n], [w, n], [w, s]]]},
                      "properties": {"layer": "hazard_zone", "level": c["level"],
                                     "hazardous": c["hazardous"], "max_ppm": c["max_ppm"],
                                     "mean_ppm": c["mean_ppm"], "readings": c["readings"]}})
    for f in mission_data.get("flags", []):
        feats.append({"type": "Feature",
                      "geometry": {"type": "Point", "coordinates": [f["longitude"], f["latitude"]]},
                      "properties": {"layer": "flagged_nh3", "max_ppm": f["max_ppm"],
                                     "level": f["level"], "readings": f["count"],
                                     "first_seen": f["first_seen"], "last_seen": f["last_seen"]}})
    for c in mission_data.get("corrosion", []):
        if c.get("latitude") is None:
            continue
        feats.append({"type": "Feature",
                      "geometry": {"type": "Point", "coordinates": [c["longitude"], c["latitude"]]},
                      "properties": {"layer": "corrosion", "class": c.get("class"),
                                     "confidence": c.get("confidence"), "time": c.get("timestamp"),
                                     "image": c.get("image")}})
    for ins in mission_data.get("inspections", []):
        if ins.get("latitude") is None:
            continue
        feats.append({"type": "Feature",
                      "geometry": {"type": "Point", "coordinates": [ins["longitude"], ins["latitude"]]},
                      "properties": {"layer": "inspection_point", "waypoint": ins.get("waypoint"),
                                     "nh3_ppm": ins.get("nh3_ppm"), "nh3_level": ins.get("nh3_level"),
                                     "corrosion": ins.get("corrosion"),
                                     "corrosion_class": ins.get("corrosion_class"),
                                     "time": ins.get("timestamp"), "image": ins.get("image")}})
    for pc in mission_data.get("pipe_checks", []):
        if pc.get("latitude") is None:
            continue
        feats.append({"type": "Feature",
                      "geometry": {"type": "Point", "coordinates": [pc["longitude"], pc["latitude"]]},
                      "properties": {"layer": "pipe_inspected", "result": pc.get("result"),
                                     "corrosion_class": pc.get("corrosion_class"),
                                     "time": pc.get("timestamp")}})
    meta = mission_data.get("meta", {})
    if meta.get("sensor_latitude") is not None:
        feats.append({"type": "Feature",
                      "geometry": {"type": "Point",
                                   "coordinates": [meta["sensor_longitude"], meta["sensor_latitude"]]},
                      "properties": {"layer": "ground_sensor", "sensor_id": meta.get("sensor_id"),
                                     "name": meta.get("sensor_name"), "alert_ppm": meta.get("alert_ppm")}})
    return {"type": "FeatureCollection",
            "properties": {"mission": mission_data.get("meta", {}).get("id"),
                           "mission_type": mission_data.get("meta", {}).get("mission_type"),
                           "alarm_ppm": config.NH3_ALARM_PPM, "danger_ppm": config.NH3_DANGER_PPM,
                           "cell_m": grid["cell_m"], "summary": grid["summary"]},
            "features": feats}
