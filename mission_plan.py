"""
Mission plans (gas leak response + corrosion inspection)
========================================================
* Reads / writes Mission Planner ".waypoints" files (QGC WPL 110 format), so every
  plan can be opened, checked and edited in Mission Planner -> Plan -> Load WP File.
* Generates the automatic gas-sampling grid around a ground sensor.
* Calculates route length and estimated flight time for the confirm dialog.
"""
import json
import math
import os

import config
from pixhawk import make_item

CMD_WAYPOINT, CMD_RTL, CMD_TAKEOFF = 16, 20, 22
FRAME_GLOBAL, FRAME_RELATIVE_ALT = 0, 3


def _offset(lat, lon, north_m, east_m):
    return (lat + north_m / 111320.0,
            lon + east_m / (111320.0 * math.cos(math.radians(lat))))


def _dist(a, b):
    dy = (b[0] - a[0]) * 111320.0
    dx = (b[1] - a[1]) * 111320.0 * math.cos(math.radians((a[0] + b[0]) / 2))
    return math.hypot(dx, dy)


def raw_item(seq, command, lat=0.0, lon=0.0, alt=0.0, p1=0.0, frame=FRAME_RELATIVE_ALT):
    return {"seq": seq, "current": 1 if seq == 0 else 0,
            "frame": FRAME_GLOBAL if seq == 0 else frame, "command": command,
            "p1": p1, "p2": 0.0, "p3": 0.0, "p4": 0.0,
            "lat": lat, "lon": lon, "alt": alt, "autocontinue": 1}


# ---------------------------------------------------------------- .waypoints files
def read_waypoints(path):
    items = []
    with open(path, encoding="utf-8") as f:
        header = f.readline().strip()
        if not header.startswith("QGC WPL"):
            raise ValueError(f"{os.path.basename(path)} is not a Mission Planner .waypoints file")
        for line in f:
            parts = line.strip().split()
            if len(parts) < 12:
                continue
            items.append({"seq": int(parts[0]), "current": int(parts[1]), "frame": int(parts[2]),
                          "command": int(parts[3]), "p1": float(parts[4]), "p2": float(parts[5]),
                          "p3": float(parts[6]), "p4": float(parts[7]), "lat": float(parts[8]),
                          "lon": float(parts[9]), "alt": float(parts[10]),
                          "autocontinue": int(float(parts[11]))})
    if not items:
        raise ValueError(f"{os.path.basename(path)} contains no waypoints")
    for i, it in enumerate(items):          # renumber 0..N-1 in file order
        it["seq"] = i
    return items


def write_waypoints(path, items):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write("QGC WPL 110\n")
        for it in items:
            f.write("\t".join(str(v) for v in [
                it["seq"], it["current"], it["frame"], it["command"],
                f"{it['p1']:.6f}", f"{it['p2']:.6f}", f"{it['p3']:.6f}", f"{it['p4']:.6f}",
                f"{it['lat']:.8f}", f"{it['lon']:.8f}", f"{it['alt']:.6f}", it["autocontinue"]]) + "\n")


def ensure_rtl(items):
    """Every plan must end with RETURN_TO_LAUNCH (FR1)."""
    if items[-1]["command"] != CMD_RTL:
        items.append(raw_item(len(items), CMD_RTL))
    return items


# ---------------------------------------------------------------- gas grid
def gas_grid(sensor, home):
    """GRID x GRID sampling points centred on the sensor, flown in a snake pattern."""
    n, s = config.GAS_GRID_POINTS, config.GAS_GRID_SPACING_M
    lat0, lon0 = sensor["latitude"], sensor["longitude"]
    half = (n - 1) / 2.0
    pts = []
    for r in range(n):
        cols = range(n) if r % 2 == 0 else reversed(range(n))
        for c in cols:
            pts.append(_offset(lat0, lon0, (r - half) * s, (c - half) * s))
    # start from the corner closest to home
    if home and _dist(home, pts[-1]) < _dist(home, pts[0]):
        pts.reverse()
    hlat, hlon = home if home else (lat0, lon0)
    items = [raw_item(0, CMD_WAYPOINT, hlat, hlon, 0.0),
             raw_item(1, CMD_TAKEOFF, 0, 0, config.TAKEOFF_ALT_M)]
    for lat, lon in pts:
        items.append(raw_item(len(items), CMD_WAYPOINT, lat, lon, config.GAS_ALT_M, p1=config.GAS_HOLD_S))
    items.append(raw_item(len(items), CMD_RTL))
    return items


# ---------------------------------------------------------------- registry
def load_sensors():
    try:
        with open(config.GROUND_SENSORS_FILE, encoding="utf-8") as f:
            return json.load(f).get("sensors", [])
    except (OSError, json.JSONDecodeError) as e:
        print("[SENSORS] could not read ground_sensors.json:", e)
        return []


def gas_plan(sensor, home):
    """Plan for one ground sensor: its own .waypoints file, or the automatic grid."""
    fname = (sensor.get("mission_file") or "").strip()
    if fname:
        path = fname if os.path.isabs(fname) else os.path.join(config.BASE_DIR, fname)
        items = ensure_rtl(read_waypoints(path))
        source = os.path.relpath(path, config.BASE_DIR)
    else:
        items = gas_grid(sensor, home)
        source = (f"automatic {config.GAS_GRID_POINTS}x{config.GAS_GRID_POINTS} grid, "
                  f"{config.GAS_GRID_SPACING_M:g} m spacing")
        # save it so it can be opened / checked in Mission Planner
        write_waypoints(os.path.join(config.MISSION_PLANS_DIR, f"gas_{sensor['id']}_auto.waypoints"), items)
    return items, source


def corrosion_plan():
    path = config.CORROSION_ROUTE_FILE
    if not os.path.exists(path):
        demo = os.path.join(config.MISSION_PLANS_DIR, "demo_corrosion_route.waypoints")
        if config.DEMO_MODE and os.path.exists(demo):
            path = demo
        else:
            raise FileNotFoundError(
                "No corrosion route. Plan it in Mission Planner and save it as "
                "mission_plans/corrosion_route.waypoints")
    return ensure_rtl(read_waypoints(path)), os.path.relpath(path, config.BASE_DIR)


# ---------------------------------------------------------------- summary
def display_items(items):
    return [make_item(it["seq"], it["command"], it["lat"], it["lon"], it["alt"], it["p1"]) for it in items]


def summarize(items, home=None, speed_ms=5.0):
    disp = display_items(items)
    pts = [(d["lat"], d["lon"]) for d in disp if d["lat"] is not None and d["seq"] > 0]
    start = home or ((disp[0]["lat"], disp[0]["lon"]) if disp and disp[0]["lat"] is not None else None)
    route = ([start] if start else []) + pts + ([start] if start else [])
    dist = sum(_dist(a, b) for a, b in zip(route, route[1:]))
    holds = sum((d["hold_s"] or 0) for d in disp if d["seq"] > 0)
    far = max((_dist(start, p) for p in pts), default=0) if start else None
    return {"items": len(items) - 1, "waypoints": len(pts),
            "inspection_points": sum(1 for d in disp if d["inspection"]),
            "distance_m": round(dist), "farthest_m": round(far) if far is not None else None,
            "est_time_s": round(dist / speed_ms + holds + 40),
            "max_alt_m": max((d["alt"] for d in disp if d["seq"] > 0), default=0)}
