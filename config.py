"""
UAV Ammonia Leak & Pipeline Inspection System — SETTINGS
=========================================================
All values you may need to change are in this one file.
Any value can also be overridden with an environment variable of the same name,
e.g.   PIXHAWK_PORT=/dev/ttyAMA0 python3 app.py
       DEMO_MODE=1 python3 app.py        (run without drone / sensor / camera)
"""
import os

BASE_DIR = os.path.dirname(os.path.abspath(__file__))


def _env(name, default):
    """Read an override from the environment, converting to the default's type."""
    raw = os.environ.get(name)
    if raw is None:
        return default
    if isinstance(default, bool):
        return raw.strip().lower() in ("1", "true", "yes", "on")
    if isinstance(default, int):
        return int(raw)
    if isinstance(default, float):
        return float(raw)
    return raw


# ---------------------------------------------------------------------------
# DEMO MODE
# Simulates the Pixhawk, an autonomous waypoint mission, the NH3 sensor and the
# camera so the whole dashboard can be tested on a laptop. Never use in flight.
# ---------------------------------------------------------------------------
DEMO_MODE = _env("DEMO_MODE", False)

# ---------------------------------------------------------------------------
# PIXHAWK / MAVLINK  (FR1, FR2)
# USB cable          -> /dev/ttyACM0 (baud ignored)
# TELEM2 to Pi UART  -> /dev/ttyAMA0, baud = SERIAL2_BAUD on Pixhawk (57600 / 921600)
# ---------------------------------------------------------------------------
PIXHAWK_PORT = _env("PIXHAWK_PORT", "/dev/ttyACM0")
PIXHAWK_BAUD = _env("PIXHAWK_BAUD", 115200)
PIXHAWK_STREAM_RATE_HZ = 4
PIXHAWK_STALE_SECONDS = 5
# MAVLink IDs used by the Raspberry Pi. 254/191 = companion computer, so it never
# clashes with Mission Planner (255). The Pi sends ONLY: mission upload, AUTO/RTL
# mode and arm commands - and only after the operator confirms on the dashboard.
# It never sends RC overrides, so the pilot's mode switch always wins (FR2).
MAVLINK_SOURCE_SYSTEM = 254
MAVLINK_SOURCE_COMPONENT = 191

# ---------------------------------------------------------------------------
# MISSION TYPES
#   GAS LEAK RESPONSE   - triggered by a ground sensor alarm, operator confirms,
#                         drone flies the pattern around that sensor, NH3 only.
#   CORROSION INSPECTION - weekly / monthly, operator starts it, fixed route over
#                         the whole plant, camera + YOLO only.
# ---------------------------------------------------------------------------
GROUND_SENSORS_FILE = os.path.join(BASE_DIR, "ground_sensors.json")
MISSION_PLANS_DIR = os.path.join(BASE_DIR, "mission_plans")
CORROSION_ROUTE_FILE = os.path.join(MISSION_PLANS_DIR, "corrosion_route.waypoints")

# Ground sensor alarm level (ppm). A report >= this raises a leak alert.
GROUND_ALARM_PPM = _env("GROUND_ALARM_PPM", 25.0)
GROUND_SENSOR_TIMEOUT_S = 60       # no report for this long -> sensor shown OFFLINE

# Automatic gas-response pattern (used when a sensor has no .waypoints file):
# a GRID x GRID square of waypoints centred on the sensor.
GAS_GRID_POINTS = 3                # 3 x 3 = 9 sampling points
GAS_GRID_SPACING_M = 8.0           # distance between sampling points
GAS_ALT_M = 6.0                    # flight height for gas sampling (low = closer to the gas)
GAS_HOLD_S = 6.0                   # hover time at each point (NH3 averaging needs ~3 s)
TAKEOFF_ALT_M = 10.0

# Pre-launch checks (operator can only launch when these pass)
LAUNCH_MIN_SATELLITES = 8
LAUNCH_MIN_GPS_FIX = 3
LAUNCH_MIN_BATTERY_PERCENT = 50
LAUNCH_MAX_DISTANCE_M = 500        # refuse a plan whose waypoints are farther than this from home
# Pixhawk must have AUTO_OPTIONS = 3 (allow arming + take-off in AUTO) for
# "Upload & Launch". "Upload only" works without it (pilot arms and switches to AUTO).

# ---------------------------------------------------------------------------
# INSPECTION POINTS  (FR3, FR6)
# GAS mission: at every waypoint the drone hovers and an averaged NH3 reading is
# taken and tagged with GPS + time. (Corrosion missions use the continuous camera.)
# ---------------------------------------------------------------------------
INSPECT_AT_WAYPOINTS = True
# None  = every NAV_WAYPOINT in the mission is an inspection point
# [2,4] = only these mission item numbers (as numbered in Mission Planner)
INSPECTION_WAYPOINTS = None
NH3_INSPECTION_SAMPLES = 10        # readings averaged at each inspection point
NH3_INSPECTION_SAMPLE_GAP = 0.3    # seconds between those readings (~3 s total)

# ---------------------------------------------------------------------------
# NH3 SENSOR: MQ-137 -> 10k/10k divider -> ADS1115 A0  (FR3)
# ---------------------------------------------------------------------------
# "auto"      = use the ADS1115 if found, otherwise simulated values
# "sensor"    = ADS1115 only (show an error if not found)
# "simulated" = simulated values only
NH3_SOURCE = _env("NH3_SOURCE", "auto")

ADS1115_I2C_BUS = 1
ADS1115_ADDRESS = 0x48
ADS1115_CHANNEL = 0                # A0
ADS1115_GAIN_VOLTS = 4.096         # PGA full-scale range

NH3_DIVIDER_RATIO = 2.0            # 10k/10k divider: module AO = 2 x ADC voltage
MQ137_SUPPLY_VOLTS = 5.0           # Vc of the MQ-137 module
MQ137_RL_OHMS = 47000.0            # load resistor on the module (check yours; ratio Rs/R0 does not depend on it as long as R0 was measured with the same module)

# >>> PUT YOUR CALIBRATION VALUES HERE <<<
# R0 = sensor resistance in clean air (run tools/calibrate_nh3.py to measure it)
MQ137_R0_OHMS = _env("MQ137_R0_OHMS", 30000.0)
# Calibration curve:  ppm = NH3_CAL_A * (Rs/R0) ** NH3_CAL_B
# Defaults approximate the MQ-137 datasheet curve. Replace with your own fit.
NH3_CAL_A = _env("NH3_CAL_A", 102.2)
NH3_CAL_B = _env("NH3_CAL_B", -2.473)
NH3_MAX_PPM = 500.0                # MQ-137 measuring range upper limit
NH3_CLEAN_AIR_RATIO = 3.6          # Rs/R0 in clean air (datasheet), used by calibrate tool

NH3_SAMPLE_INTERVAL = 2.0          # continuous survey reading interval (s)
NH3_WARMUP_SECONDS = _env("NH3_WARMUP_SECONDS", 180)   # heater warm-up after power-on

# ---------------------------------------------------------------------------
# NH3 ALARM THRESHOLDS  (FR8, FR9)
# Defaults follow common occupational exposure limits for ammonia:
#   25 ppm = NIOSH recommended 8-hour limit   -> ALARM: location is FLAGGED
#   50 ppm = OSHA permissible exposure limit  -> DANGER (red zone)
# ---------------------------------------------------------------------------
NH3_ALARM_PPM = _env("NH3_ALARM_PPM", 25.0)
NH3_DANGER_PPM = _env("NH3_DANGER_PPM", 50.0)
FLAG_MERGE_RADIUS_M = 10.0         # alarm readings closer than this = same flagged location

# ---------------------------------------------------------------------------
# 2D HAZARD ZONE MAP  (FR9)
# The surveyed area is divided into square cells. Each cell takes the HIGHEST
# NH3 reading measured inside it. Cells with no readings are not drawn
# (unsurveyed areas are never shown as safe).
# ---------------------------------------------------------------------------
HAZARD_CELL_M = 5.0

# ---------------------------------------------------------------------------
# CAMERA + YOLOv8  (corrosion inspection mission)
# Every CAMERA_INTERVAL s while flying a corrosion mission:
#   photo -> is there a PIPE?  no  -> delete photo
#                              yes -> corrosion on the pipe?  no  -> delete photo, log "pipe OK"
#                                                             yes -> SAVE photo + GPS + time
# ---------------------------------------------------------------------------
MODEL_PATH = os.path.join(BASE_DIR, "corrosion_detection", "training_results",
                          "corrosion_yolov8n", "weights", "best.pt")
CORROSION_CONFIDENCE = 0.30
CAMERA_WIDTH = 2304
CAMERA_HEIGHT = 1296
CAMERA_QUALITY = 85
CAMERA_INTERVAL = 3                # seconds between photos during a corrosion mission
CAMERA_ONLY_WHEN_ARMED = True      # do not take photos while the drone is on the ground
CAMERA_MIN_ALT_M = 3.0             # no photos during take-off / landing (below this height)

# Pipe check
PIPE_CHECK = True                  # False = run corrosion detection on every photo
PIPE_CLASS_NAME = "pipe"
PIPE_CONFIDENCE = 0.40
# Option A: one model with classes corrosion/.../pipe  -> leave PIPE_MODEL_PATH = None
# Option B: a separate pipe-only model                 -> put its best.pt path here
PIPE_MODEL_PATH = None
# A corrosion box only counts if at least this fraction of it lies on a pipe box
CORROSION_ON_PIPE_MIN_OVERLAP = 0.30

# Log NH3 readings during corrosion missions too (early warning, not mapped as a gas mission)
NH3_DURING_CORROSION = True

# ---------------------------------------------------------------------------
# BATTERY  (11.1 V 2200 mAh 3S LiPo, voltage-only power module)
# ---------------------------------------------------------------------------
BATTERY_CELLS = 3
BATTERY_CAPACITY_MAH = 2200
BATTERY_LOW_PERCENT = 30
BATTERY_CRITICAL_PERCENT = 15
BATTERY_SMOOTHING = 0.1
# Real 12.30 V measured with a voltage checker while Pixhawk showed 11.42 V.
# Set to 1.0 after calibrating BATT_VOLT_MULT in Mission Planner.
BATTERY_VOLTAGE_CORRECTION = 12.30 / 11.42

# ---------------------------------------------------------------------------
# DATA STORAGE  (FR6)
# Every mission gets its own folder: static/missions/<mission id>/
#   mission.json, nh3_log.csv, inspections.csv/.jsonl, corrosion.jsonl,
#   pipe_log.csv, flags.json and images/ (geotagged corrosion photos)
# ---------------------------------------------------------------------------
MISSIONS_DIR = os.path.join(BASE_DIR, "static", "missions")
NEW_MISSION_ON_ARM = True          # manual flights: new mission folder when armed after a finished flight
RESUME_MISSION_MINUTES = 30        # after a restart, continue the last mission if it is this recent

# ---------------------------------------------------------------------------
# WEB SERVER
# ---------------------------------------------------------------------------
HOST = "0.0.0.0"
PORT = _env("PORT", 5000)
