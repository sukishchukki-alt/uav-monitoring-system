# UAV Ammonia Leak Response & Pipeline Corrosion Inspection System

Pixhawk 2.4.8 (flight control) + Raspberry Pi 5 (companion computer) + MQ-137/ADS1115 (NH₃) +
Camera Module 3 + YOLOv8 (pipe + corrosion) + ESP32 ground sensors + Flask web dashboard.

## 1. How the system works: two separate missions

```
 ┌───────────────── MISSION A: GAS LEAK RESPONSE (on alarm) ─────────────────┐
 │ ESP32 + MQ-137 ground sensor ──► reading ≥ 25 ppm ──► LEAK ALERT on dashboard│
 │   ──► operator clicks "Launch gas response mission" ──► pre-flight checks     │
 │   ──► operator CONFIRMS ──► Pi uploads that sensor's waypoint plan to Pixhawk │
 │   ──► AUTO + arm ──► take-off ──► hover at each sampling point, NH₃ averaged  │
 │   ──► 2D gas hazard map + flagged locations ──► return to launch ──► land     │
 └───────────────────────────────────────────────────────────────────────────────┘
 ┌────────────── MISSION B: CORROSION INSPECTION (weekly / monthly) ─────────────┐
 │ operator clicks "Start corrosion inspection" ──► checks ──► CONFIRM           │
 │   ──► plant route uploaded ──► AUTO + arm ──► photo every 3 s:                │
 │        no pipe ──► delete │ pipe OK ──► delete + log GPS │ corrosion ──► SAVE  │
 │   ──► corrosion map (inspected pipe sections + corrosion sites) ──► RTL      │
 └───────────────────────────────────────────────────────────────────────────────┘
 At any moment the pilot can take over with the RC mode switch (LOITER).
```

---

## 2. Project files

```
uav/
├── app.py                 Flask server + REST API
├── config.py              ALL settings  ← edit this
├── ground_sensors.json    ground sensor IDs + GPS positions  ← edit this
├── mission_plans/         Mission Planner .waypoints files
│   ├── corrosion_route.waypoints     ← you create this in Mission Planner (Mission B)
│   └── gas_S1_auto.waypoints ...     auto-generated sampling grids (open/check in Mission Planner)
├── missions.py            ground sensor alerts, plans, pre-flight checks, operator launch
├── mission_plan.py        read/write .waypoints, automatic gas sampling grid
├── pixhawk.py             MAVLink: telemetry, mission upload, AUTO/arm/RTL, waypoint events
├── nh3_sensor.py          MQ-137 → ADS1115 → Rs/R0 → calibration curve
├── camera.py              Camera Module 3 + YOLOv8 pipe check + corrosion + geotagged photos
├── inspection.py          gas sampling at waypoints, corrosion camera loop, manual inspection
├── mission_store.py       mission folders, CSV/JSON logs, flags, pipe log
├── hazard_map.py          2D hazard zone grid + GeoJSON export
├── battery.py, events.py  battery % from voltage, event log
├── demo.py                DEMO MODE: simulated drone / sensor / camera
├── tools/
│   ├── ground_sensor_sim.py   laptop simulator for the ESP32 ground sensors
│   ├── calibrate_nh3.py       MQ-137 R0 + calibration curve
│   ├── train_pipe_model.py    train the pipe detector (Colab)
│   └── test_models.py         test pipe + corrosion detection on a folder of photos
├── esp32_ground_sensor/   Arduino sketch for the real ESP32 + MQ-137 nodes
├── PIPE_TRAINING_GUIDE.md step-by-step: label pipes, train, install, test
├── templates/, static/    dashboard (HTML / CSS / JS; Leaflet + Chart.js stored locally)
└── corrosion_detection/   ← KEEP YOUR EXISTING FOLDER (corrosion best.pt; pipe_model/ goes here too)
```

---

## 3. Install & run (Raspberry Pi 5)

```bash
sudo raspi-config        # Interface Options → I2C → Enable   (ADS1115)
pip install flask pymavlink smbus2 ultralytics pillow --break-system-packages
python3 app.py           # open http://<pi-ip>:5000 on a laptop or phone (same Wi-Fi)
```

### Test everything at home, no drone needed
Terminal 1 (laptop or Pi):
```bash
DEMO_MODE=1 python3 app.py            # Windows:  set DEMO_MODE=1 && python app.py
```
Terminal 2 (laptop): the **ground sensors**
```bash
python tools/ground_sensor_sim.py --server http://localhost:5000
leak S2          ← type this: S2 rises above 25 ppm → LEAK ALERT appears on the dashboard
```
Then on the dashboard: **Launch gas response mission → Confirm & Launch**, and watch the simulated drone
map the leak. Afterwards try **🔧 Start corrosion inspection**. Demo mode shows a yellow banner and uses
simulated values; **never use it on the real drone.**

With the real drone, run the simulator on your laptop with `--server http://<pi-ip>:5000`.
It sends exactly what the ESP32 nodes will send.

---

## 4. Functional requirements and how they are met

| FR | Requirement | How it is achieved | Where to see it |
|----|-------------|--------------------|-----------------|
| FR1 | Ground sensors shall report NH₃ periodically; a reading ≥ the alarm level shall raise a leak alert | ESP32 nodes (laptop simulator for testing) `POST /api/ground-sensor/report` every 5 s. ≥ `GROUND_ALARM_PPM` → one alert per leak episode | Ground Sensor Network panel, red alert banner, event log |
| FR2 | The drone shall launch only after the operator confirms on the dashboard | Confirm dialog with plan summary and **pre-flight checks** (link, disarmed, GPS, battery, RC, sensor or camera, mission within 500 m). "Confirm & Launch" or "Upload only (pilot launches)" | Launch dialog |
| FR3 | The system shall select the pre-defined waypoint plan for the alarming sensor and upload it to the Pixhawk | Each sensor has its own `.waypoints` file or an automatic 3×3 sampling grid around it. Uploaded with the MAVLink mission protocol | Planned route on map, `mission_plans/` |
| FR4 | The drone shall take off, follow the waypoints and return to launch autonomously | Pixhawk AUTO mode; every plan ends with RETURN_TO_LAUNCH; "RTL now" button | Mission Control (AUTONOMOUS, item x/N) |
| FR5 | The pilot shall be able to take manual control at any time | RC mode switch → LOITER. The Pi never sends RC overrides | Mission Control turns amber "PILOT (RC)" |
| FR6 | At each sampling point the system shall read NH₃ and convert it with the calibration curve | 10 readings over ~3 s averaged; ppm = A·(Rs/R0)^B | Sampling table, hazard map |
| FR7 | The system shall flag locations where NH₃ ≥ alarm threshold | ≥ 25 ppm → flagged location (merged within 10 m) | ❗ markers, Flagged Locations table |
| FR8 | The system shall generate a 2D hazard zone map | 5 m cells, safe / caution / danger by the highest reading; unsurveyed ground left blank | 2D Hazard Zone Map, GeoJSON export |
| FR9 | The operator shall be able to start a periodic corrosion inspection over a pre-defined plant route | "Start corrosion inspection" → checks → confirm → `corrosion_route.waypoints` uploaded and flown | Mission Control |
| FR10 | The camera shall detect pipes, run corrosion detection only on pipes, save photos with corrosion and delete the rest | Two-stage YOLOv8: pipe → corrosion must overlap a pipe (≥ 30 %). Clean pipe photos are deleted but logged with GPS (coverage). No photos during take-off, RTL or landing | Camera section stats, green pipe dots and ⚠ markers on map |
| FR11 | Every reading and saved image shall carry GPS position and timestamp | CSV/JSON records; photos have a printed GPS/time banner **and** EXIF GPS tags | Photo banner, `nh3_log.csv`, `pipe_log.csv` |
| FR12 | The dashboard shall display alerts, readings, detections, flags and the map; data shall be saved per mission and exportable | Live dashboard (1 s updates); one folder per mission; ZIP / GeoJSON download; past missions viewable | Whole dashboard |

---

## 5. Pixhawk setup in Mission Planner

### 5.1 Connect Pixhawk ↔ Pi
* **USB cable**: `/dev/ttyACM0` (default in `config.py`).
* **TELEM2 → Pi UART (GPIO14/15)**: Pixhawk `SERIAL2_PROTOCOL = 2`, `SERIAL2_BAUD = 57`; in `config.py`
  `PIXHAWK_PORT = "/dev/ttyAMA0"`, `PIXHAWK_BAUD = 57600`. Enable the serial hardware in `raspi-config`.

### 5.2 Allow the operator-confirmed launch
| Parameter | Value | Why |
|---|---|---|
| `AUTO_OPTIONS` | **3** | allow arming in AUTO + take-off without raising throttle, needed for **"Confirm & Launch"** |
| `ARMING_CHECK` | 1 (all) | keep all pre-arm safety checks on. If arming is refused, the reason appears in the event log as "Pixhawk: PreArm: …" |

Without `AUTO_OPTIONS = 3`, use **"Upload only (pilot launches)"**: the pilot arms in LOITER, takes off,
and flips the switch to AUTO.

### 5.3 RC mode switch: pilot override (FR5)
FS-i6: *Functions setup → Aux. channels* → **Channel 5 = SwC** (3-position).
Mission Planner → *Config → Flight Modes* (`FLTMODE_CH = 5`): **Up = LOITER**, **Middle = AUTO**, **Down = RTL**.
To take over in flight, flip to LOITER. The drone stops the mission and holds position under pilot control.

**Important:** ArduPilot only reacts when the switch **moves to a new position**. So before a dashboard
launch, put the switch in the **middle (AUTO)** position. Then flipping it **up to LOITER** is a real change
and always takes control back. (If the switch were already up in LOITER, flipping "to LOITER" would do
nothing.) For "Upload only", the pilot arms in LOITER as usual and flips to AUTO.

### 5.4 Failsafes and geofence (strongly recommended)
| Parameter | Value | Meaning |
|---|---|---|
| `FS_THR_ENABLE` / `FS_THR_VALUE` | 1 / 975 | RC lost → RTL |
| `BATT_LOW_VOLT` / `BATT_FS_LOW_ACT` | 10.5 / 2 | 3S low battery → RTL |
| `RTL_ALT` | 1500 | climb to 15 m before returning |
| `FENCE_ENABLE` | 1 | geofence on |
| `FENCE_RADIUS` / `FENCE_ALT_MAX` | e.g. 150 / 30 | never fly further than 150 m or higher than 30 m from home |

FS-i6 receiver failsafe: *System → RX setup → Failsafe → CH3 at minimum*. Test with propellers removed.

### 5.5 Mission plans
**Corrosion route (Mission B):** Mission Planner → *Plan* → TAKEOFF (8–10 m) → WAYPOINTs along the
pipe racks (fly beside the pipes so the camera sees them; slow speed: `WPNAV_SPEED = 300` = 3 m/s helps
sharp photos) → RETURN_TO_LAUNCH. **Save WP file** as `mission_plans/corrosion_route.waypoints`.

**Gas response plans (Mission A):** nothing to do. A 3×3 grid (8 m spacing, 6 m height, 6 s hover) is
generated around each sensor and saved as `mission_plans/gas_<ID>_auto.waypoints`. **Open it in Mission
Planner and check it is clear of obstacles.** For a custom pattern, make your own file and put its name in
`ground_sensors.json → "mission_file"`. Grid size, spacing and height are set in `config.py`
(`GAS_GRID_*`, `GAS_ALT_M`, `GAS_HOLD_S`).

---

## 6. Ground sensors (`ground_sensors.json`)

```json
{"id": "S1", "name": "Ammonia storage tank", "latitude": 13.0709941, "longitude": 74.9937306, "mission_file": ""}
```
* Replace the demo coordinates with the **real position** of each sensor (Google Maps → right-click → copy coordinates).
* Dashboard API used by the nodes: `POST /api/ground-sensor/report` with `{"sensor_id": "S1", "ppm": 4.2}`.
* Real nodes: `esp32_ground_sensor/esp32_ground_sensor.ino` (set Wi-Fi, server IP, sensor ID, R0 and curve).
* After editing the file: restart `app.py` or `POST /api/ground-sensors/reload`.
* Alarm level: `GROUND_ALARM_PPM` in `config.py` (default 25 ppm).

---

## 7. NH₃ sensor calibration (drone MQ-137)

Stop `app.py` first (both use I²C):
```bash
python3 tools/calibrate_nh3.py r0      # clean outdoor air, sensor warmed up ≥ 15 min → MQ137_R0_OHMS
python3 tools/calibrate_nh3.py live    # ADC V | sensor V | Rs | Rs/R0 | ppm
python3 tools/calibrate_nh3.py fit 10:1.45 25:0.98 50:0.74     # ppm:Rs/R0 pairs → NH3_CAL_A, NH3_CAL_B
```
Put the printed values in `config.py` (`MQ137_R0_OHMS`, `NH3_CAL_A`, `NH3_CAL_B`, and check `MQ137_RL_OHMS`).
Thresholds: `NH3_ALARM_PPM = 25` (NIOSH 8-h recommended limit) → flagged; `NH3_DANGER_PPM = 50`
(OSHA permissible limit) → red zone.

---

## 8. Pipe detection

See **`PIPE_TRAINING_GUIDE.md`**: collect photos → label pipes in Roboflow → train on Google Colab →
copy `best.pt` → set `PIPE_MODEL_PATH` → test with `tools/test_models.py`. Until a pipe model is
installed, every photo is checked for corrosion. The dashboard and the confirm dialog say so.

---

## 9. Data saved for every mission
`static/missions/<YYYYMMDD_HHMMSS>/`

| File | Contents |
|---|---|
| `mission.json` | type (gas_response / corrosion_survey / manual), sensor, plan, start time |
| `nh3_log.csv` | every NH₃ reading: time, GPS, altitude, ppm, level, alarm, ADC V, Rs, Rs/R0 (+ the ground sensor reading) |
| `inspections.csv` / `.jsonl` | gas sampling points: waypoint, time, GPS, NH₃ avg/min/max |
| `flags.json` | flagged NH₃ locations |
| `pipe_log.csv` | corrosion missions: every photo that showed a pipe, with GPS and result |
| `corrosion.jsonl` + `images/` | saved corrosion photos (boxes + GPS banner + EXIF GPS) |

Dashboard: **⬇ All data (ZIP)** (folder + `hazard_map.geojson` + `summary.json`) and **⬇ GeoJSON**
(QGIS / Google Earth). Past missions: mission selector above the map.

---

## 10. REST API
| Endpoint | Purpose |
|---|---|
| `POST /api/ground-sensor/report` | ground sensor reading `{sensor_id, ppm}` |
| `GET /api/ground-sensors` | sensors + alerts |
| `POST /api/alerts/<id>/dismiss` | dismiss a false alarm |
| `GET /api/mission/prepare?type=gas_response&sensor=S1` | plan + pre-flight checks |
| `POST /api/mission/launch` | `{type, sensor_id, upload_only, alert_id}`: operator-confirmed launch |
| `POST /api/mission/rtl` | return to launch now |
| `GET /api/sensor-data`, `/api/map-data` | live dashboard data |
| `GET /api/missions`, `/api/mission/<id>/download.zip`, `/hazard_map.geojson`, `/summary` | saved missions |
| `POST /api/inspect` | manual inspection (NH₃ + photo) at the current position |

---

## 11. Pre-flight checklist
1. Dashboard **CONNECTED**, GPS **3D FIX**, ≥ 8 satellites, battery ≥ 50 %.
2. NH₃ card shows **MQ-137 sensor (calibrated)**; warm-up finished.
3. Camera **CONNECTED**; terminal shows both YOLO models loaded; "Pipe check active".
4. Gas plans and corrosion route checked in Mission Planner; geofence and failsafes set.
5. Mode switch tested LOITER ↔ AUTO ↔ RTL on the ground (propellers off); for a dashboard launch leave it in the **middle (AUTO)** position.
6. Pilot holds the transmitter for every flight. Area clear.

> **Important:** the mission upload / AUTO / arm commands were tested against the built-in simulator,
> not yet against a real Pixhawk. Do the first real test **with propellers removed**: confirm a launch on
> the dashboard and check in Mission Planner that the mission arrives, the mode changes to AUTO and the
> motors arm. Then do the first flight tests in an open field.
