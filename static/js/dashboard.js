// ====================================================
// UAV MONITORING DASHBOARD
// Mission control (FR1, FR2) + 2D hazard zone map (FR9)
// + inspection log / flagged locations (FR7, FR8) + telemetry + camera/YOLO
// ====================================================

// ---------------- CONFIG ----------------
const SENSOR_POLL_MS = 1000;
const MAP_POLL_MS = 2000;
const HISTORY_POLL_MS = 3000;
const MISSIONS_POLL_MS = 15000;
const CHART_MAX_POINTS = 40;
const TRAIL_MAX_POINTS = 600;

const ALARM_PPM = (window.UAV_CONFIG && window.UAV_CONFIG.alarmPpm) || 25;
const DANGER_PPM = (window.UAV_CONFIG && window.UAV_CONFIG.dangerPpm) || 50;

const LEVEL_COLORS = {
    safe: "#22c55e",
    caution: "#f59e0b",
    danger: "#ef4444",
    unknown: "#94a3b8"
};

// ---------------- STATE ----------------
let nh3Chart = null;
let lastChartTimestamp = null;

let map = null;
let layers = {};
let droneMarker = null;
let homeMarker = null;
let dronePath = null;
let recordedPath = null;
let droneTrail = [];
let mapFitted = false;
let centeredOnDrone = false;
let userMovedMap = false;          // stop auto-fitting once the user pans / zooms

let viewMission = "current";      // which mission the map / tables show
let mapVersion = null;
let currentMissionId = null;
let planItems = [];
let flagsById = {};
let inspById = {};
let lastSensor = {};

let lastAutoImage = null;
let activeAlert = null;
let modalCtx = null;            // {kind, sensorId, alertId}
let historySignature = "";
const busy = { sensor: false, map: false, history: false };


// ====================================================
// HELPERS
// ====================================================

function $(id) { return document.getElementById(id); }

function setText(id, value) {
    const el = $(id);
    if (el) el.textContent = value;
}

function isNum(v) {
    return v !== null && v !== undefined && v !== "" && Number.isFinite(Number(v));
}

function fmt(v, digits = 2, unit = "", fallback = "--") {
    if (!isNum(v)) return fallback;
    return Number(v).toFixed(digits) + (unit ? " " + unit : "");
}

function fmtDist(m) {
    if (!isNum(m)) return "--";
    return m >= 1000 ? (m / 1000).toFixed(2) + " km" : Math.round(m) + " m";
}

function fmtArea(m2) {
    if (!isNum(m2)) return "--";
    return m2 >= 10000 ? (m2 / 10000).toFixed(2) + " ha" : Math.round(m2) + " m²";
}

function toPercent(conf) {
    let c = Number(conf || 0);
    if (c <= 1) c *= 100;
    return c;
}

function radToDeg(r) { return isNum(r) ? (Number(r) * 180 / Math.PI) : null; }

function gpsFixText(fix) {
    const f = Number(fix || 0);
    if (f >= 6) return "RTK FIXED";
    if (f === 5) return "RTK FLOAT";
    if (f === 4) return "3D DGPS";
    if (f === 3) return "3D FIX";
    if (f === 2) return "2D FIX";
    return "NO FIX";
}

function hasValidGps(d) {
    if (!d) return false;
    const lat = Number(d.latitude), lng = Number(d.longitude);
    return isNum(d.latitude) && isNum(d.longitude) && !(lat === 0 && lng === 0) &&
        Number(d.gps_fix || 0) >= 2;
}

function formatTime(iso, timeOnly = false) {
    if (!iso) return "--";
    const d = new Date(iso);
    if (Number.isNaN(d.getTime())) return String(iso);
    return timeOnly ? d.toLocaleTimeString() : d.toLocaleString();
}

function latlngText(lat, lon) {
    return isNum(lat) && isNum(lon) ? Number(lat).toFixed(6) + ", " + Number(lon).toFixed(6) : "No GPS fix";
}

function escapeHtml(s) {
    return String(s ?? "").replace(/[&<>"']/g, c => ({
        "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;"
    }[c]));
}

function levelLabel(level) {
    return { safe: "SAFE", caution: "CAUTION", danger: "DANGER" }[level] || "--";
}

function levelPill(level, text) {
    const cls = ["safe", "caution", "danger"].includes(level) ? level : "unknown";
    return '<span class="pill ' + cls + '">' + escapeHtml(text || levelLabel(level)) + "</span>";
}

function show(el) { if (el) el.classList.remove("hidden"); }
function hide(el) { if (el) el.classList.add("hidden"); }

function setStatus(id, text, state) {
    const el = $(id);
    if (!el) return;
    el.textContent = text;
    el.classList.remove("online", "offline", "warning");
    if (state === true) el.classList.add("online");
    else if (state === "warning") el.classList.add("warning");
    else el.classList.add("offline");
}

async function postJson(url) {
    const res = await fetch(url, { method: "POST" });
    let data = {};
    try { data = await res.json(); } catch (e) { /* ignore */ }
    return { ok: res.ok, data };
}

function missionQuery() {
    return viewMission === "current" ? "" : "mission=" + encodeURIComponent(viewMission);
}


// ====================================================
// HEADER
// ====================================================

function updateClock() { setText("system-clock", new Date().toLocaleTimeString()); }

function setHeaderConnection(backendOk, pixhawkOk) {
    const box = $("connection-status");
    if (!box) return;
    box.classList.remove("connected", "disconnected");
    if (!backendOk) {
        box.classList.add("disconnected");
        setText("connection-text", "BACKEND OFFLINE");
    } else if (!pixhawkOk) {
        box.classList.add("disconnected");
        setText("connection-text", "UAV DISCONNECTED");
    } else {
        box.classList.add("connected");
        setText("connection-text", "CONNECTED");
    }
}


// ====================================================
// NH3 CHART (with alarm / danger lines)
// ====================================================

function initializeChart() {
    const canvas = $("nh3Chart");
    if (!canvas || typeof Chart === "undefined") {
        console.error("NH3 chart canvas or Chart.js not found.");
        return;
    }
    Chart.defaults.color = "#64748b";
    Chart.defaults.borderColor = "#e2e8f0";

    nh3Chart = new Chart(canvas.getContext("2d"), {
        type: "line",
        data: {
            labels: [],
            datasets: [
                {
                    label: "NH₃ Concentration (ppm)", data: [],
                    borderColor: "#2563eb", backgroundColor: "rgba(37,99,235,0.08)",
                    borderWidth: 2, tension: 0.3, fill: true, pointRadius: 2
                },
                {
                    label: "Alarm (" + ALARM_PPM + " ppm)", data: [],
                    borderColor: "#f59e0b", borderDash: [6, 6], borderWidth: 1.5,
                    pointRadius: 0, fill: false
                },
                {
                    label: "Danger (" + DANGER_PPM + " ppm)", data: [],
                    borderColor: "#ef4444", borderDash: [6, 6], borderWidth: 1.5,
                    pointRadius: 0, fill: false
                }
            ]
        },
        options: {
            responsive: true,
            maintainAspectRatio: false,
            animation: false,
            scales: {
                x: { title: { display: true, text: "Time" } },
                y: { beginAtZero: true, title: { display: true, text: "NH₃ Concentration (ppm)" } }
            }
        }
    });
}

function updateNH3Chart(value, timestamp) {
    if (!nh3Chart || !isNum(value)) return;
    if (timestamp && timestamp === lastChartTimestamp) return;
    lastChartTimestamp = timestamp;

    const label = timestamp ? new Date(timestamp).toLocaleTimeString() : new Date().toLocaleTimeString();
    const ds = nh3Chart.data.datasets;
    nh3Chart.data.labels.push(label);
    ds[0].data.push(Number(value));
    ds[1].data.push(ALARM_PPM);
    ds[2].data.push(DANGER_PPM);

    if (nh3Chart.data.labels.length > CHART_MAX_POINTS) {
        nh3Chart.data.labels.shift();
        ds.forEach(d => d.data.shift());
    }
    nh3Chart.update("none");
}


// ====================================================
// MAP
// ====================================================

function divIcon(html, size) {
    return L.divIcon({ className: "", html: html, iconSize: [size, size],
                       iconAnchor: [size / 2, size / 2], popupAnchor: [0, -size / 2] });
}

function initializeMap() {
    if (!$("hazard-map") || typeof L === "undefined") {
        console.error("Leaflet not loaded.");
        return;
    }
    map = L.map("hazard-map", { preferCanvas: true, maxZoom: 22 }).setView([20, 78], 5);

    const street = L.tileLayer("https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png", {
        maxZoom: 22, maxNativeZoom: 19, attribution: "&copy; OpenStreetMap contributors"
    }).addTo(map);
    const satellite = L.tileLayer(
        "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}", {
            maxZoom: 22, maxNativeZoom: 19, attribution: "Imagery &copy; Esri"
        });

    layers = {
        zones: L.layerGroup().addTo(map),
        readings: L.layerGroup().addTo(map),
        plan: L.layerGroup().addTo(map),
        trail: L.layerGroup().addTo(map),
        inspections: L.layerGroup().addTo(map),
        flags: L.layerGroup().addTo(map),
        corrosion: L.layerGroup().addTo(map),
        pipes: L.layerGroup().addTo(map),
        sensors: L.layerGroup().addTo(map)
    };
    recordedPath = L.polyline([], { color: "#2563eb", weight: 3, opacity: 0.7 }).addTo(layers.trail);
    dronePath = L.polyline([], { color: "#2563eb", weight: 3, opacity: 0.85 }).addTo(layers.trail);

    L.control.layers(
        { "Street map": street, "Satellite": satellite },
        {
            "Hazard zones (NH₃ grid)": layers.zones,
            "NH₃ readings": layers.readings,
            "Planned route & waypoints": layers.plan,
            "Flight path": layers.trail,
            "Inspection points": layers.inspections,
            "Flagged NH₃ locations": layers.flags,
            "Corrosion detections": layers.corrosion,
            "Inspected pipe (no corrosion)": layers.pipes,
            "Ground gas sensors": layers.sensors
        },
        { collapsed: true }
    ).addTo(map);
    L.control.scale({ imperial: false }).addTo(map);

    // "Fit" button: zoom back to the whole mission and resume auto-fit
    const FitControl = L.Control.extend({
        options: { position: "topleft" },
        onAdd: function () {
            const btn = L.DomUtil.create("a", "leaflet-bar leaflet-control fit-btn");
            btn.href = "#";
            btn.title = "Fit whole mission";
            btn.innerHTML = "⤢";
            L.DomEvent.on(btn, "click", e => {
                L.DomEvent.preventDefault(e);
                L.DomEvent.stopPropagation(e);
                userMovedMap = false;
                mapVersion = null;
                updateMapData(true);
            });
            return btn;
        }
    });
    new FitControl().addTo(map);
    const container = map.getContainer();
    ["wheel", "mousedown", "touchstart"].forEach(ev =>
        container.addEventListener(ev, e => {
            if (!e.target.closest(".leaflet-control")) userMovedMap = true;
        }, { passive: true }));
}

// --- live UAV (every second) ---
function updateLiveGps(d) {
    const valid = hasValidGps(d);
    const connected = Boolean(d.telemetry_connected);

    setText("map-gps", connected ? gpsFixText(d.gps_fix) : "OFFLINE");
    setText("map-satellites", isNum(d.satellites) ? d.satellites : "--");
    setText("map-altitude", fmt(d.relative_altitude, 1, "m"));
    setText("map-heading", isNum(d.heading) ? fmt(d.heading, 0) + "°" : "--");

    const live = $("gps-map-connection");
    if (live) {
        live.textContent = !connected ? "● NO TELEMETRY" : (valid ? "● LIVE" : "● NO GPS FIX");
        live.classList.toggle("offline", !(connected && valid));
    }

    if (isNum(d.home_latitude) && map) {
        const hp = [Number(d.home_latitude), Number(d.home_longitude)];
        if (!homeMarker) {
            homeMarker = L.marker(hp, { icon: divIcon('<div class="home-map-icon">🏠</div>', 38) })
                .addTo(map).bindPopup("<b>Home / Launch point</b><br>RTL returns here");
        } else {
            homeMarker.setLatLng(hp);
        }
    }

    if (!valid) {
        setText("map-latitude", "--");
        setText("map-longitude", "--");
        return;
    }
    const lat = Number(d.latitude), lng = Number(d.longitude);
    const pos = [lat, lng];
    setText("map-latitude", lat.toFixed(6));
    setText("map-longitude", lng.toFixed(6));
    if (!map) return;

    const popup = "<b>UAV Live Position</b><br>" + latlngText(lat, lng) +
        "<br>Altitude: " + fmt(d.relative_altitude, 1, "m") +
        "<br>Mode: " + escapeHtml(d.flight_mode || "--") +
        "<br>NH₃ now: " + fmt(d.nh3, 1, "ppm");

    if (!droneMarker) {
        droneMarker = L.marker(pos, { icon: divIcon('<div class="uav-map-icon">🚁</div>', 42), zIndexOffset: 1000 })
            .addTo(map).bindPopup(popup);
    } else {
        droneMarker.setLatLng(pos);
        droneMarker.setPopupContent(popup);
    }

    if (!mapFitted && !centeredOnDrone) {
        map.setView(pos, 20);           // until survey data exists, centre on the drone
        centeredOnDrone = true;
    }

    if (d.armed) {
        const last = droneTrail[droneTrail.length - 1];
        if (!last || last[0] !== lat || last[1] !== lng) {
            droneTrail.push(pos);
            if (droneTrail.length > TRAIL_MAX_POINTS) droneTrail.shift();
            dronePath.setLatLngs(droneTrail);
        }
    }
}

// --- hazard zones, readings, plan, flags, corrosion, inspections (every 2 s) ---
async function updateMapData(force) {
    if (busy.map) return;
    busy.map = true;
    try {
        let url = "/api/map-data?" + missionQuery();
        if (mapVersion !== null && !force) url += "&v=" + encodeURIComponent(mapVersion);
        const res = await fetch(url, { cache: "no-store" });
        if (!res.ok) throw new Error("HTTP " + res.status);
        const data = await res.json();
        if (data.unchanged) return;
        mapVersion = data.version;

        if (data.current && data.mission && data.mission.id !== currentMissionId) {
            currentMissionId = data.mission.id;
            droneTrail = [];
            if (dronePath) dronePath.setLatLngs([]);
            loadMissionList();
        }
        planItems = data.plan || [];
        renderSummary(data);
        renderFlagsTable(data.flags || []);
        renderInspectionTable(data.inspections || []);
        if (map) renderMapLayers(data);
    } catch (err) {
        console.error("Map update error:", err);
    } finally {
        busy.map = false;
    }
}

function renderSummary(data) {
    const s = data.hazard_summary || {};
    setText("hz-surveyed", fmtArea(s.surveyed_area_m2 || 0));
    setText("hz-hazard", fmtArea(s.hazardous_area_m2 || 0));
    setText("hz-danger", s.danger || 0);
    setText("hz-max", isNum(s.max_ppm) ? fmt(s.max_ppm, 1, "ppm") : "--");
    setText("hz-flags", (data.flags || []).length);
    setText("hz-corrosion", (data.corrosion || []).filter(c => isNum(c.latitude)).length);
}

function renderMapLayers(data) {
    Object.values(layers).forEach(l => { if (l !== layers.trail) l.clearLayers(); });
    // (ground sensor markers are redrawn here and refreshed every second by updateSensorMarkers)
    const bounds = [];

    // Hazard zone grid (FR9)
    (data.hazard_cells || []).forEach(c => {
        const color = LEVEL_COLORS[c.level] || LEVEL_COLORS.unknown;
        L.rectangle(c.bounds, { color: color, weight: 1, opacity: 0.8, fillColor: color, fillOpacity: 0.42 })
            .bindPopup("<b>" + levelLabel(c.level) + " ZONE</b><br>Highest NH₃: " + fmt(c.max_ppm, 1, "ppm") +
                "<br>Average: " + fmt(c.mean_ppm, 1, "ppm") + "<br>Readings: " + c.readings)
            .addTo(layers.zones);
        bounds.push(c.bounds[0], c.bounds[1]);
    });

    // Individual NH3 readings
    (data.nh3_points || []).forEach(p => {
        const color = LEVEL_COLORS[p.level] || LEVEL_COLORS.unknown;
        L.circleMarker([p.lat, p.lon], {
            radius: p.kind === "inspection" ? 6 : 3.5, color: "#0f172a", weight: p.kind === "inspection" ? 1.5 : 0.5,
            fillColor: color, fillOpacity: 0.95
        }).bindPopup("<b>NH₃: " + fmt(p.ppm, 1, "ppm") + "</b>" + (data.nh3_simulated ? " (simulated)" : "") +
            "<br>" + levelLabel(p.level) + " • " + escapeHtml(p.kind || "") +
            "<br>" + latlngText(p.lat, p.lon) + "<br>" + escapeHtml(formatTime(p.time)))
            .addTo(layers.readings);
    });

    // Recorded flight path (from the GPS-tagged NH3 log, in time order)
    if (recordedPath) {
        recordedPath.setLatLngs((data.nh3_points || []).map(p => [p.lat, p.lon]));
    }

    // Inspections: index by waypoint so results appear in the waypoint popup
    const inspByWp = {};
    (data.inspections || []).forEach(i => {
        inspById[i.id] = i;
        if (i.waypoint !== null && i.waypoint !== undefined) inspByWp[i.waypoint] = i;
    });
    const inspectionHtml = i => {
        const img = i.image ? '<a href="' + escapeHtml(i.image) + '" target="_blank"><img class="popup-img" src="' +
            escapeHtml(i.image) + '" alt="inspection photo"></a>' : "";
        return "<hr style='border:none;border-top:1px solid #e2e8f0;margin:6px 0'>" +
            "<b>Inspection #" + i.id + "</b> • " + escapeHtml(formatTime(i.timestamp, true)) +
            "<br>NH₃: " + fmt(i.nh3_ppm, 1, "ppm") + " • " + levelLabel(i.nh3_level) +
            "<br>Corrosion: " + (i.corrosion ? escapeHtml(i.corrosion_class) + " " +
                toPercent(i.corrosion_confidence).toFixed(0) + "%" : "none") +
            "<br>" + latlngText(i.latitude, i.longitude) + img;
    };

    // Planned route + waypoints (FR1)
    const routePts = [];
    const planned = new Set();
    planItems.forEach(it => {
        if (!isNum(it.lat)) return;
        const ll = [it.lat, it.lon];
        routePts.push(ll);
        if (it.seq === 0) return;
        const ins = inspByWp[it.seq];
        planned.add(it.seq);
        const cls = it.inspection ? (ins ? "wp-icon done" : "wp-icon") : "wp-icon other";
        L.marker(ll, { icon: divIcon('<div class="' + cls + '">' + it.seq + "</div>", 24), zIndexOffset: 200 })
            .bindPopup("<b>Waypoint " + it.seq + "</b> • " + escapeHtml(it.command_name) +
                (it.inspection ? (ins ? " • inspected ✓" : " • inspection point") : "") +
                "<br>Alt " + fmt(it.alt, 0, "m") + (isNum(it.hold_s) && it.hold_s > 0 ? " • hold " + it.hold_s + " s" : "") +
                (ins ? inspectionHtml(ins) : ""))
            .addTo(layers.plan);
        bounds.push(ll);
    });
    if (routePts.length > 1) {
        const home = planItems.find(i => i.seq === 0 && isNum(i.lat));
        const hasRtl = planItems.some(i => i.command === 20);
        const pts = hasRtl && home ? routePts.concat([[home.lat, home.lon]]) : routePts;
        L.polyline(pts, { color: "#7c3aed", weight: 2, dashArray: "6 6", opacity: 0.9 }).addTo(layers.plan);
    }

    // Inspection points not on the plan (manual inspections, or no plan downloaded)
    (data.inspections || []).forEach(i => {
        if (!isNum(i.latitude)) return;
        bounds.push([i.latitude, i.longitude]);
        if (i.waypoint !== null && i.waypoint !== undefined && planned.has(i.waypoint)) return;
        const label = i.waypoint !== null && i.waypoint !== undefined ? i.waypoint : "M";
        i._marker = L.marker([i.latitude, i.longitude], { icon: divIcon('<div class="insp-icon">' + label + "</div>", 20) })
            .bindPopup("<b>" + (label === "M" ? "Manual inspection" : "Waypoint " + label) + "</b>" + inspectionHtml(i))
            .addTo(layers.inspections);
    });

    // Ground sensors
    (data.ground_sensors || []).forEach(gs => {
        if (!isNum(gs.latitude)) return;
        const icon = divIcon('<div class="sensor-icon ' + gs.state + '">📡</div>', 30);
        L.marker([gs.latitude, gs.longitude], { icon: icon, zIndexOffset: 400 })
            .bindPopup("<b>Ground sensor " + escapeHtml(gs.id) + "</b><br>" + escapeHtml(gs.name) +
                "<br>NH₃: " + fmt(gs.ppm, 1, "ppm") + " • " + escapeHtml(String(gs.state).toUpperCase()) +
                "<br>Last report: " + escapeHtml(formatTime(gs.last_seen, true)))
            .addTo(layers.sensors);
    });
    const ms = data.mission || {};
    if (isNum(ms.sensor_latitude)) bounds.push([ms.sensor_latitude, ms.sensor_longitude]);

    // Pipe sections inspected without corrosion (corrosion mission coverage)
    (data.pipe_checks || []).forEach(pc => {
        if (pc.result !== "ok") return;
        L.circleMarker([pc.latitude, pc.longitude], {
            radius: 5, color: "#ffffff", weight: 1.5, fillColor: "#16a34a", fillOpacity: 0.95
        }).bindPopup("<b>Pipe inspected</b><br>No corrosion found<br>" + latlngText(pc.latitude, pc.longitude) +
            "<br>" + escapeHtml(formatTime(pc.timestamp)) + "<br><i>Photo deleted (only corrosion photos are kept)</i>")
            .addTo(layers.pipes);
        bounds.push([pc.latitude, pc.longitude]);
    });

    // Flagged NH3 locations (FR8)
    flagsById = {};
    (data.flags || []).forEach(f => {
        flagsById[f.id] = f;
        f._marker = L.marker([f.latitude, f.longitude], { icon: divIcon('<div class="flag-icon">!</div>', 24), zIndexOffset: 500 })
            .bindPopup("<b>Flagged location #" + f.id + "</b><br>Max NH₃: " + fmt(f.max_ppm, 1, "ppm") +
                " • " + levelLabel(f.level) + "<br>Alarm readings: " + f.count +
                "<br>" + latlngText(f.latitude, f.longitude) +
                "<br>First: " + escapeHtml(formatTime(f.first_seen)) + "<br>Last: " + escapeHtml(formatTime(f.last_seen)))
            .addTo(layers.flags);
    });

    // Corrosion detections (FR9)
    (data.corrosion || []).forEach(c => {
        if (!isNum(c.latitude)) return;
        const src = c.source === "inspection" ? "Inspection #" + c.inspection_id + (c.waypoint !== null && c.waypoint !== undefined ? " (WP " + c.waypoint + ")" : "") : "Survey scan";
        L.marker([c.latitude, c.longitude], { icon: divIcon('<div class="corrosion-icon"><span>⚠</span></div>', 24), zIndexOffset: 600 })
            .bindPopup("<b>Corrosion: " + escapeHtml(c.class) + "</b><br>Confidence: " + toPercent(c.confidence).toFixed(1) + "%" +
                "<br>" + escapeHtml(src) + "<br>" + latlngText(c.latitude, c.longitude) +
                "<br>" + escapeHtml(formatTime(c.timestamp)) +
                (c.image ? '<a href="' + escapeHtml(c.image) + '" target="_blank"><img class="popup-img" src="' + escapeHtml(c.image) + '" alt="corrosion"></a>' : ""))
            .addTo(layers.corrosion);
        bounds.push([c.latitude, c.longitude]);
    });

    if (!userMovedMap && bounds.length) {
        map.fitBounds(L.latLngBounds(bounds).pad(0.15), { maxZoom: 21 });
        mapFitted = true;
    }
}

function focusMap(lat, lon, marker) {
    if (!map || !isNum(lat)) return;
    userMovedMap = true;
    map.setView([lat, lon], Math.max(map.getZoom(), 20));
    if (marker) marker.openPopup();
    $("hazard-map").scrollIntoView({ behavior: "smooth", block: "center" });
}


// ====================================================
// TABLES: flagged locations (FR8) + inspection log (FR7)
// ====================================================

function renderFlagsTable(flags) {
    const body = $("flag-table");
    const count = $("flag-count");
    if (count) {
        count.textContent = flags.length;
        count.className = "pill " + (flags.length ? "danger" : "none");
    }
    if (!body) return;
    if (!flags.length) {
        body.innerHTML = '<tr><td colspan="6" class="empty">No flagged locations (no reading ≥ ' + ALARM_PPM + " ppm)</td></tr>";
        return;
    }
    const sorted = flags.slice().sort((a, b) => b.max_ppm - a.max_ppm);
    body.innerHTML = sorted.map(f =>
        '<tr class="clickable" data-flag="' + f.id + '">' +
        "<td><b>" + f.id + "</b></td>" +
        "<td><b>" + fmt(f.max_ppm, 1) + "</b> ppm</td>" +
        "<td>" + levelPill(f.level) + "</td>" +
        '<td class="mono">' + latlngText(f.latitude, f.longitude) + "</td>" +
        "<td>" + f.count + "</td>" +
        "<td>" + escapeHtml(formatTime(f.last_seen, true)) + "</td></tr>"
    ).join("");
}

function renderInspectionTable(list) {
    const body = $("insp-table");
    const count = $("insp-count");
    if (count) {
        count.textContent = list.length;
        count.className = "pill " + (list.length ? "safe" : "none");
    }
    if (!body) return;
    if (!list.length) {
        body.innerHTML = '<tr><td colspan="7" class="empty">No inspections yet. They run automatically at each inspection waypoint, or press "Inspect now".</td></tr>';
        return;
    }
    body.innerHTML = list.slice().reverse().map(i => {
        const nh3 = isNum(i.nh3_ppm) ? levelPill(i.nh3_level, fmt(i.nh3_ppm, 1) + " ppm") : '<span class="pill unknown">--</span>';
        const corr = i.corrosion
            ? '<span class="pill corrosion">' + escapeHtml(i.corrosion_class) + " " + toPercent(i.corrosion_confidence).toFixed(0) + "%</span>"
            : '<span class="pill safe">None</span>';
        const photo = i.image
            ? '<a href="' + escapeHtml(i.image) + '" target="_blank" onclick="event.stopPropagation()"><img class="thumb" loading="lazy" src="' + escapeHtml(i.image) + '" alt="photo"></a>'
            : '<span title="' + escapeHtml(i.note || "") + '">--</span>';
        return '<tr class="clickable" data-insp="' + i.id + '">' +
            "<td><b>" + i.id + "</b></td>" +
            "<td>" + (i.waypoint !== null && i.waypoint !== undefined ? i.waypoint : "manual") + "</td>" +
            "<td>" + escapeHtml(formatTime(i.timestamp, true)) + "</td>" +
            '<td class="mono">' + latlngText(i.latitude, i.longitude) + "</td>" +
            "<td>" + nh3 + "</td><td>" + corr + "</td><td>" + photo + "</td></tr>";
    }).join("");
}

function initializeTables() {
    $("flag-table").addEventListener("click", e => {
        const tr = e.target.closest("tr[data-flag]");
        if (!tr) return;
        const f = flagsById[tr.dataset.flag];
        if (f) focusMap(f.latitude, f.longitude, f._marker);
    });
    $("insp-table").addEventListener("click", e => {
        const tr = e.target.closest("tr[data-insp]");
        if (!tr) return;
        const i = inspById[tr.dataset.insp];
        if (i) focusMap(i.latitude, i.longitude, i._marker);
    });
}


// ====================================================
// MISSION CONTROL (FR1, FR2)
// ====================================================

function updateMissionControl(d) {
    const banner = $("control-banner");
    const control = d.control || "NO LINK";
    if (banner) {
        banner.classList.remove("autonomous", "pilot", "nolink");
        if (control === "AUTONOMOUS") banner.classList.add("autonomous");
        else if (control.startsWith("PILOT")) banner.classList.add("pilot");
        else if (control === "NO LINK") banner.classList.add("nolink");
    }
    setText("control-value", control);
    setText("mc-mode", d.telemetry_connected ? (d.flight_mode || "--") : "--");
    setText("mission-phase", d.mission_phase || "--");
    setText("header-mission", d.mission_name || "--");
    const badge = $("mission-type-badge");
    if (badge) {
        const names = { gas_response: "🚨 Gas leak response" + (d.mission_sensor ? " - " + d.mission_sensor : ""),
                        corrosion_survey: "🔧 Corrosion inspection", manual: "Manual flight" };
        badge.textContent = names[d.mission_type] || d.mission_type;
        badge.className = "mission-badge " + (d.mission_type || "manual");
    }
    setText("mc-progress-label", d.mission_type === "gas_response" ? "Gas sampling points completed" : "Waypoints completed");
    const rtlBtn = $("btn-rtl");
    if (rtlBtn) rtlBtn.disabled = !(d.telemetry_connected && d.armed);
    const corrBtn = $("btn-corrosion");
    if (corrBtn) corrBtn.disabled = Boolean(d.armed);

    const total = d.mission_item_count ? d.mission_item_count - 1 : d.mission_total;
    setText("mc-item", isNum(d.mission_seq) && d.armed ? d.mission_seq + " / " + (total || "?") : "--");
    const nxt = d.next_waypoint;
    setText("mc-next", nxt && d.armed && isNum(d.distance_to_next_wp_m)
        ? "#" + nxt.seq + " • " + fmtDist(d.distance_to_next_wp_m) : "--");
    setText("mc-home", fmtDist(d.distance_to_home_m));
    const rc = d.rc_connected === null || d.rc_connected === undefined ? "--" : (d.rc_connected ? "CONNECTED" : "LOST");
    setText("mc-rc", rc);
    const rcEl = $("mc-rc");
    if (rcEl) rcEl.style.color = d.rc_connected === false ? "var(--danger)" : (d.rc_connected ? "var(--safe)" : "");

    // inspection progress
    const inspItems = planItems.filter(i => i.inspection);
    // gas / manual missions: a waypoint is "done" when its NH3 sample was taken;
    // corrosion missions: when the drone has reached it (camera runs continuously)
    const doneSet = new Set(d.mission_type === "corrosion_survey"
        ? inspItems.filter(i => isNum(d.last_reached_seq) && i.seq <= d.last_reached_seq).map(i => i.seq)
        : (d.inspected_waypoints || []));
    const doneCount = inspItems.filter(i => doneSet.has(i.seq)).length;
    const totalInsp = inspItems.length || d.inspection_point_count || 0;
    setText("mc-progress-text", totalInsp ? doneCount + " / " + totalInsp : (d.inspection_count || 0) + " done (no mission plan)");
    const bar = $("mc-progress-bar");
    if (bar) bar.style.width = totalInsp ? Math.round(100 * doneCount / totalInsp) + "%" : "0%";
    const chips = $("wp-chips");
    if (chips) {
        chips.innerHTML = inspItems.map(i => {
            const cls = doneSet.has(i.seq) ? "wp-chip done" : (i.seq === d.mission_seq && d.armed ? "wp-chip active" : "wp-chip");
            return '<span class="' + cls + '">WP ' + i.seq + (doneSet.has(i.seq) ? " ✓" : "") + "</span>";
        }).join("");
    }

    const insp = d.inspection_running;
    const box = $("inspecting");
    if (box) box.classList.toggle("show", Boolean(insp));
    if (insp) {
        setText("inspecting-text", "Inspecting " + (insp.waypoint !== null && insp.waypoint !== undefined ? "waypoint " + insp.waypoint : "current position") +
            ": reading NH₃, taking photo, running YOLO...");
    }
    const btn = $("btn-inspect");
    if (btn) btn.disabled = Boolean(insp);
}

function updateEventLog(evts) {
    const ul = $("event-log");
    if (!ul || !evts) return;
    if (!evts.length) {
        ul.innerHTML = "<li><time>--</time><span>Waiting for events...</span></li>";
        return;
    }
    ul.innerHTML = evts.map(e =>
        '<li class="' + escapeHtml(e.kind) + '"><time>' + escapeHtml(formatTime(e.time, true)) +
        "</time><span>" + escapeHtml(e.text) + "</span></li>").join("");
}

function initializeButtons() {
    $("btn-inspect").addEventListener("click", async () => {
        setText("mc-message", "Starting inspection...");
        const r = await postJson("/api/inspect");
        setText("mc-message", r.data.message || (r.ok ? "Started" : "Failed"));
    });
    $("btn-load-plan").addEventListener("click", async () => {
        const r = await postJson("/api/mission/load-plan");
        setText("mc-message", r.data.message || "Requested");
        setTimeout(() => updateMapData(true), 2500);
    });
    $("btn-new-mission").addEventListener("click", async () => {
        if (!confirm("Start a new mission? The current mission is kept and can still be viewed from the mission list.")) return;
        const r = await postJson("/api/mission/new");
        setText("mc-message", r.ok ? "New mission " + r.data.mission_id + " started" : "Failed");
        selectMission("current");
        loadMissionList();
    });
}


// ====================================================
// GROUND SENSOR NETWORK + LEAK ALERT
// ====================================================

function updateGroundSensors(d) {
    const sensors = d.ground_sensors || [];
    const grid = $("sensor-grid");
    if (grid) {
        grid.innerHTML = sensors.length ? sensors.map(gs => {
            const state = gs.state || "offline";
            const label = { normal: "NORMAL", alarm: "ALARM", offline: "OFFLINE" }[state] || state;
            return '<div class="sensor-card ' + state + '">' +
                '<div class="s-head"><span class="s-id">📡 ' + escapeHtml(gs.id) + '</span><span class="pill ' + state + '">' + label + "</span></div>" +
                '<div class="s-name">' + escapeHtml(gs.name) + "</div>" +
                '<div class="s-ppm">' + (isNum(gs.ppm) && state !== "offline" ? fmt(gs.ppm, 1) + " ppm" : "--") + "</div>" +
                '<div class="s-foot"><span>' + (gs.last_seen ? "Last report " + escapeHtml(formatTime(gs.last_seen, true)) : "No reports yet") + "</span>" +
                '<button class="btn btn-small" data-launch-sensor="' + escapeHtml(gs.id) + '" type="button"' + (d.armed ? " disabled" : "") + ">🚁 Send drone</button></div></div>";
        }).join("") : '<div class="sensor-card offline"><span class="card-label">No ground sensors configured (ground_sensors.json)</span></div>';
    }

    // newest alert that is still active / being responded to
    const alerts = d.alerts || [];
    activeAlert = alerts.find(a => a.status === "active") || null;
    const responding = alerts.find(a => a.status === "responding");
    const banner = $("alert-banner");
    const shown = activeAlert || responding;
    if (banner) {
        banner.classList.toggle("hidden", !shown);
        banner.classList.toggle("responding", !activeAlert && Boolean(responding));
        if (shown) {
            setText("alert-title", activeAlert
                ? "LEAK ALERT: Sensor " + shown.sensor_id + " (" + shown.sensor_name + ")"
                : "Responding to leak at " + shown.sensor_id + " (" + shown.sensor_name + ")");
            setText("alert-detail", (activeAlert
                ? "Reading " + fmt(shown.ppm, 1) + " ppm (max " + fmt(shown.max_ppm, 1) + " ppm) since " + formatTime(shown.time, true) +
                  ". Confirm to launch the drone and map the leak."
                : "Drone mission " + (shown.mission_id || "") + " in progress. Watch the hazard map."));
            $("btn-alert-launch").style.display = activeAlert ? "" : "none";
            $("btn-alert-dismiss").style.display = activeAlert ? "" : "none";
            $("btn-alert-launch").disabled = Boolean(d.armed);
        }
    }
    const hist = $("alert-history");
    if (hist) {
        const past = alerts.filter(a => a.status !== "active").slice(0, 5);
        hist.innerHTML = past.length ? "<span>Recent alerts:</span>" + past.map(a =>
            "<span><b>" + escapeHtml(a.sensor_id) + "</b> " + escapeHtml(formatTime(a.time, true)) + " • max " +
            fmt(a.max_ppm, 1) + " ppm • " + escapeHtml(a.status) + "</span>").join("") : "";
    }
    updateSensorMarkers(sensors);
}

function updateSensorMarkers(sensors) {
    if (!map || !layers.sensors || viewMission !== "current") return;
    layers.sensors.clearLayers();
    sensors.forEach(gs => {
        if (!isNum(gs.latitude)) return;
        L.marker([gs.latitude, gs.longitude], { icon: divIcon('<div class="sensor-icon ' + gs.state + '">📡</div>', 30), zIndexOffset: 400 })
            .bindPopup("<b>Ground sensor " + escapeHtml(gs.id) + "</b><br>" + escapeHtml(gs.name) +
                "<br>NH₃: " + fmt(gs.ppm, 1, "ppm") + " • " + escapeHtml(String(gs.state).toUpperCase()) +
                "<br>Last report: " + escapeHtml(formatTime(gs.last_seen, true)))
            .addTo(layers.sensors);
    });
}

function updateCommandStatus(d) {
    const el = $("command-status");
    const st = d.command_status || {};
    if (!el) return;
    const recent = isNum(st.age_s) && st.age_s < 60;
    const show = st.state === "running" || (recent && (st.state === "done" || st.state === "failed"));
    el.classList.toggle("hidden", !show);
    if (show) {
        el.className = "command-status " + (st.state === "running" ? "" : st.state);
        el.textContent = (st.state === "running" ? "⏳ " : st.state === "done" ? "✔ " : "✖ ") + (st.message || "");
    }
}

// ---------------- launch confirmation dialog ----------------
async function openLaunch(kind, sensorId, alertId) {
    modalCtx = { kind: kind, sensorId: sensorId || null, alertId: alertId || null };
    $("modal-title").textContent = kind === "gas_response"
        ? "Gas leak response: Sensor " + sensorId : "Corrosion inspection (whole plant)";
    $("modal-kicker").textContent = kind === "gas_response" ? "CONFIRM LAUNCH • GAS LEAK" : "CONFIRM LAUNCH • SCHEDULED INSPECTION";
    $("modal-body").innerHTML = "Loading plan and pre-flight checks...";
    $("modal-launch").disabled = true;
    $("modal-upload").disabled = true;
    $("launch-modal").classList.remove("hidden");
    await refreshLaunchChecks();
}

async function refreshLaunchChecks() {
    if (!modalCtx) return;
    try {
        const q = "type=" + modalCtx.kind + (modalCtx.sensorId ? "&sensor=" + encodeURIComponent(modalCtx.sensorId) : "");
        const res = await fetch("/api/mission/prepare?" + q, { cache: "no-store" });
        const p = await res.json();
        if (!p.ok) {
            $("modal-body").innerHTML = '<div class="modal-error">' + escapeHtml(p.error) + "</div>";
            return;
        }
        const sm = p.summary || {};
        const mins = Math.floor((sm.est_time_s || 0) / 60), secs = (sm.est_time_s || 0) % 60;
        let html = "";
        if (p.sensor) {
            html += "<p><b>" + escapeHtml(p.sensor.name) + "</b> • sensor reading " + fmt(p.sensor.ppm, 1, "ppm") +
                " • " + latlngText(p.sensor.latitude, p.sensor.longitude) + "</p>";
        }
        html += "<p>Plan: <b>" + escapeHtml(p.source) + "</b></p>" +
            '<div class="plan-grid">' +
            "<div><span>" + (p.kind === "gas_response" ? "Sampling points" : "Waypoints") + "</span><strong>" + (p.kind === "gas_response" ? sm.inspection_points : sm.waypoints) + "</strong></div>" +
            "<div><span>Route length</span><strong>" + fmtDist(sm.distance_m) + "</strong></div>" +
            "<div><span>Est. flight time</span><strong>" + mins + " min " + secs + " s</strong></div>" +
            "<div><span>Farthest from home</span><strong>" + fmtDist(sm.farthest_m) + "</strong></div>" +
            "<div><span>Max altitude</span><strong>" + fmt(sm.max_alt_m, 0, "m") + "</strong></div>" +
            "<div><span>Ends with</span><strong>Return to launch</strong></div></div>" +
            "<b>Pre-flight checks</b>" +
            '<ul class="check-list">' + p.checks.map(c => {
                const cls = c.info ? "info" : (c.ok ? "ok" : "bad");
                const mark = c.info ? "ℹ" : (c.ok ? "✓" : "✗");
                return '<li class="' + cls + '"><span class="mark">' + mark + "</span><span>" + escapeHtml(c.name) +
                    '</span><span class="detail">' + escapeHtml(c.detail) + "</span></li>";
            }).join("") + "</ul>";
        if (!p.can_launch) {
            html += '<p style="color:var(--danger);margin-top:10px">Launch is blocked until all checks pass.' +
                (p.can_upload ? " You can still upload the mission and let the pilot launch manually." : "") + "</p>";
        }
        $("modal-body").innerHTML = html;
        $("modal-launch").disabled = !p.can_launch;
        $("modal-upload").disabled = !p.can_upload;
    } catch (e) {
        $("modal-body").innerHTML = '<div class="modal-error">Could not load plan: ' + escapeHtml(e.message) + "</div>";
    }
}

function closeLaunch() {
    $("launch-modal").classList.add("hidden");
    modalCtx = null;
}

async function confirmLaunch(uploadOnly) {
    if (!modalCtx) return;
    $("modal-launch").disabled = true;
    $("modal-upload").disabled = true;
    const res = await fetch("/api/mission/launch", {
        method: "POST", headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ type: modalCtx.kind, sensor_id: modalCtx.sensorId,
                               alert_id: modalCtx.alertId, upload_only: uploadOnly })
    });
    const data = await res.json().catch(() => ({}));
    if (!res.ok || !data.success) {
        $("modal-body").insertAdjacentHTML("afterbegin", '<div class="modal-error">' + escapeHtml(data.message || "Launch failed") + "</div>");
        refreshLaunchChecks();
        return;
    }
    closeLaunch();
    setText("mc-message", data.message);
    selectMission("current");
    loadMissionList();
    $("mission-type-badge").scrollIntoView({ behavior: "smooth", block: "center" });
}

function initializeMissionButtons() {
    $("btn-alert-launch").addEventListener("click", () => {
        if (activeAlert) openLaunch("gas_response", activeAlert.sensor_id, activeAlert.id);
    });
    $("btn-alert-dismiss").addEventListener("click", async () => {
        if (!activeAlert || !confirm("Dismiss the leak alert from " + activeAlert.sensor_id + "? (Use this only for a false alarm.)")) return;
        await postJson("/api/alerts/" + activeAlert.id + "/dismiss");
    });
    $("sensor-grid").addEventListener("click", e => {
        const b = e.target.closest("[data-launch-sensor]");
        if (!b) return;
        const sid = b.dataset.launchSensor;
        const al = activeAlert && activeAlert.sensor_id === sid ? activeAlert.id : null;
        openLaunch("gas_response", sid, al);
    });
    $("btn-corrosion").addEventListener("click", () => openLaunch("corrosion_survey"));
    $("btn-rtl").addEventListener("click", async () => {
        if (!confirm("Command RETURN TO LAUNCH now?")) return;
        const r = await postJson("/api/mission/rtl");
        setText("mc-message", r.data.message || (r.ok ? "RTL sent" : "Failed"));
    });
    $("modal-close").addEventListener("click", closeLaunch);
    $("modal-cancel").addEventListener("click", closeLaunch);
    $("modal-launch").addEventListener("click", () => confirmLaunch(false));
    $("modal-upload").addEventListener("click", () => confirmLaunch(true));
    document.addEventListener("keydown", e => { if (e.key === "Escape") closeLaunch(); });
    setInterval(() => { if (modalCtx) refreshLaunchChecks(); }, 3000);
}

function updateCameraStats(d) {
    const st = d.camera_stats || {};
    setText("ps-photos", st.photos || 0);
    setText("ps-nopipe", st.no_pipe || 0);
    setText("ps-ok", st.pipe_ok || 0);
    setText("ps-corr", st.corrosion || 0);
    const note = $("pipe-note");
    if (note) {
        const active = d.camera_active ? "Camera ACTIVE (corrosion inspection in flight). " : "Camera idle: it runs during corrosion inspection flights. ";
        note.textContent = active + (d.pipe_check_note || "");
        note.classList.toggle("warn", d.pipe_check === false);
    }
}


// ====================================================
// MISSION SELECTOR (view previous missions)
// ====================================================

async function loadMissionList() {
    try {
        const res = await fetch("/api/missions", { cache: "no-store" });
        const data = await res.json();
        const sel = $("mission-select");
        if (!sel) return;
        const options = ['<option value="current">Current mission (live)</option>'].concat(
            (data.missions || []).filter(m => !m.current).map(m =>
                '<option value="' + escapeHtml(m.id) + '">' + escapeHtml(m.name || m.id) + "</option>"));
        sel.innerHTML = options.join("");
        sel.value = viewMission;
        if (sel.value !== viewMission) { sel.value = "current"; viewMission = "current"; }
    } catch (e) {
        console.error("Mission list error:", e);
    }
}

function selectMission(id) {
    viewMission = id || "current";
    mapVersion = null;
    mapFitted = false;
    centeredOnDrone = false;
    userMovedMap = false;
    historySignature = "";
    const m = viewMission === "current" ? "current" : encodeURIComponent(viewMission);
    $("dl-geojson").href = "/api/mission/" + m + "/hazard_map.geojson";
    $("dl-zip").href = "/api/mission/" + m + "/download.zip";
    const vb = $("viewing-banner");
    if (vb) {
        vb.classList.toggle("show", viewMission !== "current");
        vb.textContent = viewMission !== "current"
            ? "Viewing saved mission " + viewMission + ". The live UAV position is still shown. Choose \"Current mission\" to go back."
            : "";
    }
    const sel = $("mission-select");
    if (sel) sel.value = viewMission;
    if (dronePath) dronePath.setStyle({ opacity: viewMission === "current" ? 0.85 : 0 });
    updateMapData(true);
    updateCorrosionHistory();
}


// ====================================================
// TELEMETRY + SNAPSHOT
// ====================================================

function updateTelemetry(d) {
    const connected = Boolean(d.telemetry_connected);
    setHeaderConnection(true, connected);
    setText("telemetry-connection", connected ? "ONLINE" : "OFFLINE");

    setText("drone-status", connected ? (d.flight_mode || "UNKNOWN") : "OFFLINE");
    setText("drone-status-sub", connected ? (d.armed ? "ARMED" : "DISARMED") + " • " + (d.control || "") : "Pixhawk not connected");
    setText("telemetry-flight-status", connected ? (d.flight_mode || "UNKNOWN") + " • " + (d.armed ? "ARMED" : "DISARMED") : "OFFLINE");

    const valid = hasValidGps(d);
    setText("telemetry-lat", valid ? fmt(d.latitude, 6) : "--");
    setText("telemetry-lng", valid ? fmt(d.longitude, 6) : "--");
    setText("latitude", valid ? "Lat " + fmt(d.latitude, 6) : "--");
    setText("longitude", valid ? "Lng " + fmt(d.longitude, 6) : gpsFixText(d.gps_fix));
    setText("telemetry-gps-status", gpsFixText(d.gps_fix) + " • " + (isNum(d.satellites) ? d.satellites : 0) + " satellites");

    setText("telemetry-altitude", fmt(d.relative_altitude, 1, "m"));
    setText("telemetry-groundspeed", fmt(d.groundspeed, 1, "m/s"));
    setText("telemetry-heading", isNum(d.heading) ? fmt(d.heading, 0) + "°" : "--");
    const r = radToDeg(d.roll), p = radToDeg(d.pitch), y = radToDeg(d.yaw);
    setText("telemetry-attitude", (r === null && p === null && y === null) ? "--" :
        fmt(r, 1) + "° / " + fmt(p, 1) + "° / " + fmt(y, 1) + "°");

    const battery = isNum(d.battery_percentage) ? d.battery_percentage : d.battery;
    const est = d.battery_estimated ? " (est.)" : "";
    setText("telemetry-battery", isNum(battery) ? fmt(battery, 0, "%") + est : "--");
    setText("battery-value", isNum(battery) ? fmt(battery, 0, "%") : "--");
    setText("telemetry-battery-voltage", fmt(d.battery_voltage, 2, "V"));
    setText("battery-voltage-summary", "Voltage: " + fmt(d.battery_voltage, 2, "V", "-- V") + (d.battery_estimated ? " • % estimated" : ""));
    const batColor = d.battery_level === "critical" ? "var(--danger)" : d.battery_level === "low" ? "var(--warn)" : "";
    ["battery-value", "telemetry-battery"].forEach(id => { const el = $(id); if (el) el.style.color = batColor; });

    setText("telemetry-nh3-raw", isNum(d.nh3_adc_volts)
        ? fmt(d.nh3_adc_volts, 3, "V") + " / " + fmt(d.nh3_rs_ohms / 1000, 1, "kΩ") + " / " + fmt(d.nh3_ratio, 3)
        : (d.nh3_simulated ? "simulated values" : (d.nh3_error || "--")));
}


// ====================================================
// NH3 DISPLAY
// ====================================================

function updateNH3(d) {
    const status = String(d.nh3_status || "unknown").toLowerCase();
    const el = $("nh3-status");
    const src = d.nh3_source === "sensor" ? "MQ-137 sensor (calibrated)" :
        d.nh3_source === "simulated" ? "SIMULATED values" : "Sensor unavailable";
    setText("nh3-source", d.nh3_warmup_remaining > 0
        ? "Sensor warming up: " + Math.floor(d.nh3_warmup_remaining / 60) + ":" + String(d.nh3_warmup_remaining % 60).padStart(2, "0")
        : src);

    if (!isNum(d.nh3)) {
        setText("nh3-value", "--");
        if (el) { el.textContent = "NO DATA"; el.className = "status-safe status-warning"; }
        return;
    }
    setText("nh3-value", Number(d.nh3).toFixed(1) + " ppm");
    if (el) {
        el.textContent = levelLabel(status) + (d.nh3_simulated ? " (DEMO)" : "");
        if (status === "danger") el.className = "status-safe status-danger";
        else if (status === "caution") el.className = "status-safe status-warning";
        else el.className = "status-safe";
    }
    if (!(d.nh3_warmup_remaining > 0)) updateNH3Chart(d.nh3, d.nh3_timestamp);
}


// ====================================================
// SAFETY ALERT
// ====================================================

function updateAlerts(d) {
    const el = $("alert-message");
    if (!el) return;
    const s = String(d.nh3_status || "").toLowerCase();
    const demo = d.nh3_simulated ? " (simulated)" : "";
    const set = (text, cls) => { el.textContent = text; el.className = "alert-message " + cls; };

    const leak = (d.alerts || []).find(a => a.status === "active");
    if (leak)
        return set("🚨 Leak alert at ground sensor " + leak.sensor_id + " (" + fmt(leak.ppm, 1) + " ppm). Confirm drone launch", "danger");
    if (d.battery_level === "critical")
        return set("⚠ Battery critical: " + fmt(d.battery_percentage, 0, "%") + " (" + fmt(d.battery_voltage, 2, "V") + "). Land now", "danger");
    if (s === "danger")
        return set("⚠ NH₃ DANGER: " + fmt(d.nh3, 1) + " ppm" + demo + ". Location flagged", "danger");
    if (s === "caution")
        return set("⚠ NH₃ above alarm level: " + fmt(d.nh3, 1) + " ppm" + demo + ". Location flagged", "warning");
    if (d.corrosion_detected)
        return set("⚠ Corrosion in current frame: " + (d.corrosion_class || "Unknown") + " (" + toPercent(d.corrosion_confidence).toFixed(1) + "%)", "danger");
    if (d.telemetry_connected && d.armed && d.rc_connected === false)
        return set("⚠ RC transmitter signal lost", "danger");
    if (d.battery_level === "low")
        return set("⚠ Battery low: " + fmt(d.battery_percentage, 0, "%") + " (" + fmt(d.battery_voltage, 2, "V") + ")", "warning");
    if (!d.telemetry_connected)
        return set("UAV telemetry not connected", "warning");
    if (d.nh3_warmup_remaining > 0)
        return set("NH₃ sensor warming up. Readings are not recorded yet", "warning");
    if (d.flag_count > 0)
        return set(d.flag_count + " flagged NH₃ location(s) this mission. See map", "warning");
    set("SYSTEM NORMAL", "normal");
}


// ====================================================
// AUTOMATIC CAMERA + YOLO
// ====================================================

function updateAutomaticCorrosion(d) {
    setStatus("auto-camera-status", d.camera_connected ? (d.camera_active ? "CAPTURING" : "READY") : "NOT AVAILABLE",
        Boolean(d.camera_connected));
    setText("auto-camera-error", d.camera_error ? "⚠ " + d.camera_error : "");

    const detected = Boolean(d.corrosion_detected);
    const st = $("auto-corrosion-status");
    if (st) {
        st.textContent = detected ? "CORROSION DETECTED" : "NO CORROSION IN CURRENT FRAME";
        st.classList.remove("safe", "danger");
        st.classList.add(detected ? "danger" : "safe");
    }
    setText("auto-corrosion-class", d.corrosion_class || "--");
    setText("auto-corrosion-confidence", isNum(d.corrosion_confidence) ? toPercent(d.corrosion_confidence).toFixed(1) + " %" : "--");
    setText("auto-corrosion-count", d.corrosion_detection_count ?? 0);
    setText("auto-camera-last-capture", formatTime(d.camera_last_capture));
    setText("auto-corrosion-time", d.corrosion_timestamp ? "Last detection: " + formatTime(d.corrosion_timestamp) : "");

    const img = $("auto-corrosion-image");
    const ph = $("auto-corrosion-image-placeholder");
    if (img && ph) {
        if (d.corrosion_image) {
            if (d.corrosion_image !== lastAutoImage) {
                lastAutoImage = d.corrosion_image;
                img.onerror = function () {
                    hide(img); show(ph);
                    setText("auto-placeholder-title", "Detection image could not be loaded");
                };
                img.onload = function () { show(img); hide(ph); };
                img.src = d.corrosion_image;
            }
        } else {
            lastAutoImage = null;
            img.removeAttribute("src");
            hide(img); show(ph);
            setText("auto-placeholder-title", "Waiting for detection");
        }
    }

    const list = $("auto-corrosion-list");
    if (!list) return;
    const dets = Array.isArray(d.corrosion_detections) ? d.corrosion_detections : [];
    if (!dets.length) {
        list.innerHTML = '<p class="empty-detection">No corrosion regions in the current frame.</p>';
        return;
    }
    list.innerHTML = dets.map(det =>
        '<div class="detection-item"><div class="detection-info"><span class="detection-class">' +
        escapeHtml(det.class || "Unknown") + '</span></div><span class="detection-confidence">' +
        toPercent(det.confidence).toFixed(1) + "%</span></div>").join("");
}

async function updateCorrosionHistory() {
    if (busy.history) return;
    busy.history = true;
    try {
        const res = await fetch("/api/corrosion-history?" + missionQuery(), { cache: "no-store" });
        if (!res.ok) throw new Error("HTTP " + res.status);
        const data = await res.json();
        const evs = Array.isArray(data.events) ? data.events : [];
        const sig = viewMission + "|" + evs.length + "|" + (evs[0] ? evs[0].id : "");
        if (sig === historySignature) return;
        historySignature = sig;

        const box = $("corrosion-history");
        if (!box) return;
        if (!evs.length) {
            box.innerHTML = '<p class="empty-detection">No saved corrosion detections yet.</p>';
            return;
        }
        box.innerHTML = evs.map(ev => {
            const n = Array.isArray(ev.detections) ? ev.detections.length : 1;
            const src = ev.source === "inspection"
                ? "Inspection #" + ev.inspection_id + (ev.waypoint !== null && ev.waypoint !== undefined ? " • WP " + ev.waypoint : "")
                : "Survey scan";
            return '<div class="corrosion-history-card">' +
                '<a href="' + escapeHtml(ev.image) + '" target="_blank" rel="noopener">' +
                '<img loading="lazy" src="' + escapeHtml(ev.image) + '" alt="Corrosion detection"></a>' +
                '<div class="history-meta"><b>' + escapeHtml(ev.class || "Unknown") + "</b> • " +
                toPercent(ev.confidence).toFixed(1) + "%" + (n > 1 ? " • " + n + " regions" : "") + "<br>" +
                "🔎 " + escapeHtml(src) + "<br>" +
                "🕒 " + escapeHtml(formatTime(ev.timestamp)) + "<br>" +
                "📍 " + escapeHtml(latlngText(ev.latitude, ev.longitude)) +
                (isNum(ev.altitude) ? "<br>↑ " + fmt(ev.altitude, 1, "m") : "") +
                "<br>🛰 " + escapeHtml(gpsFixText(ev.gps_fix)) + " • " + (ev.satellites ?? 0) + " sats" +
                "</div></div>";
        }).join("");
    } catch (err) {
        console.error("Corrosion history error:", err);
    } finally {
        busy.history = false;
    }
}


// ====================================================
// MAIN SENSOR UPDATE
// ====================================================

async function updateDashboard() {
    if (busy.sensor) return;
    busy.sensor = true;
    try {
        const res = await fetch("/api/sensor-data", { cache: "no-store" });
        if (!res.ok) throw new Error("HTTP " + res.status);
        const d = await res.json();
        lastSensor = d;

        updateNH3(d);
        updateTelemetry(d);
        updateMissionControl(d);
        updateGroundSensors(d);
        updateCommandStatus(d);
        updateCameraStats(d);
        updateEventLog(d.events);
        updateAutomaticCorrosion(d);
        updateAlerts(d);
        updateLiveGps(d);
        if (d.mission_id && currentMissionId && d.mission_id !== currentMissionId && viewMission === "current") {
            updateMapData(true);
        }
    } catch (err) {
        console.error("Dashboard update error:", err);
        setHeaderConnection(false, false);
        setText("telemetry-connection", "OFFLINE");
        setText("drone-status", "OFFLINE");
        const el = $("alert-message");
        if (el) {
            el.textContent = "Dashboard cannot reach the Flask backend";
            el.className = "alert-message danger";
        }
    } finally {
        busy.sensor = false;
    }
}


// ====================================================
// PAGE LOAD
// ====================================================

document.addEventListener("DOMContentLoaded", function () {
    updateClock();
    setInterval(updateClock, 1000);

    initializeChart();
    initializeMap();
    initializeButtons();
    initializeMissionButtons();
    initializeTables();

    $("mission-select").addEventListener("change", e => selectMission(e.target.value));

    updateDashboard();
    updateMapData(true);
    updateCorrosionHistory();
    loadMissionList();

    setInterval(updateDashboard, SENSOR_POLL_MS);
    setInterval(() => updateMapData(false), MAP_POLL_MS);
    setInterval(updateCorrosionHistory, HISTORY_POLL_MS);
    setInterval(loadMissionList, MISSIONS_POLL_MS);

    setTimeout(() => { if (map) map.invalidateSize(); }, 500);
    window.addEventListener("resize", () => { if (map) map.invalidateSize(); });
});
