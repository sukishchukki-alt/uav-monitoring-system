"""
Inspection manager
==================
What happens depends on the current mission type (store.meta["mission_type"]):

GAS LEAK RESPONSE ("gas_response")
    * every waypoint reached -> drone hovers -> averaged NH3 reading (calibration curve)
      tagged with GPS + time -> hazard map / flagged locations          (FR3, FR6, FR8, FR9)
    * continuous NH3 readings between waypoints add detail to the map
    * camera is NOT used

CORROSION INSPECTION ("corrosion_survey")
    * photo every CAMERA_INTERVAL s while flying:
        no pipe            -> photo deleted
        pipe, no corrosion -> photo deleted, "pipe OK" logged with GPS (coverage map)
        pipe + corrosion   -> annotated photo SAVED with GPS + time    (FR4, FR5, FR6)
    * NH3 is logged as an early warning (NH3_DURING_CORROSION)

MANUAL FLIGHT ("manual")
    * "Inspect now" button: NH3 + photo + corrosion check at the current position
"""
import os
import threading
import time
from datetime import datetime

import config
import events
from camera import timestamp_name
from nh3_sensor import is_alarm
from pixhawk import distance_m


def now_iso():
    return datetime.now().isoformat(timespec="seconds")


def gps_valid(px):
    lat, lon = px.get("latitude"), px.get("longitude")
    return (px.get("connected") and lat is not None and lon is not None
            and not (lat == 0 and lon == 0) and (px.get("gps_fix") or 0) >= 2)


class Inspector:
    def __init__(self, store, pixhawk, sensor, camera):
        self.store, self.pixhawk, self.sensor, self.camera = store, pixhawk, sensor, camera
        self.lock = threading.Lock()
        self.running = None
        self.latest_nh3 = {"ppm": None, "level": "unknown", "timestamp": None}
        self.camera_status = {"camera_connected": camera.available, "corrosion_detected": False,
                              "detections": [], "latest_class": None, "latest_confidence": None,
                              "latest_image": None, "timestamp": None, "last_capture": None,
                              "error": camera.error, "active": False, "last_result": None,
                              "pipe_check": camera.pipe_check_active,
                              "pipe_check_note": camera.pipe_check_note(),
                              "stats": self._empty_stats()}
        self._last_survey_point = None
        self._restore_camera_status()

    @staticmethod
    def _empty_stats():
        return {"photos": 0, "no_pipe": 0, "pipe_ok": 0, "corrosion": 0, "rejected": 0}

    def reset_stats(self):
        self.camera_status["stats"] = self._empty_stats()
        self.camera_status.update(corrosion_detected=False, detections=[], last_result=None)

    def _restore_camera_status(self):
        corr = self.store.data()["corrosion"]
        if corr:
            last = corr[-1]
            self.camera_status.update(latest_image=last["image"], latest_class=last["class"],
                                      latest_confidence=last["confidence"], timestamp=last["timestamp"])

    def start(self):
        threading.Thread(target=self._nh3_survey, daemon=True, name="nh3").start()
        threading.Thread(target=self._camera_survey, daemon=True, name="camera").start()

    # ------------------------------------------------------------ callbacks
    def on_arm_change(self, armed):
        if not armed or not config.NEW_MISSION_ON_ARM:
            return
        meta = self.store.meta
        d = self.store.data()
        if meta.get("mission_type") != "manual" and meta.get("flights", 0) == 0:
            self.store.update_meta(flights=1)          # first take-off of an operator-launched mission
        elif d["inspections"] or d["corrosion"] or d["pipe_checks"] or meta.get("flights", 0) > 0:
            self.store.start_new("armed", "manual")    # a new (manual) flight after a finished one
            self.store.update_meta(flights=1)
            self.reset_stats()
        else:
            self.store.update_meta(flights=1)

    def on_waypoint_reached(self, seq, item):
        if not config.INSPECT_AT_WAYPOINTS:
            return
        mtype = self.store.mission_type()
        if mtype == "corrosion_survey":
            return                                     # camera runs continuously instead
        if item is None:
            if seq <= 1 and not config.INSPECTION_WAYPOINTS:
                return
            if config.INSPECTION_WAYPOINTS and seq not in config.INSPECTION_WAYPOINTS:
                return
        elif not item["inspection"]:
            return
        self.trigger("waypoint", seq, photo=(mtype != "gas_response"))

    # ------------------------------------------------------------ inspection
    def trigger(self, trigger="manual", waypoint=None, photo=True):
        with self.lock:
            if self.running:
                return False, "An inspection is already running"
            self.running = {"trigger": trigger, "waypoint": waypoint, "photo": photo, "started": now_iso()}
        threading.Thread(target=self._run, args=(trigger, waypoint, photo), daemon=True,
                         name="inspection").start()
        return True, "Inspection started"

    def status(self):
        with self.lock:
            return dict(self.running) if self.running else None

    def _run(self, trigger, waypoint, photo):
        try:
            self._inspect(trigger, waypoint, photo)
        except Exception as e:
            events.add(f"Inspection failed: {e}", "danger")
        finally:
            with self.lock:
                self.running = None

    def _inspect(self, trigger, waypoint, photo):
        store = self.store
        n = len(store.data()["inspections"]) + 1
        label = f"WP {waypoint}" if waypoint is not None else "Manual"
        events.add(f"Inspection #{n} started ({label})" + ("" if photo else " - NH3 sampling"), "info")

        px = self.pixhawk.snapshot()                    # GPS + time at the inspection point (FR6)
        ts = now_iso()
        has_gps = gps_valid(px)
        notes = [] if has_gps else ["no GPS fix"]

        nh3 = self.sensor.read_average(config.NH3_INSPECTION_SAMPLES, config.NH3_INSPECTION_SAMPLE_GAP)
        if nh3.get("warming_up"):
            notes.append("NH3 sensor warming up")

        image = image_raw = None
        detections = []
        if photo:
            tag = f"insp{n:03d}" + (f"_wp{waypoint}" if waypoint is not None else "_manual")
            tmp = os.path.join(store.image_dir(), f"_tmp_{tag}.jpg")
            ok, err = self.camera.capture(tmp)
            if ok:
                ppm_txt = f"NH3 {nh3['ppm']:.1f} ppm" if nh3.get("ppm") is not None else "NH3 --"
                banner = f"Inspection #{n} {label}  |  {ppm_txt}"
                gps = px if has_gps else {}
                raw_name = timestamp_name(f"{tag}_photo")
                self.camera.save_geotagged(tmp, os.path.join(store.image_dir(), raw_name), gps, ts, banner)
                image_raw = image = store.image_url(raw_name)
                try:
                    detections, annotated = self.camera.detect(tmp)
                except Exception as e:
                    notes.append(f"YOLO error: {e}")
                    detections, annotated = [], None
                if detections:
                    ann_name = timestamp_name(f"{tag}_corrosion")
                    self.camera.save_geotagged(tmp, os.path.join(store.image_dir(), ann_name), gps, ts,
                                               banner, image=annotated)
                    image = store.image_url(ann_name)
                self.camera_status.update(camera_connected=True, last_capture=ts, error=None)
                try:
                    os.remove(tmp)
                except OSError:
                    pass
            else:
                notes.append(f"camera: {err}")

        best = max(detections, key=lambda d: d["confidence"]) if detections else None
        rec = {
            "id": n, "timestamp": ts, "trigger": trigger, "waypoint": waypoint,
            "latitude": px["latitude"] if has_gps else None,
            "longitude": px["longitude"] if has_gps else None,
            "altitude_rel_m": px.get("relative_altitude"), "altitude_amsl_m": px.get("altitude"),
            "gps_fix": px.get("gps_fix"), "satellites": px.get("satellites"),
            "flight_mode": px.get("flight_mode"),
            "nh3_ppm": nh3.get("ppm"), "nh3_min": nh3.get("ppm_min"), "nh3_max": nh3.get("ppm_max"),
            "nh3_level": nh3.get("level"), "nh3_alarm": is_alarm(nh3.get("ppm")),
            "nh3_source": nh3.get("source"), "nh3_samples": nh3.get("samples"),
            "adc_volts": nh3.get("adc_volts"), "rs_ohms": nh3.get("rs_ohms"), "ratio": nh3.get("ratio"),
            "photo": photo, "corrosion": bool(detections),
            "corrosion_class": best["class"] if best else None,
            "corrosion_confidence": best["confidence"] if best else None,
            "detections": detections, "image": image, "image_raw": image_raw,
            "note": "; ".join(notes),
        }
        store.add_inspection(rec)

        if nh3.get("ppm") is not None and not nh3.get("warming_up"):
            store.add_nh3({"timestamp": ts, "latitude": rec["latitude"], "longitude": rec["longitude"],
                           "altitude_rel_m": rec["altitude_rel_m"], "nh3": nh3["ppm"],
                           "level": nh3["level"], "kind": "inspection", "source": nh3.get("source"),
                           "gps_fix": px.get("gps_fix"), "satellites": px.get("satellites"),
                           "adc_volts": nh3.get("adc_volts"), "rs_ohms": nh3.get("rs_ohms"),
                           "ratio": nh3.get("ratio"), "inspection_id": n})
        if detections:
            self._record_corrosion(detections, image, px if has_gps else {}, ts, "inspection", n, waypoint)

        ppm = nh3.get("ppm")
        txt = f"Inspection #{n} done ({label}): NH3 {ppm:.1f} ppm" if ppm is not None else f"Inspection #{n} done ({label}): NH3 --"
        if detections:
            txt += f", corrosion: {best['class']} {best['confidence'] * 100:.0f}%"
        events.add(txt, "danger" if rec["nh3_alarm"] or detections else "success")

    def _record_corrosion(self, detections, image, gps, ts, source, inspection_id=None, waypoint=None):
        best = max(detections, key=lambda d: d["confidence"])
        ev = {"id": datetime.now().strftime("%Y%m%d%H%M%S%f"), "timestamp": ts, "image": image,
              "class": best["class"], "confidence": best["confidence"], "detections": detections,
              "source": source, "inspection_id": inspection_id, "waypoint": waypoint,
              "gps_valid": bool(gps), "latitude": gps.get("latitude"), "longitude": gps.get("longitude"),
              "altitude": gps.get("relative_altitude"), "gps_fix": gps.get("gps_fix"),
              "satellites": gps.get("satellites")}
        self.store.add_corrosion(ev)
        self.camera_status.update(corrosion_detected=True, detections=detections,
                                  latest_class=best["class"], latest_confidence=best["confidence"],
                                  latest_image=image, timestamp=ts)

    # ------------------------------------------------------------ continuous NH3
    def _nh3_survey(self):
        while True:
            try:
                r = self.sensor.read_once()
                ts = now_iso()
                self.latest_nh3 = dict(r, timestamp=ts)
                px = self.pixhawk.snapshot()
                mtype = self.store.mission_type()
                record = mtype != "corrosion_survey" or config.NH3_DURING_CORROSION
                if record and r.get("ppm") is not None and not r.get("warming_up") and gps_valid(px):
                    if self._should_store(px, r):
                        self.store.add_nh3({
                            "timestamp": ts, "latitude": px["latitude"], "longitude": px["longitude"],
                            "altitude_rel_m": px.get("relative_altitude"), "nh3": r["ppm"],
                            "level": r["level"], "kind": "survey", "source": r.get("source"),
                            "gps_fix": px.get("gps_fix"), "satellites": px.get("satellites"),
                            "adc_volts": r.get("adc_volts"), "rs_ohms": r.get("rs_ohms"),
                            "ratio": r.get("ratio")})
            except Exception as e:
                print("[NH3 SURVEY ERROR]", e)
            time.sleep(config.NH3_SAMPLE_INTERVAL)

    def _should_store(self, px, r):
        """Avoid thousands of identical points while the drone sits still."""
        last = self._last_survey_point
        now = time.time()
        moved = last is None or (distance_m(last["lat"], last["lon"], px["latitude"], px["longitude"]) or 0) >= 1.0
        changed = last is None or r["level"] != last["level"] or is_alarm(r["ppm"])
        if moved or changed or now - last["t"] >= 10:
            self._last_survey_point = {"lat": px["latitude"], "lon": px["longitude"],
                                       "level": r["level"], "t": now}
            return True
        return False

    # ------------------------------------------------------------ corrosion mission camera
    def _camera_survey(self):
        if not self.camera.available:
            self.camera_status.update(camera_connected=False, error=self.camera.error)
        while True:
            try:
                px = self.pixhawk.snapshot()
                active = (self.camera.available and self.store.mission_type() == "corrosion_survey"
                          and not self.running and self._on_route(px))
                self.camera_status["active"] = active
                if not active:
                    time.sleep(1)
                    continue
                self._check_one_photo()
            except Exception as e:
                self.camera_status.update(camera_connected=False, error=str(e))
                print("[CAMERA ERROR]", e)
            time.sleep(config.CAMERA_INTERVAL)

    @staticmethod
    def _on_route(px):
        """Only photograph while inspecting: not on the ground, not during take-off,
        return-to-launch or landing. Pilot-flown modes (LOITER etc.) are allowed."""
        if not config.CAMERA_ONLY_WHEN_ARMED:
            return True
        if not px.get("armed") or px.get("flight_mode") in ("RTL", "SMART_RTL", "AUTO_RTL", "LAND"):
            return False
        if (px.get("relative_altitude") or 0) < config.CAMERA_MIN_ALT_M:
            return False
        if px.get("flight_mode") == "AUTO":
            return (px.get("last_reached_seq") or 0) >= 1      # take-off item finished
        return True

    def _check_one_photo(self):
        st = self.camera_status
        tmp = os.path.join(self.store.image_dir(), "_tmp_survey.jpg")
        ok, err = self.camera.capture(tmp)
        ts = now_iso()
        if not ok:
            st.update(camera_connected=False, error=err)
            return
        st.update(camera_connected=True, last_capture=ts, error=None)
        if not self.camera.yolo_available:
            st["error"] = "YOLO model unavailable"
            self._delete(tmp)
            return

        px = self.pixhawk.snapshot()
        gps = px if gps_valid(px) else {}
        a = self.camera.analyse(tmp)
        st["stats"]["photos"] += 1
        st["stats"]["rejected"] += len(a["rejected"]) if a["result"] != "no_pipe" else 0
        st["last_result"] = a["result"]
        st["pipe_check"] = a["pipe_check"]

        if a["result"] == "no_pipe":
            st["stats"]["no_pipe"] += 1
            st.update(corrosion_detected=False, detections=[])
            self._delete(tmp)
            return

        log = {"timestamp": ts, "latitude": gps.get("latitude"), "longitude": gps.get("longitude"),
               "altitude_rel_m": gps.get("relative_altitude"), "pipes": len(a["pipes"]),
               "corrosion_class": None, "corrosion_confidence": None, "image": None}
        if a["result"] == "pipe_ok":
            st["stats"]["pipe_ok"] += 1
            st.update(corrosion_detected=False, detections=[])
            self.store.add_pipe_check(dict(log, result="ok"))
            self._delete(tmp)
            return

        # corrosion on a pipe -> save the evidence
        best = max(a["corrosion"], key=lambda d: d["confidence"])
        name = timestamp_name("corrosion")
        self.camera.save_geotagged(tmp, os.path.join(self.store.image_dir(), name), gps, ts,
                                   f"Corrosion inspection  |  {best['class']} {best['confidence'] * 100:.0f}%",
                                   image=a["annotated"])
        url = self.store.image_url(name)
        st["stats"]["corrosion"] += 1
        self._record_corrosion(a["corrosion"], url, gps, ts, "survey")
        self.store.add_pipe_check(dict(log, result="corrosion", corrosion_class=best["class"],
                                       corrosion_confidence=best["confidence"], image=url))
        events.add(f"CORROSION on pipe: {best['class']} {best['confidence'] * 100:.0f}% "
                   f"at {gps.get('latitude', 0) or 0:.6f}, {gps.get('longitude', 0) or 0:.6f}", "danger")
        self._delete(tmp)

    @staticmethod
    def _delete(path):
        try:
            os.remove(path)
        except OSError:
            pass
