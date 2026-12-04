"""
Camera Module 3 + YOLOv8: pipe check + corrosion detection
==========================================================
analyse(photo):
    1. Is there a PIPE in the photo?          (class "pipe" in the corrosion model,
                                               or a separate pipe model)
    2. Is there CORROSION on that pipe?       (a corrosion box must overlap a pipe box)
    -> result "no_pipe" | "pipe_ok" | "corrosion"

save_geotagged(): saves the photo with a GPS/time banner on the image and the GPS
position + time in the JPEG EXIF data (Google Photos, QGIS, exiftool, Windows ...).
"""
import os
import random
import shutil
import subprocess
import threading
from datetime import datetime

import config

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
    np = None

try:
    from PIL import Image
except ImportError:
    Image = None

try:
    from ultralytics import YOLO
except ImportError:
    YOLO = None

DEMO_CLASSES = ["corrosion", "moderate corrosion", "rust", "severe corrosion"]
COLOR_PIPE = (235, 140, 30)        # BGR blue
COLOR_CORROSION = (0, 0, 230)      # red
COLOR_REJECTED = (150, 150, 150)   # grey: rust that is not on a pipe


def _load_model(path, label):
    if YOLO is None:
        print(f"[YOLO] ultralytics not installed - {label} disabled")
        return None
    if not path or not os.path.exists(path):
        print(f"[YOLO] {label} file not found: {path}")
        return None
    try:
        m = YOLO(path)
        print(f"[YOLO] {label} loaded: {path}  classes={list(m.names.values())}")
        return m
    except Exception as e:
        print(f"[YOLO] {label} error:", e)
        return None


def overlap_fraction(box, other):
    """Fraction of `box` area that lies inside `other` (boxes = x1,y1,x2,y2)."""
    x1, y1 = max(box[0], other[0]), max(box[1], other[1])
    x2, y2 = min(box[2], other[2]), min(box[3], other[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    area = max(1e-6, (box[2] - box[0]) * (box[3] - box[1]))
    return inter / area


class Camera:
    def __init__(self):
        self.lock = threading.Lock()          # only one capture at a time
        self.cmd = None
        self.error = None
        self.demo = config.DEMO_MODE
        self._demo_truth = {}

        if not self.demo:
            for name in ("rpicam-still", "libcamera-still"):
                if shutil.which(name):
                    self.cmd = name
                    break
            if self.cmd is None:
                self.error = "rpicam-still not found"

        self.model = _load_model(config.MODEL_PATH, "corrosion model")
        self.pipe_model = _load_model(config.PIPE_MODEL_PATH, "pipe model") if config.PIPE_MODEL_PATH else None

    # ------------------------------------------------------------ status
    @property
    def available(self):
        return self.demo or self.cmd is not None

    @property
    def yolo_available(self):
        return self.model is not None or self.demo

    @property
    def pipe_check_active(self):
        """True when the pipe check can really run (pipe class or pipe model present)."""
        if not config.PIPE_CHECK:
            return False
        if self.demo and self.model is None:
            return True
        if self.pipe_model is not None:
            return True
        return self.model is not None and config.PIPE_CLASS_NAME in self.model.names.values()

    def pipe_check_note(self):
        if not config.PIPE_CHECK:
            return "Pipe check switched off (PIPE_CHECK = False)"
        if self.pipe_check_active:
            return "Pipe check active"
        return ("Pipe check NOT available: model has no 'pipe' class and no PIPE_MODEL_PATH. "
                "All photos are checked for corrosion.")

    # ------------------------------------------------------------ capture
    def capture(self, path):
        """Take one photo. Returns (ok, error_message)."""
        with self.lock:
            if self.demo:
                return self._demo_capture(path)
            if self.cmd is None:
                return False, self.error
            cmd = [self.cmd, "-n", "-t", "100", "--width", str(config.CAMERA_WIDTH),
                   "--height", str(config.CAMERA_HEIGHT), "--quality", str(config.CAMERA_QUALITY),
                   "-o", path]
            try:
                r = subprocess.run(cmd, capture_output=True, text=True, timeout=15)
            except Exception as e:
                return False, str(e)
            if r.returncode != 0 or not os.path.exists(path):
                return False, (r.stderr or "").strip()[-300:] or "Camera capture failed"
            return True, None

    # ------------------------------------------------------------ YOLO
    @staticmethod
    def _run(model, path, conf):
        dets = []
        for r in model(path, conf=conf, verbose=False):
            if r.boxes is None:
                continue
            for box in r.boxes:
                cls_id = int(box.cls[0])
                dets.append({"class": r.names.get(cls_id, str(cls_id)),
                             "confidence": round(float(box.conf[0]), 4),
                             "box": [round(float(v), 1) for v in box.xyxy[0].tolist()]})
        return dets

    def analyse(self, path):
        """Pipe check + corrosion detection on one photo."""
        if self.model is None and self.demo:
            pipes, corrosion = self._demo_truth.pop(path, ([], []))
        elif self.model is not None:
            all_dets = self._run(self.model, path, min(config.CORROSION_CONFIDENCE, config.PIPE_CONFIDENCE))
            corrosion = [d for d in all_dets if d["class"] != config.PIPE_CLASS_NAME
                         and d["confidence"] >= config.CORROSION_CONFIDENCE]
            if self.pipe_model is not None:
                pipes = self._run(self.pipe_model, path, config.PIPE_CONFIDENCE)
                for p in pipes:
                    p["class"] = config.PIPE_CLASS_NAME
            else:
                pipes = [d for d in all_dets if d["class"] == config.PIPE_CLASS_NAME
                         and d["confidence"] >= config.PIPE_CONFIDENCE]
        else:
            return {"result": "error", "pipes": [], "corrosion": [], "rejected": [], "annotated": None,
                    "pipe_check": False}

        check = self.pipe_check_active
        if check:
            if not pipes:
                return {"result": "no_pipe", "pipes": [], "corrosion": [], "rejected": corrosion,
                        "annotated": None, "pipe_check": True}
            valid, rejected = [], []
            for c in corrosion:
                best = max(overlap_fraction(c["box"], p["box"]) for p in pipes)
                (valid if best >= config.CORROSION_ON_PIPE_MIN_OVERLAP else rejected).append(c)
        else:
            valid, rejected = corrosion, []

        result = "corrosion" if valid else "pipe_ok"
        annotated = self._draw(path, pipes, valid, rejected) if valid else None
        return {"result": result, "pipes": pipes, "corrosion": valid, "rejected": rejected,
                "annotated": annotated, "pipe_check": check}

    def detect(self, path):
        """Manual inspection: (corrosion detections, annotated image)."""
        a = self.analyse(path)
        return a["corrosion"], a["annotated"]

    @staticmethod
    def _draw(path, pipes, valid, rejected):
        if cv2 is None:
            return None
        img = cv2.imread(path)
        if img is None:
            return None
        h, w = img.shape[:2]
        s = max(0.6, w / 1600)
        th = max(2, int(3 * s))

        def box(d, color, label):
            x1, y1, x2, y2 = (int(v) for v in d["box"])
            cv2.rectangle(img, (x1, y1), (x2, y2), color, th)
            cv2.putText(img, label, (x1, max(20, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.7 * s, color,
                        max(1, int(2 * s)), cv2.LINE_AA)
        for d in pipes:
            box(d, COLOR_PIPE, f"pipe {d['confidence']:.2f}")
        for d in rejected:
            box(d, COLOR_REJECTED, f"{d['class']} (not on pipe)")
        for d in valid:
            box(d, COLOR_CORROSION, f"{d['class']} {d['confidence']:.2f}")
        return img

    # ------------------------------------------------------------ geotagging
    def save_geotagged(self, src_path, dest_path, gps, timestamp, label, image=None):
        """Save a copy of the photo with a GPS/time banner + EXIF GPS tags."""
        lat, lon = gps.get("latitude"), gps.get("longitude")
        pos = f"{lat:.6f}, {lon:.6f}" if lat is not None and lon is not None else "NO GPS FIX"
        alt = gps.get("relative_altitude")
        alt_txt = f"Alt {alt:.1f} m" if alt is not None else "Alt --"
        line = f"{label}  |  {pos}  |  {alt_txt}  |  {timestamp.replace('T', ' ')}"
        if cv2 is not None:
            img = image if image is not None else cv2.imread(src_path)
            if img is not None:
                h, w = img.shape[:2]
                scale = max(0.5, w / 1600)
                bar = int(46 * scale)
                img = img.copy()
                cv2.rectangle(img, (0, h - bar), (w, h), (0, 0, 0), -1)
                cv2.putText(img, line, (int(12 * scale), h - int(14 * scale)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.75 * scale, (255, 255, 255),
                            max(1, int(2 * scale)), cv2.LINE_AA)
                cv2.imwrite(dest_path, img, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not os.path.exists(dest_path):
            shutil.copyfile(src_path, dest_path)
        self._write_exif(dest_path, gps, timestamp, label)

    @staticmethod
    def _write_exif(path, gps, timestamp, label):
        """Store GPS position + time inside the JPEG (EXIF) using Pillow."""
        if Image is None:
            return
        try:
            def dms(value):
                value = abs(value)
                d = int(value)
                m = int((value - d) * 60)
                sec = round((value - d - m / 60) * 3600, 3)
                return (float(d), float(m), sec)
            img = Image.open(path)
            img.load()
            exif = img.getexif()
            exif[0x010E] = label                                            # ImageDescription
            exif[0x0132] = timestamp.replace("-", ":").replace("T", " ")    # DateTime
            lat, lon = gps.get("latitude"), gps.get("longitude")
            if lat is not None and lon is not None:
                g = {1: "N" if lat >= 0 else "S", 2: dms(lat), 3: "E" if lon >= 0 else "W", 4: dms(lon)}
                if gps.get("altitude") is not None:
                    g[5] = 0 if gps["altitude"] >= 0 else 1
                    g[6] = round(abs(gps["altitude"]), 2)
                exif[0x8825] = g                                            # GPS IFD
            img.save(path, "JPEG", quality=92, exif=exif)
        except Exception as e:
            print("[EXIF] could not write GPS tags:", e)

    # ------------------------------------------------------------ demo only
    def _demo_capture(self, path):
        """Synthetic photo: 70% show a pipe, 20% of pipe photos have rust (demo only)."""
        if cv2 is None:
            return False, "opencv not installed (needed for demo images)"
        w, h = 1280, 720
        img = np.full((h, w, 3), (120, 150, 135), np.uint8)              # grass / ground
        noise = np.random.randint(0, 25, (h, w, 1), dtype=np.uint8)
        img = cv2.add(img, np.repeat(noise, 3, axis=2))
        pipes, rust = [], []
        if random.random() < 0.7:
            top, bottom = random.randint(200, 300), random.randint(440, 520)
            for y in range(top, bottom):                                    # shaded metal pipe
                t = (y - top) / (bottom - top)
                shade = int(120 + 110 * (1 - abs(t - 0.35) * 1.8))
                img[y, :] = (shade, shade, min(255, shade + 8))
            pipes.append({"class": "pipe", "confidence": round(random.uniform(0.75, 0.95), 4),
                          "box": [0, top, w - 1, bottom]})
            if random.random() < 0.2:
                for _ in range(random.randint(1, 2)):
                    cx, cy = random.randint(200, 1080), random.randint(top + 40, bottom - 40)
                    rx, ry = random.randint(50, 100), random.randint(25, 45)
                    cv2.ellipse(img, (cx, cy), (rx, ry), random.randint(0, 40), 0, 360, (30, 75, 150), -1)
                    cv2.ellipse(img, (cx + 10, cy - 5), (rx // 2, ry // 2), 0, 0, 360, (20, 50, 110), -1)
                    rust.append({"class": random.choice(DEMO_CLASSES),
                                 "confidence": round(random.uniform(0.35, 0.9), 4),
                                 "box": [cx - rx, cy - ry, cx + rx, cy + ry]})
        cv2.putText(img, "DEMO IMAGE (simulated camera)", (20, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (40, 40, 40), 2, cv2.LINE_AA)
        cv2.imwrite(path, img)
        self._demo_truth[path] = (pipes, rust)
        return True, None


def timestamp_name(prefix, ext="jpg"):
    return datetime.now().strftime(f"{prefix}_%Y%m%d_%H%M%S_%f.{ext}")
