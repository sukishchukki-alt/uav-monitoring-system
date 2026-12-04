"""
GROUND SENSOR SIMULATOR - run on your laptop
============================================
Pretends to be the ESP32 + MQ-137 ground sensor nodes. Every few seconds it
sends each sensor's NH3 reading to the drone's dashboard exactly like a real
ESP32 node would:   POST http://<pi>:5000/api/ground-sensor/report
                    {"sensor_id": "S1", "ppm": 4.2}

Needs only standard Python 3 (no pip installs). Usage:

    python ground_sensor_sim.py --server http://192.168.1.50:5000
    python ground_sensor_sim.py --server http://localhost:5000 --leak S2

Commands while it runs (type and press Enter):
    leak S2        start a gas leak at sensor S2 (rises to 45 ppm)
    leak S2 70     leak with a different final value
    stop S2        stop the leak at S2 (value falls back to normal)
    stop all       stop every leak
    list           show sensors
    quit           exit
"""
import argparse
import json
import random
import threading
import time
import urllib.error
import urllib.request

INTERVAL = 5            # seconds between reports (ESP32 nodes would do the same)
NORMAL = (2.0, 7.0)     # clean-air range in ppm


def post(server, sensor_id, ppm):
    data = json.dumps({"sensor_id": sensor_id, "ppm": round(ppm, 1)}).encode()
    req = urllib.request.Request(server.rstrip("/") + "/api/ground-sensor/report", data=data,
                                 headers={"Content-Type": "application/json"}, method="POST")
    with urllib.request.urlopen(req, timeout=5) as r:
        return json.loads(r.read().decode())


def get_sensors(server):
    with urllib.request.urlopen(server.rstrip("/") + "/api/ground-sensors", timeout=5) as r:
        data = json.loads(r.read().decode())
    return {s["id"]: s for s in data["sensors"]}, data.get("alarm_ppm")


class Simulator:
    def __init__(self, server):
        self.server = server
        self.sensors, self.alarm_ppm = get_sensors(server)
        self.value = {sid: random.uniform(*NORMAL) for sid in self.sensors}
        self.target = {}            # sensor id -> leak ppm
        self.running = True
        self.lock = threading.Lock()

    def step(self, sid):
        v = self.value[sid]
        if sid in self.target:
            v += (self.target[sid] - v) * 0.35 + random.uniform(-1.5, 1.5)       # rising gas
        else:
            v += (random.uniform(*NORMAL) - v) * 0.5                             # clean air
        self.value[sid] = max(0.0, v)
        return self.value[sid]

    def loop(self):
        while self.running:
            parts = []
            for sid in self.sensors:
                with self.lock:
                    v = self.step(sid)
                try:
                    r = post(self.server, sid, v)
                    tag = " ALARM" if r.get("alarm") else ""
                except (urllib.error.URLError, OSError) as e:
                    tag = f" (send failed: {e})"
                parts.append(f"{sid} {v:5.1f} ppm{tag}")
            print(f"[{time.strftime('%H:%M:%S')}] " + " | ".join(parts))
            time.sleep(INTERVAL)

    def command(self, line):
        p = line.strip().split()
        if not p:
            return
        cmd = p[0].lower()
        with self.lock:
            if cmd == "leak" and len(p) >= 2:
                sid = p[1].upper()
                if sid not in self.sensors:
                    print("Unknown sensor. Sensors:", ", ".join(self.sensors))
                    return
                self.target[sid] = float(p[2]) if len(p) > 2 else 45.0
                print(f">>> LEAK started at {sid} ({self.sensors[sid]['name']}) -> {self.target[sid]} ppm. "
                      f"Alarm level on the drone: {self.alarm_ppm} ppm")
            elif cmd == "stop" and len(p) >= 2:
                if p[1].lower() == "all":
                    self.target.clear()
                else:
                    self.target.pop(p[1].upper(), None)
                print(">>> leak stopped")
            elif cmd == "list":
                for s in self.sensors.values():
                    print(f"  {s['id']}: {s['name']}  ({s['latitude']:.6f}, {s['longitude']:.6f})"
                          + ("  LEAKING" if s['id'] in self.target else ""))
            elif cmd in ("quit", "exit", "q"):
                self.running = False
            else:
                print("Commands: leak S1 [ppm] | stop S1 | stop all | list | quit")


def main():
    ap = argparse.ArgumentParser(description="Ground NH3 sensor simulator (ESP32 nodes)")
    ap.add_argument("--server", default="http://localhost:5000", help="dashboard address, e.g. http://192.168.1.50:5000")
    ap.add_argument("--leak", help="start with a leak at this sensor, e.g. S2")
    ap.add_argument("--ppm", type=float, default=45.0, help="leak value (default 45)")
    args = ap.parse_args()
    try:
        sim = Simulator(args.server)
    except (urllib.error.URLError, OSError) as e:
        print(f"Cannot reach the dashboard at {args.server}: {e}")
        print("Is app.py running? Is the laptop on the same Wi-Fi as the Raspberry Pi?")
        return
    print(f"Connected to {args.server}. Sensors: {', '.join(sim.sensors)}. "
          f"Sending readings every {INTERVAL} s.")
    print("Type  leak S1  to simulate a gas leak,  stop S1  to end it,  quit  to exit.\n")
    if args.leak:
        sim.command(f"leak {args.leak} {args.ppm}")
    threading.Thread(target=sim.loop, daemon=True).start()
    try:
        while sim.running:
            sim.command(input())
    except (KeyboardInterrupt, EOFError):
        pass
    sim.running = False
    print("Simulator stopped.")


if __name__ == "__main__":
    main()
