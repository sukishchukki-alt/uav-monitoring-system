"""
MQ-137 calibration helper (FR3)
===============================
Run on the Raspberry Pi from the project folder (stop app.py first, both use I2C):

  1) Measure R0 in CLEAN AIR (outdoors, sensor warmed up for 15+ minutes):
         python3 tools/calibrate_nh3.py r0
     -> copy the printed MQ137_R0_OHMS value into config.py

  2) Watch live values (voltage, Rs, Rs/R0, ppm):
         python3 tools/calibrate_nh3.py live

  3) Fit your own calibration curve from known concentrations:
         python3 tools/calibrate_nh3.py fit  10:1.45  25:0.98  50:0.74
     (each pair = known_ppm:measured_Rs/R0 ratio)
     -> copy the printed NH3_CAL_A and NH3_CAL_B into config.py
"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config                                   # noqa: E402
from nh3_sensor import ADS1115, adc_to_reading  # noqa: E402


def open_adc():
    return ADS1115(config.ADS1115_I2C_BUS, config.ADS1115_ADDRESS, config.ADS1115_GAIN_VOLTS)


def measure_r0(seconds=60):
    adc = open_adc()
    print(f"Measuring Rs in clean air for {seconds} s ... keep the sensor away from any ammonia.")
    values = []
    end = time.time() + seconds
    while time.time() < end:
        r = adc_to_reading(adc.read_voltage(config.ADS1115_CHANNEL))
        if r["rs_ohms"]:
            values.append(r["rs_ohms"])
            print(f"  ADC {r['adc_volts']:.4f} V | sensor {r['sensor_volts']:.4f} V | Rs {r['rs_ohms']:.0f} ohm", end="\r")
        time.sleep(0.5)
    print()
    if not values:
        print("No valid readings - check wiring and heater power.")
        return
    rs = sum(values) / len(values)
    r0 = rs / config.NH3_CLEAN_AIR_RATIO
    print(f"\nAverage Rs in clean air = {rs:.0f} ohm  ({len(values)} readings)")
    print(f"Clean-air Rs/R0 ratio    = {config.NH3_CLEAN_AIR_RATIO}")
    print("\nPut this in config.py:")
    print(f"    MQ137_R0_OHMS = {r0:.0f}")


def live():
    adc = open_adc()
    print("Live MQ-137 values (Ctrl+C to stop)")
    print(f"R0 = {config.MQ137_R0_OHMS:.0f} ohm | curve: ppm = {config.NH3_CAL_A} * (Rs/R0)^{config.NH3_CAL_B}")
    while True:
        r = adc_to_reading(adc.read_voltage(config.ADS1115_CHANNEL))
        if r["error"]:
            print(r["error"])
        else:
            print(f"ADC {r['adc_volts']:.4f} V | sensor {r['sensor_volts']:.4f} V | "
                  f"Rs {r['rs_ohms']:>8.0f} ohm | Rs/R0 {r['ratio']:.3f} | NH3 {r['ppm']:.1f} ppm")
        time.sleep(1)


def fit(pairs):
    """Least-squares fit of log(ppm) = log(A) + B*log(ratio)."""
    pts = []
    for p in pairs:
        ppm, ratio = (float(x) for x in p.split(":"))
        pts.append((math.log(ratio), math.log(ppm)))
    if len(pts) < 2:
        print("Need at least 2 points, e.g.  fit 10:1.45 50:0.74")
        return
    n = len(pts)
    mx = sum(x for x, _ in pts) / n
    my = sum(y for _, y in pts) / n
    b = sum((x - mx) * (y - my) for x, y in pts) / sum((x - mx) ** 2 for x, _ in pts)
    a = math.exp(my - b * mx)
    ss_tot = sum((y - my) ** 2 for _, y in pts)
    ss_res = sum((y - (math.log(a) + b * x)) ** 2 for x, y in pts)
    r2 = 1 - ss_res / ss_tot if ss_tot else 1.0
    print(f"ppm = {a:.4f} * (Rs/R0) ^ {b:.4f}     (R^2 = {r2:.4f})")
    print("\nPut this in config.py:")
    print(f"    NH3_CAL_A = {a:.4f}")
    print(f"    NH3_CAL_B = {b:.4f}")


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "live"
    if cmd == "r0":
        measure_r0(int(sys.argv[2]) if len(sys.argv) > 2 else 60)
    elif cmd == "fit":
        fit(sys.argv[2:])
    else:
        try:
            live()
        except KeyboardInterrupt:
            pass
