"""
NH3 measurement (FR3)
=====================
MQ-137 analog output -> 10k/10k divider -> ADS1115 A0 -> Raspberry Pi (I2C 0x48)

    ADC voltage  ->  module voltage (x divider)  ->  sensor resistance Rs
    ->  Rs / R0  ->  calibration curve  ->  NH3 concentration (ppm)

    Rs  = RL * (Vc - Vout) / Vout
    ppm = A * (Rs/R0) ** B
"""
import math
import random
import threading
import time

import config

try:
    from smbus2 import SMBus
except ImportError:          # smbus2 missing (e.g. on a laptop)
    SMBus = None


# ---------------------------------------------------------------------------
# ADS1115 (direct I2C, no extra library needed except smbus2)
# ---------------------------------------------------------------------------
_PGA_BITS = {6.144: 0, 4.096: 1, 2.048: 2, 1.024: 3, 0.512: 4, 0.256: 5}


class ADS1115:
    REG_CONVERSION = 0x00
    REG_CONFIG = 0x01

    def __init__(self, bus=1, address=0x48, gain_volts=4.096):
        if SMBus is None:
            raise RuntimeError("smbus2 is not installed (pip install smbus2)")
        self.address = address
        self.gain_volts = gain_volts
        self.pga = _PGA_BITS[gain_volts]
        self.bus = SMBus(bus)
        self.lock = threading.Lock()
        self.read_voltage(config.ADS1115_CHANNEL)   # raises if the chip is not present

    def read_voltage(self, channel=0):
        # Single-shot, single-ended AINx vs GND, 128 samples/s, comparator off
        cfg = (0x8000                       # start a conversion
               | ((0x4 + channel) << 12)    # MUX: AINx vs GND
               | (self.pga << 9)            # gain
               | (1 << 8)                   # single-shot mode
               | (0x4 << 5)                 # 128 SPS
               | 0x3)                       # comparator disabled
        with self.lock:
            self.bus.write_i2c_block_data(self.address, self.REG_CONFIG, [cfg >> 8, cfg & 0xFF])
            deadline = time.time() + 0.1
            while time.time() < deadline:   # wait for conversion to finish (OS bit = 1)
                time.sleep(0.009)
                hi, lo = self.bus.read_i2c_block_data(self.address, self.REG_CONFIG, 2)
                if hi & 0x80:
                    break
            hi, lo = self.bus.read_i2c_block_data(self.address, self.REG_CONVERSION, 2)
        raw = (hi << 8) | lo
        if raw > 0x7FFF:
            raw -= 0x10000
        return raw * self.gain_volts / 32768.0


# ---------------------------------------------------------------------------
# Conversion: voltage -> Rs -> ratio -> ppm
# ---------------------------------------------------------------------------
def adc_to_reading(adc_volts):
    """Convert one ADS1115 voltage into all intermediate values and ppm."""
    vout = adc_volts * config.NH3_DIVIDER_RATIO
    result = {"adc_volts": round(adc_volts, 4), "sensor_volts": round(vout, 4),
              "rs_ohms": None, "ratio": None, "ppm": None, "error": None}
    if vout <= 0.01:
        result["error"] = "Sensor output ~0 V (check wiring / heater power)"
        return result
    if vout >= config.MQ137_SUPPLY_VOLTS:
        vout = config.MQ137_SUPPLY_VOLTS - 0.001
    rs = config.MQ137_RL_OHMS * (config.MQ137_SUPPLY_VOLTS - vout) / vout
    ratio = rs / config.MQ137_R0_OHMS
    ppm = config.NH3_CAL_A * (ratio ** config.NH3_CAL_B)
    ppm = max(0.0, min(ppm, config.NH3_MAX_PPM))
    result.update(rs_ohms=round(rs, 1), ratio=round(ratio, 4), ppm=round(ppm, 2))
    return result


def nh3_level(ppm):
    """safe < alarm <= caution < danger"""
    if ppm is None:
        return "unknown"
    if ppm >= config.NH3_DANGER_PPM:
        return "danger"
    if ppm >= config.NH3_ALARM_PPM:
        return "caution"
    return "safe"


def is_alarm(ppm):
    return ppm is not None and ppm >= config.NH3_ALARM_PPM


# ---------------------------------------------------------------------------
# Simulated gas field (demo / testing only)
# Every ground sensor that currently reports gas acts as a leak source: the
# simulated plume is centred a few metres from the sensor (the real leak point)
# with a peak about 1.6 x the sensor reading, so the drone's map can show where
# the leak actually is. With no reporting sensors only background (2-8 ppm).
# ---------------------------------------------------------------------------
class SimulatedField:
    SIGMA_M = 8.0

    def __init__(self):
        self.sources = lambda: []          # set by app.py: [(lat, lon, ppm), ...]

    def ppm_at(self, lat, lon):
        ppm = random.uniform(2.0, 6.0)
        if lat is None or lon is None:
            return round(ppm, 2)
        for slat, slon, sppm in self.sources():
            if not sppm or sppm < 10:
                continue
            clat = slat + 4 / 111320.0                                   # leak 4 m N, 6 m E of sensor
            clon = slon + 6 / (111320.0 * math.cos(math.radians(slat)))
            dy = (lat - clat) * 111320.0
            dx = (lon - clon) * 111320.0 * math.cos(math.radians(lat))
            ppm += 1.6 * sppm * math.exp(-(dx * dx + dy * dy) / (2 * self.SIGMA_M ** 2))
        return round(max(0.0, ppm + random.uniform(-1.0, 1.0)), 2)


# ---------------------------------------------------------------------------
# Public sensor object
# ---------------------------------------------------------------------------
class NH3Sensor:
    def __init__(self, gps_getter):
        """gps_getter() -> dict with latitude/longitude (used by the simulator)."""
        self.gps_getter = gps_getter
        self.adc = None
        self.source = "simulated"
        self.error = None
        self.start_time = time.time()
        self.sim = SimulatedField()

        if config.DEMO_MODE or config.NH3_SOURCE == "simulated":
            self.source = "simulated"
        else:
            try:
                self.adc = ADS1115(config.ADS1115_I2C_BUS, config.ADS1115_ADDRESS,
                                   config.ADS1115_GAIN_VOLTS)
                self.source = "sensor"
                print(f"[NH3] ADS1115 found at 0x{config.ADS1115_ADDRESS:02X} - using MQ-137")
            except Exception as e:
                self.error = f"ADS1115 not available: {e}"
                if config.NH3_SOURCE == "sensor":
                    self.source = "unavailable"
                    print("[NH3]", self.error)
                else:
                    self.source = "simulated"
                    print("[NH3]", self.error, "- using SIMULATED values")
        if self.source == "simulated":
            self.start_time -= config.NH3_WARMUP_SECONDS   # no warm-up for simulation

    @property
    def simulated(self):
        return self.source == "simulated"

    def warmup_remaining(self):
        return max(0, int(config.NH3_WARMUP_SECONDS - (time.time() - self.start_time)))

    def ready(self):
        return self.source in ("sensor", "simulated") and self.warmup_remaining() == 0

    def read_once(self):
        """One reading -> dict(ppm, level, adc_volts, sensor_volts, rs_ohms, ratio, ...)."""
        if self.source == "sensor":
            try:
                reading = adc_to_reading(self.adc.read_voltage(config.ADS1115_CHANNEL))
                self.error = reading["error"]
            except Exception as e:
                self.error = f"ADS1115 read failed: {e}"
                reading = {"ppm": None, "error": self.error}
        elif self.source == "simulated":
            gps = self.gps_getter() or {}
            reading = {"ppm": self.sim.ppm_at(gps.get("latitude"), gps.get("longitude")),
                       "adc_volts": None, "sensor_volts": None, "rs_ohms": None,
                       "ratio": None, "error": None}
        else:
            reading = {"ppm": None, "error": self.error}
        reading["level"] = nh3_level(reading.get("ppm"))
        reading["source"] = self.source
        reading["warming_up"] = not self.ready()
        return reading

    def read_average(self, samples, gap):
        """Average several readings (used at inspection points)."""
        values, last = [], None
        for i in range(samples):
            last = self.read_once()
            if last.get("ppm") is not None:
                values.append(last["ppm"])
            if i < samples - 1:
                time.sleep(gap)
        if not values:
            return last or {"ppm": None, "level": "unknown"}
        avg = sum(values) / len(values)
        out = dict(last)
        out.update(ppm=round(avg, 2), ppm_min=round(min(values), 2),
                   ppm_max=round(max(values), 2), samples=len(values),
                   level=nh3_level(avg))
        return out
