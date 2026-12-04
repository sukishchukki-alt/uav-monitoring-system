"""Battery % estimate from voltage (3S LiPo, voltage-only power module)."""
import config

LIPO_CURVE = [(4.20, 100), (4.15, 95), (4.11, 90), (4.08, 85), (4.02, 80), (3.98, 75),
              (3.95, 70), (3.91, 65), (3.87, 60), (3.85, 55), (3.84, 50), (3.82, 45),
              (3.80, 40), (3.79, 35), (3.77, 30), (3.75, 25), (3.73, 20), (3.71, 15),
              (3.69, 10), (3.61, 5), (3.27, 0)]


def estimate_percent(voltage):
    if voltage is None or config.BATTERY_CELLS <= 0:
        return None
    v = voltage / config.BATTERY_CELLS
    if v >= LIPO_CURVE[0][0]:
        return 100
    if v <= LIPO_CURVE[-1][0]:
        return 0
    for (v_hi, p_hi), (v_lo, p_lo) in zip(LIPO_CURVE, LIPO_CURVE[1:]):
        if v_lo <= v <= v_hi:
            return int(round(p_lo + (v - v_lo) * (p_hi - p_lo) / (v_hi - v_lo)))
    return None


def level(percent):
    if percent is None:
        return "unknown"
    if percent < config.BATTERY_CRITICAL_PERCENT:
        return "critical"
    if percent < config.BATTERY_LOW_PERCENT:
        return "low"
    return "ok"


def from_snapshot(px):
    """(percent, estimated?) - Pixhawk's own % if available, else estimated from voltage."""
    if px.get("battery_remaining") is not None:
        return px["battery_remaining"], False
    pct = estimate_percent(px.get("battery_voltage_smooth"))
    return pct, pct is not None
