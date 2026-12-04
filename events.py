"""Small shared event log shown on the dashboard (mission events, inspections, alarms)."""
import threading
from collections import deque
from datetime import datetime

_events = deque(maxlen=60)
_lock = threading.Lock()
_counter = 0


def add(text, kind="info"):
    """kind: info | success | warning | danger | autopilot"""
    global _counter
    with _lock:
        _counter += 1
        _events.appendleft({"id": _counter, "time": datetime.now().isoformat(timespec="seconds"),
                            "text": str(text), "kind": kind})
    print(f"[EVENT] {text}")


def recent(limit=25):
    with _lock:
        return list(_events)[:limit]
