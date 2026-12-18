"""Válaszidő-mérés: a robot_config.json "debug.latency_log" kapcsolójával indítható.

Bekapcsolva minden mérési pont egy sort ír a ~/minirobot_latency.log fájlba:
    <monoton idő mp-ben> <TAB> <esemény> <TAB> <kiegészítő adatok JSON-ban>
A monoton óra a rendszeren közös, így az asr_node, az agent és a tts_node sorai összevethetők.
Váltott beszédnél egyszerre egy kérdés van úton, ezért az események időrendje megadja az összetartozást.
"""

import json
import os
import threading
import time

LOG_PATH = os.path.expanduser("~/minirobot_latency.log")
_CONFIG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "robot_config.json")
_lock = threading.Lock()


def _read_enabled() -> bool:
    try:
        with open(_CONFIG_PATH, "r", encoding="utf-8") as f:
            return bool(json.load(f).get("debug", {}).get("latency_log", False))
    except (OSError, ValueError):
        return False


ENABLED = _read_enabled()


def mark(event: str, t: float = None, **extra):
    """Egy mérési pont naplózása. t: az esemény ideje (time.monotonic()), ha nem most történt."""
    if not ENABLED:
        return
    line = f"{time.monotonic() if t is None else t:.3f}\t{event}\t{json.dumps(extra, ensure_ascii=False)}\n"
    with _lock, open(LOG_PATH, "a", encoding="utf-8") as f:
        f.write(line)
