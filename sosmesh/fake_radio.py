"""Deterministic gateway-radio feed for testing the bridge and dashboard without hardware.

Scenario (positions in metres from the gateway): two SOS nodes (1, 2) can only reach the
relay (3); the relay can reach the gateway (0). Every node sends heartbeats; node 1 presses
SOS (with one retry) and node 2 presses SOS; later the relay fails, which cuts off both
SOS nodes. Output lines use the serial protocol of docs/SERIAL_PROTOCOL.md.
"""
import math
import time
from typing import Iterator, List, Tuple

from . import packet as pk
from .gps import to_latlon
from .models import Heartbeat, LinkStats, SosPacket

POS = {0: (0.0, 0.0), 1: (560.0, 110.0), 2: (570.0, -140.0), 3: (300.0, 0.0)}
RELAY = 3
BATTERY = {1: 85.0, 2: 60.0, 3: 90.0}


def link(a: int, b: int) -> LinkStats:
    d = max(1.0, math.dist(POS[a], POS[b]))
    return LinkStats(rssi=round(-40 - 30 * math.log10(d)), snr=round(10 - d / 20, 2),
                     delivery=round(max(0.0, min(1.0, 1 - d / 500)), 2))


def _neighbors(n: int) -> dict:
    allowed = {1: [3], 2: [3], 3: [1, 2]}[n]
    return {m: link(n, m) for m in allowed}


def scenario(period: float = 5.0, sos1: float = 3.2, sos2: float = 4.6, fail: float = 7.0,
             duration: float = 25.0) -> List[Tuple[float, str]]:
    """Time-ordered (seconds, serial line) events. sos1, sos2, fail, duration are in heartbeat periods."""
    tx = []                                                   # (time, node, kind, payload)
    k = 0
    while k * period < duration * period:
        for n, off in ((1, 0.5), (2, 1.0), (RELAY, 1.5)):
            tx.append((k * period + off, n, "hb", None))
        k += 1
    tx.append((sos1 * period, 1, "sos", SosPacket(1, 0, 0, "medical", *to_latlon(*POS[1]), 1.2, 9, 85.0,
                                                  frozenset({"child"}), "still")))
    tx.append((sos1 * period + period, 1, "retry", None))
    tx.append((sos2 * period, 2, "sos", SosPacket(2, 0, 0, "trapped", *to_latlon(*POS[2]), 1.2, 9, 60.0,
                                                  frozenset(), "moving")))
    tx.sort(key=lambda e: e[0])
    fail_t = fail * period
    seq = {1: 0, 2: 0, 3: 0}
    last_sos = {}
    events: List[Tuple[float, str]] = []

    def rx(t, raw, a, b):
        l = link(a, b)
        events.append((round(t, 3), f"RX {l.rssi:.0f} {l.snr:.2f} {raw.hex().upper()}"))

    for t, n, kind, payload in tx:
        if t >= fail_t and n == RELAY:
            continue                                          # relay is down
        if kind == "retry":
            raw = last_sos[n]
        else:
            seq[n] += 1
            if kind == "hb":
                lat, lon = to_latlon(*POS[n])
                raw = pk.encode_heartbeat(Heartbeat(n, 0, BATTERY[n], lat, lon, 1.2, 9, 0, _neighbors(n)), seq[n])
            else:
                payload.seq = seq[n]
                raw = pk.encode_sos(payload)
                last_sos[n] = raw
        if n == RELAY:
            rx(t + 0.05, raw, RELAY, 0)                       # gateway hears the relay directly
        elif t + 0.3 < fail_t:
            rx(t + 0.3, pk.relay_forward(raw), RELAY, 0)      # relay forwards; gateway hears hop 1
    events.sort(key=lambda e: e[0])
    return events


def run_realtime(bridge, period: float = 5.0, **kw) -> None:
    """Replay the scenario into a bridge in real time (bridge clock must be real time)."""
    start = time.monotonic()
    for t, line in scenario(period, **kw):
        delay = start + t - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        bridge.handle_line(line)
