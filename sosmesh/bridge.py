"""Serial bridge: gateway radio lines -> gateway engine.

Line protocol with the gateway board (ASCII, newline terminated; see docs/SERIAL_PROTOCOL.md):

    board -> host   RX <rssi_dbm> <snr_db> <hex bytes>     one received LoRa packet
    board -> host   # <text>                                debug output, ignored
    host  -> board  TX <hex bytes>                          packet to transmit (ACKs)

The bridge decodes each packet (CRC-checked), updates the gateway engine, and keeps the
gateway's own link table. Nodes report their neighbour links inside heartbeats; the
gateway itself has no heartbeat, so its links come from packets heard directly
(hop_count == 0): RSSI/SNR from the radio, delivery ratio from sequence-number gaps.
"""
import re
import sys
import threading
import time
from typing import Callable, Dict, Optional

from . import packet as pk
from .gateway import Gateway
from .link_quality import link_quality
from .models import Heartbeat, LinkStats, SosPacket

_RX = re.compile(r"^RX\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)\s+((?:[0-9A-Fa-f]{2}\s*)+)$")
_EMA = 0.3          # smoothing for RSSI / SNR
_DECAY = 0.9        # decay for the delivery-ratio counters
_MAX_GAP = 100      # larger sequence jumps are treated as a node restart


class DirectLink:
    """Link estimate for a neighbour the gateway hears directly."""

    def __init__(self, rssi: float, snr: float, seq: int, now: float):
        self.rssi, self.snr, self.last_seq, self.last_heard = rssi, snr, seq, now
        self.rx, self.expected = 1.0, 1.0

    def update(self, rssi: float, snr: float, seq: int, now: float) -> None:
        self.rssi += _EMA * (rssi - self.rssi)
        self.snr += _EMA * (snr - self.snr)
        self.last_heard = now
        gap = (seq - self.last_seq) & 0xFFFF
        if gap == 0:                      # retransmission of the same packet
            return
        if gap > _MAX_GAP:                # restart or long outage: resynchronise
            gap = 1
        self.rx = self.rx * _DECAY + 1.0
        self.expected = self.expected * _DECAY + gap
        self.last_seq = seq

    @property
    def delivery(self) -> float:
        return min(1.0, self.rx / self.expected)

    def stats(self) -> LinkStats:
        return LinkStats(rssi=self.rssi, snr=self.snr, delivery=self.delivery)


class Bridge:
    def __init__(self, gateway: Optional[Gateway] = None, clock: Callable[[], float] = time.monotonic,
                 tx: Optional[Callable[[str], None]] = None):
        self.gw = gateway or Gateway()
        self.clock, self.tx = clock, tx
        self.t0 = clock()
        self.lock = threading.RLock()
        self.direct: Dict[int, DirectLink] = {}
        self.tx_seq = 0
        self.stats = {"rx": 0, "bad_line": 0, "bad_packet": 0, "heartbeat": 0, "sos": 0, "ack": 0}

    def now(self) -> float:
        return self.clock() - self.t0

    # ---- input -------------------------------------------------------------
    def handle_line(self, line: str) -> str:
        """Process one line from the gateway board. Returns a short result tag."""
        line = line.strip()
        if not line or line.startswith("#"):
            return "ignored"
        m = _RX.match(line)
        if not m:
            self.stats["bad_line"] += 1
            return "bad_line"
        raw = bytes.fromhex("".join(m.group(3).split()))
        return self.handle_packet(raw, float(m.group(1)), float(m.group(2)))

    def handle_packet(self, raw: bytes, rssi: float, snr: float) -> str:
        with self.lock:
            now = self.now()
            self.stats["rx"] += 1
            try:
                h, obj = pk.decode(raw, ts=now)
            except pk.PacketError:
                self.stats["bad_packet"] += 1
                return "bad_packet"
            if h.src_id == self.gw.cfg.gateway_id:
                return "ignored"
            if h.hop_count == 0:
                self._update_direct(h, rssi, snr, now)
            if isinstance(obj, Heartbeat):
                self.stats["heartbeat"] += 1
                self.gw.ingest_heartbeat(obj, now)
                return "heartbeat"
            if isinstance(obj, SosPacket):
                self.stats["sos"] += 1
                result = self.gw.ingest_sos(obj, now)
                self._send_ack(h.src_id, result)
                return "sos:" + result["status"]
            self.stats["ack"] += 1
            return "ack"

    # ---- gateway link table ---------------------------------------------------
    def _update_direct(self, h: pk.Header, rssi: float, snr: float, now: float) -> None:
        link = self.direct.get(h.src_id)
        if link is None:
            self.direct[h.src_id] = DirectLink(rssi, snr, h.seq, now)
        else:
            link.update(rssi, snr, h.seq, now)
        timeout = 3 * self.gw.cfg.hb_period
        self.gw.graph.reports[self.gw.cfg.gateway_id] = {
            n: link_quality(l.snr, l.rssi, l.delivery)
            for n, l in self.direct.items() if now - l.last_heard <= timeout}

    # ---- output ---------------------------------------------------------------
    def _send_ack(self, node_id: int, result: dict) -> None:
        if self.tx is None or "ack" not in result:
            return
        raw = pk.encode_ack(node_id, result["ack"], seq=self.tx_seq)
        self.tx_seq = (self.tx_seq + 1) & 0xFFFF
        self.tx("TX " + raw.hex().upper())

    def snapshot(self) -> dict:
        with self.lock:
            return self.gw.snapshot(self.now())


# ---- serial transport ---------------------------------------------------------
class SerialLink:
    """Thin wrapper over pyserial (imported lazily so the rest of the package has no dependencies)."""

    def __init__(self, port: str, baud: int = 115200):
        try:
            import serial
        except ImportError:
            raise SystemExit("pyserial is required for live mode: pip install pyserial")
        self.ser = serial.Serial(port, baud, timeout=1)
        self._wlock = threading.Lock()

    def lines(self):
        while True:
            raw = self.ser.readline()
            if raw:
                yield raw.decode("ascii", "replace").strip()

    def write_line(self, text: str) -> None:
        with self._wlock:
            self.ser.write((text + "\n").encode("ascii"))


def run_reader(bridge: Bridge, lines) -> None:
    """Feed lines to the bridge forever; a bad line or engine error never stops the reader."""
    for line in lines:
        try:
            bridge.handle_line(line)
        except Exception as exc:            # keep the reader alive during the demo
            print(f"bridge: error handling {line!r}: {exc}", file=sys.stderr)
