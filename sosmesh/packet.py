"""Over-the-air packet format: encoder, decoder and relay helpers.

Byte layout is specified in docs/PACKET_FORMAT.md. All multi-byte fields are
big-endian. Every packet ends with a CRC16-CCITT-FALSE (poly 0x1021, init
0xFFFF) computed over all preceding bytes.

The decoder returns the existing Heartbeat / SosPacket models. The node has no
real-time clock, so the gateway supplies the arrival time as `ts`.
"""
import struct
from collections import OrderedDict
from dataclasses import dataclass
from typing import Optional, Tuple, Union

from .models import Heartbeat, LinkStats, SosPacket

TYPE_HEARTBEAT, TYPE_SOS, TYPE_ACK = 0, 1, 2
GATEWAY_ID = 0
DEFAULT_TTL = 8

HEADER_FMT = ">BBHBB"        # type, src_id, seq, ttl, hop_count
HB_BODY_FMT = ">BiiBBB"      # battery, lat_e6, lon_e6, hdop_x10, sats, neighbour_count
NBR_FMT = ">BBbB"            # neighbour id, -rssi dBm, snr x4 (int8), delivery percent
MAX_NEIGHBORS = 8
SOS_BODY_FMT = ">BiiBBB"     # HB body + packed info byte
ACK_BODY_FMT = ">BH"         # target node id, acknowledged seq
CRC_FMT = ">H"

HEADER_LEN = struct.calcsize(HEADER_FMT)
CRC_LEN = struct.calcsize(CRC_FMT)
NBR_LEN = struct.calcsize(NBR_FMT)                                      # 4
HEARTBEAT_MIN_LEN = HEADER_LEN + struct.calcsize(HB_BODY_FMT) + CRC_LEN  # 20 (no neighbours)
SOS_LEN = HEADER_LEN + struct.calcsize(SOS_BODY_FMT) + CRC_LEN         # 20
ACK_LEN = HEADER_LEN + struct.calcsize(ACK_BODY_FMT) + CRC_LEN         # 11
_FIXED_LEN = {TYPE_SOS: SOS_LEN, TYPE_ACK: ACK_LEN}

KINDS = ("medical", "trapped", "supplies")
MOTIONS = ("moving", "still", "dropped")
FLAG_BITS = {"child": 2, "elderly": 3, "injured": 4}
_KIND_MASK, _MOTION_SHIFT, _MOTION_MASK, _CANCEL_BIT = 0x03, 5, 0x03, 7


class PacketError(ValueError):
    """Raised for malformed, truncated or corrupted packets."""


@dataclass(frozen=True)
class Header:
    ptype: int
    src_id: int
    seq: int
    ttl: int
    hop_count: int


@dataclass(frozen=True)
class Ack:
    target_id: int
    acked_seq: int


def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def _finish(body: bytes) -> bytes:
    return body + struct.pack(CRC_FMT, crc16_ccitt(body))


def _check_u8(name: str, v: int) -> int:
    if not 0 <= int(v) <= 255:
        raise ValueError(f"{name} out of range 0..255: {v}")
    return int(v)


def _header(ptype, src_id, seq, ttl, hop_count) -> bytes:
    return struct.pack(HEADER_FMT, ptype, _check_u8("src_id", src_id), int(seq) & 0xFFFF,
                       _check_u8("ttl", ttl), _check_u8("hop_count", hop_count))


def _coord_e6(name: str, v: float, limit: float) -> int:
    if not -limit <= v <= limit:
        raise ValueError(f"{name} out of range +-{limit}: {v}")
    return int(round(v * 1_000_000))


def _common_body(lat, lon, battery, hdop, sats):
    return (max(0, min(100, int(round(battery)))),
            _coord_e6("lat", lat, 90.0), _coord_e6("lon", lon, 180.0),
            max(0, min(255, int(round(hdop * 10)))), _check_u8("sats", sats))


def _pack_neighbors(neighbors) -> bytes:
    """Up to MAX_NEIGHBORS entries (strongest RSSI kept), ordered by node id."""
    best = sorted(neighbors.items(), key=lambda kv: -kv[1].rssi)[:MAX_NEIGHBORS]
    out = b""
    for nid, ls in sorted(best):
        out += struct.pack(NBR_FMT, _check_u8("neighbour id", nid),
                           max(0, min(255, int(round(-ls.rssi)))),
                           max(-128, min(127, int(round(ls.snr * 4)))),
                           max(0, min(100, int(round(ls.delivery * 100)))))
    return out


def encode_heartbeat(hb: Heartbeat, seq: int, ttl: int = DEFAULT_TTL) -> bytes:
    nbrs = _pack_neighbors(hb.neighbors)
    body = _header(TYPE_HEARTBEAT, hb.node_id, seq, ttl, hb.hop_count) + struct.pack(
        HB_BODY_FMT, *_common_body(hb.lat, hb.lon, hb.battery, hb.hdop, hb.sats),
        len(nbrs) // NBR_LEN) + nbrs
    return _finish(body)


def pack_info(kind: str, flags, motion: str, cancel: bool) -> int:
    if kind not in KINDS:
        raise ValueError(f"unknown kind: {kind}")
    if motion not in MOTIONS:
        raise ValueError(f"unknown motion: {motion}")
    info = KINDS.index(kind) | (MOTIONS.index(motion) << _MOTION_SHIFT)
    for f in flags:
        if f not in FLAG_BITS:
            raise ValueError(f"unknown flag: {f}")
        info |= 1 << FLAG_BITS[f]
    if cancel:
        info |= 1 << _CANCEL_BIT
    return info


def encode_sos(p: SosPacket, ttl: int = DEFAULT_TTL, hop_count: int = 0) -> bytes:
    info = pack_info(p.kind, p.flags, p.motion, p.cancel)
    body = _header(TYPE_SOS, p.node_id, p.seq, ttl, hop_count) + struct.pack(
        SOS_BODY_FMT, *_common_body(p.lat, p.lon, p.battery, p.hdop, p.sats), info)
    return _finish(body)


def encode_ack(target_id: int, acked_seq: int, seq: int, ttl: int = DEFAULT_TTL) -> bytes:
    body = _header(TYPE_ACK, GATEWAY_ID, seq, ttl, 0) + struct.pack(
        ACK_BODY_FMT, _check_u8("target_id", target_id), int(acked_seq) & 0xFFFF)
    return _finish(body)


def _expected_len(raw: bytes) -> int:
    ptype = raw[0]
    if ptype == TYPE_HEARTBEAT:
        if len(raw) < HEARTBEAT_MIN_LEN:
            raise PacketError("heartbeat too short")
        n = raw[HEADER_LEN + struct.calcsize(HB_BODY_FMT) - 1]
        if n > MAX_NEIGHBORS:
            raise PacketError(f"too many neighbours: {n}")
        return HEARTBEAT_MIN_LEN + NBR_LEN * n
    if ptype in _FIXED_LEN:
        return _FIXED_LEN[ptype]
    raise PacketError(f"unknown packet type {ptype}")


def parse_header(raw: bytes) -> Header:
    """Validate length and CRC, then return the header (no payload decoding)."""
    if len(raw) < HEADER_LEN + CRC_LEN:
        raise PacketError("packet too short")
    want = _expected_len(raw)
    if len(raw) != want:
        raise PacketError(f"bad length {len(raw)} for type {raw[0]}, expected {want}")
    if crc16_ccitt(raw[:-CRC_LEN]) != struct.unpack(CRC_FMT, raw[-CRC_LEN:])[0]:
        raise PacketError("CRC mismatch")
    return Header(*struct.unpack(HEADER_FMT, raw[:HEADER_LEN]))


def decode(raw: bytes, ts: float = 0.0) -> Tuple[Header, Union[Heartbeat, SosPacket, Ack]]:
    """Decode a packet. `ts` is the gateway arrival time (nodes have no RTC)."""
    h = parse_header(raw)
    body = raw[HEADER_LEN:-CRC_LEN]
    if h.ptype == TYPE_ACK:
        target, acked = struct.unpack(ACK_BODY_FMT, body)
        return h, Ack(target, acked)
    if h.ptype == TYPE_HEARTBEAT:
        fixed = struct.calcsize(HB_BODY_FMT)
        batt, lat, lon, hdop10, sats, n = struct.unpack(HB_BODY_FMT, body[:fixed])
        nbrs = {}
        for i in range(n):
            nid, rssi, snr4, dlv = struct.unpack(NBR_FMT, body[fixed + i * NBR_LEN: fixed + (i + 1) * NBR_LEN])
            if dlv > 100:
                raise PacketError("invalid delivery value")
            nbrs[nid] = LinkStats(rssi=-float(rssi), snr=snr4 / 4.0, delivery=dlv / 100.0)
        return h, Heartbeat(node_id=h.src_id, ts=ts, battery=float(batt), lat=lat / 1e6,
                            lon=lon / 1e6, hdop=hdop10 / 10.0, sats=sats, hop_count=h.hop_count,
                            neighbors=nbrs)
    batt, lat, lon, hdop10, sats, info = struct.unpack(SOS_BODY_FMT, body)
    kind_i = info & _KIND_MASK
    motion_i = (info >> _MOTION_SHIFT) & _MOTION_MASK
    if kind_i >= len(KINDS) or motion_i >= len(MOTIONS):
        raise PacketError("invalid kind or motion code")
    flags = frozenset(n for n, bit in FLAG_BITS.items() if info & (1 << bit))
    return h, SosPacket(node_id=h.src_id, seq=h.seq, ts=ts, kind=KINDS[kind_i], lat=lat / 1e6,
                        lon=lon / 1e6, hdop=hdop10 / 10.0, sats=sats, battery=float(batt),
                        flags=flags, motion=MOTIONS[motion_i], cancel=bool(info & (1 << _CANCEL_BIT)))


def relay_forward(raw: bytes) -> Optional[bytes]:
    """Relay step: returns the packet to retransmit, or None to drop it.

    Drops corrupted packets and packets with ttl == 0. Otherwise decrements ttl,
    increments hop_count (saturating at 255) and recomputes the CRC. The payload
    is not interpreted.
    """
    try:
        h = parse_header(raw)
    except PacketError:
        return None
    if h.ttl == 0:
        return None
    body = bytearray(raw[:-CRC_LEN])
    body[4] = h.ttl - 1
    body[5] = min(255, h.hop_count + 1)
    return _finish(bytes(body))


class DuplicateCache:
    """Fixed-capacity (src_id, seq) cache used by relays to suppress loops.

    With `window` set, an entry only suppresses copies for `window` seconds, so a source
    retransmission (same seq, sent after the window) is forwarded again. The firmware uses a
    4 s window, which must stay shorter than the SOS retry interval.
    """

    def __init__(self, capacity: int = 32, window: Optional[float] = None):
        self.capacity = capacity
        self.window = window
        self._seen: "OrderedDict[Tuple[int, int], float]" = OrderedDict()

    def seen(self, src_id: int, seq: int, now: float = 0.0) -> bool:
        """Return True if a copy was seen within the window; otherwise record it and return False."""
        key = (src_id, seq)
        if key in self._seen:
            if self.window is None or now - self._seen[key] < self.window:
                self._seen.move_to_end(key)
                return True
        self._seen[key] = now
        self._seen.move_to_end(key)
        if len(self._seen) > self.capacity:
            self._seen.popitem(last=False)
        return False
