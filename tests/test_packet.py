import unittest

from sosmesh import packet as pk
from sosmesh.models import Heartbeat, LinkStats, SosPacket


def _hb(**kw):
    d = dict(node_id=3, ts=0.0, battery=76.0, lat=15.855432, lon=74.512345, hdop=1.2, sats=9, hop_count=0)
    d.update(kw)
    return Heartbeat(**d)


def _sos(**kw):
    d = dict(node_id=5, seq=42, ts=0.0, kind="trapped", lat=-33.868820, lon=151.209290, hdop=2.5,
             sats=7, battery=40.0, flags=frozenset({"child", "injured"}), motion="still", cancel=False)
    d.update(kw)
    return SosPacket(**d)


class TestPacket(unittest.TestCase):
    def test_crc_check_value(self):
        self.assertEqual(pk.crc16_ccitt(b"123456789"), 0x29B1)

    def test_sizes(self):
        self.assertEqual(len(pk.encode_heartbeat(_hb(), 1)), 20)
        nb = {i: LinkStats(-90, 5.0, 0.9) for i in range(1, 4)}
        self.assertEqual(len(pk.encode_heartbeat(_hb(neighbors=nb), 1)), 20 + 4 * 3)
        self.assertEqual(len(pk.encode_sos(_sos())), 20)
        self.assertEqual(len(pk.encode_ack(5, 42, 1)), 11)

    def test_heartbeat_roundtrip(self):
        h, hb = pk.decode(pk.encode_heartbeat(_hb(hop_count=2), seq=300, ttl=6), ts=12.5)
        self.assertEqual((h.ptype, h.src_id, h.seq, h.ttl, h.hop_count), (pk.TYPE_HEARTBEAT, 3, 300, 6, 2))
        self.assertEqual((hb.node_id, hb.ts, hb.battery, hb.sats, hb.hop_count), (3, 12.5, 76.0, 9, 2))
        self.assertAlmostEqual(hb.lat, 15.855432, places=6)
        self.assertAlmostEqual(hb.lon, 74.512345, places=6)
        self.assertAlmostEqual(hb.hdop, 1.2, places=1)

    def test_sos_roundtrip_with_negative_coordinates(self):
        _, p = pk.decode(pk.encode_sos(_sos()), ts=99.0)
        self.assertEqual((p.node_id, p.seq, p.kind, p.motion, p.cancel), (5, 42, "trapped", "still", False))
        self.assertEqual(p.flags, frozenset({"child", "injured"}))
        self.assertAlmostEqual(p.lat, -33.868820, places=6)
        self.assertAlmostEqual(p.lon, 151.209290, places=6)
        self.assertEqual((p.battery, p.sats, p.ts), (40.0, 7, 99.0))

    def test_all_kinds_motions_flags_cancel(self):
        for kind in pk.KINDS:
            for motion in pk.MOTIONS:
                for cancel in (False, True):
                    flags = frozenset(pk.FLAG_BITS)
                    _, p = pk.decode(pk.encode_sos(_sos(kind=kind, motion=motion, cancel=cancel, flags=flags)))
                    self.assertEqual((p.kind, p.motion, p.cancel, p.flags), (kind, motion, cancel, flags))

    def test_info_byte_bit_layout(self):
        self.assertEqual(pk.pack_info("medical", [], "moving", False), 0b00000000)
        self.assertEqual(pk.pack_info("supplies", [], "moving", False), 0b00000010)
        self.assertEqual(pk.pack_info("medical", ["child"], "moving", False), 0b00000100)
        self.assertEqual(pk.pack_info("medical", ["elderly"], "moving", False), 0b00001000)
        self.assertEqual(pk.pack_info("medical", ["injured"], "moving", False), 0b00010000)
        self.assertEqual(pk.pack_info("medical", [], "dropped", False), 0b01000000)
        self.assertEqual(pk.pack_info("medical", [], "moving", True), 0b10000000)

    def test_ack_roundtrip(self):
        h, a = pk.decode(pk.encode_ack(5, 42, seq=7))
        self.assertEqual((h.ptype, h.src_id), (pk.TYPE_ACK, pk.GATEWAY_ID))
        self.assertEqual((a.target_id, a.acked_seq), (5, 42))

    def test_seq_wraps_to_16_bits(self):
        h, _ = pk.decode(pk.encode_heartbeat(_hb(), seq=65537))
        self.assertEqual(h.seq, 1)

    def test_hdop_and_battery_clamped(self):
        _, hb = pk.decode(pk.encode_heartbeat(_hb(hdop=99.0, battery=150.0), 1))
        self.assertEqual((hb.hdop, hb.battery), (25.5, 100.0))

    def test_corrupted_byte_rejected(self):
        raw = bytearray(pk.encode_sos(_sos()))
        for i in range(len(raw)):
            bad = bytearray(raw)
            bad[i] ^= 0x01
            with self.assertRaises(pk.PacketError):
                pk.decode(bytes(bad))

    def test_bad_length_and_type_rejected(self):
        raw = pk.encode_sos(_sos())
        for bad in (raw[:-1], raw + b"\x00", b"", b"\x01"):
            with self.assertRaises(pk.PacketError):
                pk.decode(bad)
        unknown = bytearray(raw)
        unknown[0] = 9
        with self.assertRaises(pk.PacketError):
            pk.decode(bytes(unknown))

    def test_invalid_codes_rejected(self):
        raw = bytearray(pk.encode_sos(_sos()))
        raw[-3] = 0b00000011                     # kind code 3 is undefined
        raw[-2:] = pk.struct.pack(">H", pk.crc16_ccitt(bytes(raw[:-2])))
        with self.assertRaises(pk.PacketError):
            pk.decode(bytes(raw))

    def test_encode_range_errors(self):
        with self.assertRaises(ValueError):
            pk.encode_heartbeat(_hb(lat=91.0), 1)
        with self.assertRaises(ValueError):
            pk.encode_heartbeat(_hb(lon=-181.0), 1)
        with self.assertRaises(ValueError):
            pk.encode_heartbeat(_hb(node_id=256), 1)
        with self.assertRaises(ValueError):
            pk.encode_sos(_sos(kind="fire"))

    def test_relay_forward(self):
        raw = pk.encode_sos(_sos(), ttl=3)
        fwd = pk.relay_forward(raw)
        h, p = pk.decode(fwd)
        self.assertEqual((h.ttl, h.hop_count, h.src_id, h.seq), (2, 1, 5, 42))
        self.assertEqual(p.kind, "trapped")
        self.assertEqual(fwd[pk.HEADER_LEN:-2], raw[pk.HEADER_LEN:-2])    # payload untouched

    def test_relay_drops_ttl_zero_and_corrupt(self):
        self.assertIsNone(pk.relay_forward(pk.encode_sos(_sos(), ttl=0)))
        bad = bytearray(pk.encode_sos(_sos()))
        bad[8] ^= 0xFF
        self.assertIsNone(pk.relay_forward(bytes(bad)))

    def test_relay_chain_exhausts_ttl(self):
        raw, hops = pk.encode_sos(_sos(), ttl=4), 0
        while raw is not None:
            nxt = pk.relay_forward(raw)
            hops += nxt is not None
            raw = nxt
        self.assertEqual(hops, 4)

    def test_neighbor_list_roundtrip(self):
        nb = {1: LinkStats(-87.0, 7.5, 0.95), 2: LinkStats(-102.0, -3.25, 0.80)}
        _, hb = pk.decode(pk.encode_heartbeat(_hb(neighbors=nb), 1))
        self.assertEqual(set(hb.neighbors), {1, 2})
        self.assertEqual(hb.neighbors[1], LinkStats(-87.0, 7.5, 0.95))
        self.assertEqual(hb.neighbors[2], LinkStats(-102.0, -3.25, 0.80))

    def test_neighbor_quantisation_and_limit(self):
        nb = {i: LinkStats(-60.0 - i, 0.1, 1.0) for i in range(1, 13)}     # 12 neighbours
        _, hb = pk.decode(pk.encode_heartbeat(_hb(neighbors=nb), 1))
        self.assertEqual(len(hb.neighbors), pk.MAX_NEIGHBORS)
        self.assertEqual(set(hb.neighbors), set(range(1, 9)))             # strongest 8 kept
        self.assertEqual(hb.neighbors[1].snr, 0.0)                         # 0.1 dB -> 0.25 dB steps

    def test_neighbor_count_validation(self):
        raw = bytearray(pk.encode_heartbeat(_hb(), 1))
        raw[17] = 9                                                        # claims 9 neighbours
        raw[-2:] = pk.struct.pack(">H", pk.crc16_ccitt(bytes(raw[:-2])))
        with self.assertRaises(pk.PacketError):
            pk.decode(bytes(raw))
        raw = bytearray(pk.encode_heartbeat(_hb(), 1))
        raw[17] = 2                                                        # count disagrees with length
        raw[-2:] = pk.struct.pack(">H", pk.crc16_ccitt(bytes(raw[:-2])))
        with self.assertRaises(pk.PacketError):
            pk.decode(bytes(raw))

    def test_relay_forwards_heartbeat_with_neighbors(self):
        nb = {1: LinkStats(-87.0, 7.5, 0.95)}
        fwd = pk.relay_forward(pk.encode_heartbeat(_hb(neighbors=nb), 5, ttl=2))
        h, hb = pk.decode(fwd)
        self.assertEqual((h.ttl, h.hop_count), (1, 1))
        self.assertEqual(hb.neighbors[1], LinkStats(-87.0, 7.5, 0.95))

    def test_reference_vectors(self):
        """Fixed byte sequences for verifying firmware encoders (see docs/PACKET_FORMAT.md)."""
        hb = Heartbeat(node_id=3, ts=0, battery=76, lat=15.855432, lon=74.512345, hdop=1.2, sats=9)
        hb2 = Heartbeat(node_id=3, ts=0, battery=76, lat=15.855432, lon=74.512345, hdop=1.2, sats=9,
                        neighbors={1: LinkStats(-87, 7.5, 0.95), 2: LinkStats(-102, -3.25, 0.80)})
        sos = SosPacket(node_id=5, seq=42, ts=0, kind="trapped", lat=15.855432, lon=74.512345,
                        hdop=1.2, sats=9, battery=76, flags=frozenset({"child", "injured"}), motion="still")
        self.assertEqual(pk.encode_heartbeat(hb, seq=300, ttl=8).hex(" ").upper(),
                         "00 03 01 2C 08 00 4C 00 F1 EF 48 04 70 F7 D9 0C 09 00 F6 71")
        self.assertEqual(pk.encode_heartbeat(hb2, seq=300, ttl=8).hex(" ").upper(),
                         "00 03 01 2C 08 00 4C 00 F1 EF 48 04 70 F7 D9 0C 09 02 "
                         "01 57 1E 5F 02 66 F3 50 B1 09")
        self.assertEqual(pk.encode_sos(sos, ttl=8).hex(" ").upper(),
                         "01 05 00 2A 08 00 4C 00 F1 EF 48 04 70 F7 D9 0C 09 35 7C B5")
        self.assertEqual(pk.encode_ack(5, 42, seq=7, ttl=8).hex(" ").upper(),
                         "02 00 00 07 08 00 05 00 2A 7A A1")

    def test_duplicate_cache(self):
        c = pk.DuplicateCache(capacity=2)
        self.assertFalse(c.seen(1, 1))
        self.assertTrue(c.seen(1, 1))
        self.assertFalse(c.seen(1, 2))
        self.assertFalse(c.seen(2, 1))        # evicts (1, 1)
        self.assertFalse(c.seen(1, 1))


if __name__ == "__main__":
    unittest.main()
