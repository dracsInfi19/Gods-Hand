import unittest

from sosmesh import fake_radio, packet as pk
from sosmesh.bridge import Bridge, DirectLink
from sosmesh.gateway import Config, Gateway

PERIOD = 5.0


def _bridge(out=None):
    t = [0.0]
    b = Bridge(Gateway(Config(hb_period=PERIOD)), clock=lambda: t[0],
               tx=(out.append if out is not None else None))
    return b, t


def _play(b, t, events, until):
    for et, line in events:
        if et > until:
            break
        t[0] = et
        b.handle_line(line)
    t[0] = until


class TestLineHandling(unittest.TestCase):
    def test_ignored_and_bad_lines(self):
        b, _ = _bridge()
        self.assertEqual(b.handle_line(""), "ignored")
        self.assertEqual(b.handle_line("# boot ok"), "ignored")
        self.assertEqual(b.handle_line("garbage"), "bad_line")
        self.assertEqual(b.handle_line("RX -80 5 ZZ"), "bad_line")
        self.assertEqual(b.stats["bad_line"], 2)

    def test_corrupted_packet_counted_and_dropped(self):
        b, _ = _bridge()
        line = fake_radio.scenario()[0][1]
        bad = line[:-4] + ("0000" if not line.endswith("0000") else "FFFF")
        self.assertEqual(b.handle_line(bad), "bad_packet")
        self.assertEqual(b.stats["bad_packet"], 1)
        self.assertEqual(b.snapshot()["nodes"], [])

    def test_good_heartbeat_registers_node(self):
        b, _ = _bridge()
        self.assertEqual(b.handle_line(fake_radio.scenario()[0][1]), "heartbeat")
        self.assertEqual([n["id"] for n in b.snapshot()["nodes"]], [1])


class TestDirectLink(unittest.TestCase):
    def test_delivery_drops_with_sequence_gaps(self):
        good, lossy = DirectLink(-80, 5, 1, 0.0), DirectLink(-80, 5, 1, 0.0)
        for s in range(2, 20):
            good.update(-80, 5, s, float(s))
        for s in range(3, 40, 2):                          # every other packet lost
            lossy.update(-80, 5, s, float(s))
        self.assertGreater(good.delivery, 0.95)
        self.assertLess(lossy.delivery, 0.7)

    def test_retry_and_restart_do_not_distort(self):
        l = DirectLink(-80, 5, 10, 0.0)
        l.update(-80, 5, 10, 1.0)                          # same seq: retransmission
        self.assertEqual(l.delivery, 1.0)
        l.update(-80, 5, 5000, 2.0)                        # huge jump: treated as restart
        self.assertEqual(l.delivery, 1.0)


class TestScenario(unittest.TestCase):
    def setUp(self):
        self.out = []
        self.b, self.t = _bridge(self.out)
        self.events = fake_radio.scenario(PERIOD)

    def test_topology_routes_and_sos_before_failure(self):
        _play(self.b, self.t, self.events, until=30.0)
        snap = self.b.snapshot()
        self.assertEqual({n["id"]: n["state"] for n in snap["nodes"]}, {1: "ACTIVE", 2: "ACTIVE", 3: "ACTIVE"})
        self.assertEqual(snap["routes"][1]["path"], [1, 3, 0])
        self.assertEqual(snap["routes"][2]["path"], [2, 3, 0])
        self.assertEqual(snap["routes"][3]["path"], [3, 0])
        by_node = {s["node"]: s for s in snap["sos"]}
        self.assertEqual(set(by_node), {1, 2})
        self.assertEqual(by_node[1]["presses"], 1)          # the retry did not count as a second press
        self.assertIn("child", by_node[1]["flags"])
        self.assertEqual(snap["sos"][0]["node"], 1)         # medical + child outranks trapped
        self.assertIsNone(snap["relay"])                     # nothing cut off yet

    def test_acks_are_sent_for_each_sos_including_retry(self):
        _play(self.b, self.t, self.events, until=30.0)
        acks = [pk.decode(bytes.fromhex(l.split()[1]))[1] for l in self.out]
        self.assertEqual(sorted((a.target_id) for a in acks), [1, 1, 2])
        self.assertTrue(all(l.startswith("TX ") for l in self.out))

    def test_relay_failure_partitions_network(self):
        fail_t = 7 * PERIOD
        _play(self.b, self.t, self.events, until=fail_t + PERIOD)
        self.assertEqual({n["state"] for n in self.b.snapshot()["nodes"]}, {"ACTIVE"})
        _play(self.b, self.t, self.events, until=fail_t + 5 * PERIOD)
        snap = self.b.snapshot()
        self.assertEqual({n["state"] for n in snap["nodes"]}, {"STALE"})
        self.assertIsNotNone(snap["relay"])
        self.assertTrue({1, 2} <= set(snap["relay"][2]))
        _play(self.b, self.t, self.events, until=fail_t + 12 * PERIOD)
        self.assertEqual({n["state"] for n in self.b.snapshot()["nodes"]}, {"LOST"})
        self.assertEqual({s["node"] for s in self.b.snapshot()["sos"]}, {1, 2})   # incidents are kept


if __name__ == "__main__":
    unittest.main()
