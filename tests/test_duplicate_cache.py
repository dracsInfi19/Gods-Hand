import unittest

from sosmesh import packet as pk


class TestDuplicateCacheWindow(unittest.TestCase):
    def test_window_lets_retransmission_through(self):
        c = pk.DuplicateCache(window=4.0)
        self.assertFalse(c.seen(5, 42, now=1.0))
        self.assertTrue(c.seen(5, 42, now=2.5))       # relay echo inside the window
        self.assertTrue(c.seen(5, 42, now=4.9))
        self.assertFalse(c.seen(5, 42, now=5.1))      # source retry after the window
        self.assertTrue(c.seen(5, 42, now=6.0))

    def test_without_window_entries_never_expire(self):
        c = pk.DuplicateCache()
        self.assertFalse(c.seen(1, 1, now=0.0))
        self.assertTrue(c.seen(1, 1, now=1000.0))

    def test_capacity_evicts_oldest(self):
        c = pk.DuplicateCache(capacity=2, window=10.0)
        c.seen(1, 1, now=0.0)
        c.seen(1, 2, now=1.0)
        c.seen(1, 3, now=2.0)                         # evicts (1, 1)
        self.assertFalse(c.seen(1, 1, now=3.0))


if __name__ == "__main__":
    unittest.main()
