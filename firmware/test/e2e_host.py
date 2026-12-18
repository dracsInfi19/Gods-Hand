#!/usr/bin/env python3
"""End-to-end test on a PC: the real sketch compiled four times (gateway, relay, 2 SOS nodes) over a
simulated radio, feeding the Python bridge and gateway engine. Needs g++. Run: python3 e2e_host.py"""
import os
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
from sosmesh.bridge import Bridge                      # noqa: E402
from sosmesh.gateway import Config, Gateway            # noqa: E402

FLAGS = ["-DHB_PERIOD_MS=1000UL", "-DSOS_RETRY_MS=2000UL", "-DDEDUP_WINDOW_MS=700UL"]
ROLES = {"gw": ("ROLE_GATEWAY", 0), "relay": ("ROLE_RELAY", 3), "sos1": ("ROLE_SOS", 1), "sos2": ("ROLE_SOS", 2)}
PORT = {"gw": 47100, "relay": 47103, "sos1": 47101, "sos2": 47102}
results = []


def check(name, ok):
    results.append(ok)
    print(("PASS  " if ok else "FAIL  ") + name, flush=True)


def wait(cond, timeout, step=0.25):
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(step)
    return cond()


class Node:
    def __init__(self, name, binary):
        self.name, self.binary, self.log, self.proc, self.on_line = name, binary, [], None, None

    def start(self):
        env = dict(os.environ, GH_PORT=str(PORT[self.name]),
                   GH_PEERS=",".join(str(p) for n, p in PORT.items() if n != self.name))
        self.proc = subprocess.Popen([self.binary], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     text=True, bufsize=1, env=env)
        threading.Thread(target=self._read, args=(self.proc,), daemon=True).start()

    def _read(self, proc):
        for line in proc.stdout:
            line = line.rstrip("\n")
            self.log.append(line)
            if self.on_line:
                self.on_line(line)

    def send(self, text):
        self.proc.stdin.write(text)
        self.proc.stdin.flush()

    def stop(self):
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            self.proc.wait(timeout=3)

    def saw(self, text):
        return any(text in l for l in self.log)


def main():
    bins = {}
    for name, (role, nid) in ROLES.items():
        bins[name] = f"/tmp/gh_{name}"
        subprocess.check_call(["sh", os.path.join(HERE, "build_host.sh"), bins[name], f"-DNODE_ROLE={role}", f"-DNODE_ID={nid}"] + FLAGS)
    nodes = {n: Node(n, b) for n, b in bins.items()}
    bridge = Bridge(Gateway(Config(hb_period=1.0)), tx=lambda line: nodes["gw"].send(line + "\n"))
    nodes["gw"].on_line = lambda l: bridge.handle_line(l)
    try:
        for n in ("gw", "relay", "sos1", "sos2"):
            nodes[n].start()
        states = lambda: {n["id"]: n["state"] for n in bridge.snapshot()["nodes"]}

        check("all three nodes become ACTIVE", wait(lambda: states() == {1: "ACTIVE", 2: "ACTIVE", 3: "ACTIVE"}, 15))
        snap = bridge.snapshot()
        check("route SOS1 -> relay -> gateway", (snap["routes"].get(1) or {}).get("path") == [1, 3, 0])
        check("route SOS2 -> relay -> gateway", (snap["routes"].get(2) or {}).get("path") == [2, 3, 0])
        check("gateway hears only the relay directly (range simulation)", set(bridge.direct) == {3})
        check("no corrupted packets so far", bridge.stats["bad_packet"] == 0 and bridge.stats["bad_line"] == 0)

        nodes["sos1"].send("s\n")
        check("SOS 1 reaches the dashboard engine", wait(lambda: any(s["node"] == 1 for s in bridge.snapshot()["sos"]), 8))
        check("SOS node 1 receives the gateway ACK", wait(lambda: nodes["sos1"].saw("ACK received"), 8))
        recs = {s["node"]: s for s in bridge.snapshot()["sos"]}
        check("SOS 1 content: medical, child flag, still", recs.get(1, {}).get("kind") == "medical"
              and "child" in recs[1]["flags"] and recs[1]["motion"] == "still")
        check("retransmissions did not create extra presses", recs.get(1, {}).get("presses") == 1)
        time.sleep(3)

        nodes["relay"].stop()
        check("relay failure detected: nodes leave ACTIVE", wait(lambda: all(s != "ACTIVE" for s in states().values()), 8))
        check("partition: drone relay point computed", wait(lambda: bridge.snapshot()["relay"] is not None, 3))

        nodes["sos2"].send("s\n")
        time.sleep(5)
        check("SOS 2 pressed during outage is NOT delivered (stored on the node)",
              not any(s["node"] == 2 for s in bridge.snapshot()["sos"]) and not nodes["sos2"].saw("ACK received"))
        check("SOS node 2 keeps retrying", nodes["sos2"].saw("# retry seq="))

        nodes["relay"].start()
        check("store-and-forward: SOS 2 delivered after the relay returns",
              wait(lambda: any(s["node"] == 2 for s in bridge.snapshot()["sos"]), 15))
        check("SOS node 2 receives its ACK", wait(lambda: nodes["sos2"].saw("ACK received"), 10))
        check("network heals: all nodes ACTIVE again", wait(lambda: states() == {1: "ACTIVE", 2: "ACTIVE", 3: "ACTIVE"}, 15))

        nodes["sos1"].send("c\n")
        check("cancel removes SOS 1 and is acknowledged",
              wait(lambda: not any(s["node"] == 1 for s in bridge.snapshot()["sos"]), 10)
              and wait(lambda: sum("ACK received" in l for l in nodes["sos1"].log) >= 2, 10))
        check("still no corrupted packets", bridge.stats["bad_packet"] == 0)
    finally:
        for n in nodes.values():
            n.stop()
    ok = all(results)
    print(f"\n{sum(results)}/{len(results)} checks passed")
    if not ok:
        for n in ("gw", "relay", "sos1", "sos2"):
            print(f"--- last log lines: {n}")
            print("\n".join(nodes[n].log[-12:]))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
