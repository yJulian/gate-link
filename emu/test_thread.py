"""The firmware on a Thread network instead of Wi-Fi: provisioned with the
network's dataset, it joins OpenThread's own node (see thread_net.py) and
talks MQTT to it.

The radio driver is the one part that differs from the real image (see
src/infra/emu_radio.rs). `emu/thread.sh` builds what this needs; without it
the tests are skipped.
"""

from __future__ import annotations

import os
import re
import tempfile
import time
import unittest

from cosim import free_port
from gate_emu import A_OPEN, HERE, PUSH_BUTTON, GateEmu
from provision import CONNECTED_LOG, submit_form
from thread_net import OT_CLI, Air, OtNode

IMAGE = os.path.join(HERE, "..", "target", "emu", "thread.bin")
ELF = os.path.join(HERE, "..", "target", "emu-thread", "riscv32imac-unknown-none-elf", "release", "mqtt_gate")
CHANNEL = 18
# What a border router announces: the prefix for addresses that are valid
# beyond the mesh, and the one IPv4 addresses are mapped into (NAT64).
OMR_PREFIX = "fd11:22:33:44::/64"
NAT64_PREFIX = "fd11:22:33:64:0:0::/96"
BROKER_IPV4 = "192.168.1.10"
BROKER_OVER_NAT64 = "fd11:22:33:64::c0a8:10a"


@unittest.skipUnless(os.path.exists(IMAGE) and os.path.exists(OT_CLI), "run emu/thread.sh")
class TestThread(unittest.TestCase):
    def setUp(self):
        sim_port = 20000 + os.getpid() % 2000 * 10
        self.node = OtNode(sim_port)
        self.addCleanup(self.node.close)
        for command in ("dataset init new", f"dataset channel {CHANNEL}", "dataset commit active",
                        "ifconfig up", "thread start"):
            self.node.cmd(command)
        self.wait(lambda: self.node.cmd("state") == ["leader"], 30)
        for command in (f"prefix add {OMR_PREFIX} paros high", f"route add {NAT64_PREFIX} sn med",
                        "netdata register", f"ipaddr add {BROKER_OVER_NAT64}",
                        "tcp init", "tcp listen :: 1883"):
            self.node.cmd(command)
        self.dataset, = self.node.cmd("dataset active -x")

        self.air = Air(CHANNEL, sim_port)
        self.addCleanup(self.air.close)
        self.http = free_port()
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.emu = GateEmu(
            IMAGE, hostfwd={self.http: 80},
            extra_args=("--wifi-fw-ap-password", "", "--elf", ELF, *self.air.emu_args))
        self.emu.__enter__()
        self.addCleanup(self.emu.__exit__, None, None, None)

    def wait(self, condition, seconds: float) -> bool:
        deadline = time.monotonic() + seconds
        while not condition():
            if time.monotonic() > deadline:
                return False
            time.sleep(0.1)
        return True

    def run_until(self, condition, seconds: float) -> bool:
        """Runs the chip no faster than real time, which the network it
        talks to lives in."""
        start, t0 = time.monotonic(), self.emu.now_ms
        while not condition():
            elapsed = (self.emu.now_ms - t0) / 1000
            if elapsed > seconds:
                return False
            self.emu.run(10)
            time.sleep(max(0, start + elapsed - time.monotonic()))
        return True

    def logged(self, text: str, since: int = 0):
        return lambda: any(text in line for line in self.emu.log()[since:])

    def connect(self, output_since: int = 0):
        """Plays the broker for the client's CONNECT: the CLI doesn't show
        binary data, but it can send some."""
        node, n_log = self.node, len(self.emu.log())
        self.assertTrue(
            self.run_until(lambda: any(re.match(r"TCP: Received \d+ bytes", l) for l in node.output[output_since:]), 40),
            "\n".join(self.emu.log()[-30:] + node.output[-20:]))
        node.cmd("tcp send -x 20020000")  # CONNACK: accepted
        self.assertTrue(
            self.run_until(self.logged(CONNECTED_LOG, n_log), 20),
            "\n".join(self.emu.log()[-30:] + node.output[-20:]))

    def join(self):
        emu = self.emu
        emu.boot()
        result = submit_form(emu, self.http, {
            "ssid": "", "wifi_password": "", "thread_dataset": self.dataset,
            "mqtt_host": BROKER_IPV4, "mqtt_port": "1883",
        })
        self.assertIn("Saved", result["saved"].get("body", ""), result)
        self.assertTrue(emu.run_until(lambda: emu.boots > 0, timeout_ms=5000, step_ms=10))
        self.assertTrue(
            self.run_until(self.logged("Thread connected"), 60),
            "\n".join(emu.log()[-40:] + [str(self.air.frames)]))

    def test_joins_and_talks_mqtt_through_the_border_router(self):
        self.join()
        address = next(re.search(r"address (\S+?)(\x1b|$)", l)[1] for l in self.emu.log() if "Thread connected" in l)
        self.assertTrue(address.startswith("fd11:22:33:44:"), address)

        # The MQTT client connects to the IPv4 broker over NAT64.
        self.connect()
        self.assertTrue(any(address in l for l in self.node.output if "Accepted connection" in l))

        # What it sends then - subscriptions, discovery, the gate's state -
        # arrives, too.
        n = len(self.node.output)
        size = lambda: sum(int(m[1]) for l in self.node.output[n:] if (m := re.match(r"TCP: Received (\d+) bytes", l)))
        self.run_until(lambda: size() > 2000, 20)
        self.assertGreater(size(), 2000, "\n".join(self.emu.log()[-30:]))

    def test_rejoins_after_a_reset_with_what_it_stored(self):
        self.join()
        self.run_until(lambda: False, 3)  # time to write the settings to flash
        addr = self.node.cmd("child table")
        n_log = len(self.emu.log())
        self.emu.reset()
        self.assertTrue(
            self.run_until(self.logged("Thread connected", n_log), 60),
            "\n".join(self.emu.log()[-40:]))
        # As the same node as before, not as a new one next to it.
        self.assertEqual(len(self.node.cmd("child table")), len(addr))

    def test_the_gate_works_without_the_network(self):
        self.join()
        self.node.close()
        self.emu.press(PUSH_BUTTON)
        self.run_until(lambda: self.emu.levels[A_OPEN], 1)
        self.assertTrue(self.emu.levels[A_OPEN])


if __name__ == "__main__":
    unittest.main()
