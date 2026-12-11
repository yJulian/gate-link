"""The Matter firmware on a Thread network: added to it over Bluetooth, it
joins OpenThread's own node (see thread_net.py), registers itself there, and
is controlled through it.

The radio driver is the one part that differs from the real image (see
matter/src/emu_radio.rs). `emu/matter_thread.sh` builds what this needs;
without it the tests are skipped.
"""

from __future__ import annotations

import os
import re
import unittest

import test_matter
from gate_emu import A_OPEN, BOOT_BUTTON, HERE, PUSH_BUTTON
from matter_controller import missing, pairing_code, run_until
from test_matter import CLOSURE, DEVICE_TYPES, MOVING, STOPPED, TO_OPEN
from thread_net import OT_CLI, Air, Announcer, OtNode, UdpRelay

IMAGE = os.path.join(HERE, "..", "target", "emu", "matter-thread.bin")
ELF = os.path.join(HERE, "..", "target", "emu-matter-thread", "riscv32imac-unknown-none-elf", "release", "matter_gate")
CHANNEL = 18
OMR_PREFIX = "fd11:22:33:44::/64"
SERVICE = "_matter._tcp"


class TestMatterThread(test_matter.MatterTestCase):
    IMAGE, ELF = IMAGE, ELF

    def setUp(self):
        sim_port = 20000 + os.getpid() % 2000 * 10
        self.node = OtNode(sim_port)
        self.addCleanup(self.node.close)
        self.air = Air(CHANNEL, sim_port)
        self.addCleanup(self.air.close)
        self.boot(*self.air.emu_args)
        # A press of BOOT changes from Wi-Fi to Thread.
        self.wait(lambda: self.matter.advertising, 10, "no Bluetooth advertising")
        self.matter.advertising = None
        n_log = len(self.emu.log())
        self.emu.press(BOOT_BUTTON, 200)
        self.wait(lambda: any("Matter over Thread" in l for l in self.emu.log()[n_log:]), 5, "still Wi-Fi")
        self.wait(lambda: self.matter.advertising, 10, "no Bluetooth advertising")
        # Not earlier: a frame that the emulator has to deliver while the
        # firmware doesn't use its Thread radio blocks it for good.
        for command in ("dataset init new", f"dataset channel {CHANNEL}", "dataset commit active",
                        "srp server enable", "ifconfig up", "thread start"):
            self.node.cmd(command)
        self.wait(lambda: self.node.cmd("state") == ["leader"], 30, "no Thread network")
        self.node.cmd(f"prefix add {OMR_PREFIX} paros high")
        self.node.cmd("netdata register")

    def registered(self) -> dict | None:
        """The device's service at the SRP server, if it's there yet."""
        services = "\n".join(self.node.cmd("srp server service"))
        found = re.search(
            rf"^(\S+)\.{re.escape(SERVICE)}\.default\.service\.arpa\.$.*?^port: (\d+)$.*?^TXT: \[(.*?)\]$.*?^addresses: \[(.*?)\]$",
            services, re.M | re.S)
        if not found or not found[4]:
            return None
        txt = [k.encode() + b"=" + bytes.fromhex(v) for k, v in re.findall(r"(\w+)=([0-9a-f]+)", found[3])]
        return {"instance": found[1], "port": int(found[2]), "txt": txt, "address": found[4].split(",")[0].strip()}

    def test_controls_the_gate_over_thread(self):
        emu = self.emu
        dataset, = self.node.cmd("dataset active -x")
        request = self.matter.start("commission", pairingCode=pairing_code(emu), thread=dataset)
        self.wait(lambda: self.registered() or self.matter.answered(request), 90,
                  f"not in the Thread network, {self.air.frames}")
        if self.matter.answered(request):
            self.matter.result(request)
        device = self.registered()
        self.assertTrue(device["address"].startswith("fd11:22:33:44:"), device)

        relay = UdpRelay(self.node, device["address"], device["port"])
        self.addCleanup(relay.close)
        announcer = Announcer(device["instance"], SERVICE, device["txt"], relay.port)
        self.addCleanup(announcer.close)
        self.wait(lambda: self.matter.answered(request), 90, "not commissioned")
        self.matter.result(request)

        node = self.ask("describe", 60)
        self.assertEqual(
            {int(e): c["descriptor"]["deviceTypeList"][0]["deviceType"] for e, c in node.items() if e != "0"},
            DEVICE_TYPES)

        # Short: once its receiver is on for good, the emulator runs the chip
        # at a few per cent of real time.
        t0 = emu.now_ms
        self.move_to(TO_OPEN)
        self.assertIsNotNone(emu.on_at(A_OPEN, t0))
        self.wait_state(5, mainState=MOVING)
        self.ask("invoke", endpoint=CLOSURE, cluster="closureControl", command="stop")
        self.assertEqual(emu.relays_on(), [])
        self.wait_state(5, mainState=STOPPED)

        # And without the network: as ever.
        self.node.close()
        emu.press(PUSH_BUTTON)
        # After the pause before a motor may reverse.
        self.assertTrue(emu.run_until(lambda: emu.relays_on(), 5000), "\n".join(emu.log()[-20:]))


if not (os.path.exists(IMAGE) and os.path.exists(OT_CLI)) or missing():
    TestMatterThread = unittest.skip("run emu/matter_thread.sh")(TestMatterThread)

if __name__ == "__main__":
    unittest.main()
