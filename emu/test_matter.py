"""The Matter firmware: added to a network over Bluetooth by a real Matter
controller (see matter_controller.py), then controlled over Wi-Fi.

`emu/matter.sh` builds and installs what this needs; without it the tests
are skipped.
"""

from __future__ import annotations

import os
import unittest

from cosim import free_port
from gate_emu import (
    A_CLOSE, A_OPEN, B_CLOSE, B_OPEN, BARRIER1, BARRIER_LATENCY_MS, BOOT_BUTTON, HERE, LAMP, LEAF_DELAY_MS, OVERRUN_MS, PUSH_BUTTON,
    RELAYS, RUN_MS, SSR2, SSR3, SSR4, WIND_SENSOR, GateTestCase, LeafModel, MotorWorld,
)
from matter_controller import ControllerError, MatterController, missing, pairing_code, run_until

IMAGE = os.path.join(HERE, "..", "target", "emu", "matter.bin")
ELF = os.path.join(HERE, "..", "matter", "target", "riscv32imac-unknown-none-elf", "release", "matter_gate")
# The emulator's access point.
WIFI = {"ssid": "myssid", "password": "mypassword"}

# matter/core/src/node.rs
CLOSURE = 1
OUTPUTS = {2: SSR2, 3: SSR3, 4: SSR4}
BYPASS, WIND_LOCK = 5, 6
MOTORS = 7
MAINS_VOLTAGE_V = 230
# Device types (Matter device library).
DEVICE_TYPES = {CLOSURE: 0x0230, 2: 0x010A, 3: 0x010A, 4: 0x010A, 5: 0x010A, 6: 0x010A, MOTORS: 0x0510}

# ClosureControl: MainStateEnum, CurrentPositionEnum, TargetPositionEnum, ClosureErrorEnum
STOPPED, MOVING, PROTECTED = 0, 1, 5
FULLY_CLOSED, FULLY_OPENED, PARTIALLY_OPENED = 0, 1, 2
TO_CLOSED, TO_OPEN = 0, 1
BLOCKED_BY_SENSOR = 1

TRAVEL_S = (RUN_MS + LEAF_DELAY_MS + OVERRUN_MS) / 1000 + 2


class MatterTestCase(GateTestCase):
    """The firmware `IMAGE` next to a controller, and what one does with it."""

    IMAGE, ELF = IMAGE, ELF

    def boot(self, *extra_args: str):
        hci = free_port()
        self.matter = MatterController(hci)
        self.addCleanup(self.matter.close)
        self.start(self.IMAGE, net_options=("mdns-nat=yes",), extra_args=(
            "--elf", self.ELF, "--ble-hci", f"tcp:127.0.0.1:{hci}", *extra_args))
        self.world = MotorWorld(self.emu, LeafModel(A_OPEN, A_CLOSE, 0, RUN_MS), LeafModel(B_OPEN, B_CLOSE, 1, RUN_MS))

    def wait(self, condition, seconds: float, what: str):
        """Until `condition`, for at most `seconds` of the chip's time, which
        runs no faster than real time (and slower if the emulator can't keep
        up)."""
        if not run_until(self.emu, condition, seconds):
            log = [line for line in self.emu.log() if "BUMP" not in line and "██" not in line]
            self.fail(f"{what}\n" + "\n".join(log[-40:]) + "\n" + self.matter.log())

    def ask(self, cmd: str, seconds: float = 20, **fields):
        request = self.matter.start(cmd, **fields)
        self.wait(lambda: self.matter.answered(request), seconds, f"no answer to {cmd} {fields}")
        return self.matter.result(request)

    def state(self, endpoint: int, cluster: str = "closureControl") -> dict:
        return self.ask("state", endpoint=endpoint, cluster=cluster)

    def wait_state(self, seconds: float, endpoint: int = CLOSURE, cluster: str = "closureControl", **expected):
        """Until the controller's subscription shows `expected`."""
        def seen():
            state = self.state(endpoint, cluster)
            return all(state[k] == v for k, v in expected.items())
        self.wait(seen, seconds, f"endpoint {endpoint} never became {expected}")

    def commission(self):
        self.wait(lambda: self.matter.advertising, 10, "no Bluetooth advertising")
        self.ask("commission", 120, pairingCode=pairing_code(self.emu), wifi=WIFI)

    def move_to(self, position: int):
        self.ask("invoke", endpoint=CLOSURE, cluster="closureControl", command="moveTo", fields={"position": position})

    def switch(self, endpoint: int, on: bool):
        self.ask("invoke", endpoint=endpoint, cluster="onOff", command="on" if on else "off")

    def position(self) -> int:
        return self.state(CLOSURE)["overallCurrentState"]["position"]

    def wait_stopped_at(self, position: int):
        def seen():
            state = self.state(CLOSURE)
            return state["mainState"] == STOPPED and state["overallCurrentState"]["position"] == position
        self.wait(seen, TRAVEL_S, f"never stopped at {position}")


@unittest.skipUnless(os.path.exists(IMAGE) and not missing(), f"run emu/matter.sh ({missing()})")
class TestMatter(MatterTestCase):
    def test_the_gate_works_before_it_is_added_to_anything(self):
        self.boot()
        self.emu.press(PUSH_BUTTON)
        self.emu.run(500)
        self.assertEqual(self.emu.relays_on(), ["A_OPEN"])
        self.wait(lambda: self.matter.advertising, 10, "no Bluetooth advertising")
        self.assertTrue(pairing_code(self.emu))

    def test_controls_the_gate_over_wifi(self):
        self.boot()
        self.commission()
        emu = self.emu

        node = self.ask("describe")
        self.assertEqual(
            {int(e): c["descriptor"]["deviceTypeList"][0]["deviceType"] for e, c in node.items() if e != "0"},
            DEVICE_TYPES)
        self.assertEqual(node["1"]["closureControl"]["mainState"], STOPPED)
        self.assertEqual(self.position(), FULLY_CLOSED)

        # Opening, as it is seen from both sides.
        t0 = emu.now_ms
        self.move_to(TO_OPEN)
        self.assertIsNotNone(emu.on_at(A_OPEN, t0))
        self.wait_state(5, mainState=MOVING)
        self.assertEqual(self.state(CLOSURE)["overallTargetState"]["position"], TO_OPEN)
        # Both motors as one, and the power at the mains voltage.
        self.wait(lambda: abs(self.state(MOTORS, "electricalPowerMeasurement")["activeCurrent"] - 2000) < 200,
                  15, "no motor current")
        motors = self.state(MOTORS, "electricalPowerMeasurement")
        self.assertEqual(motors["activePower"], motors["activeCurrent"] * MAINS_VOLTAGE_V)
        self.wait_stopped_at(FULLY_OPENED)
        self.assertEqual([leaf.position for leaf in self.world.leaves], [1.0, 1.0])

        # Stopped on the way, and at once.
        self.move_to(TO_CLOSED)
        self.wait(lambda: "B_CLOSE" in emu.relays_on(), 5, "doesn't close")
        run_until(emu, lambda: False, 5)
        self.ask("invoke", endpoint=CLOSURE, cluster="closureControl", command="stop")
        self.assertEqual(emu.relays_on(), [])
        self.wait_stopped_at(PARTIALLY_OPENED)

        # A light barrier keeps it where it is, and the controller knows why.
        emu.set(BARRIER1, False)
        t0 = emu.now_ms
        self.move_to(TO_CLOSED)
        self.wait_state(5, currentErrorList=[BLOCKED_BY_SENSOR])
        self.assertEqual(emu.relay_edges(t0), [])
        emu.set(BARRIER1, True)
        self.move_to(TO_CLOSED)
        self.wait_state(5, currentErrorList=[])
        self.wait_stopped_at(FULLY_CLOSED)

        # What happens at the gate itself is reported, too.
        emu.press(PUSH_BUTTON)
        self.wait_state(5, mainState=MOVING)
        self.wait_stopped_at(FULLY_OPENED)

    def test_a_light_barrier_works_at_once_while_it_is_added(self):
        # Adding it computes cryptography for long stretches at a time.
        self.boot()
        emu = self.emu
        self.wait(lambda: self.matter.advertising, 10, "no Bluetooth advertising")
        request = self.matter.start("commission", pairingCode=pairing_code(emu), wifi=WIFI)
        latencies = []
        while not self.matter.answered(request):
            latencies.append(emu.input_latency())
            run_until(emu, lambda: False, 0.02)
        self.matter.result(request)
        self.assertGreater(len(latencies), 100)
        self.assertLess(max(latencies), BARRIER_LATENCY_MS, latencies)

    def test_switches_and_the_wind_lock(self):
        self.boot()
        self.commission()
        emu = self.emu
        for endpoint, pin in OUTPUTS.items():
            self.switch(endpoint, True)
            emu.run(50)
            self.assertEqual([p for p in OUTPUTS.values() if emu.levels[p]], [pin])
            self.wait_state(5, endpoint, "onOff", onOff=True)
            self.switch(endpoint, False)
            emu.run(50)
            self.assertFalse(emu.levels[pin])

        # The bypass makes the warning light blink.
        t0 = emu.now_ms
        self.switch(BYPASS, True)
        self.wait(lambda: emu.on_at(LAMP, t0), 2, "the light doesn't blink")
        self.switch(BYPASS, False)

        # The wind sensor opens the gate and locks it...
        emu.press(WIND_SENSOR)
        self.wait_state(5, WIND_LOCK, "onOff", onOff=True)
        self.wait_state(TRAVEL_S, mainState=PROTECTED)
        self.assertEqual(self.position(), FULLY_OPENED)
        t0 = emu.now_ms
        with self.assertRaises(ControllerError):
            self.move_to(TO_CLOSED)
        self.assertEqual([e for e in emu.edges_since(t0) if e.pin in RELAYS], [])
        # ...until it's unlocked.
        self.switch(WIND_LOCK, False)
        self.wait_state(5, mainState=STOPPED)
        self.move_to(TO_CLOSED)
        self.wait_stopped_at(FULLY_CLOSED)

    def test_comes_back_after_a_power_cut_until_it_is_reset(self):
        self.boot()
        code = pairing_code(self.emu) if self.emu.wait_for_log("PairingCode", 5000) else None
        self.commission()
        emu = self.emu
        self.move_to(TO_OPEN)
        self.wait_state(5, mainState=MOVING)
        self.wait_stopped_at(FULLY_OPENED)
        run_until(emu, lambda: False, 1)

        # Back in the network on its own, with the gate where it was.
        self.matter.advertising = None
        n_log = len(emu.log())
        emu.reset()
        self.wait(lambda: any("Netif up" in line for line in emu.log()[n_log:]), 30, "not back in the Wi-Fi")
        self.assertFalse(any("PairingCode" in line for line in emu.log()[n_log:]))
        # The controller finds out with its first command that its session is
        # gone, when nobody answers - and then makes a new one.
        for attempt in range(3):
            try:
                self.ask("invoke", 90, endpoint=CLOSURE, cluster="closureControl", command="moveTo",
                         fields={"position": TO_CLOSED})
                break
            except ControllerError:
                self.assertLess(attempt, 2, self.matter.log())
        self.wait(lambda: "B_CLOSE" in emu.relays_on(), 5, "doesn't close")
        self.wait(lambda: not emu.relays_on() and self.world.leaves[0].position == 0, TRAVEL_S + 5, "doesn't stop")
        self.assertIsNone(self.matter.advertising)

        # BOOT held for 5 s from the start: as new, with the code on the
        # label still right.
        emu.set(BOOT_BUTTON, False)
        n_log = len(emu.log())
        emu.reset()
        emu.run(6000)
        emu.set(BOOT_BUTTON, True)
        self.wait(lambda: self.matter.advertising, 10, "no Bluetooth advertising")
        self.assertEqual(pairing_code(emu, n_log), code)

    def test_identify_blinks_the_warning_light(self):
        self.boot()
        self.commission()
        emu = self.emu
        t0 = emu.now_ms
        self.ask("invoke", endpoint=CLOSURE, cluster="identify", command="identify", fields={"identifyTime": 3})
        self.wait(lambda: emu.on_at(LAMP, t0), 2, "the light doesn't blink")
        self.assertEqual(emu.relays_on(), [])
        # And stops after those 3 s.
        run_until(emu, lambda: False, 4)
        t1 = emu.now_ms
        run_until(emu, lambda: False, 2)
        self.assertIsNone(emu.on_at(LAMP, t1))
        self.assertFalse(emu.levels[LAMP])

        # Every switch has its own, which blinks the same light.
        t0 = emu.now_ms
        self.ask("invoke", endpoint=WIND_LOCK, cluster="identify", command="identify", fields={"identifyTime": 60})
        self.wait(lambda: emu.on_at(LAMP, t0), 2, "the light doesn't blink")
        self.ask("invoke", endpoint=WIND_LOCK, cluster="identify", command="identify", fields={"identifyTime": 0})
        run_until(emu, lambda: False, 1)
        t1 = emu.now_ms
        run_until(emu, lambda: False, 2)
        self.assertIsNone(emu.on_at(LAMP, t1))

    def test_a_scene_sets_the_outputs_but_not_the_bypass(self):
        self.boot()
        self.commission()
        emu = self.emu
        scene = {"groupId": 0, "sceneId": 1}
        # Output 2 on, the bypass armed: stored as scene 1 on both endpoints.
        self.switch(2, True)
        self.switch(BYPASS, True)
        for endpoint in 2, BYPASS:
            answer = self.ask("invoke", endpoint=endpoint, cluster="scenesManagement", command="storeScene", fields=scene)
            self.assertEqual(answer["status"], 0)
        self.switch(2, False)
        self.switch(BYPASS, False)
        emu.run(50)
        self.assertFalse(emu.levels[SSR2])

        for endpoint in 2, BYPASS:
            self.ask("invoke", endpoint=endpoint, cluster="scenesManagement", command="recallScene", fields=scene)
        emu.run(50)
        self.assertTrue(emu.levels[SSR2])
        self.wait_state(5, 2, "onOff", onOff=True)
        # A scene never arms a safety bypass.
        self.assertFalse(self.state(BYPASS, "onOff")["onOff"])

        # Still there after a reboot.
        self.switch(2, False)
        n_log = len(emu.log())
        emu.reset()
        self.wait(lambda: any("Netif up" in line for line in emu.log()[n_log:]), 30, "not back in the Wi-Fi")
        for attempt in range(3):
            try:
                self.ask("invoke", 90, endpoint=2, cluster="scenesManagement", command="recallScene", fields=scene)
                break
            except ControllerError:
                self.assertLess(attempt, 2, self.matter.log())
        emu.run(50)
        self.assertTrue(emu.levels[SSR2])

    def test_groups_are_offered(self):
        self.boot()
        self.commission()
        for endpoint in CLOSURE, 2, WIND_LOCK:
            answer = self.ask("invoke", endpoint=endpoint, cluster="groups", command="getGroupMembership",
                              fields={"groupList": []})
            self.assertEqual(answer["groupList"], [])


if __name__ == "__main__":
    unittest.main()
