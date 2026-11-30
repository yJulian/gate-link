"""Shared by the emulator tests: the gate board's wiring (pins as in
src/bin/main.rs, timing as in src/physical/gate_config.rs), `GateEmu` and a
TestCase base that checks the relay interlocks after every test."""

import os
import unittest

from cosim import Emulator, Edge

HERE = os.path.dirname(os.path.abspath(__file__))
IMAGE = os.environ.get("GATE_EMU_IMAGE", os.path.join(HERE, "..", "target", "emu", "flash.bin"))

# src/bin/main.rs - inputs are active-low with pull-up.
BOOT_BUTTON = 0  # held 5 s at boot: erase the stored config
PUSH_BUTTON = 7
RADIO = 8
WIND_SENSOR = 9
WIND_RESET = 10
BARRIER1 = 11
BARRIER2 = 12
BYPASS = 13
INPUTS = (BOOT_BUTTON, PUSH_BUTTON, RADIO, WIND_SENSOR, WIND_RESET, BARRIER1, BARRIER2, BYPASS)

A_OPEN, A_CLOSE, B_OPEN, B_CLOSE, LAMP = 15, 16, 17, 18, 21
RELAYS = (A_OPEN, A_CLOSE, B_OPEN, B_CLOSE)
NAMES = {A_OPEN: "A_OPEN", A_CLOSE: "A_CLOSE", B_OPEN: "B_OPEN", B_CLOSE: "B_CLOSE", LAMP: "LAMP"}

# src/physical/gate_config.rs
RUN_MS = 15_000
OVERRUN_MS = 1_000
LEAF_DELAY_MS = 3_000  # A opens first, B closes first
REVERSE_PAUSE_MS = 1_000
BLINK_HALF_MS = 500

# A press is accepted after 5 stable 10ms samples; a barrier level is polled
# every 20ms. Upper bounds for "how soon after the input did it react".
PRESS_LATENCY_MS = (40, 60)
BARRIER_LATENCY_MS = 25
TIMING_SLACK_MS = 5  # timer granularity between two relay switches


class GateEmu(Emulator):
    """The firmware with the gate board's wiring: inputs driven, relays and
    lamp watched."""

    def __init__(self, image: str = IMAGE, **kwargs):
        super().__init__(image, INPUTS, RELAYS + (LAMP,), **kwargs)

    def boot(self):
        if not self.wait_for_log("Embassy initialized!", timeout_ms=3000):
            raise AssertionError("firmware did not boot:\n" + "\n".join(self.log()))
        self.run(200)  # input tasks take their first samples

    def relay_edges(self, since_ms: float) -> list[Edge]:
        return [e for e in self.edges_since(since_ms) if e.pin in RELAYS]

    def on_at(self, pin: int, since_ms: float) -> float | None:
        """When `pin` was first switched on at or after `since_ms`."""
        for e in self.edges_since(since_ms):
            if e.pin == pin and e.level:
                return e.t_ms
        return None

    def off_at(self, pin: int, since_ms: float) -> float | None:
        for e in self.edges_since(since_ms):
            if e.pin == pin and not e.level:
                return e.t_ms
        return None

    def relays_on(self) -> list[str]:
        return [NAMES[p] for p in RELAYS if self.levels[p]]


class GateTestCase(unittest.TestCase):
    """Base for tests with one `self.emu`: after every test, checks the
    invariants a real installation relies on."""

    emu: GateEmu

    def start(self, image: str = IMAGE, **kwargs) -> GateEmu:
        if not os.path.exists(image):
            self.skipTest(f"no flash image at {image} - run emu/run.sh")
        self.emu = GateEmu(image, **kwargs)
        self.addCleanup(self.emu.close)
        self.emu.boot()
        return self.emu

    def tearDown(self):
        if not hasattr(self, "emu"):
            return
        # Hold every test to the invariants a real installation relies on.
        self.assert_interlocks()
        self.assertEqual(self.emu.clock.get("events_fired_late", 0), 0, "input drive fired late")

    # -- invariants

    def assert_interlocks(self):
        """For each boot: a leaf's open and close relays are never on
        together, and a motor stays off for REVERSE_PAUSE before it is
        energized in the other direction."""
        for boot in range(self.emu.boots + 1):
            for open_pin, close_pin in ((A_OPEN, A_CLOSE), (B_OPEN, B_CLOSE)):
                on = {open_pin: False, close_pin: False}
                last_off = {open_pin: None, close_pin: None}
                # Until main() first drives a relay pin low it is released,
                # which esp-emu reports as high: not "on" - on the board the
                # pull-downs decide what the relay drivers see.
                driven = {open_pin: False, close_pin: False}
                for e in self.emu.edges:
                    if e.boot != boot or e.pin not in on:
                        continue
                    if not driven[e.pin]:
                        driven[e.pin] = not e.level
                        continue
                    other = close_pin if e.pin == open_pin else open_pin
                    if e.level:
                        self.assertFalse(on[other], f"{NAMES[e.pin]} on while {NAMES[other]} on at {e.t_ms:.1f}ms")
                        if last_off[other] is not None:
                            self.assertGreaterEqual(
                                e.t_ms - last_off[other], REVERSE_PAUSE_MS - TIMING_SLACK_MS,
                                f"{NAMES[e.pin]} reversed {e.t_ms - last_off[other]:.0f}ms after {NAMES[other]} off",
                            )
                    else:
                        last_off[e.pin] = e.t_ms
                    on[e.pin] = e.level

    def assertNear(self, actual, expected, slack=TIMING_SLACK_MS, msg=None):
        self.assertIsNotNone(actual, msg)
        self.assertLessEqual(abs(actual - expected), slack, msg or f"{actual:.1f} != {expected:.1f} ± {slack}")

    def press_and_get_start(self, pin: int) -> float:
        """Press `pin`; return when the first relay switched on, after
        checking the debounce latency."""
        emu = self.emu
        t_press = emu.now_ms
        emu.press(pin, 200)
        starts = [e.t_ms for e in emu.relay_edges(t_press) if e.level]
        self.assertTrue(starts, f"no relay after pressing GPIO{pin}")
        latency = starts[0] - t_press
        lo, hi = PRESS_LATENCY_MS
        self.assertTrue(lo <= latency <= hi, f"press took {latency:.1f}ms to act")
        return starts[0]
