"""Shared by the emulator tests: the gate board's wiring (pins as in
src/bin/main.rs, timing as in src/physical/gate_config.rs), `GateEmu` and a
TestCase base that checks the relay interlocks after every test."""

import math
import os
import unittest

from cosim import MS, Edge, Emulator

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
        kwargs.setdefault("analog_pins", (CLAMP_A, CLAMP_B))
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


# ------------------------------------------------------------ motor currents

# src/bin/main.rs / src/physical/current.rs: one clamp per leaf on ADC1.
CLAMP_A, CLAMP_B = 1, 2
CLAMP_BIAS_MV = 1650
CLAMP_MV_PER_A = 200  # SCT-013-005: 5 A -> 1 V RMS

INRUSH_MS = 800
INRUSH_A = 3.0
RUNNING_A = 1.0
STALL_A = 1.9

MAINS_HZ = 50
WAVE_PERIOD_NS = 1_000_000  # a voltage every 1 ms: 20 per mains period, 2x the ADC's 500 Hz


class LeafModel:
    """One leaf as the physical world sees it: it moves while one of its
    relays is energized, at its *real* speed, and its motor draws inrush,
    running or stall current (against the end stop or an obstacle)."""

    def __init__(self, open_pin: int, close_pin: int, clamp_pin: int, full_ms: float, open: bool = False):
        self.open_pin, self.close_pin, self.clamp_pin = open_pin, close_pin, clamp_pin
        self.full_ms = full_ms
        self.position_ms = full_ms if open else 0.0
        self.running: tuple[str, float] | None = None  # (direction, since_ms)
        # (from_ms, direction or None for both): something blocks the leaf.
        self.obstacle: tuple[float, str | None] | None = None
        # Current the clamp reports while the motor is off (a fault).
        self.idle_a = 0.0
        # No clamp plugged in: the pad only sees the bias, flat.
        self.missing = False
        # The motor current during the last step (A RMS), and its direction.
        self.last_amps = 0.0
        self.direction: str | None = None

    @property
    def position(self) -> float:
        """Real position, 0.0 = closed .. 1.0 = open."""
        return self.position_ms / self.full_ms

    @property
    def clamp(self) -> str:
        """"ok", "missing" (nothing plugged in) or "faulty" (reads 1 A
        with the motor off)."""
        return "missing" if self.missing else "faulty" if self.idle_a else "ok"

    @clamp.setter
    def clamp(self, mode: str):
        if mode not in ("ok", "missing", "faulty"):
            raise ValueError(mode)
        self.missing = mode == "missing"
        self.idle_a = 1.0 if mode == "faulty" else 0.0

    def set_travel(self, full_ms: float):
        """A new real travel time, keeping the leaf where it is."""
        position = self.position
        self.full_ms = full_ms
        self.position_ms = position * full_ms

    def blocked(self, direction: str, now_ms: float) -> bool:
        at_end = self.position_ms >= self.full_ms if direction == "open" else self.position_ms <= 0
        obstacle = self.obstacle is not None and now_ms >= self.obstacle[0] and self.obstacle[1] in (None, direction)
        return at_end or obstacle

    def step(self, levels: dict[int, bool], now_ms: float, step_ms: float) -> float:
        """Advances the leaf over one step from the relay levels at its
        start; returns the motor current (A RMS) during it."""
        direction = "open" if levels[self.open_pin] else "close" if levels[self.close_pin] else None
        self.direction = direction
        self.last_amps = self._step(direction, now_ms, step_ms)
        return self.last_amps

    def _step(self, direction: str | None, now_ms: float, step_ms: float) -> float:
        if direction is None:
            self.running = None
            return self.idle_a
        if self.running is None or self.running[0] != direction:
            self.running = (direction, now_ms)
        if now_ms - self.running[1] < INRUSH_MS:
            current = INRUSH_A
        elif self.blocked(direction, now_ms):
            current = STALL_A
        else:
            current = RUNNING_A
        if not self.blocked(direction, now_ms):
            delta = step_ms if direction == "open" else -step_ms
            self.position_ms = min(self.full_ms, max(0.0, self.position_ms + delta))
        return current


class MotorWorld:
    """Both leaves, feeding each clamp's output (a 50 Hz sine around the
    bias, scaled to the motor current) into its ADC pad, step by step."""

    def __init__(self, emu: "GateEmu", a: LeafModel, b: LeafModel):
        self.emu, self.leaves = emu, (a, b)
        emu.before_step = self.before_step
        # Relay pins the firmware has driven since the last chip reset.
        # Before that they are released, which esp-emu reports as high -
        # not "motor on" (on the board the pull-downs keep the relays off).
        self._driven: set[int] = set()
        self._boots = emu.boots

    def _relay_levels(self) -> dict[int, bool]:
        emu = self.emu
        if emu.boots != self._boots:
            self._driven.clear()
            self._boots = emu.boots
        levels = {}
        for leaf in self.leaves:
            for pin in (leaf.open_pin, leaf.close_pin):
                if not emu.levels[pin]:
                    self._driven.add(pin)
                levels[pin] = emu.levels[pin] and pin in self._driven
        return levels

    def before_step(self, start_ns: int, length_ns: int):
        now_ms, step_ms = start_ns / MS, length_ns / MS
        count = max(1, length_ns // WAVE_PERIOD_NS)
        levels = self._relay_levels()
        for leaf in self.leaves:
            amps = leaf.step(levels, now_ms, step_ms)
            peak_mv = 0.0 if leaf.missing else amps * CLAMP_MV_PER_A * math.sqrt(2)
            wave = [
                CLAMP_BIAS_MV + peak_mv * math.sin(2 * math.pi * MAINS_HZ * (start_ns + k * WAVE_PERIOD_NS) / 1e9)
                for k in range(count)
            ]
            self.emu.analog_wave(leaf.clamp_pin, start_ns, WAVE_PERIOD_NS, wave)
