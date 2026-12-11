"""Shared by the emulator tests: the gate-link board's wiring (as in
src/physical/board.rs, timing as in src/physical/gate_config.rs), a model
of its two I2C I/O expanders, `GateEmu` and a TestCase base that checks the
relay interlocks after every test."""

import math
import os
import unittest

from cosim import MS, Edge, Emulator

HERE = os.path.dirname(os.path.abspath(__file__))
IMAGE = os.environ.get("GATE_EMU_IMAGE", os.path.join(HERE, "..", "target", "emu", "flash.bin"))

# ESP32-C6 GPIOs (src/physical/board.rs).
BOOT_BUTTON = 9  # held 5 s at boot: erase the stored config (active-low)
INPUT_INT = 3  # the input expander's interrupt (open drain, active-low)
I2C_SDA, I2C_SCL = 8, 10
INPUT_EXPANDER, OUTPUT_EXPANDER = 0x20, 0x21

# Everything else sits behind the expanders. Tests name those pins with
# numbers that are no GPIO: inputs 300 + expander bit (IN1 = 300), outputs
# 100 + bit, so `set`/`press`, `levels` and `edges` work alike for them.
PUSH_BUTTON = 300  # IN1
RADIO = 301  # IN2
WIND_SENSOR = 302  # IN3
WIND_RESET = 303  # IN4
BARRIER1 = 304  # IN5
BARRIER2 = 305  # IN6
BYPASS = 306  # IN7
IN8 = 307
EXPANDER_INPUTS = (PUSH_BUTTON, RADIO, WIND_SENSOR, WIND_RESET, BARRIER1, BARRIER2, BYPASS, IN8)

# The relays and triacs as the output expander switches them.
A_PWR, A_DIR, B_PWR, B_DIR, LAMP, SSR2, SSR3, SSR4 = range(100, 108)
PHYSICAL = (A_PWR, A_DIR, B_PWR, B_DIR)
# What the motors do, derived from power + direction relay: the direction
# relay is energized for closing (gate_config::DIRECTION_RELAY_ENERGIZED_FOR).
A_OPEN, A_CLOSE, B_OPEN, B_CLOSE = 200, 201, 202, 203
RELAYS = (A_OPEN, A_CLOSE, B_OPEN, B_CLOSE)
NAMES = {
    A_OPEN: "A_OPEN", A_CLOSE: "A_CLOSE", B_OPEN: "B_OPEN", B_CLOSE: "B_CLOSE", LAMP: "LAMP",
    A_PWR: "A_PWR", A_DIR: "A_DIR", B_PWR: "B_PWR", B_DIR: "B_DIR",
    SSR2: "SSR2", SSR3: "SSR3", SSR4: "SSR4",
}

# src/physical/gate_config.rs
RUN_MS = 15_000
OVERRUN_MS = 1_000
LEAF_DELAY_MS = 3_000  # A opens first, B closes first
REVERSE_PAUSE_MS = 1_000
BLINK_HALF_MS = 500
# RELAY_SETTLE: closing energizes the direction relay this long before power.
DIR_SETTLE_MS = 100

# A press is accepted after 5 stable 10ms samples (the input task may sleep
# until the expander's interrupt, then polls every 10 ms); a light barrier
# acts on the first sample after the interrupt. Upper bounds for "how soon
# after the input did a relay react".
PRESS_LATENCY_MS = (40, 60)
BARRIER_LATENCY_MS = 15
# How late a drive may fire. Those scheduled while the chip stands still are
# exact, but the expander releases its interrupt in the middle of a step, in
# answer to a read: depending on the host, the chip is then already a
# microsecond or two further. Far below anything the firmware can notice.
MAX_LATENESS_NS = 50_000
TIMING_SLACK_MS = 5  # timer granularity between two relay switches


class Pca9554:
    """A PCA9554/TCA9554 as the board has them: input, output, polarity and
    config register; a write sets the register pointer and writes the
    following bytes to that register, a read returns it (no
    auto-increment). Its state survives a reset of the ESP32."""

    def __init__(self):
        self.regs = [0xFF, 0xFF, 0x00, 0xFF]  # power-up values
        self.pointer = 0

    def transaction(self, write: bytes, read_len: int, input_port: int) -> bytes:
        self.regs[0] = input_port
        if write:
            self.pointer = write[0] & 3
            for b in write[1:]:
                if self.pointer != 0:
                    self.regs[self.pointer] = b
        return bytes([self.regs[self.pointer]] * read_len)

    @property
    def driven_high(self) -> int:
        """Output pins driving high (a pin that is an input is released, and
        the board's pull-downs keep its relay or triac off)."""
        return self.regs[1] & ~self.regs[3] & 0xFF


class GateEmu(Emulator):
    """The firmware on the gate-link board: the BOOT button and the input
    expander's interrupt driven, both expanders answered on the I2C bus,
    the sensor pads fed with analog values."""

    def __init__(self, image: str = IMAGE, **kwargs):
        kwargs.setdefault("analog_pins", (SENSOR_A, SENSOR_B))
        self.outputs = Pca9554()
        self.inputs = Pca9554()
        self.input_port = 0xFF  # all released (high)
        self._scheduled: list[tuple[int, int, bool]] = []  # (t_ns, bit, level)
        self.input_read_ms = 0.0  # when the firmware last read the inputs
        super().__init__(
            image, (BOOT_BUTTON, INPUT_INT), (), i2c=(I2C_SCL, I2C_SDA, (INPUT_EXPANDER, OUTPUT_EXPANDER)),
            **kwargs,
        )
        for pin in EXPANDER_INPUTS:
            self.levels[pin] = True
        for pin in PHYSICAL + (LAMP, SSR2, SSR3, SSR4) + RELAYS:
            self.levels[pin] = False
        self.on_i2c = self._i2c
        self.on_chip_reset = self._chip_reset

    def boot(self):
        if not self.wait_for_log("Embassy initialized!", timeout_ms=3000):
            raise AssertionError("firmware did not boot:\n" + "\n".join(self.log()))
        self.run(200)  # the input task takes its first samples

    # -- the expanders

    def set(self, pin: int, level: bool, after_ms: float = 0):
        if pin not in EXPANDER_INPUTS:
            return super().set(pin, level, after_ms)
        at = self.now_ns + int(after_ms * MS)
        self._scheduled.append((at, pin - 300, level))
        self._scheduled.sort()
        # The expander pulls INT low on every input change (until it is read).
        super().set(INPUT_INT, False, after_ms)

    def _inputs_at(self, t_ns: int) -> int:
        while self._scheduled and self._scheduled[0][0] <= t_ns:
            _, bit, level = self._scheduled.pop(0)
            self.input_port = self.input_port | 1 << bit if level else self.input_port & ~(1 << bit)
            self.levels[300 + bit] = level
        return self.input_port

    def _chip_reset(self, t_ns: int):
        # The inputs stay as driven; anything still scheduled happens now
        # (the new boot's clock restarts at 0).
        self._inputs_at(1 << 62)

    def _i2c(self, t_ns: int, addr: int, write: bytes, read_len: int, continues: bool):
        port = self._inputs_at(t_ns)
        if addr == INPUT_EXPANDER:
            data = self.inputs.transaction(write, read_len, port)
            if read_len:  # reading clears the interrupt
                self.input_read_ms = t_ns / MS
                self._send_drive(t_ns, INPUT_INT, True)
            return True, data
        if addr == OUTPUT_EXPANDER:
            data = self.outputs.transaction(write, read_len, self.outputs.driven_high)
            self._outputs_changed(t_ns)
            return True, data
        return False, b""

    def _send_drive(self, t_ns: int, pin: int, level: bool):
        from cosim import _gpio_drive

        self._send(_gpio_drive(t_ns, pin, level))

    def _record(self, t_ns: int, pin: int, level: bool):
        if self.levels.get(pin) != level:
            self.levels[pin] = level
            self.edges.append(Edge(t_ns / MS, pin, level, self.boots))

    def _outputs_changed(self, t_ns: int):
        high = self.outputs.driven_high
        for bit in range(8):
            self._record(t_ns, 100 + bit, bool(high >> bit & 1))
        for pwr, dir_, opening, closing in ((A_PWR, A_DIR, A_OPEN, A_CLOSE), (B_PWR, B_DIR, B_OPEN, B_CLOSE)):
            # Open first if it goes off, so "on" edges never overlap.
            powered, energized = self.levels[pwr], self.levels[dir_]
            for pin, on in sorted(((opening, powered and not energized), (closing, powered and energized)), key=lambda x: x[1]):
                self._record(t_ns, pin, on)

    def input_latency(self) -> float:
        """Changes an input (IN8, which nothing is connected to) and returns
        how long the firmware takes to read it: how long any other, like a
        light barrier, has to wait right now."""
        t0 = self.now_ms
        self.set(IN8, not self.levels[IN8])
        if not self.run_until(lambda: self.input_read_ms >= t0, 5000, step_ms=5):
            raise AssertionError("the firmware doesn't read its inputs")
        return self.input_read_ms - t0

    # -- what a test reads

    def relay_edges(self, since_ms: float) -> list[Edge]:
        """Motor starts and stops (open/close per leaf)."""
        return [e for e in self.edges_since(since_ms) if e.pin in RELAYS]

    def physical_edges(self, since_ms: float) -> list[Edge]:
        """Every power and direction relay switching."""
        return [e for e in self.edges_since(since_ms) if e.pin in PHYSICAL]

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
        """The motors running, e.g. ["A_OPEN", "B_OPEN"]."""
        return [NAMES[p] for p in RELAYS if self.levels[p]]

    def physical_on(self) -> list[str]:
        return [NAMES[p] for p in PHYSICAL if self.levels[p]]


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
        late_ns = self.emu.clock.get("max_lateness_ns", 0)
        self.assertLessEqual(late_ns, MAX_LATENESS_NS, f"input drive fired {late_ns} ns late")

    # -- invariants

    def assert_interlocks(self):
        """Per leaf: the direction relay never switches while the power
        relay is closed, nor within DIR_SETTLE of it opening, and the power
        relay closes only DIR_SETTLE after the direction relay switched;
        the motor stays off for REVERSE_PAUSE before it runs the other way.
        (A chip reset doesn't reset the expander: what was on stays on until
        the new boot switches it off, so timings are compared per boot.)"""
        slack = TIMING_SLACK_MS
        for pwr, dir_ in ((A_PWR, A_DIR), (B_PWR, B_DIR)):
            powered, boot, power_off, dir_at = False, 0, None, None
            for e in self.emu.edges:
                if e.pin not in (pwr, dir_):
                    continue
                if e.boot != boot:
                    boot, power_off, dir_at = e.boot, None, None
                name = NAMES[e.pin]
                if e.pin == dir_:
                    self.assertFalse(powered, f"{name} switched under load at {e.t_ms:.1f}ms")
                    if power_off is not None:
                        self.assertGreaterEqual(e.t_ms - power_off, DIR_SETTLE_MS - slack, f"{name} at {e.t_ms:.1f}ms")
                    dir_at = e.t_ms
                else:
                    if e.level and dir_at is not None:
                        self.assertGreaterEqual(e.t_ms - dir_at, DIR_SETTLE_MS - slack, f"{name} on at {e.t_ms:.1f}ms")
                    if not e.level:
                        power_off = e.t_ms
                    powered = e.level
        for boot in range(self.emu.boots + 1):
            for open_pin, close_pin in ((A_OPEN, A_CLOSE), (B_OPEN, B_CLOSE)):
                on = {open_pin: False, close_pin: False}
                last_off = {open_pin: None, close_pin: None}
                for e in self.emu.edges:
                    if e.boot != boot or e.pin not in on:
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
        """Press `pin`; return when the first relay switched on (for
        closing: the direction relay, DIR_SETTLE before the motor starts),
        after checking the debounce latency."""
        emu = self.emu
        t_press = emu.now_ms
        emu.press(pin, 200)
        starts = [e.t_ms for e in emu.physical_edges(t_press) if e.level]
        self.assertTrue(starts, f"no relay after pressing {NAMES.get(pin, pin)}")
        latency = starts[0] - t_press
        lo, hi = PRESS_LATENCY_MS
        self.assertTrue(lo <= latency <= hi, f"press took {latency:.1f}ms to act")
        return starts[0]


# ------------------------------------------------------------ motor currents

# src/physical/current.rs: an ACS724 per leaf (100 mV/A around 2.5 V),
# halved by a divider, on ADC1.
SENSOR_A, SENSOR_B = 0, 1
SENSOR_BIAS_MV = 1250
SENSOR_MV_PER_A = 50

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
        # Current the sensor reports while the motor is off (a fault).
        self.idle_a = 0.0
        # No sensor signal (unpowered, not fitted): the pad only sees the bias, flat.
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
    """Both leaves, feeding each current sensor's output (a 50 Hz sine
    around the bias, scaled to the motor current) into its ADC pad, step by
    step."""

    def __init__(self, emu: "GateEmu", a: LeafModel, b: LeafModel):
        self.emu, self.leaves = emu, (a, b)
        emu.before_step = self.before_step

    def before_step(self, start_ns: int, length_ns: int):
        now_ms, step_ms = start_ns / MS, length_ns / MS
        count = max(1, length_ns // WAVE_PERIOD_NS)
        levels = self.emu.levels
        for leaf in self.leaves:
            amps = leaf.step(levels, now_ms, step_ms)
            peak_mv = 0.0 if leaf.missing else amps * SENSOR_MV_PER_A * math.sqrt(2)
            wave = [
                SENSOR_BIAS_MV + peak_mv * math.sin(2 * math.pi * MAINS_HZ * (start_ns + k * WAVE_PERIOD_NS) / 1e9)
                for k in range(count)
            ]
            self.emu.analog_wave(leaf.clamp_pin, start_ns, WAVE_PERIOD_NS, wave)
