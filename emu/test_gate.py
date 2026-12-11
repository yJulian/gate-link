"""End-to-end tests of the real firmware image in esp-emu.

The gate logic itself is unit-tested on the host (gate-core); these tests
check what only the real binary can show: the board wiring (which expander
pin is which input, relay and triac), the expanders driven through the real
I2C driver, input polarity and debouncing on real reads, the task wiring,
and persistence through the real flash driver across a chip reset.

The image boots with blank config, i.e. in provisioning mode - local control
has to work there too.

    emu/run.sh                     # build, make the image, run all tests
    python3 -m unittest -v test_gate.TestGate.test_push_button_opens
"""

from gate_emu import (
    A_CLOSE, A_DIR, A_OPEN, A_PWR, B_CLOSE, B_DIR, B_OPEN, B_PWR, BARRIER1, BARRIER2,
    BLINK_HALF_MS, BYPASS, DIR_SETTLE_MS, LAMP, LEAF_DELAY_MS, OVERRUN_MS, PRESS_LATENCY_MS,
    BARRIER_LATENCY_MS, RADIO, RUN_MS, PUSH_BUTTON, SSR2, SSR3, SSR4, WIND_RESET,
    WIND_SENSOR, GateTestCase,
)


class TestGate(GateTestCase):
    def setUp(self):
        self.start()

    # -- scenarios

    def test_boot_leaves_relays_off(self):
        emu = self.emu
        self.assertEqual(emu.relays_on(), [])
        self.assertFalse(emu.levels[LAMP])
        t = emu.now_ms
        emu.run(3000)
        self.assertEqual(emu.edges_since(t), [], "an output moved without any input")

    def test_push_button_opens(self):
        emu = self.emu
        t0 = self.press_and_get_start(PUSH_BUTTON)
        emu.run(RUN_MS + OVERRUN_MS + LEAF_DELAY_MS + 1000)

        self.assertNear(emu.on_at(A_OPEN, t0), t0)
        self.assertNear(emu.on_at(B_OPEN, t0), t0 + LEAF_DELAY_MS)
        self.assertNear(emu.off_at(A_OPEN, t0), t0 + RUN_MS + OVERRUN_MS)
        self.assertNear(emu.off_at(B_OPEN, t0), t0 + LEAF_DELAY_MS + RUN_MS + OVERRUN_MS)
        self.assertIsNone(emu.on_at(A_CLOSE, t0))
        self.assertIsNone(emu.on_at(B_CLOSE, t0))

        lamp = [e for e in emu.edges_since(t0) if e.pin == LAMP]
        self.assertGreater(len(lamp), 30, "warning light did not blink through the movement")
        for a, b in zip(lamp, lamp[1:]):
            self.assertNear(b.t_ms - a.t_ms, BLINK_HALF_MS)
        self.assertEqual(emu.relays_on(), [])
        self.assertFalse(emu.levels[LAMP], "warning light left on after the gate settled")

    def test_radio_impulse_stops_moving_gate(self):
        emu = self.emu
        self.press_and_get_start(RADIO)
        emu.run(5000)
        self.assertEqual(emu.relays_on(), ["A_OPEN", "B_OPEN"])

        t_stop = emu.now_ms
        emu.press(RADIO, 200)
        emu.run(1000)
        self.assertEqual(emu.relays_on(), [])
        for pin in (A_OPEN, B_OPEN):
            self.assertLessEqual(emu.off_at(pin, t_stop) - t_stop, PRESS_LATENCY_MS[1])
        self.assertFalse(emu.levels[LAMP])

    def test_short_spike_is_not_a_press(self):
        emu = self.emu
        t = emu.now_ms
        emu.set(PUSH_BUTTON, False)
        emu.set(PUSH_BUTTON, True, after_ms=30)  # shorter than 5 samples
        emu.run(2000)
        self.assertEqual(emu.relay_edges(t), [])

    def test_light_barrier1_stops_opening_and_blocks(self):
        emu = self.emu
        self.press_and_get_start(PUSH_BUTTON)
        emu.run(5000)
        t_break = emu.now_ms
        emu.set(BARRIER1, False)  # beam broken
        emu.run(500)
        self.assertEqual(emu.relays_on(), [])
        for pin in (A_OPEN, B_OPEN):
            self.assertLessEqual(emu.off_at(pin, t_break) - t_break, BARRIER_LATENCY_MS)

        # While the beam stays broken, an impulse does not move the gate.
        t = emu.now_ms
        emu.press(PUSH_BUTTON, 200)
        emu.run(2000)
        self.assertEqual([e for e in emu.relay_edges(t) if e.level], [])

    def test_wind_forces_open_and_ignores_impulse(self):
        emu = self.emu
        t0 = self.press_and_get_start(WIND_SENSOR)
        self.assertNear(emu.on_at(A_OPEN, t0), t0)
        emu.run(4000)

        # Impulse is ignored while the wind lock holds: nothing stops.
        t = emu.now_ms
        emu.press(PUSH_BUTTON, 200)
        emu.run(500)
        self.assertEqual(emu.relays_on(), ["A_OPEN", "B_OPEN"])
        self.assertEqual([e for e in emu.relay_edges(t) if not e.level], [])

        # Resetting the lock does not stop the forced open either.
        emu.press(WIND_RESET, 200)
        emu.run(500)
        self.assertEqual(emu.relays_on(), ["A_OPEN", "B_OPEN"])

    def test_open_position_survives_reset(self):
        emu = self.emu
        self.press_and_get_start(PUSH_BUTTON)
        emu.run(RUN_MS + OVERRUN_MS + LEAF_DELAY_MS + 1000)  # fully open, persisted
        self.assertEqual(emu.relays_on(), [])

        emu.reset()
        emu.boot()
        self.assertEqual(emu.relays_on(), [])

        # The firmware still knows it is open, so an impulse closes:
        # B first, A after its delay.
        t0 = self.press_and_get_start(PUSH_BUTTON)
        emu.run(LEAF_DELAY_MS + 1000)
        self.assertNear(emu.on_at(B_CLOSE, t0), t0 + DIR_SETTLE_MS)
        self.assertNear(emu.on_at(A_CLOSE, t0), t0 + LEAF_DELAY_MS + DIR_SETTLE_MS)
        self.assertIsNone(emu.on_at(A_OPEN, t0))
        self.assertIsNone(emu.on_at(B_OPEN, t0))

    def test_light_barrier2_only_blocks_closing(self):
        emu = self.emu
        self.press_and_get_start(PUSH_BUTTON)
        emu.run(2000)

        # Opening ignores barrier 2 (and B still starts after its delay).
        t = emu.now_ms
        emu.set(BARRIER2, False)
        emu.run(2000)
        self.assertEqual(emu.relays_on(), ["A_OPEN", "B_OPEN"])
        self.assertEqual([e for e in emu.relay_edges(t) if not e.level], [])
        emu.set(BARRIER2, True)
        emu.run(RUN_MS + OVERRUN_MS + LEAF_DELAY_MS)
        self.assertEqual(emu.relays_on(), [])

        # Closing (B first) stops as soon as barrier 2 breaks ...
        t0 = self.press_and_get_start(PUSH_BUTTON)
        self.assertNear(emu.on_at(B_CLOSE, t0), t0 + DIR_SETTLE_MS)
        emu.run(2000)
        t_break = emu.now_ms
        emu.set(BARRIER2, False)
        emu.run(500)
        self.assertEqual(emu.relays_on(), [])
        self.assertLessEqual(emu.off_at(B_CLOSE, t_break) - t_break, BARRIER_LATENCY_MS)

        # ... and cannot start again while it stays broken.
        t = emu.now_ms
        emu.press(PUSH_BUTTON, 200)
        emu.run(2000)
        self.assertEqual([e for e in emu.relay_edges(t) if e.level], [])

    def test_bypass_input_lets_one_movement_past_barrier1(self):
        emu = self.emu
        emu.set(BARRIER1, False)  # faulty barrier: beam reads broken
        emu.run(200)

        # Arming the bypass blinks the lamp but moves nothing.
        t = emu.now_ms
        emu.press(BYPASS, 200)
        emu.run(1500)
        self.assertEqual(emu.relay_edges(t), [])
        self.assertTrue([e for e in emu.edges_since(t) if e.pin == LAMP], "lamp does not show the armed bypass")

        # The next movement ignores the broken beam and runs to the end.
        t0 = self.press_and_get_start(PUSH_BUTTON)
        emu.run(RUN_MS + OVERRUN_MS + LEAF_DELAY_MS + 1000)
        self.assertNear(emu.off_at(B_OPEN, t0), t0 + LEAF_DELAY_MS + RUN_MS + OVERRUN_MS)
        self.assertFalse(emu.levels[LAMP])

        # One-shot: with the beam still broken, nothing moves any more.
        t = emu.now_ms
        emu.press(PUSH_BUTTON, 200)
        emu.run(2000)
        self.assertEqual([e for e in emu.relay_edges(t) if e.level], [])

    def test_closing_switches_direction_then_power_and_back(self):
        emu = self.emu
        self.press_and_get_start(PUSH_BUTTON)
        emu.run(RUN_MS + OVERRUN_MS + LEAF_DELAY_MS + 1000)  # open

        t0 = self.press_and_get_start(PUSH_BUTTON)  # close: B first
        emu.run(LEAF_DELAY_MS + RUN_MS + OVERRUN_MS + 1000)
        b = [(e.pin, e.level, round(e.t_ms - t0)) for e in emu.physical_edges(t0) if e.pin in (B_PWR, B_DIR)]
        run = RUN_MS + OVERRUN_MS
        self.assertEqual(
            [(pin, level) for pin, level, _ in b],
            [(B_DIR, True), (B_PWR, True), (B_PWR, False), (B_DIR, False)],
        )
        # The direction relay drops out once the whole gate is idle (A
        # finishes 3 s later), and only once A's power relay has opened.
        for (_, _, t), expected in zip(b, (0, DIR_SETTLE_MS, DIR_SETTLE_MS + run, LEAF_DELAY_MS + DIR_SETTLE_MS + run)):
            self.assertLessEqual(abs(t - expected), 5, b)
        self.assertNear(emu.off_at(A_DIR, t0), t0 + LEAF_DELAY_MS + DIR_SETTLE_MS + run + DIR_SETTLE_MS)
        self.assertEqual(emu.physical_on(), [])

    def test_a_reset_releases_relays_left_on(self):
        emu = self.emu
        # The expander isn't reset with the chip: a reset mid-movement leaves
        # the motors running until the new boot takes the expander over.
        self.press_and_get_start(PUSH_BUTTON)
        emu.run(4000)
        self.assertEqual(emu.physical_on(), ["A_PWR", "B_PWR"])
        self.assertTrue(emu.levels[A_OPEN] and emu.levels[B_OPEN])
        emu.reset()
        # Nearly all of this is the bootloader, which checks the whole image
        # first: every 100 KiB of firmware cost some 8 ms (here about 100 ms).
        emu.run(150)
        self.assertEqual(emu.physical_on(), [])
        off = [e.t_ms for e in emu.physical_edges(0) if not e.level]
        self.assertTrue(off and max(off) < 150, f"relays released only at {off} ms after the reset")

    def test_spare_outputs_stay_off(self):
        emu = self.emu
        self.press_and_get_start(PUSH_BUTTON)
        emu.run(2000)
        for pin in (SSR2, SSR3, SSR4):
            self.assertFalse(emu.levels[pin])
            self.assertEqual([e for e in emu.edges if e.pin == pin], [])


if __name__ == "__main__":
    unittest.main()
