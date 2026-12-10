"""Motor current monitoring end to end: a model of the two leaves feeds each
current sensor's 50 Hz output into the real ADC pads (GPIO0/1), and the built
firmware has to see end stops and obstacles in it - through esp-hal's ADC
driver and calibration, the sampling task, the RMS windows and the gate.

The decisions themselves are unit-tested in gate-core (gate/current_tests.rs
uses the same model); these tests show the hardware path delivers them.
"""

import re

from gate_emu import (
    A_CLOSE, A_OPEN, B_CLOSE, B_OPEN, DIR_SETTLE_MS, SENSOR_A, SENSOR_B, LEAF_DELAY_MS, OVERRUN_MS,
    PUSH_BUTTON, RUN_MS, GateTestCase, LeafModel, MotorWorld,
)

# The firmware's window is 100 ms and the hold 400 ms; a sample lands up to
# a window after the stall began, and a window is never aligned with it.
TRIP_AFTER_MS = (400, 600)


class TestCurrent(GateTestCase):
    def setUp(self):
        self.start()

    def world(self, full_ms: float, open: bool = False) -> MotorWorld:
        return MotorWorld(
            self.emu,
            LeafModel(A_OPEN, A_CLOSE, SENSOR_A, full_ms, open),
            LeafModel(B_OPEN, B_CLOSE, SENSOR_B, full_ms, open),
        )

    def assertTripped(self, off_ms, stalled_ms):
        self.assertIsNotNone(off_ms, "relay never switched off")
        lo, hi = TRIP_AFTER_MS
        self.assertTrue(lo <= off_ms - stalled_ms <= hi, f"off {off_ms - stalled_ms:.0f} ms after the stall")

    def test_end_stop_by_current_stops_each_leaf_early(self):
        emu = self.emu
        self.world(13_000)  # the real leaves are faster than the configured 15 s
        t0 = self.press_and_get_start(PUSH_BUTTON)
        emu.run(LEAF_DELAY_MS + RUN_MS + OVERRUN_MS + 1000)

        self.assertTripped(emu.off_at(A_OPEN, t0), t0 + 13_000)
        self.assertTripped(emu.off_at(B_OPEN, t0), t0 + LEAF_DELAY_MS + 13_000)
        self.assertEqual(emu.relays_on(), [])

    def test_obstacle_stops_and_backs_off(self):
        emu = self.emu
        world = self.world(13_000)
        self.press_and_get_start(PUSH_BUTTON)
        emu.run(LEAF_DELAY_MS + 13_000 + 1500)  # open, by current
        self.assertEqual(emu.relays_on(), [])

        # B, closing first, runs into something 5 s into the close.
        t0 = self.press_and_get_start(PUSH_BUTTON)
        world.leaves[1].obstacle = (t0 + 5000, "close")
        emu.run(5000 + 600)

        stop = emu.off_at(B_CLOSE, t0)
        self.assertTripped(stop, t0 + 5000)
        self.assertNear(emu.off_at(A_CLOSE, t0), stop)
        emu.run(6000)
        # Back off in opening order after the reverse pause: A, then B
        # after its delay, each for 2 s - each once its direction relay
        # (energized for closing) has dropped out.
        self.assertNear(emu.on_at(A_OPEN, stop), stop + 1000 + DIR_SETTLE_MS)
        self.assertNear(emu.off_at(A_OPEN, stop), stop + 3000 + DIR_SETTLE_MS)
        self.assertNear(emu.on_at(B_OPEN, stop), stop + 3000 + DIR_SETTLE_MS)
        self.assertNear(emu.off_at(B_OPEN, stop), stop + 5000 + DIR_SETTLE_MS)
        self.assertIsNone(emu.on_at(B_CLOSE, stop + 1), "closed again after the obstacle")

    def test_sensor_reading_current_with_motors_off_is_ignored(self):
        emu = self.emu
        world = self.world(13_000)
        # A sensor that reads 1 A even with the motor off (faulty, a broken
        # connection picking up hum): the firmware stops trusting it ...
        for leaf in world.leaves:
            leaf.idle_a = 1.0
        emu.run(4000)
        self.assertTrue(any("ignoring it" in line for line in emu.log()), "no self-check warning")

        # ... and the leaves run on time alone, past the real end stop.
        t0 = self.press_and_get_start(PUSH_BUTTON)
        emu.run(LEAF_DELAY_MS + RUN_MS + OVERRUN_MS + 1000)
        self.assertNear(emu.off_at(A_OPEN, t0), t0 + RUN_MS + OVERRUN_MS)
        self.assertNear(emu.off_at(B_OPEN, t0), t0 + LEAF_DELAY_MS + RUN_MS + OVERRUN_MS)

    def test_faster_and_slower_leaves_than_configured_find_their_end_stops(self):
        emu = self.emu
        # Configured: 15 s each. A really takes 10 s: it hits its end stop
        # at 67 % of the configured travel - only the wide end zone, used
        # until a time is learned, makes that the end stop. B takes 17 s,
        # past its 15 s + 1 s: it keeps looking while its sensor shows it
        # running.
        MotorWorld(
            emu,
            LeafModel(A_OPEN, A_CLOSE, SENSOR_A, 10_000),
            LeafModel(B_OPEN, B_CLOSE, SENSOR_B, 17_000),
        )
        t0 = self.press_and_get_start(PUSH_BUTTON)
        emu.run(LEAF_DELAY_MS + 17_000 + 5000)

        self.assertTripped(emu.off_at(A_OPEN, t0), t0 + 10_000)
        self.assertTripped(emu.off_at(B_OPEN, t0), t0 + LEAF_DELAY_MS + 17_000)
        self.assertFalse(any("Obstacle" in line for line in emu.log()), "end stop taken for an obstacle")
        self.assertTrue(any("Leaf B: no end stop yet, looking" in line for line in emu.log()))
        self.assertEqual(emu.relays_on(), [])

    def test_learned_travel_times_survive_a_reset(self):
        emu = self.emu
        # Configured: 15 s each. Real: A 12 s, B 13 s.
        world = MotorWorld(
            emu,
            LeafModel(A_OPEN, A_CLOSE, SENSOR_A, 12_000),
            LeafModel(B_OPEN, B_CLOSE, SENSOR_B, 13_000),
        )

        def learned():
            return {
                (m[1], m[2]): int(m[3])
                for line in emu.log()
                if (m := re.search(r"Leaf (A|B) (Opening|Closing): travel time (\d+) ms", line))
            }

        # Open (confirms the open end), close and open again: whole travels.
        for _ in range(3):
            self.press_and_get_start(PUSH_BUTTON)
            emu.run(LEAF_DELAY_MS + 13_000 + 1500)
            self.assertEqual(emu.relays_on(), [])
        times = learned()
        self.assertEqual(set(times), {("A", "Opening"), ("B", "Opening"), ("A", "Closing"), ("B", "Closing")})
        for (leaf, _), ms in times.items():
            real = 12_000 if leaf == "A" else 13_000
            # A trip lands about one 100 ms window after the stall, which the
            # firmware takes off: right to within about -60..+40 ms.
            self.assertTrue(abs(ms - real) <= 100, f"{leaf}: learned {ms} ms for {real} ms")

        # After a reset the learned times come back from flash. Make both
        # sensors untrustworthy, so the leaves run on time alone - the
        # learned time, not the configured 15 s. Closing starts once the
        # direction relays have settled.
        emu.reset()
        emu.boot()
        for leaf in world.leaves:
            leaf.idle_a = 1.0
        emu.run(3000)
        t0 = self.press_and_get_start(PUSH_BUTTON) + DIR_SETTLE_MS  # open -> close
        emu.run(LEAF_DELAY_MS + 15_000 + OVERRUN_MS + 1000)
        self.assertNear(emu.off_at(B_CLOSE, t0), t0 + times[("B", "Closing")] + OVERRUN_MS, slack=10)
        self.assertNear(emu.off_at(A_CLOSE, t0), t0 + LEAF_DELAY_MS + times[("A", "Closing")] + OVERRUN_MS, slack=10)


if __name__ == "__main__":
    import unittest

    unittest.main()
