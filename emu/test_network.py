"""End-to-end over the network: provisioning through the firmware's own
soft AP, then station mode against a real MQTT broker on the host.

    host --hostfwd--> esp-emu's station --Wi-Fi--> firmware soft AP :80
    firmware station --Wi-Fi--> esp-emu soft AP "myssid" --> 10.0.2.1 = host
                                                              mosquitto

`setUpClass` provisions a blank image once through the HTTP form (that is
the provisioning test) and keeps the flash as the firmware left it; every
test then boots that provisioned image straight into station mode, with a
fresh broker (no retained messages from the test before).
"""

import os
import shutil
import tempfile
import time
import unittest

from broker import Broker
from provision import CONNECTED_LOG, EMU_SSID, provision
from gate_emu import (
    A_CLOSE, A_OPEN, B_CLOSE, B_OPEN, BARRIER1, BARRIER_LATENCY_MS, BOOT_BUTTON, SENSOR_A, SENSOR_B, IMAGE, LAMP,
    LEAF_DELAY_MS, OVERRUN_MS, PUSH_BUTTON, RUN_MS, SSR2, SSR3, SSR4, GateTestCase, LeafModel,
    MotorWorld,
)

# app-core/src/mqtt.rs
COVER_SET = "mqtt_gate/cover/set"
COVER_STATE = "mqtt_gate/cover/state"
WIND_STATE = "mqtt_gate/wind/state"
BYPASS_SET = "mqtt_gate/barrier_bypass/set"
BYPASS_STATE = "mqtt_gate/barrier_bypass/state"
OBSTACLE_STATE = "mqtt_gate/obstacle/state"
CURRENT_A = "mqtt_gate/leaf_a/current"
CURRENT_B = "mqtt_gate/leaf_b/current"
OUTPUT_SET = ("mqtt_gate/output2/set", "mqtt_gate/output3/set", "mqtt_gate/output4/set")
OUTPUT_STATE = ("mqtt_gate/output2/state", "mqtt_gate/output3/state", "mqtt_gate/output4/state")
DISCOVERY = (
    "homeassistant/cover/mqtt_gate/config",
    "homeassistant/binary_sensor/mqtt_gate_wind/config",
    "homeassistant/switch/mqtt_gate_barrier_bypass/config",
    "homeassistant/button/mqtt_gate_impulse/config",
    "homeassistant/binary_sensor/mqtt_gate_obstacle/config",
    "homeassistant/sensor/mqtt_gate_current_a/config",
    "homeassistant/sensor/mqtt_gate_current_b/config",
    "homeassistant/switch/mqtt_gate_output2/config",
    "homeassistant/switch/mqtt_gate_output3/config",
    "homeassistant/switch/mqtt_gate_output4/config",
)

class TestNetwork(GateTestCase):
    @classmethod
    def setUpClass(cls):
        if not os.path.exists(IMAGE):
            raise unittest.SkipTest(f"no flash image at {IMAGE} - run emu/run.sh")
        missing = [b for b in ("mosquitto", "mosquitto_sub", "mosquitto_pub") if not shutil.which(b)]
        if missing:
            raise unittest.SkipTest(f"needs {', '.join(missing)} (apt install mosquitto mosquitto-clients)")
        cls.broker = Broker()
        cls._tmp = tempfile.mkdtemp(prefix="gate-net-")
        cls.image = os.path.join(cls._tmp, "provisioned.bin")
        try:
            cls.provisioning = provision(cls.broker.port, cls.image)
        except BaseException:
            cls.tearDownClass()
            raise

    @classmethod
    def tearDownClass(cls):
        cls.broker.close()
        shutil.rmtree(cls._tmp, ignore_errors=True)

    def setUp(self):
        self.broker.restart()
        self.sub = self.broker.subscribe()
        self.addCleanup(self.sub.close)
        self.start(self.image)
        self.assertTrue(self.emu.wait_for_log(CONNECTED_LOG, 60_000), "\n".join(self.emu.log()))
        self.wait_for(lambda: self.sub.last(COVER_STATE) is not None, "no state after connect")

    def wait_for(self, predicate, msg: str, timeout_ms: float = 10_000):
        """Run the chip until `predicate` holds; broker traffic is host-side,
        so poll a little wall time too."""
        def check():
            if predicate():
                return True
            time.sleep(0.002)
            return predicate()

        self.assertTrue(self.emu.run_until(check, timeout_ms, step_ms=10), msg)

    # -- provisioning (done once in setUpClass)

    def test_provisioning_form_saves_and_reboots_into_station_mode(self):
        p = self.provisioning
        self.assertEqual(p["form"].get("status"), 200, p["form"])
        for field in ("ssid", "wifi_password", "mqtt_host", "mqtt_port", "mqtt_username", "mqtt_password"):
            self.assertIn(f'name="{field}"', p["form"]["body"])
        self.assertEqual(p["saved"].get("status"), 200, p["saved"])
        self.assertIn("Saved", p["saved"]["body"])
        self.assertTrue(p["rebooted"], "no reboot after saving")
        self.assertTrue(p["connected"], "\n".join(p["log"]))
        self.assertTrue(any(f'Joining Wi-Fi network "{EMU_SSID}"' in line for line in p["log"]))

    # -- station mode

    def test_a_light_barrier_works_at_once_while_wifi_connects(self):
        """The Wi-Fi driver computes the network's key for more than a second
        when it connects: the gate must not wait for that."""
        emu = self.emu
        emu.reset()
        emu.run(500)
        latencies, n_log = [], len(emu.log())
        while not any(CONNECTED_LOG in line for line in emu.log()[n_log:]) and len(latencies) < 1000:
            latencies.append(emu.input_latency())
            emu.run(20)
        self.assertGreater(len(latencies), 20)
        self.assertLess(max(latencies), BARRIER_LATENCY_MS, latencies)

    def test_publishes_discovery_and_initial_state(self):
        self.wait_for(lambda: all(self.sub.messages(t) for t in DISCOVERY), "discovery incomplete")
        self.wait_for(lambda: self.sub.last(OBSTACLE_STATE) is not None, "state incomplete")
        self.assertEqual(self.sub.last(COVER_STATE), "closed")
        self.assertEqual(self.sub.last(WIND_STATE), "OFF")
        self.assertEqual(self.sub.last(BYPASS_STATE), "OFF")
        self.assertEqual(self.sub.last(OBSTACLE_STATE), "OFF")
        for topic in OUTPUT_STATE:
            self.wait_for(lambda topic=topic: self.sub.last(topic) == "OFF", f"{topic} not OFF")

        # Retained: what HA gets when it (re)subscribes later. (A live
        # subscriber is always sent retain=0, so ask a late one.)
        late = self.broker.subscribe()
        self.addCleanup(late.close)
        topics = DISCOVERY + (COVER_STATE, WIND_STATE, BYPASS_STATE, OBSTACLE_STATE) + OUTPUT_STATE
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and not all(late.messages(t) for t in topics):
            time.sleep(0.05)
        for topic in topics:
            msgs = late.messages(topic)
            self.assertTrue(msgs and msgs[-1].retained, f"{topic} not retained")
        self.assertEqual(late.last(COVER_STATE), "closed")

    def test_mqtt_open_drives_relays_and_reports_state(self):
        emu = self.emu
        t = emu.now_ms
        self.broker.publish(COVER_SET, "OPEN")
        self.wait_for(lambda: emu.levels[A_OPEN], "OPEN did not reach the relays")
        self.wait_for(lambda: self.sub.last(COVER_STATE) == "opening", "no 'opening'")

        t0 = emu.on_at(A_OPEN, t)
        emu.run(LEAF_DELAY_MS + RUN_MS + OVERRUN_MS + 500)
        self.assertNear(emu.on_at(B_OPEN, t0), t0 + LEAF_DELAY_MS)
        self.assertEqual(emu.relays_on(), [])
        self.wait_for(lambda: self.sub.last(COVER_STATE) == "open", "no 'open' after the run")

    def test_motor_currents_and_obstacle_reach_broker(self):
        emu = self.emu
        world = MotorWorld(
            emu,
            LeafModel(A_OPEN, A_CLOSE, SENSOR_A, 13_000),
            LeafModel(B_OPEN, B_CLOSE, SENSOR_B, 13_000),
        )
        # Something in A's way 5 s into the open.
        world.leaves[0].obstacle = (emu.now_ms + 5000, "open")
        self.broker.publish(COVER_SET, "OPEN")
        self.wait_for(lambda: emu.levels[A_OPEN], "OPEN did not reach the relays")

        # While moving: about the model's 1 A running current, once a second.
        self.wait_for(
            lambda: any(0.9 <= float(p) <= 1.1 for p in self.sub.payloads(CURRENT_A)),
            "no running current for leaf A",
        )
        self.wait_for(lambda: self.sub.last(OBSTACLE_STATE) == "ON", "obstacle not reported")
        self.assertTrue(any("Obstacle at leaf A" in line for line in emu.log()))
        # After the back-off both motors are off, and a last 0 is published.
        self.wait_for(lambda: emu.relays_on() == [], "still moving", timeout_ms=10_000)
        self.wait_for(lambda: self.sub.last(CURRENT_A) == "0.00", "no final current")

        # The next command clears it.
        world.leaves[0].obstacle = None
        self.broker.publish(COVER_SET, "OPEN")
        self.wait_for(lambda: self.sub.last(OBSTACLE_STATE) == "OFF", "obstacle not cleared")

    def test_mqtt_stop_interrupts(self):
        emu = self.emu
        self.broker.publish(COVER_SET, "OPEN")
        self.wait_for(lambda: emu.levels[A_OPEN], "OPEN did not reach the relays")
        emu.run(2000)
        self.broker.publish(COVER_SET, "STOP")
        self.wait_for(lambda: emu.relays_on() == [], "STOP did not stop the relays")
        # A partially open gate counts as open for HA's cover.
        self.wait_for(lambda: self.sub.last(COVER_STATE) == "open", "no state after STOP")

    def test_local_button_state_reaches_broker(self):
        emu = self.emu
        self.press_and_get_start(PUSH_BUTTON)
        self.wait_for(lambda: self.sub.last(COVER_STATE) == "opening", "no 'opening' from a local press")
        emu.run(LEAF_DELAY_MS + RUN_MS + OVERRUN_MS + 500)
        self.wait_for(lambda: self.sub.last(COVER_STATE) == "open", "no 'open' after a local press")

    def test_mqtt_bypass_lets_one_movement_past_barrier1(self):
        emu = self.emu
        emu.set(BARRIER1, False)
        emu.run(200)
        self.broker.publish(COVER_SET, "OPEN")
        emu.run(1000)
        self.assertEqual(emu.relays_on(), [], "opened through a broken beam without bypass")

        t = emu.now_ms
        self.broker.publish(BYPASS_SET, "ON")
        self.wait_for(lambda: self.sub.last(BYPASS_STATE) == "ON", "bypass state not ON")
        emu.run(1200)
        self.assertTrue([e for e in emu.edges_since(t) if e.pin == LAMP], "lamp does not show the bypass")

        self.broker.publish(COVER_SET, "OPEN")
        self.wait_for(lambda: emu.levels[A_OPEN], "OPEN with bypass did not move")
        emu.run(LEAF_DELAY_MS + RUN_MS + OVERRUN_MS + 500)
        self.wait_for(lambda: self.sub.last(BYPASS_STATE) == "OFF", "bypass not cleared after the movement")
        self.wait_for(lambda: self.sub.last(COVER_STATE) == "open", "no 'open'")

    def test_holding_boot_button_erases_config(self):
        emu = self.emu

        def logged_after(first: str, then: str) -> bool:
            log = emu.log()
            starts = [i for i, line in enumerate(log) if first in line]
            return bool(starts) and any(then in line for line in log[starts[-1]:])

        # Note: esp-emu takes the strapping from --strap-mode, not from
        # GPIO9, so holding BOOT through the reset still boots the app. On
        # the board, BOOT held at reset enters the ROM download mode: there
        # it is pressed right after power-up.
        emu.set(BOOT_BUTTON, False)
        emu.reset()
        self.assertTrue(
            emu.run_until(lambda: logged_after("erasing stored config", "starting provisioning hotspot"), 8000),
            "\n".join(emu.log()[-20:]),
        )
        emu.set(BOOT_BUTTON, True)

        # The erase is persistent: the next boot provisions again.
        def hotspot_starts() -> int:
            return sum("starting provisioning hotspot" in line for line in emu.log())

        before = hotspot_starts()
        emu.reset()
        self.assertTrue(
            emu.run_until(lambda: hotspot_starts() > before, 3000),
            "\n".join(emu.log()[-20:]),
        )
        # Local control keeps working through all of it.
        emu.run(200)
        self.press_and_get_start(PUSH_BUTTON)

    def test_spare_outputs_switch_over_mqtt(self):
        emu = self.emu
        t = emu.now_ms
        self.broker.publish(OUTPUT_SET[1], "ON")
        self.wait_for(lambda: emu.levels[SSR3], "SSR3 not switched on")
        self.wait_for(lambda: self.sub.last(OUTPUT_STATE[1]) == "ON", "SSR3 state not ON")
        self.assertFalse(emu.levels[SSR2] or emu.levels[SSR4])

        # Independent of the gate: a movement leaves it alone.
        self.broker.publish(COVER_SET, "OPEN")
        self.wait_for(lambda: emu.levels[A_OPEN], "OPEN did not reach the relays")
        emu.run(1000)
        self.assertTrue(emu.levels[SSR3])

        self.broker.publish(OUTPUT_SET[1], "OFF")
        self.wait_for(lambda: not emu.levels[SSR3], "SSR3 not switched off")
        self.wait_for(lambda: self.sub.last(OUTPUT_STATE[1]) == "OFF", "SSR3 state not OFF")
        self.assertEqual([e.pin for e in emu.edges_since(t) if e.pin in (SSR2, SSR4)], [])


if __name__ == "__main__":
    unittest.main()
