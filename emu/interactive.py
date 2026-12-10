"""Interactive harness: the real firmware image running in esp-emu in real
time, with a browser page to work the inputs by hand and watch the gate.

    emu/play.sh                  # build, then open http://127.0.0.1:8765
    emu/play.sh --mqtt           # + a local broker; the ESP is provisioned
    emu/play.sh --flash my.bin   # keep the ESP's flash between sessions

The page drives every input the board has (buttons, radio, wind sensor and
its reset, both light barriers, the bypass input, BOOT), shows both leaves
from above at their *real* position, what the motors do and the power and
direction relays behind it, the warning light and the spare outputs, the
motor currents and the firmware log, and lets you change the physical
world: each leaf's real travel time, an obstacle in its way, its current
sensor (ok / no signal / faulty). With --mqtt it also shows the broker
traffic and sends commands the way Home Assistant does.

The harness holds the emulator's clock (as the tests do) and grants it
time paced against the wall clock, so "real time" can also be paused or
sped up - 20 s of gate travel need not take 20 s.
"""

from __future__ import annotations

import argparse
import json
import os
import queue
import re
import shutil
import signal
import sys
import tempfile
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from broker import Broker
from cosim import EmulatorError
from gate_emu import (
    A_CLOSE, A_DIR, A_OPEN, A_PWR, B_CLOSE, B_DIR, B_OPEN, B_PWR, SSR2, SSR3, SSR4, BARRIER1, BARRIER2, BOOT_BUTTON, BYPASS, SENSOR_A, SENSOR_B,
    IMAGE, LAMP, MAX_LATENESS_NS, PUSH_BUTTON, RADIO, WIND_RESET, WIND_SENSOR, GateEmu, LeafModel, MotorWorld,
)

HERE = os.path.dirname(os.path.abspath(__file__))
PAGE = os.path.join(HERE, "interactive.html")

STEP_MS = 10  # emulated time granted per step
HISTORY_EVERY_MS = 100  # one current sample per firmware RMS window
HISTORY_LEN = 600  # 60 s of currents
DEFAULT_MQTT_PORT = 18830  # fixed, so a kept flash stays provisioned for it

# name -> (pin, kind, label). "momentary": low while held (or a 200 ms
# press); "toggle": a level that stays (light barriers: active = broken).
INPUTS = {
    "push": (PUSH_BUTTON, "momentary", "IN1 Taster"),
    "radio": (RADIO, "momentary", "IN2 Funk"),
    "wind": (WIND_SENSOR, "momentary", "IN3 Windwächter"),
    "wind_reset": (WIND_RESET, "momentary", "IN4 Wind-Reset"),
    "barrier1": (BARRIER1, "toggle", "IN5 Lichtschranke 1"),
    "barrier2": (BARRIER2, "toggle", "IN6 Lichtschranke 2"),
    "bypass": (BYPASS, "momentary", "IN7 LS-Bypass"),
    "boot": (BOOT_BUTTON, "momentary", "BOOT (5 s beim Start: Reset)"),
}
RELAY_NAMES = {
    A_OPEN: "A_OPEN", A_CLOSE: "A_CLOSE", B_OPEN: "B_OPEN", B_CLOSE: "B_CLOSE",
    A_PWR: "A_PWR", A_DIR: "A_DIR", B_PWR: "B_PWR", B_DIR: "B_DIR",
    SSR2: "SSR2", SSR3: "SSR3", SSR4: "SSR4",
}
MQTT_COMMANDS = {
    "open": ("mqtt_gate/cover/set", "OPEN"),
    "close": ("mqtt_gate/cover/set", "CLOSE"),
    "stop": ("mqtt_gate/cover/set", "STOP"),
    "bypass_on": ("mqtt_gate/barrier_bypass/set", "ON"),
    "bypass_off": ("mqtt_gate/barrier_bypass/set", "OFF"),
    "reset_wind": ("mqtt_gate/impulse/set", "reset_anemometer"),
    **{f"out{n}_{state.lower()}": (f"mqtt_gate/output{n}/set", state) for n in (2, 3, 4) for state in ("ON", "OFF")},
}
ANSI = re.compile(r"\x1b\[[0-9;]*m")


class Session:
    """The emulator, the physical world around it and the loop that runs
    them. Only the loop thread touches the emulator; the web server hands
    it commands through `self.commands`."""

    def __init__(self, image: str, world_file: str | None, speed: float, broker: Broker | None,
                 flash_out: str | None):
        self.broker = broker
        self.flash_out = flash_out
        self.world_file = world_file
        self.sub = broker.subscribe() if broker else None
        self.emu = GateEmu(image)
        self.world = MotorWorld(
            self.emu,
            LeafModel(A_OPEN, A_CLOSE, SENSOR_A, 15_000),
            LeafModel(B_OPEN, B_CLOSE, SENSOR_B, 15_000),
        )
        self._load_world()
        self.speed = speed
        self.paused = False
        self.active: set[str] = set()  # inputs held active (low)
        self.commands: queue.Queue = queue.Queue()
        self.history: deque = deque(maxlen=HISTORY_LEN)
        self.lock = threading.Lock()
        self.snapshot: dict = {}
        self.stopped = threading.Event()
        self.behind = False
        self._next_history = 0.0

    # -- the physical world, kept beside a kept flash

    def _load_world(self):
        if not (self.world_file and os.path.exists(self.world_file)):
            return
        with open(self.world_file) as f:
            saved = json.load(f)
        for leaf, data in zip(self.world.leaves, saved.get("leaves", [])):
            leaf.set_travel(data["travel_ms"])
            leaf.position_ms = data["position"] * leaf.full_ms
            leaf.clamp = data.get("clamp", "ok")

    def _save_world(self, mqtt_port: int | None):
        if not self.world_file:
            return
        data = {
            "mqtt_port": mqtt_port,
            "leaves": [
                {"travel_ms": l.full_ms, "position": l.position, "clamp": l.clamp} for l in self.world.leaves
            ],
        }
        with open(self.world_file, "w") as f:
            json.dump(data, f, indent=2)

    # -- commands from the page, applied by the loop between steps

    def apply(self, cmd: dict):
        kind = cmd.get("cmd")
        emu = self.emu
        if kind == "input":
            name, action = cmd["name"], cmd["action"]
            pin, input_kind, _ = INPUTS[name]
            if action == "press":
                emu.set(pin, False)
                emu.set(pin, True, after_ms=200)
            elif action in ("down", "up"):
                active = action == "down"
                emu.set(pin, not active)
                (self.active.add if active else self.active.discard)(name)
            elif action == "toggle":
                active = name not in self.active
                emu.set(pin, not active)
                (self.active.add if active else self.active.discard)(name)
        elif kind == "leaf":
            leaf = self.world.leaves[0 if cmd["leaf"] == "A" else 1]
            if "obstacle" in cmd:
                leaf.obstacle = (emu.now_ms, None) if cmd["obstacle"] else None
            if "travel_ms" in cmd:
                leaf.set_travel(max(1000.0, float(cmd["travel_ms"])))
            if "clamp" in cmd:
                leaf.clamp = cmd["clamp"]
            if "position" in cmd:  # moved by hand
                leaf.position_ms = min(1.0, max(0.0, float(cmd["position"]))) * leaf.full_ms
        elif kind == "sim":
            if "speed" in cmd:
                self.speed = min(50.0, max(0.1, float(cmd["speed"])))
            if "paused" in cmd:
                self.paused = bool(cmd["paused"])
            if cmd.get("reset"):
                emu.reset()
                emu.boot()
        elif kind == "mqtt" and self.broker:
            topic, payload = MQTT_COMMANDS[cmd["name"]]
            # Off the loop thread: mosquitto_pub takes a few ms.
            threading.Thread(target=self.broker.publish, args=(topic, payload), daemon=True).start()

    # -- the loop

    def run(self):
        try:
            self._run()
        except EmulatorError as err:
            if not self.stopped.is_set():
                print(f"The emulator stopped: {err}")
            self.stopped.set()

    def _run(self):
        emu = self.emu
        emu.boot()
        anchor_wall, anchor_emu, boots = time.monotonic(), emu.now_ms, emu.boots
        last_snapshot = 0.0
        while not self.stopped.is_set():
            changed = False
            while True:
                try:
                    cmd = self.commands.get_nowait()
                except queue.Empty:
                    break
                try:
                    self.apply(cmd)
                except (KeyError, ValueError) as err:
                    print(f"bad command {cmd}: {err!r}")
                changed = True
            if changed or emu.boots != boots:
                # New speed, a reset (time starts at 0 again), unpausing:
                # pace from here.
                anchor_wall, anchor_emu, boots = time.monotonic(), emu.now_ms, emu.boots

            if self.paused:
                time.sleep(0.02)
                anchor_wall, anchor_emu = time.monotonic(), emu.now_ms
            else:
                emu.run(STEP_MS)
                if emu.now_ms >= self._next_history or emu.now_ms < self._next_history - HISTORY_EVERY_MS * 2:
                    a, b = self.world.leaves
                    self.history.append((round(emu.now_ms), round(a.last_amps, 2), round(b.last_amps, 2)))
                    self._next_history = emu.now_ms + HISTORY_EVERY_MS
                due = anchor_wall + (emu.now_ms - anchor_emu) / 1000 / self.speed
                ahead = due - time.monotonic()
                if ahead > 0:
                    time.sleep(ahead)
                self.behind = ahead < -0.25
                if ahead < -0.5:  # can't keep up at this speed: don't try to catch up
                    anchor_wall, anchor_emu = time.monotonic(), emu.now_ms

            if time.monotonic() - last_snapshot >= 0.03:
                self._take_snapshot()
                last_snapshot = time.monotonic()

        if self.flash_out:
            emu.save_flash(self.flash_out)
            self._save_world(self.broker.port if self.broker else None)
            print(f"Flash saved to {self.flash_out}")

    def _take_snapshot(self):
        emu = self.emu
        leaves = []
        for name, leaf, (open_pin, close_pin) in zip("AB", self.world.leaves, ((A_OPEN, A_CLOSE), (B_OPEN, B_CLOSE))):
            leaves.append({
                "name": name,
                "position": round(leaf.position, 4),
                "travel_ms": leaf.full_ms,
                "amps": round(leaf.last_amps, 2),
                "obstacle": leaf.obstacle is not None,
                "clamp": leaf.clamp,
                "open_relay": emu.levels[open_pin],
                "close_relay": emu.levels[close_pin],
            })
        snapshot = {
            "t_ms": round(emu.now_ms),
            "boots": emu.boots,
            "speed": self.speed,
            "paused": self.paused,
            "behind": self.behind,
            "relays": {name: emu.levels[pin] for pin, name in RELAY_NAMES.items()},
            "lamp": emu.levels[LAMP],
            "inputs": {name: name in self.active for name in INPUTS},
            "leaves": leaves,
            "late": emu.clock.get("events_fired_late", 0) if emu.clock.get("max_lateness_ns", 0) > MAX_LATENESS_NS else 0,
        }
        with self.lock:
            self.snapshot = snapshot

    def state(self, log_from: int, mqtt_from: int) -> dict:
        with self.lock:
            state = dict(self.snapshot)
            state["history"] = list(self.history)
        log = self.emu.log()
        state["log"] = [ANSI.sub("", line) for line in log[log_from:]]
        state["log_next"] = len(log)
        if self.sub:
            msgs = self.sub.messages()
            state["mqtt"] = [
                {"topic": m.topic, "payload": m.payload, "retained": m.retained} for m in msgs[mqtt_from:]
            ]
            state["mqtt_next"] = len(msgs)
        else:
            state["mqtt"], state["mqtt_next"] = None, 0
        return state

    def close(self):
        self.stopped.set()
        if self.sub:
            self.sub.close()
        self.emu.close()


def make_handler(session: Session):
    with open(PAGE, "rb") as f:
        page = f.read()
    meta = json.dumps({
        "inputs": [{"name": n, "kind": k, "label": l} for n, (_, k, l) in INPUTS.items()],
        "mqtt": session.broker is not None,
        "mqtt_port": session.broker.port if session.broker else None,
    }).encode()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, body: bytes, content_type: str, status: int = 200):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            url = urlparse(self.path)
            if url.path == "/":
                self._send(page, "text/html; charset=utf-8")
            elif url.path == "/api/meta":
                self._send(meta, "application/json")
            elif url.path == "/api/state":
                q = parse_qs(url.query)
                state = session.state(int(q.get("log", ["0"])[0]), int(q.get("mqtt", ["0"])[0]))
                self._send(json.dumps(state).encode(), "application/json")
            else:
                self._send(b"not found", "text/plain", 404)

        def do_POST(self):
            if urlparse(self.path).path != "/api/command":
                self._send(b"not found", "text/plain", 404)
                return
            length = int(self.headers.get("Content-Length", "0"))
            try:
                cmd = json.loads(self.rfile.read(length) or b"{}")
            except json.JSONDecodeError:
                self._send(b"bad json", "text/plain", 400)
                return
            session.commands.put(cmd)
            self._send(b"{}", "application/json")

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--image", default=IMAGE, help="merged flash image (default: the one emu/run.sh builds)")
    ap.add_argument("--flash", help="keep the ESP's flash in this file: start from it if it exists, save it on exit")
    ap.add_argument("--mqtt", action="store_true", help="run a local mosquitto and provision the ESP for it")
    ap.add_argument("--mqtt-port", type=int, default=DEFAULT_MQTT_PORT, help="broker port (default %(default)s)")
    ap.add_argument("--speed", type=float, default=1.0, help="emulated seconds per real second (default 1)")
    ap.add_argument("--port", type=int, default=8765, help="web page port (default %(default)s)")
    args = ap.parse_args()
    sys.stdout.reconfigure(line_buffering=True)  # progress shows even when piped

    tmp = tempfile.mkdtemp(prefix="gate-play-")
    world_file = args.flash + ".world.json" if args.flash else None
    saved_world = {}
    if world_file and os.path.exists(world_file):
        with open(world_file) as f:
            saved_world = json.load(f)
    image = args.flash if args.flash and os.path.exists(args.flash) else args.image

    broker = None
    # A flash provisioned earlier expects its broker: without one the ESP's
    # connect attempts would stall the emulator, so bring it up anyway.
    mqtt_port = args.mqtt_port if args.mqtt else saved_world.get("mqtt_port")
    try:
        if mqtt_port:
            broker = Broker(mqtt_port)
            print(f"mosquitto on 127.0.0.1:{mqtt_port}")
            if image == args.image or saved_world.get("mqtt_port") != mqtt_port:
                from provision import provision

                print("Provisioning the ESP through its own hotspot ...")
                provisioned = os.path.join(tmp, "provisioned.bin")
                result = provision(mqtt_port, provisioned, args.image)
                if not result.get("connected"):
                    raise SystemExit("provisioning failed:\n" + "\n".join(result.get("log", [])[-20:]))
                image = provisioned

        session = Session(image, world_file, args.speed, broker, args.flash)
        loop = threading.Thread(target=session.run, daemon=True)
        loop.start()
        server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(session))
        threading.Thread(target=server.serve_forever, daemon=True).start()
        print(f"Open http://127.0.0.1:{args.port}/  (Ctrl+C to stop)")

        stop = threading.Event()
        # Both set explicitly: a process started in the background by a
        # script inherits SIGINT ignored, and Ctrl+C would do nothing.
        signal.signal(signal.SIGTERM, lambda *_: stop.set())
        signal.signal(signal.SIGINT, lambda *_: stop.set())
        while not stop.is_set() and loop.is_alive():
            stop.wait(0.5)
        session.stopped.set()
        loop.join(10)
        server.shutdown()
        session.close()
    finally:
        if broker:
            broker.close()
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    main()
