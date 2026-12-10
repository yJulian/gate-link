"""A throwaway mosquitto broker on the host, and a subscriber recording
everything it carries.

The firmware reaches the host at the emulator's gateway, 10.0.2.1 (user-mode
networking redirects it to 127.0.0.1), so the broker only listens on
loopback. Uses the mosquitto, mosquitto_sub and mosquitto_pub binaries; no
Python packages.
"""

from __future__ import annotations

import socket
import subprocess
import threading
import time
from collections import deque
from dataclasses import dataclass

from cosim import _die_with_parent, free_port

# What the firmware is told the broker is (src/infra/mqtt_client.rs resolves
# it; an IP needs no DNS).
FIRMWARE_BROKER_HOST = "10.0.2.1"


@dataclass(frozen=True)
class Message:
    topic: str
    payload: str
    retained: bool


def _spawn(args, **kw) -> subprocess.Popen:
    return subprocess.Popen(args, preexec_fn=_die_with_parent, **kw)


class Broker:
    """mosquitto on 127.0.0.1:`port`, anonymous, no persistence.
    `restart()` keeps the port (the firmware's config names it) and drops
    every retained message.

    Started without a config file, which is mosquitto's "local only mode":
    exactly that. A config file of ours could not be read everywhere anyway:
    Ubuntu 26.04's AppArmor profile confines mosquitto to /etc/mosquitto."""

    def __init__(self, port: int | None = None):
        self.port = port or free_port()
        self._proc = None
        self.start()

    def start(self):
        proc = self._proc = _spawn(
            ["mosquitto", "-p", str(self.port)],
            stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True, errors="replace",
        )
        log: deque[str] = deque(maxlen=20)  # its last words, if it fails

        def drain():
            with proc.stderr:
                log.extend(proc.stderr)

        pump = threading.Thread(target=drain, daemon=True)
        pump.start()
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and proc.poll() is None:
            try:
                socket.create_connection(("127.0.0.1", self.port), timeout=0.2).close()
                return
            except OSError:
                time.sleep(0.05)
        self.stop()
        pump.join(1)
        raise RuntimeError(
            f"mosquitto did not come up on port {self.port} (exit code {proc.returncode}):\n{''.join(log)}"
        )

    def stop(self):
        if self._proc and self._proc.poll() is None:
            self._proc.terminate()
            self._proc.wait(5)

    def restart(self):
        self.stop()
        self.start()

    def publish(self, topic: str, payload: str, retain: bool = False):
        args = ["mosquitto_pub", "-p", str(self.port), "-t", topic, "-m", payload]
        if retain:
            args.append("-r")
        subprocess.run(args, check=True, timeout=5)

    def subscribe(self, topic: str = "#") -> Subscriber:
        return Subscriber(self.port, topic)

    def close(self):
        self.stop()


class Subscriber:
    """Records every message on `topic` (in arrival order) until closed."""

    def __init__(self, port: int, topic: str):
        # One line per message: topic, retain flag, payload. The firmware's
        # payloads are short text/JSON without newlines.
        self._proc = _spawn(
            ["mosquitto_sub", "-p", str(port), "-t", topic, "-F", "%t %r %p"],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
        )
        self._messages: list[Message] = []
        self._lock = threading.Lock()
        threading.Thread(target=self._pump, daemon=True).start()
        time.sleep(0.2)  # let the SUBSCRIBE reach the broker

    def _pump(self):
        assert self._proc.stdout is not None
        for line in self._proc.stdout:
            topic, retained, payload = line.rstrip("\n").split(" ", 2)
            with self._lock:
                self._messages.append(Message(topic, payload, retained == "1"))

    def messages(self, topic: str | None = None) -> list[Message]:
        with self._lock:
            return [m for m in self._messages if topic is None or m.topic == topic]

    def payloads(self, topic: str) -> list[str]:
        return [m.payload for m in self.messages(topic)]

    def last(self, topic: str) -> str | None:
        p = self.payloads(topic)
        return p[-1] if p else None

    def close(self):
        self._proc.kill()
        self._proc.wait()
        if self._proc.stdout:
            self._proc.stdout.close()
