"""Provisioning a blank image the way a user does: through the firmware's
own soft AP and its HTTP form. Shared by test_network.py and the
interactive harness.

    host --hostfwd--> esp-emu's station --Wi-Fi--> firmware soft AP :80

After saving, the firmware reboots into station mode, joins esp-emu's own
soft AP and connects to the broker at the emulator's gateway (host
loopback). The flash is then saved, so later runs start provisioned.
"""

from __future__ import annotations

import threading
import time
import urllib.parse
import urllib.request

from broker import FIRMWARE_BROKER_HOST
from cosim import free_port
from gate_emu import IMAGE, GateEmu

# esp-emu's own soft AP (its defaults), which the firmware joins as a station.
EMU_SSID = "myssid"
EMU_PASSWORD = "mypassword"

CONNECTED_LOG = "Connected to MQTT broker"


def http_in_background(url: str, data: bytes | None, out: dict) -> threading.Thread:
    """GET/POST `url` from a thread, retrying while the emulator is still
    joining the firmware's AP; the chip only runs while the caller grants
    it time, so this must not block the thread that does."""

    def go():
        for _ in range(200):
            try:
                with urllib.request.urlopen(url, data, timeout=2) as resp:
                    out["status"], out["body"] = resp.status, resp.read().decode()
                return
            except OSError as err:
                out["error"] = repr(err)
                time.sleep(0.1)

    t = threading.Thread(target=go, daemon=True)
    t.start()
    return t


def provision(broker_port: int, out_path: str, image: str = IMAGE) -> dict:
    """Submits the provisioning form of the blank `image` (Wi-Fi: esp-emu's
    AP, MQTT: the host broker on `broker_port`), waits for the firmware to
    connect, and saves the flash to `out_path`. Returns what happened, for
    a test to check: the form page, the save response, whether it rebooted
    and connected, and the log."""
    http = free_port()
    result: dict = {}
    # The firmware's AP is open: the emulator joins it without a password.
    with GateEmu(image, hostfwd={http: 80}, extra_args=("--wifi-fw-ap-password", "")) as emu:
        emu.boot()
        if not emu.wait_for_log("starting provisioning hotspot", 3000):
            raise RuntimeError("blank image did not start provisioning:\n" + "\n".join(emu.log()))
        page: dict = {}
        t = http_in_background(f"http://127.0.0.1:{http}/", None, page)
        emu.run_until(lambda: not t.is_alive(), timeout_ms=120_000, step_ms=20)
        result["form"] = page

        form = urllib.parse.urlencode({
            "ssid": EMU_SSID,
            "wifi_password": EMU_PASSWORD,
            "mqtt_host": FIRMWARE_BROKER_HOST,
            "mqtt_port": str(broker_port),
        }).encode()
        saved: dict = {}
        t = http_in_background(f"http://127.0.0.1:{http}/", form, saved)
        emu.run_until(lambda: not t.is_alive(), timeout_ms=120_000, step_ms=20)
        result["saved"] = saved

        # The firmware reboots itself into station mode and connects.
        result["rebooted"] = emu.run_until(lambda: emu.boots > 0, timeout_ms=5000, step_ms=10)
        result["connected"] = emu.wait_for_log(CONNECTED_LOG, timeout_ms=60_000)
        result["log"] = emu.log()
        emu.save_flash(out_path)
    return result
