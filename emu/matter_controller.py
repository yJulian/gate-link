"""The other side of a Matter device in the emulator: a Bluetooth central
(Bumble) next to the emulated radio, and a controller (matter.js,
emu/matter/controller.mjs) that uses it and the emulated network."""

from __future__ import annotations

import asyncio
import json
import os
import re
import shutil
import subprocess
import tempfile
import threading
import time

from cosim import _die_with_parent

try:
    from bumble.controller import Controller
    from bumble.core import AdvertisingData, UUID
    from bumble.device import Device, Peer
    from bumble.hci import Address
    from bumble.host import Host
    from bumble.link import LocalLink
    from bumble.transport import open_transport
except ImportError:
    Controller = None

HERE = os.path.dirname(os.path.abspath(__file__))
NODE_DIR = os.path.join(HERE, "matter")

MATTER_SERVICE = 0xFFF6
C1 = "18EE2EF5-263D-4559-959F-4F9C429F9D11"
C2 = "18EE2EF5-263D-4559-959F-4F9C429F9D12"


def missing() -> str | None:
    """What isn't installed, if anything."""
    if Controller is None:
        return "bumble (pip install bumble)"
    if not shutil.which("node"):
        return "node"
    if not os.path.isdir(os.path.join(NODE_DIR, "node_modules")):
        return "matter.js (npm ci in emu/matter)"
    return None


class ControllerError(RuntimeError):
    pass


class MatterController:
    """Both run beside the test, in their own thread and process: the test
    has to keep the emulator's clock going while it waits."""

    def __init__(self, hci_port: int):
        self._tmp = tempfile.mkdtemp(prefix="gate-matter-")
        self._next_id = 0
        self._answers: dict[int, dict] = {}
        self._log_path = os.path.join(self._tmp, "controller.log")
        self.advertising: bytes | None = None  # the Matter service data last seen
        self._scanning = False
        self._peer_address = None
        self._connection = None
        self._c1 = self._c2 = None
        self._hci_port = hci_port
        self._loop = asyncio.new_event_loop()
        self._ready = threading.Event()
        self._stop = asyncio.Event()
        self._thread = threading.Thread(target=self._loop.run_until_complete, args=(self._bluetooth(),), daemon=True)
        self._thread.start()
        if not self._ready.wait(10):
            raise ControllerError("Bumble did not start")
        self._log = open(self._log_path, "wb")
        self._node = subprocess.Popen(
            ["node", "controller.mjs", os.path.join(self._tmp, "storage")], cwd=NODE_DIR,
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self._log, text=True,
            preexec_fn=_die_with_parent if os.name == "posix" else None,
        )
        threading.Thread(target=self._pump, daemon=True).start()

    # -- for the test

    def start(self, cmd: str, **fields) -> int:
        self._next_id += 1
        self._tell({"id": self._next_id, "cmd": cmd, **fields})
        return self._next_id

    def answered(self, request: int) -> bool:
        if self._node.poll() is not None:
            raise ControllerError(f"the controller exited\n{self.log()}")
        return request in self._answers

    def result(self, request: int):
        answer = self._answers.pop(request)
        if "error" in answer:
            raise ControllerError(answer["error"])
        return answer["result"]

    def log(self, lines: int = 40) -> str:
        with open(self._log_path, errors="replace") as f:
            return "".join([line for line in f if " DEBUG " not in line][-lines:])

    def close(self):
        try:
            self._node.stdin.close()
        except BrokenPipeError:
            pass
        try:
            self._node.wait(5)
        except subprocess.TimeoutExpired:
            self._node.kill()
            self._node.wait()
        self._node.stdout.close()
        self._log.close()
        self._loop.call_soon_threadsafe(self._stop.set)
        self._thread.join(5)
        shutil.rmtree(self._tmp, ignore_errors=True)

    # -- the controller process

    def _tell(self, message: dict):
        try:
            self._node.stdin.write(json.dumps(message) + "\n")
            self._node.stdin.flush()
        except (BrokenPipeError, ValueError):
            pass  # it exited: `answered` says so

    def _pump(self):
        for line in self._node.stdout:
            message = json.loads(line)
            if "ble" in message:
                asyncio.run_coroutine_threadsafe(self._radio(message), self._loop)
            else:
                self._answers[message["id"]] = message

    # -- the Bluetooth central

    async def _bluetooth(self):
        link = LocalLink()
        async with await open_transport(f"tcp-server:127.0.0.1:{self._hci_port}") as hci:
            # The emulated chip's radio, and the one of the controller.
            self._device_radio = Controller("device", host_source=hci.source, host_sink=hci.sink, link=link)
            radio = Controller("controller", link=link)
            self._central = Device("controller", address=Address("F0:F1:F2:F3:F4:F5"), host=Host(radio, radio))
            self._central.on("advertisement", self._advertisement)
            await self._central.power_on()
            await self._central.start_scanning(filter_duplicates=False)
            self._ready.set()
            await self._stop.wait()

    def _advertisement(self, advertisement):
        for uuid, data in advertisement.data.get_all(AdvertisingData.SERVICE_DATA_16_BIT_UUID):
            if uuid == UUID.from_16_bits(MATTER_SERVICE):
                self.advertising = bytes(data)
                self._peer_address = advertisement.address
                if self._scanning:
                    self._tell({"ble": "found", "data": self.advertising.hex()})

    async def _radio(self, message: dict):
        error = None
        try:
            await getattr(self, f"_{message['ble']}")(message)
        except Exception as e:  # noqa: BLE001 - the controller deals with it
            error = repr(e)
        self._tell({"ble": "done", "error": error})

    async def _scan(self, message: dict):
        self._scanning = message["on"]

    async def _connect(self, _):
        self._connection = await self._central.connect(self._peer_address, timeout=30)
        self._connection.on("disconnection", lambda _: self._tell({"ble": "disconnected"}))
        peer = Peer(self._connection)
        await peer.request_mtu(247)
        service, = await peer.discover_service(UUID.from_16_bits(MATTER_SERVICE))
        await service.discover_characteristics()
        self._c1, = service.get_characteristics_by_uuid(UUID(C1))
        self._c2, = service.get_characteristics_by_uuid(UUID(C2))
        await self._c2.discover_descriptors()

    async def _write(self, message: dict):
        await self._c1.write_value(bytes.fromhex(message["data"]), with_response=True)

    async def _subscribe(self, _):
        await self._c2.subscribe(
            lambda data: self._tell({"ble": "data", "data": bytes(data).hex()}), prefer_notify=False)

    async def _disconnect(self, _):
        await self._connection.disconnect()


def pairing_code(emu, since: int = 0) -> str:
    """The setup code as the firmware prints it when it can be added."""
    return next(re.search(r"PairingCode: \[([\d-]+)\]", line)[1]
                for line in emu.log()[since:] if "PairingCode: [" in line)


def run_until(emu, condition, seconds: float) -> bool:
    """Runs the chip no faster than real time, which the controller and the
    network between them live in."""
    start, t0 = time.monotonic(), emu.now_ms
    while not condition():
        elapsed = (emu.now_ms - t0) / 1000
        if elapsed > seconds:
            return False
        emu.run(10)
        time.sleep(max(0, start + elapsed - time.monotonic()))
    return True
