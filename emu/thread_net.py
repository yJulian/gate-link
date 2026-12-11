"""A Thread network for the emulated firmware to join: OpenThread's own CLI
node (`ot-cli-ftd`, built for the host with its simulated radio) as leader
and border router, and the "air" between the two.

    firmware in esp-emu <--UDP--> Air <--UDP multicast--> ot-cli-ftd

Both ends send 802.15.4 frames as UDP packets, with one byte in front:
esp-emu the length, the simulation the channel. The simulation acknowledges
frames and waits for acknowledgements, like a real radio; esp-emu leaves
those to the hardware it stands in for, so `Air` does it for the firmware.
"""

from __future__ import annotations

import os
import queue
import re
import socket
import struct
import subprocess
import tempfile
import threading
import time

from cosim import free_port

OT_CLI = os.environ.get(
    "OT_CLI", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "target", "ot-sim", "ot-cli-ftd"))

SIM_GROUP = "224.0.0.116"


def crc16(data: bytes) -> bytes:
    """The 802.15.4 frame check sequence."""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = crc >> 1 ^ (0x8408 if crc & 1 else 0)
    return struct.pack("<H", crc)


class Air:
    def __init__(self, channel: int, sim_port: int):
        self.channel = channel
        self.sim_port = sim_port
        self.emu_bind, our_port = free_port(), free_port()
        self.emu_args = ("--thread-sim", f"bind:{self.emu_bind},peer:127.0.0.1:{our_port}")
        self.frames = {"firmware": 0, "network": 0}

        self._emu = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._emu.bind(("127.0.0.1", our_port))
        # A simulated node is told by the port it sends from: we are node 2.
        self._out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._out.bind(("127.0.0.1", sim_port + 2))
        self._out.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton("127.0.0.1"))
        self._in = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._in.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._in.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        self._in.bind((SIM_GROUP, sim_port))
        self._in.setsockopt(
            socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, socket.inet_aton(SIM_GROUP) + socket.inet_aton("127.0.0.1"))
        for run in self._from_firmware, self._from_network:
            threading.Thread(target=run, daemon=True).start()

    def close(self) -> None:
        for s in self._emu, self._out, self._in:
            s.close()

    def _to_network(self, psdu: bytes) -> None:
        self._out.sendto(bytes([self.channel]) + psdu, (SIM_GROUP, self.sim_port))

    def _from_firmware(self) -> None:
        while True:
            try:
                packet = self._emu.recv(256)
            except OSError:
                return
            psdu = packet[1:1 + packet[0]]
            self.frames["firmware"] += 1
            # The radio hardware fills in the checksum.
            try:
                self._to_network(psdu[:-2] + crc16(psdu[:-2]))
            except OSError:  # closed
                return

    def _from_network(self) -> None:
        while True:
            try:
                packet, (_, port) = self._in.recvfrom(256)
            except OSError:
                return
            psdu = packet[1:]
            frame_type, wants_ack = psdu[0] & 7, psdu[0] & 0x20
            if port == self.sim_port + 2 or frame_type == 2:  # our own, or an ACK
                continue
            self.frames["network"] += 1
            # A radio that isn't in use yet hears nothing. (Bluetooth in the
            # emulator hangs if it's made to.)
            if not self.frames["firmware"]:
                continue
            if wants_ack:
                ack = bytes([2, 0, psdu[2]])
                self._to_network(ack + crc16(ack))
            try:
                self._emu.sendto(bytes([len(psdu)]) + psdu, ("127.0.0.1", self.emu_bind))
            except OSError:  # closed
                return


class OtNode:
    """`ot-cli-ftd` as the one node of a new network.

    Built by matter_thread.sh so that it prints received UDP as hex and takes
    lines long enough to send whole packets: `UdpRelay` needs both."""

    def __init__(self, sim_port: int, node_id: int = 1):
        self._tmp = tempfile.TemporaryDirectory(prefix="ot-node-")
        self.output: list[str] = []
        self._lines: queue.Queue[str] = queue.Queue()
        self._lock = threading.Lock()
        self.on_udp = lambda data: None
        self._proc = subprocess.Popen(
            [os.path.abspath(OT_CLI), str(node_id)],
            cwd=self._tmp.name, env={**os.environ, "PORT_BASE": str(sim_port)},
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace")
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()

    def _read(self) -> None:
        for line in self._proc.stdout:
            line = re.sub(r"^(> )+", "", line).strip()
            if udp := re.match(r"\d+ bytes from \S+ \d+ ([0-9a-f]+)$", line):
                self.on_udp(bytes.fromhex(udp[1]))
                continue
            self.output.append(line)
            self._lines.put(line)

    def cmd(self, command: str, timeout: float = 5) -> list[str]:
        """Runs a CLI command and returns what it printed before `Done`."""
        with self._lock:
            return self._cmd(command, timeout)

    def _cmd(self, command: str, timeout: float) -> list[str]:
        while not self._lines.empty():
            self._lines.get()
        self._proc.stdin.write(command + "\n")
        self._proc.stdin.flush()
        out: list[str] = []
        deadline = time.monotonic() + timeout
        while True:
            line = self._lines.get(timeout=max(0.01, deadline - time.monotonic()))
            if line == "Done":
                return out
            if line.startswith("Error "):
                raise RuntimeError(f"{command}: {line}")
            if line and line != command:
                out.append(line)

    def close(self) -> None:
        self._proc.kill()
        self._proc.wait()
        self._proc.stdin.close()
        self._reader.join()
        self._proc.stdout.close()
        self._tmp.cleanup()


class UdpRelay:
    """The border router's other job: carries UDP between a port on this host
    and a device in the mesh, through the node's command line."""

    def __init__(self, node: OtNode, address: str, port: int):
        self.node, self.device = node, f"{address} {port}"
        self.port = free_port()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind(("127.0.0.1", self.port))
        self._peer = None
        self._closed = False
        node.cmd("udp open")
        node.cmd("udp bind :: 5550")
        node.on_udp = self._from_device
        threading.Thread(target=self._from_host, daemon=True).start()

    def _from_host(self) -> None:
        while True:
            try:
                data, self._peer = self._sock.recvfrom(2048)
            except OSError:  # closed
                return
            try:
                self.node.cmd(f"udp send {self.device} -x {data.hex()}")
            except (RuntimeError, OSError, queue.Empty):
                pass  # lost, as over the air

    def _from_device(self, data: bytes) -> None:
        if self._peer and not self._closed:
            self._sock.sendto(data, self._peer)

    def close(self) -> None:
        self._closed = True
        self._sock.close()


class Announcer:
    """The border router's third job: what devices register with its SRP
    server, it announces on the host's network (DNS-SD over mDNS), here with
    the relay's address instead of the device's."""

    def __init__(self, instance: str, service: str, txt: list[bytes], port: int):
        host, service, instance = "gate-thread.local", f"{service}.local", f"{instance}.{service}.local"
        ptr, txt_type, srv, a, flush, ttl = 12, 16, 33, 1, 0x8000, 120
        records = [
            (service, ptr, 1, self._name(instance)),
            (instance, srv, 1 | flush, struct.pack(">HHH", 0, 0, port) + self._name(host)),
            (instance, txt_type, 1 | flush, b"".join(bytes([len(t)]) + t for t in txt) or b"\0"),
            (host, a, 1 | flush, socket.inet_aton("127.0.0.1")),
        ]
        self._packet = struct.pack(">HHHHHH", 0, 0x8400, 0, len(records), 0, 0) + b"".join(
            self._name(name) + struct.pack(">HHIH", kind, cls, ttl, len(data)) + data
            for name, kind, cls, data in records)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        self._sock.bind(("", 5353))
        self._sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1)
        self._closed = threading.Event()
        self._thread = threading.Thread(target=self._announce, daemon=True)
        self._thread.start()

    @staticmethod
    def _name(name: str) -> bytes:
        return b"".join(bytes([len(p)]) + p.encode() for p in name.split(".")) + b"\0"

    def _announce(self) -> None:
        # Again and again, instead of answering questions.
        while not self._closed.wait(1):
            self._sock.sendto(self._packet, ("224.0.0.251", 5353))

    def close(self) -> None:
        self._closed.set()
        self._thread.join()
        self._sock.close()
