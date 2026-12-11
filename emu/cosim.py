"""Run the real firmware image in esp-emu and drive its pins from Python.

Uses esp-emu's co-simulation socket (`--cosim-tcp`, esp-emu >= 1.3.0): this
process registers as one consumer that

- holds the clock (TimeClaim): the chip only runs as far as we grant it, so a
  test is deterministic and as fast as the host allows - 20 s of gate travel
  take well under that in wall time, and what is scheduled between two steps never fires late;
- drives the input pins (GpioClaim.drive_pins): buttons, radio, wind sensor,
  light barriers - active-low, like the real board;
- watches the relay/lamp outputs (GpioClaim.watch_pins): every edge arrives
  stamped with its exact emulated time;
- optionally puts voltages on analog pads (AnalogClaim + AnalogWave), e.g.
  a current sensor's output, computed per time step by `before_step`;
- optionally answers I2C transactions for claimed addresses (I2cClaim +
  BusRequest/BusReply): device models in Python, e.g. an I/O expander.

The wire format is proto/esp_cosim.proto of the esp-emulator repository,
encoded by hand (no protobuf dependency), following its
tools/cosim_tcp/wire.py. Only the handful of messages a GPIO test needs are
here.
"""

from __future__ import annotations

import atexit
import ctypes
import os
import shutil
import socket
import struct
import subprocess
import tempfile
import threading
import time
from dataclasses import dataclass

# ------------------------------------------------------------------ protobuf


def _varint(n: int) -> bytes:
    out = b""
    while n > 0x7F:
        out += bytes([(n & 0x7F) | 0x80])
        n >>= 7
    return out + bytes([n])


def _field(num: int, value: int) -> bytes:  # varint field
    return _varint(num << 3) + _varint(value)


def _ld(num: int, inner: bytes) -> bytes:  # length-delimited field
    return _varint((num << 3) | 2) + _varint(len(inner)) + inner


def _read_varint(buf: bytes, i: int) -> tuple[int, int]:
    v, shift = 0, 0
    while True:
        b = buf[i]
        i += 1
        v |= (b & 0x7F) << shift
        shift += 7
        if not b & 0x80:
            return v, i


def _decode(buf: bytes) -> dict[int, object]:
    """Top-level fields as {number: value}; the last one wins if repeated."""
    out: dict[int, object] = {}
    i = 0
    while i < len(buf):
        tag, i = _read_varint(buf, i)
        num, wire = tag >> 3, tag & 7
        if wire == 0:
            v, i = _read_varint(buf, i)
        elif wire == 1:
            v, i = buf[i : i + 8], i + 8
        elif wire == 2:
            n, i = _read_varint(buf, i)
            v, i = buf[i : i + n], i + n
        elif wire == 5:
            v, i = buf[i : i + 4], i + 4
        else:
            raise ValueError(f"unsupported wire type {wire}")
        out[num] = v
    return out


def _mask(pins) -> int:
    m = 0
    for p in pins:
        m |= 1 << p
    return m


# EmulatorMessage field numbers (proto/esp_cosim.proto)
_SIM_TIME = 1
_CLOCK_SYNC = 2
_GPIO_LEVEL = 3
_REGISTER = 4
_REGISTER_ACK = 5
_GPIO_DRIVE = 6
_BUS_REQUEST = 7
_BUS_REPLY = 8
_CHIP_RESET = 9
_TIME_GRANT = 40
_TIME_WAITING = 41
_ANALOG_WAVE = 42

_PROTO_VERSION = 1


def _register(name: str, drive_pins, watch_pins, analog_pins=(), i2c=None) -> bytes:
    gpio = _field(1, _mask(drive_pins)) + _field(2, _mask(watch_pins))
    claims = _ld(3, _ld(1, gpio)) + _ld(3, _ld(23, b""))  # Claim.gpio, Claim.time
    for pin in analog_pins:
        claims += _ld(3, _ld(5, _field(1, pin)))  # Claim.analog
    if i2c is not None:
        scl, sda, addresses = i2c
        for addr in addresses:  # Claim.i2c: addr, scl_pin, sda_pin
            claims += _ld(3, _ld(2, _field(1, addr) + _field(2, scl) + _field(3, sda)))
    reg = _field(1, _PROTO_VERSION) + _ld(2, name.encode()) + claims
    return _ld(_REGISTER, reg)


def _gpio_drive(at_ns: int, pin: int, level: bool) -> bytes:
    g = _field(1, pin) + _field(2, int(level))
    return _field(_SIM_TIME, at_ns) + _ld(_GPIO_DRIVE, g)


def _analog_wave(at_ns: int, pin: int, period_ns: int, millivolts) -> bytes:
    packed = b"".join(_varint(max(0, int(mv))) for mv in millivolts)
    w = _field(1, pin) + _field(2, period_ns) + _ld(3, packed)
    return _field(_SIM_TIME, at_ns) + _ld(_ANALOG_WAVE, w)


def _bus_reply(correlation_id: int, ack: bool, data: bytes) -> bytes:
    r = _field(1, correlation_id) + _field(2, int(ack)) + _ld(3, data) + _field(4, 1)  # BUS_OP_I2C
    return _ld(_BUS_REPLY, r)


def _time_grant(advance_ns: int) -> bytes:
    return _ld(_TIME_GRANT, _field(1, advance_ns))


# ------------------------------------------------------------------ harness

MS = 1_000_000  # ns


@dataclass(frozen=True)
class Edge:
    """One output level change, as the chip drove it."""

    t_ms: float  # emulated time since the last chip reset
    pin: int
    level: bool
    boot: int  # how many chip resets happened before it (0 = first boot)


class EmulatorError(RuntimeError):
    pass


def _die_with_parent():
    """Runs in the child before exec: esp-emu gets SIGTERM when this Python
    process dies, however it dies - no orphaned emulators."""
    PR_SET_PDEATHSIG = 1
    try:
        ctypes.CDLL("libc.so.6", use_errno=True).prctl(PR_SET_PDEATHSIG, 15)
    except OSError:
        pass


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Emulator:
    """One esp-emu process running a merged flash image, in lockstep.

    The flash image is copied, so every Emulator starts from the same flash
    content and never writes back to the image it was given. Use as a
    context manager.
    """

    STALL_TIMEOUT_S = 60

    def __init__(
        self,
        image: str,
        drive_pins,
        watch_pins,
        *,
        esp_emu: str = "esp-emu",
        chip: str = "esp32c6",
        quantum_ms: float = 10.0,
        hostfwd: dict[int, int] | None = None,
        net_options: tuple[str, ...] = (),
        extra_args: tuple[str, ...] = (),
        analog_pins=(),
        i2c=None,
    ):
        """`i2c`: (scl_pin, sda_pin, addresses) - I2C targets answered by
        `on_i2c`."""
        self._tmp = tempfile.mkdtemp(prefix="gate-emu-")
        self._image = os.path.join(self._tmp, "flash.bin")
        shutil.copyfile(image, self._image)
        self.drive_pins = tuple(drive_pins)
        self.watch_pins = tuple(watch_pins)
        self.analog_pins = tuple(analog_pins)
        # Called as before_step(start_ns, length_ns) right before the chip is
        # granted each step: the place to send what the chip should see
        # during it (e.g. analog_wave), from the levels it left.
        self.before_step = None
        # Called as on_i2c(t_ns, addr, write, read_len, continues) for every
        # transaction to a claimed address; returns (ack, data).
        self.on_i2c = None
        # Called as on_chip_reset(t_ns) when the chip resets (the boot
        # counter is already up).
        self.on_chip_reset = None
        self.quantum_ns = int(quantum_ms * MS)

        self.now_ns = 0  # emulated time the chip is stopped at
        self.boots = 0  # chip resets seen since start
        self.edges: list[Edge] = []
        self.levels: dict[int, bool] = {}  # watched pin -> current level
        self.clock: dict[str, int] = {}  # last ClockSync counters
        self._log: list[str] = []
        self._log_lock = threading.Lock()

        port, control_port = free_port(), free_port()
        self._proc = subprocess.Popen(
            [
                esp_emu,
                "--chip", chip,
                "--firmware", self._image,
                # Gateway 10.0.2.1 is host loopback: a broker on the host is
                # reachable there. `hostfwd` maps host ports to the firmware's
                # (through its own soft AP while that is up).
                "--net", ",".join(
                    ["user", "net=10.0.2.0/24"]
                    + [f"hostfwd=tcp:127.0.0.1:{h}-:{g}" for h, g in (hostfwd or {}).items()]
                    + list(net_options)
                ),
                "--cosim-tcp", f"127.0.0.1:{port}",
                "--control-tcp", f"127.0.0.1:{control_port}",
                "--log-color", "never",
                # esp-println writes to USB-Serial/JTAG (the board's USB-C).
                "--console", "usb-jtag",
                "--log-file", os.path.join(self._tmp, "emu.log"),
                *extra_args,
            ],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            preexec_fn=_die_with_parent if os.name == "posix" else None,
        )
        threading.Thread(target=self._pump_uart, daemon=True).start()
        atexit.register(self.close)

        self._sock = self._connect(port)
        # Several small messages go out per step (waves, drives, the grant)
        # before we wait for the answer: without this, Nagle holds each one
        # back for the peer's delayed ACK - tens of ms per step.
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        # The chip only stops for us, so a silent socket means the emulator
        # is stuck (e.g. a user-net TCP connect blocking it): fail, don't hang.
        self._sock.settimeout(self.STALL_TIMEOUT_S)
        self._control_sock = self._connect(control_port)
        self._control = self._control_sock.makefile("rw", newline="\n")
        self._send(_register("gate-link-test", self.drive_pins, self.watch_pins, self.analog_pins, i2c))
        self._handshake()
        # The chip stands still at registration until we grant time; keep
        # every input released (high = not pressed / barrier clear).
        for pin in self.drive_pins:
            self.set(pin, True)

    # -- process / socket plumbing

    def _connect(self, port: int) -> socket.socket:
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            if self._proc.poll() is not None:
                raise EmulatorError(f"esp-emu exited with {self._proc.returncode}")
            try:
                return socket.create_connection(("127.0.0.1", port))
            except ConnectionRefusedError:
                time.sleep(0.05)
        raise EmulatorError("esp-emu did not open its co-simulation socket")

    def _pump_uart(self):
        assert self._proc.stdout is not None
        for raw in self._proc.stdout:
            line = raw.decode(errors="replace").rstrip("\r\n")
            with self._log_lock:
                self._log.append(line)

    def _send(self, msg: bytes):
        self._sock.sendall(struct.pack("<I", len(msg)) + msg)

    def _recv_exact(self, n: int) -> bytes:
        buf = b""
        while len(buf) < n:
            try:
                chunk = self._sock.recv(n - len(buf))
            except TimeoutError:
                raise EmulatorError(
                    f"esp-emu sent nothing for {self.STALL_TIMEOUT_S}s at {self.now_ms:.1f}ms emulated"
                ) from None
            if not chunk:
                raise EmulatorError("esp-emu closed the co-simulation socket")
            buf += chunk
        return buf

    def _recv(self) -> dict[int, object]:
        (n,) = struct.unpack("<I", self._recv_exact(4))
        frame = self._recv_exact(n)
        (topic_len,) = struct.unpack("<H", frame[:2])
        return _decode(frame[2 + topic_len :])

    def _handshake(self):
        while True:
            msg = self._recv()
            if _REGISTER_ACK in msg:
                break
            self._handle(msg)
        ack = _decode(msg[_REGISTER_ACK])
        if not ack.get(5, 0):
            raise EmulatorError(f"registration refused: {ack.get(6, b'').decode()}")
        levels = ack.get(7, 0)
        for pin in self.watch_pins:
            self.levels[pin] = bool(levels >> pin & 1)
        # ... and the chip announces it stopped at the end of no grants.
        self._wait_stopped()

    def _handle(self, msg: dict[int, object]) -> bool:
        """Apply one message; True once the chip is stopped (TimeWaiting)."""
        t = msg.get(_SIM_TIME, 0)
        if _GPIO_LEVEL in msg:
            g = _decode(msg[_GPIO_LEVEL])
            pin, level = g.get(1, 0), bool(g.get(2, 0))
            if pin in self.levels and self.levels[pin] != level:
                self.edges.append(Edge(t / MS, pin, level, self.boots))
            self.levels[pin] = level
        elif _CHIP_RESET in msg:
            self.boots += 1
            levels = _decode(msg[_CHIP_RESET]).get(1, 0)
            for pin in self.watch_pins:
                self.levels[pin] = bool(levels >> pin & 1)
            self.now_ns = t
            if self.on_chip_reset is not None:
                self.on_chip_reset(t)
        elif _BUS_REQUEST in msg:
            req = _decode(msg[_BUS_REQUEST])
            cid = req.get(1, 0)
            i2c = _decode(req.get(2, b""))
            ack, data = False, b""
            if self.on_i2c is not None:
                ack, data = self.on_i2c(t, i2c.get(2, 0), i2c.get(3, b""), i2c.get(4, 0), bool(i2c.get(5, 0)))
            self._send(_bus_reply(cid, ack, data))
        elif _CLOCK_SYNC in msg:
            c = _decode(msg[_CLOCK_SYNC])
            names = ("events_fired_late", "max_lateness_ns", "broadcasts_dropped", "scheduled_dropped")
            self.clock = {name: c.get(i + 1, 0) for i, name in enumerate(names)}
        elif _TIME_WAITING in msg:
            self.now_ns = t
            return True
        return False

    def _wait_stopped(self):
        while not self._handle(self._recv()):
            pass

    def _command(self, line: str) -> str:
        self._control.write(line + "\n")
        self._control.flush()
        reply = self._control.readline().strip()
        if not reply.startswith("ok"):
            raise EmulatorError(f"control {line!r}: {reply}")
        return reply

    def close(self):
        for s in (self._control, self._control_sock, self._sock):
            try:
                s.close()
            except OSError:
                pass
        if self._proc.poll() is None:
            self._proc.terminate()
            try:
                self._proc.wait(5)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                self._proc.wait()
        if self._proc.stdout is not None:
            self._proc.stdout.close()
        shutil.rmtree(self._tmp, ignore_errors=True)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # -- what a test uses

    @property
    def now_ms(self) -> float:
        return self.now_ns / MS

    def run(self, ms: float):
        """Let the chip run `ms` more emulated milliseconds, a quantum at a
        time (so watched levels and the log are current at every step)."""
        end = self.now_ns + int(ms * MS)
        while self.now_ns < end:
            step = min(self.quantum_ns, end - self.now_ns)
            if self.before_step is not None:
                self.before_step(self.now_ns, step)
            self._send(_time_grant(step))
            self._wait_stopped()

    def run_until(self, predicate, timeout_ms: float, step_ms: float = 10) -> bool:
        """Run until `predicate()` holds, checking every `step_ms`."""
        end = self.now_ns + int(timeout_ms * MS)
        while self.now_ns < end:
            if predicate():
                return True
            self.run(step_ms)
        return predicate()

    def wait_for_log(self, text: str, timeout_ms: float = 5000) -> bool:
        def seen():
            # The chip is stopped, but its UART bytes may still be in the
            # pipe to our reader thread: give it a moment.
            for _ in range(20):
                if any(text in line for line in self.log()):
                    return True
                time.sleep(0.005)
            return False

        return self.run_until(seen, timeout_ms, step_ms=20)

    def set(self, pin: int, level: bool, after_ms: float = 0):
        """Drive an input pin, now or `after_ms` from now (exact: the chip
        is stopped while we schedule)."""
        self._send(_gpio_drive(self.now_ns + int(after_ms * MS), pin, level))

    def analog_wave(self, pin: int, at_ns: int, period_ns: int, millivolts):
        """Voltages on a claimed analog pad: millivolts[k] from at_ns + k *
        period_ns, the last one held (at most 4096)."""
        self._send(_analog_wave(at_ns, pin, period_ns, millivolts))

    def press(self, pin: int, hold_ms: float = 200):
        """Press an active-low button for `hold_ms`, letting time run."""
        self.set(pin, False)
        self.run(hold_ms)
        self.set(pin, True)

    def save_flash(self, path: str):
        """Write the running machine's whole flash, as the firmware left it,
        to `path` - an image a later Emulator can start from."""
        size = os.path.getsize(self._image)
        self._command(f"read-region 0x0 {size:#x} {os.path.abspath(path)}")

    def reset(self):
        """Chip reset (as EN or a DTR/RTS toggle would): the firmware boots
        again from the flash as it left it - what it persisted survives.
        What we drive on the inputs stays driven, as on a real board. Edge
        times restart at 0; `boots` counts up."""
        boots = self.boots
        self._command("reset")
        # The chip was stopped, so nothing of a grant is left: it stops at
        # the start of the new timeline and says so (TimeWaiting) without
        # being granted anything. Take that stop, or every later grant would
        # be answered by the stop of the one before.
        while self.boots == boots:
            self._wait_stopped()

    def log(self) -> list[str]:
        with self._log_lock:
            return list(self._log)

    def edges_since(self, t_ms: float, boot: int | None = None) -> list[Edge]:
        boot = self.boots if boot is None else boot
        return [e for e in self.edges if e.boot == boot and e.t_ms >= t_ms]
