# Firmware tests in esp-emu

Runs the **real firmware image** in [esp-emu](https://github.com/espressif/esp-emulator)
(>= 1.3.0), as an ESP32-C6 on the gate-link board: Python plays the
board's two I2C I/O expanders, so the tests press buttons and break light
barriers on the input expander and assert the exact relay sequence the
firmware writes to the output expander, with emulated-time timestamps. They also go through provisioning and talk MQTT to a real
broker. CI runs them in the `emulator-tests` job.

```sh
emu/run.sh            # build, merge the flash image, run everything (~1.5 min)
emu/run.sh -v test_gate                                   # GPIO scenarios only (~15 s)
emu/run.sh -v test_gate.TestGate.test_open_position_survives_reset
```

Needs `esp-emu`, `espflash`, Python 3.10+ with no packages, and for
`test_network` `mosquitto` + `mosquitto-clients` (skipped without them).

## The Matter firmware

```sh
emu/matter.sh          # test_matter: the `wifi` build, commissioned over Bluetooth, controlled over Wi-Fi (~10 min)
emu/matter_thread.sh   # test_matter_thread: the `thread` build over a simulated Thread network
```

`matter.sh` builds `matter/` and installs, below `target/emu` and
`emu/matter/node_modules`, what these need besides esp-emu: Node.js
(22.13 or newer) with [matter.js](https://github.com/matter-js/matter.js) as the
controller (`matter/controller.mjs`) and Python's
[Bumble](https://github.com/google/bumble) as the Bluetooth link between
it and the emulator's (`matter_controller.py`). The controller does what Home
Assistant's does: it finds the device's Bluetooth advertisement, sets up
the PASE session with the pairing code from the log, checks the (test)
attestation, hands over the Wi-Fi credentials or the Thread dataset, finds
the device on the network by mDNS and talks CASE to it from then on. The
tests check the node's endpoints, open/close/stop and the reported state,
light barrier errors, the switches, the wind lock, motor current and
power, Identify (the warning light blinks), scenes (outputs yes, bypass no,
kept across a reboot), groups, a power cut (back in the network on its own)
and the factory reset, and that inputs are read at once while the device
is being added.

`matter_thread.sh` also needs `cmake` and a C++ compiler, once: it builds
OpenThread's own CLI node for the host (`thread_net.py`), which is leader,
SRP server and border router: `UdpRelay` carries the controller's UDP
through it (its CLI is built to print received UDP as hex) and `Announcer`
announces the device's SRP registration by mDNS, as a real border router
advertises it. The emulator has no 802.15.4 registers, only a
[replacement for ESP-IDF's C driver](https://github.com/espressif/esp-emulator/blob/main/docs/guides/THREAD.md),
so this is a build of its own with `matter/src/emu_radio.rs` as the radio
(`--features emu-radio`, which implies `thread`; useless on a chip), which also commissions without
concurrent Bluetooth: the emulator hangs when it has to deliver Bluetooth
and 802.15.4 at the same time. Once the device's receiver is on for good,
the emulator runs it at a few per cent of real time, so that test is short.

## Trying it by hand

```sh
emu/play.sh                           # then open http://127.0.0.1:8765
emu/play.sh --mqtt                    # + mosquitto; the ESP gets provisioned for it
emu/play.sh --mqtt --flash gate.bin   # keep the ESP's flash between sessions
```

`interactive.py` runs the same image in real time and serves a page that
works every input by hand:

- **Inputs:** hold the buttons (push button, radio, wind sensor and reset,
  bypass, BOOT) as on the board; the light barriers toggle.
- **The gate:** both leaves from above at their *real* position, what the
  motors do and the power/direction relays (K1–K4) behind it, the warning
  light and the spare outputs SSR2–4, the motor currents of the last 60 s
  and the firmware log.
- **The physical world, per leaf:** its real travel time, an obstacle in
  its way, its current sensor (ok / no signal / faulty), and moving it by
  hand.
- **Time:** pause, ½× to 10× (the harness holds the emulator's clock),
  and a chip reset that keeps the flash.
- **With `--mqtt`:** the broker traffic, and Open/Close/Stop/Bypass/Wind
  reset and the spare outputs sent the way Home Assistant does. The broker port (default 18830)
  is open on localhost, e.g. for MQTT Explorer.

`--flash FILE` starts from that file if it exists and saves the flash
(position, learned travel times, config) back on exit, plus the model
state beside it (`FILE.world.json`). A flash provisioned for MQTT gets its
broker started again on the next run: without one, the ESP's connect
attempts would stall the emulator (see the caveats below).

## What it covers (and what it doesn't)

The gate logic is unit-tested on the host in `gate-core`, and the MQTT and
config formats in `app-core`. These tests cover what only the built binary
can show.

`test_gate.py` boots a blank image, i.e. in provisioning mode, so local
control is shown to work without Wi-Fi/MQTT. It covers:

- the board wiring in `gate-board/src/board.rs`: which expander pin is which
  input, relay and triac, and input polarity, through the real I2C driver
- the input expander's interrupt waking the input task, and debouncing on
  real reads (5 × 10 ms samples); a 30 ms spike is not a press
- the task wiring for every input: push button, radio, wind sensor and
  reset, both light barriers, the bypass input, and the warning light
- closing: direction relay, 100 ms, power; and back, the direction relay
  dropping out once the gate is idle
- a chip reset mid-movement: the expander keeps the motors running until
  the new boot switches them off (within 100 ms)
- persistence through the real `esp-storage` driver across a chip reset

`test_network.py` covers:

- provisioning: GET the form and POST it through the firmware's own soft
  AP, then the firmware reboots into station mode, joins esp-emu's AP and
  connects to mosquitto on the host
- HA discovery configs and state, retained
- MQTT `OPEN`/`STOP` reaching the relays, a local press reaching the broker,
  the bypass switch and the spare outputs over MQTT
- holding BOOT 5 s at boot erases the config, persistently
- motor currents (about 1 A while running) and the obstacle flag reaching
  the broker

`test_current.py` covers motor current monitoring through the real ADC
path. `MotorWorld` (in `gate_emu.py`) models both leaves: each moves while
its motor is powered, at a *real* speed that can differ from the
configured run time. Their current sensors' 50 Hz output (inrush, running
and stall current; 1.25 V ± 50 mV/A as after the board's divider) goes
into GPIO0/1 as `AnalogWave`s:

- an end stop seen by current stops each leaf early
- an obstacle stops both leaves, which then back off in leaf order
- a sensor reading current with the motor off is ignored, and the leaves
  run on time

After **every** test the relay invariants are checked: a direction relay
never switches while its power relay is closed or within 100 ms of it
opening, a power relay closes only 100 ms after its direction relay
switched, and the reverse pause is respected.

## How it works

`cosim.py` starts `esp-emu --cosim-tcp` and registers as one co-simulation
consumer (protocol: `proto/esp_cosim.proto` upstream, hand-encoded, with no
protobuf dependency):

- **TimeClaim:** the chip only runs as far as the test grants it. Runs are
  deterministic and faster than real time, and a pin change scheduled
  between two steps fires exactly on time. One sent in the middle of a step
  (the expander's interrupt release) can be a microsecond or two late;
  every test asserts it stays below `MAX_LATENESS_NS`.
- **I2cClaim:** 0x20 (input expander) and 0x21 (output expander) on
  GPIO10/8. Every transaction arrives as a `BusRequest` at its exact
  emulated time (the chip stands still until `on_i2c` has answered).
  `gate_emu.Pca9554` keeps the registers: an output write records an edge
  for every relay/triac that changes (pins `A_PWR`..`SSR4`), and a motor's
  open/close (`A_OPEN`..`B_CLOSE`) follows from power + direction relay.
  The expander state survives a chip reset, as on the board.
- **GpioClaim.drive_pins:** GPIO9 (BOOT) and GPIO3 (the input expander's
  interrupt: pulled low at every input change, released when the firmware
  reads the port). Inputs on the expander are set with `GateEmu.set` like
  pins (`PUSH_BUTTON` = 300 + its bit); a change is applied when the
  firmware next reads.
- **AnalogClaim:** GPIO0/1 (current sensors). `Emulator.before_step` sends
  each step's voltages (`AnalogWave`) right before that step is granted.
  The socket is `TCP_NODELAY`: with several small messages per step,
  Nagle plus delayed ACK otherwise costs ~20 ms per step.
- `--control-tcp`: `reset` reboots the chip with its flash as the firmware
  left it; `read-region` saves the provisioned flash for later tests.
- `--net user,net=10.0.2.0/24`: the gateway `10.0.2.1` is host loopback,
  which is where the firmware finds the broker. `hostfwd` reaches the
  firmware's port 80 through its own AP.

The firmware logs over USB-Serial/JTAG (the board's USB-C), so esp-emu
runs with `--console usb-jtag`.

`gate_emu.py` holds the board wiring and the shared `GateTestCase`, and
`broker.py` holds mosquitto and a recording subscriber.

Edge times are emulated milliseconds since the last chip reset; `Edge.boot`
says which boot an edge belongs to. Host-side traffic (HTTP, MQTT) runs in
wall time, so network tests poll with `run_until` instead of fixed delays.

## Emulator caveats

- esp-emu takes the boot strapping from `--strap-mode`, not from GPIO9.
  Holding BOOT through a reset therefore still boots the app here; on the
  board it enters ROM download mode, so BOOT is pressed right after
  power-up.
- With `--net user`, a firmware TCP connect to a host port where nothing
  listens can stall the whole emulator until the host connect times out (on
  WSL it times out instead of being refused). Keep the broker running
  while the firmware is in station mode; a stalled run fails after 60 s
  (`Emulator.STALL_TIMEOUT_S`) instead of hanging.
