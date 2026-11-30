# Firmware tests in esp-emu

Runs the **real firmware image** in [esp-emu](https://github.com/espressif/esp-emulator)
(>= 1.3.0). The tests drive its GPIOs from Python (press buttons, break
light barriers) and assert the exact relay sequence with emulated-time
timestamps. They also go through provisioning and talk MQTT to a real
broker. CI runs them in the `emulator-tests` job.

```sh
emu/run.sh            # build, merge the flash image, run everything (~1.5 min)
emu/run.sh -v test_gate                                   # GPIO scenarios only (~15 s)
emu/run.sh -v test_gate.TestGate.test_open_position_survives_reset
```

Needs `esp-emu`, `espflash`, Python 3.10+ with no packages, and for
`test_network` `mosquitto` + `mosquitto-clients` (skipped without them).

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
- **The gate:** both leaves from above at their *real* position, the
  relays, the warning light, the motor currents of the last 60 s and the
  firmware log.
- **The physical world, per leaf:** its real travel time, an obstacle in
  its way, its clamp (ok / not plugged in / faulty), and moving it by hand.
- **Time:** pause, ½× to 10× (the harness holds the emulator's clock),
  and a chip reset that keeps the flash.
- **With `--mqtt`:** the broker traffic, and Open/Close/Stop/Bypass/Wind
  reset sent the way Home Assistant does. The broker port (default 18830)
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

- the GPIO pin mapping and input polarity in `src/bin/main.rs`
- debouncing on real GPIO reads (5 × 10 ms samples), and that a 30 ms spike
  is not a press
- the task wiring for every input: push button, radio, wind sensor and
  reset, both light barriers, the bypass input, and the warning light
- persistence through the real `esp-storage` driver across a chip reset

`test_network.py` covers:

- provisioning: GET the form and POST it through the firmware's own soft
  AP, then the firmware reboots into station mode, joins esp-emu's AP and
  connects to mosquitto on the host
- HA discovery configs and state, retained
- MQTT `OPEN`/`STOP` reaching the relays, a local press reaching the broker,
  and the bypass switch over MQTT
- holding BOOT 5 s at boot erases the config, persistently
- motor currents (about 1 A while running) and the obstacle flag reaching
  the broker

`test_current.py` covers motor current monitoring through the real ADC
path. `MotorWorld` (in `gate_emu.py`) models both leaves: each moves while
its relay is on, at a *real* speed that can differ from the configured run
time. Their clamps' 50 Hz output (inrush, running and stall current) goes
into GPIO1/2 as `AnalogWave`s:

- an end stop seen by current stops each leaf early
- an obstacle stops both leaves, which then back off in leaf order
- a clamp reading current with the motor off is ignored, and the leaves
  run on time

After **every** test the relay invariants are checked: a leaf's open and
close relays are never on together, and the reverse pause is respected.

## How it works

`cosim.py` starts `esp-emu --cosim-tcp` and registers as one co-simulation
consumer (protocol: `proto/esp_cosim.proto` upstream, hand-encoded, with no
protobuf dependency):

- **TimeClaim:** the chip only runs as far as the test grants it. Runs are
  deterministic and faster than real time, and a scheduled pin change never
  fires late (`events_fired_late` is asserted to be 0).
- **GpioClaim.drive_pins:** GPIO0 (BOOT) and GPIO7–13 (inputs). All are
  released (high) at start, as on a board with nothing pressed.
- **GpioClaim.watch_pins:** GPIO15–18 (relays) and 21 (lamp). Every edge
  arrives with its exact emulated time.
- **AnalogClaim:** GPIO1/2 (current clamps). `Emulator.before_step` sends
  each step's voltages (`AnalogWave`) right before that step is granted.
  The socket is `TCP_NODELAY`: with several small messages per step,
  Nagle plus delayed ACK otherwise costs ~20 ms per step.
- `--control-tcp`: `reset` reboots the chip with its flash as the firmware
  left it; `read-region` saves the provisioned flash for later tests.
- `--net user,net=10.0.2.0/24`: the gateway `10.0.2.1` is host loopback,
  which is where the firmware finds the broker. `hostfwd` reaches the
  firmware's port 80 through its own AP.

`gate_emu.py` holds the board wiring and the shared `GateTestCase`, and
`broker.py` holds mosquitto and a recording subscriber.

Edge times are emulated milliseconds since the last chip reset; `Edge.boot`
says which boot an edge belongs to. Host-side traffic (HTTP, MQTT) runs in
wall time, so network tests poll with `run_until` instead of fixed delays.

## Emulator caveats

- Before `main()` drives the relay pins low (about 67 ms after reset),
  esp-emu reports them as *released*, which is encoded as high. That is not
  "relay on": on the board the pull-downs decide what the relay drivers
  see. The interlock check ignores a pin until the firmware first drives
  it.
- esp-emu takes the boot strapping from `--strap-mode`, not from GPIO0.
  Holding BOOT through a reset therefore still boots the app here; on the
  board it enters ROM download mode, so BOOT is pressed right after
  power-up.
- With `--net user`, a firmware TCP connect to a host port where nothing
  listens can stall the whole emulator until the host connect times out (on
  WSL it times out instead of being refused). Keep the broker running
  while the firmware is in station mode; a stalled run fails after 60 s
  (`Emulator.STALL_TIMEOUT_S`) instead of hanging.
