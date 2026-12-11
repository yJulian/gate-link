# Gate Link

Firmware for the gate-link board (ESP32-C6, `pcb/`): a two-leaf gate controller for [Home Assistant](https://www.home-assistant.io/), in two versions:

- **MQTT** (this directory): over Wi-Fi, with [MQTT Discovery](https://www.home-assistant.io/integrations/mqtt/#mqtt-discovery). No manual YAML entity setup needed.
- **Matter** (`matter/`): a Matter device over **Wi-Fi or Thread**, added with the pairing code like any other Matter device. No broker needed. See [Matter](#matter).

Both do the same at the gate itself, with the same code (`gate-board`, `gate-core`).

`no_std` Rust on the [Embassy](https://embassy.dev/) async executor (via `esp-rtos`), targeting `riscv32imac-unknown-none-elf`.

## Features

- Open / close / stop, plus impulse control (local push button and radio
  remote) with the classic open → stop → close → stop → open press cycle
- Two independent light barriers: one stops the gate outright, the other
  only blocks closing
- Wind guard (anemometer) input that force-opens and locks the gate until
  explicitly reset (dedicated input or an MQTT button)
- Light barrier bypass (MQTT switch or local input) for faulty barriers:
  the next open/close movement ignores both barriers, then it turns itself
  off again
- Warning light that blinks while the gate moves and while the bypass is on
- Three spare 230 V triac outputs, switched from Home Assistant
- Motor current monitoring with one hall-effect current sensor per leaf:
  a leaf stops as soon as it is against its end stop, and its position is
  corrected to that end; a rise anywhere else is an obstacle, and the gate
  stops and backs off briefly. Currents and obstacles show up in Home
  Assistant
- Gate leaf position and wind-lock state persisted to flash, so a power
  loss doesn't lose track of where the gate was
- First-boot provisioning: the device opens its own Wi-Fi hotspot with an
  HTTP form to collect Wi-Fi + MQTT settings — no hardcoded credentials

## Hardware / wiring

The board is the gate-link PCB in `pcb/` (a git submodule; KiCad project in
`pcb/boards/gate-link/`). Which expander pin is what is in
`gate-board/src/board.rs`; leaf timing and the motor wiring in
`gate-board/src/gate_config.rs`.

ESP32-C6-WROOM-1 (N4, 4 MB flash):

| Signal                                 | GPIO |
|----------------------------------------|------|
| I2C SDA / SCL (both expanders)         | 8 / 10 |
| Input expander interrupt (`INT_IN`)    | 3    |
| Motor 1 / 2 current (`M1/M2_ISENSE_ADC`, ADC1) | 0 / 1 |
| BOOT button (SW2, config reset)        | 9    |
| USB (log, flashing)                    | 12 / 13 |

Output expander U14 (TCA9554, I2C address 0x21) - relays and triacs:

| Pin | Net         | Drives                                              |
|-----|-------------|-----------------------------------------------------|
| P0  | DRV_M1_PWR  | K1: power to motor 1 (leaf A)                       |
| P1  | DRV_M1_DIR  | K2: motor 1 direction (rest: DIR1, energized: DIR2) |
| P2  | DRV_M2_PWR  | K3: power to motor 2 (leaf B)                       |
| P3  | DRV_M2_DIR  | K4: motor 2 direction                               |
| P4  | DRV_SSR1    | SSR1 (J9): warning light                            |
| P5–P7 | DRV_SSR2–4 | SSR2–SSR4 (J10–J12): spare outputs, MQTT switches  |

Input expander U5 (TCA9554, 0x20) - opto-isolated inputs (J4, J5, ≤ 24 V
against IN_COM), active while current flows:

| Pin | Input | Function                  |
|-----|-------|---------------------------|
| P0  | IN1   | local push button         |
| P1  | IN2   | radio remote              |
| P2  | IN3   | wind sensor (anemometer)  |
| P3  | IN4   | wind lock reset           |
| P4  | IN5   | light barrier 1           |
| P5  | IN6   | light barrier 2           |
| P6  | IN7   | light barrier bypass      |
| P7  | IN8   | not used                  |

Each leaf runs 15s per direction by default, with leaf A opening first and
leaf B closing first.

### Motors: power and direction relay

Each motor (230 V, J7 / J8) gets mains through its power relay and then a
changeover direction relay: DIR1 is its rest contact, DIR2 the energized
one, COM the motor's common wire. By default the direction relay is
energized for **closing**: wire the open winding to DIR1 and the close
winding to DIR2 (or change `DIRECTION_RELAY_ENERGIZED_FOR`). The firmware
never switches a direction relay under load: power off, 100 ms, direction,
100 ms, power on (`RELAY_SETTLE`); the direction relay drops out again once
the gate is idle. So closing starts 100 ms after the command's own delay.

The expanders are not reset with the ESP32: the firmware takes the output
expander over first thing after every reset (all off), and the panic
handler switches everything off before it reboots. If the output expander
can't be written, the firmware switches all its pins off the hard way and
reboots; if the inputs can't be read for 50 ms, the light barriers count as
broken.

### Motor current sensors

One ACS724-20AB (±20 A, 100 mV/A at 5 V) per motor, in its **common**
wire, which carries its current in both directions; a 10k/10k divider
brings that to 1.25 V ± 50 mV/A at the ADC.

The firmware samples both at 500 Hz and works on the RMS current of every
100 ms. Each leaf's running current is learned while it moves; a rise of
40 % for 0.4 s trips (the start-up inrush is ignored for 1.5 s). In the
last 20 % of the travel a trip is the end stop: the leaf stops and its
position is set to that end. Before that, it is an obstacle: both leaves
stop, then back off for up to 2 s, in the order that undoes the movement
(not while the wind lock holds the gate open). All thresholds are in
`gate-board/src/gate_config.rs` (`CURRENT_LIMITS`; `None` turns it off).

The two leaves may differ in length and speed, and so may opening and
closing: each leaf and direction is handled on its own. Their real travel
times are learned, too. Every whole travel from one end stop to the other
(both confirmed by the current) measures one, averaged in by a quarter, and
kept in flash. From then on, the position estimate, the run time and the
end zone use it instead of the configured time. So the durations in
`gate_config.rs` only need to be within about ±40 %:

- Until a direction is learned, the end zone is 40 % wide, so a leaf
  faster than configured doesn't take its own end stop for an obstacle.
- A leaf slower than configured looks for its end stop up to 25 % longer,
  but only while its sensor delivers readings.

A sensor that reads current while its motor is off (more than 250 mA) is
not trusted: that leaf runs on time alone. Check the "Motor Current Leaf
A/B" sensors with the motors off once the board is installed: the ADC's
noise must stay well below that.

## Building

The toolchain is pinned via `rust-toolchain.toml` to the `esp` channel,
installed with [`espup`](https://github.com/esp-rs/espup) (its nightly
compiler is what the code needs; it builds RISC-V too). The target
(`riscv32imac-unknown-none-elf`) and `build-std` are already configured in
`.cargo/config.toml`, so no extra flags are needed:

```sh
cargo build --release              # what CI builds
cargo fmt --all -- --check
cargo clippy --all-features --workspace -- -D warnings
cargo test-core                    # host unit tests (gate-core, app-core, MQTT client)
emu/run.sh                         # the built image in esp-emu (see emu/README.md)
emu/play.sh                        # ... interactively, with a web page to work the inputs by hand
cargo run                          # builds, flashes and opens a serial monitor via espflash
```

So there are three firmwares to choose from, when building:

| | build | flash + serial monitor |
|---|---|---|
| MQTT over Wi-Fi | `cargo build --release` | `cargo run --release` |
| Matter over Wi-Fi | `cd matter && cargo build --release --features wifi` | `cd matter && cargo run --release --features wifi` |
| Matter over Thread | `cd matter && cargo build --release --features thread` | `cd matter && cargo run --release --features thread` |

The Matter firmware is a cargo workspace of its own (`matter/`), and the
network is a feature of it: exactly one of `wifi` and `thread`.

```sh
cd matter
cargo test-matter                  # host unit tests of matter-core
emu/matter.sh                      # (from the top) Matter over Wi-Fi in esp-emu, added by a real Matter controller
emu/matter_thread.sh               # ... over Thread, on a simulated Thread network
```

Both use the same partition table (`partitions.csv`). Flashing one over the
other keeps the gate's position and learned travel times; the MQTT
settings and the Matter pairing are each only read by their own firmware.

## First boot / provisioning

1. On first boot (or after a config reset), the device has no stored Wi-Fi
   credentials and opens an open (passwordless) hotspot named
   `mqtt-gate-setup` at `192.168.2.1`.
2. Connect to it and open `http://192.168.2.1/` to fill in the Wi-Fi SSID/
   password and MQTT broker host/port/credentials.
3. Submitting the form persists the config to flash and reboots the device
   into station mode, where it joins your Wi-Fi and connects to the broker.
4. To reprovision, hold the board's **BOOT** button (SW2, GPIO9) for 5 seconds
   during boot — this erases the stored config and drops back into
   provisioning mode.

## Home Assistant integration

On connecting to the broker, the device publishes retained MQTT Discovery
configs for these entities:

| Entity                                               | Type          | Notes                                              |
|------------------------------------------------------|---------------|----------------------------------------------------|
| Gate (`mqtt_gate_cover`)                             | Cover         | open / close / stop, reports position              |
| Wind Monitor Input (`mqtt_gate_wind`)                | Binary sensor | on while the wind lock is engaged                  |
| Light Barrier Bypass (`mqtt_gate_barrier_bypass`)    | Switch        | ignore the light barriers for the next movement    |
| Reset Windmonitor (`mqtt_gate_reset_anemometer`)     | Button        | clears the wind lock                               |
| Obstacle (`mqtt_gate_obstacle`)                      | Binary sensor | the motor current stopped the last movement; off with the next |
| Motor Current Leaf A / B (`mqtt_gate_current_a/_b`)  | Sensor (A)    | once a second while a motor runs, 0 when both stop |
| Output 2 / 3 / 4 (`mqtt_gate_output2/3/4`)           | Switch        | spare triac outputs SSR2–SSR4; off after a reboot  |

No manual entity configuration in Home Assistant is required — they appear
automatically once the device connects.

## Matter

The firmware in `matter/` makes the gate a Matter device. Home Assistant
adds it with its Matter integration, other Matter controllers too. The gate
itself is a Closure (Matter 1.5): a controller that doesn't know that device
type yet still shows the switches and sensors, but not the gate.

### Adding it

1. Flash the build for your network and open the serial log (`cargo run
   --release --features wifi` or `--features thread`, in `matter/`). On
   every boot while it's in no Matter network, it prints its **pairing
   code** and QR code (`PairingCode: [....-...-....]`). The code is made up
   on the very first boot and kept: note it, it's the device's label.
2. In Home Assistant: Settings → Devices & services → Add → Matter, and
   the pairing code. The phone app does Bluetooth and hands over the Wi-Fi
   credentials or the Thread network (Thread needs a border router, e.g.
   Home Assistant's OpenThread Border Router or a Matter hub).
3. Home Assistant shows an "Uncertified device" warning: it uses the
   test attestation certificates every self-built Matter device uses.
   Confirm it.

To take it out of its network(s): hold **BOOT** for 5 s while it boots. Its
Matter settings are erased; position, travel times and its pairing code
stay.

### What it shows

| Matter endpoint                     | Home Assistant           | Notes                                          |
|-------------------------------------|--------------------------|------------------------------------------------|
| 1: Closure (ClosureControl)         | Cover, device class gate | open / close / stop; position: closed, open, partially open |
| 2–4: "Output 2/3/4" (OnOff)         | Switch                   | spare triac outputs SSR2–SSR4; off after a reboot |
| 5: "Light Barrier Bypass" (OnOff)   | Switch                   | ignore the light barriers for the next movement |
| 6: "Wind Lock" (OnOff)              | Switch                   | on while locked; off releases it; can't be switched on |
| 7: "Motors" (Electrical Power Measurement) | Current (A), power (W) | both motors together, while they run; 0 when both stop |

The closure and the switches can **identify** themselves: the warning light
blinks for as long as the controller asks (the gate doesn't move). They can
be put in **groups**, and the switches in **scenes**: a scene sets the spare
outputs, but never arms the light barrier bypass or touches the wind lock.
The scene table is kept across reboots.

The board measures the motors' current, not the mains voltage: the power is
the current times 230 V. That's really the apparent power, so it reads
somewhat high (the motors' power factor is below 1).

A light barrier or an obstacle that stops the gate is reported as the
closure's error (blocked by sensor / physically blocked) until the next
movement; while the wind lock holds the gate open, it refuses open/close.

### Limits

- The Closure device type is new (Matter 1.5); Home Assistant shows it as a
  cover.
- The power is computed, not measured (see above).
- `rs-matter-embassy` is used at a fixed git revision.
- Tested in esp-emu with matter.js as the controller, over Wi-Fi and over a
  simulated Thread network with OpenThread's own node as border router —
  not yet on the board, with Home Assistant or a real border router.
