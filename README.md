# Gate Link

ESP32-S3 firmware for a two-leaf gate controller, exposed to [Home Assistant](https://www.home-assistant.io/) over MQTT with [MQTT Discovery](https://www.home-assistant.io/integrations/mqtt/#mqtt-discovery). No manual YAML entity setup needed.

`no_std` Rust on the [Embassy](https://embassy.dev/) async executor (via `esp-rtos`), targeting `xtensa-esp32s3-none-elf`.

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
- Motor current monitoring with one clamp-on current transformer per leaf:
  a leaf stops as soon as it is against its end stop, and its position is
  corrected to that end; a rise anywhere else is an obstacle, and the gate
  stops and backs off briefly. Currents and obstacles show up in Home
  Assistant
- Gate leaf position and wind-lock state persisted to flash, so a power
  loss doesn't lose track of where the gate was
- First-boot provisioning: the device opens its own Wi-Fi hotspot with an
  HTTP form to collect Wi-Fi + MQTT settings — no hardcoded credentials

## Hardware / wiring

GPIO assignments and input polarity are hardcoded in the wiring section at
the top of `main()` in `src/bin/main.rs`; leaf timing lives in
`src/physical/gate_config.rs`. Default pinout (ESP32-S3-DevKitC-1):

| Signal                        | GPIO |
|-------------------------------|------|
| BOOT button (config reset)    | 0    |
| Leaf A: open / close relay    | 15 / 16 |
| Leaf B: open / close relay    | 17 / 18 |
| Warning light (`LAMP_BLINK`)  | 21   |
| IN1 local push button         | 7    |
| IN2 radio remote              | 8    |
| IN3 wind sensor (anemometer)  | 9    |
| IN4 wind lock reset           | 10   |
| IN5 light barrier 1           | 11   |
| IN6 light barrier 2           | 12   |
| IN7 light barrier bypass      | 13   |
| Leaf A / B motor current clamp (ADC1) | 1 / 2 |

All inputs are active-low with an internal pull-up. Each leaf runs 15s per
direction by default, with leaf A opening first and leaf B closing first.

### Motor current clamps

One SCT-013-005 (5 A → 1 V RMS, voltage output) per leaf, clamped around
the motor's **common** wire, which carries its current in both directions.
Each clamp is biased to mid-range of the ADC and low-pass filtered:

```text
  3V3 ──[10k]──┬──[10k]── GND      bias 1.65 V
               └──[10µF]── GND
  clamp sleeve ─ bias
  clamp tip ─────[1k]──┬───── GPIO1 (leaf A) / GPIO2 (leaf B)
                       └─[470nF]── GND
```

The firmware samples both at 500 Hz and works on the RMS current of every
100 ms. Each leaf's running current is learned while it moves; a rise of
40 % for 0.4 s trips (the start-up inrush is ignored for 1.5 s). In the
last 20 % of the travel a trip is the end stop: the leaf stops and its
position is set to that end. Before that, it is an obstacle: both leaves
stop, then back off for up to 2 s, in the order that undoes the movement
(not while the wind lock holds the gate open). All thresholds are in
`src/physical/gate_config.rs` (`CURRENT_LIMITS`; `None` turns it off).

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
  but only while its clamp delivers readings.

A clamp that reads current while its motor is off (no bias circuit, a
floating pin) is not trusted: that leaf runs on time alone, as before. So
a board without the clamp circuit behaves exactly like one without
current monitoring.

## Building

The toolchain is pinned via `rust-toolchain.toml` to the `esp` channel,
installed with [`espup`](https://github.com/esp-rs/espup). The target
(`xtensa-esp32s3-none-elf`) and `build-std` are already configured in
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

## First boot / provisioning

1. On first boot (or after a config reset), the device has no stored Wi-Fi
   credentials and opens an open (passwordless) hotspot named
   `mqtt-gate-setup` at `192.168.2.1`.
2. Connect to it and open `http://192.168.2.1/` to fill in the Wi-Fi SSID/
   password and MQTT broker host/port/credentials.
3. Submitting the form persists the config to flash and reboots the device
   into station mode, where it joins your Wi-Fi and connects to the broker.
4. To reprovision, hold the onboard **BOOT** button (GPIO0) for 5 seconds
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

No manual entity configuration in Home Assistant is required — they appear
automatically once the device connects.
