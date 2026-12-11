# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Firmware for the gate-link board (`pcb/`, a git submodule with the KiCad
project: ESP32-C6-WROOM-1 (N4: 4 MB flash), two TCA9554 I2C expanders for relays/triacs and
opto inputs, ACS724 motor current sensors) that drives a two-leaf
sliding/swing gate (two 230 V motors, each on a power + direction relay)
and exposes it to Home Assistant. There are **two firmwares** for it,
sharing everything local (the `gate-board` crate):

- the **MQTT firmware** (the root package, `src/`): Wi-Fi only, MQTT with HA
  MQTT Discovery, provisioned through its own hotspot;
- the **Matter firmware** (`matter/`, a cargo workspace of its own): a Matter
  device over **Wi-Fi or Thread** - chosen when building, `--features wifi`
  or `--features thread` - commissioned over Bluetooth (see "The Matter
  firmware" below).

`no_std` Rust on Embassy (async executor via `esp-rtos`), targeting
`riscv32imac-unknown-none-elf`.

## Build / lint / flash

This is embedded firmware, not a hosted binary — the firmware itself needs
physical hardware (or `espflash`) to run. Everything that doesn't touch the
ESP32 lives in hardware-independent crates that *are* unit-tested on the
host:

- `gate-core` — gate control: relay timing (incl. the power/direction relay
  sequencing), safety inputs, barrier bypass, warning light, input
  debouncing and the input bank, motor current monitoring, the
  PCA9554 expander driver, and the flash record format (`storage`).
- `app-core` — (MQTT firmware) provisioning config + form, MQTT
  topics/commands/state, HA discovery configs.
- `vendor/mqtt-async-embedded` — the patched MQTT client (wire format,
  packet framing, keep-alive).
- `matter/core` (`matter-core`, in the `matter/` workspace) — the gate as a
  Matter node: endpoints, clusters, what changed since the last report,
  the setup code. `cargo test-matter` in `matter/`.

`gate-board` (not host-testable) is the ESP32 side of local gate control,
shared by both firmwares: the board's wiring, I2C and the expanders, the
gate/input/current/warning-light tasks, the spare outputs, flash access,
the BOOT button.

```sh
cargo build --release              # what CI builds
cargo fmt --all -- --check         # CI also runs this
cargo clippy --all-features --workspace -- -D warnings   # CI: warnings are hard errors
cargo test-core                    # CI: host unit tests of the root workspace's crates (alias, see below)
(cd matter && cargo build --release --features wifi)   # the Matter firmware (or `thread`); also fmt/clippy/`cargo test-matter` there, as CI does
cargo run                          # builds + flashes + monitors via espflash (see .cargo/config.toml runner)
emu/run.sh                         # builds the real image and runs it in esp-emu (>= 1.3.0), see below
emu/matter.sh                      # the Matter image in esp-emu, commissioned by matter.js (needs node)
emu/matter_thread.sh               # ... on a simulated Thread network (also needs cmake + g++)
emu/play.sh [--mqtt]               # the same image interactively: web page on http://127.0.0.1:8765
```

`emu/` holds end-to-end tests of the *built firmware* in esp-emu (CI job
`emulator-tests`): `emu/cosim.py` talks to esp-emu's co-simulation socket
in lockstep (it holds the emulated clock), drives GPIOs and answers I2C
transactions; `emu/gate_emu.py` models both PCA9554 expanders on it (inputs
with their interrupt line, every relay/triac edge recorded, motor
open/close derived from power + direction relay). `emu/test_gate.py`
asserts the board wiring, debouncing, task wiring, relay interlocks
(direction relay never switched under load) and flash persistence across a
chip reset (the expander keeps its state across it);
`emu/test_network.py` provisions through the firmware's soft AP and drives
the gate over MQTT against a local mosquitto; `emu/test_current.py` feeds
modelled 50 Hz current sensor signals into the ADC pads; `emu/test_matter.py`
and `emu/test_matter_thread.py` commission the Matter image over the
emulator's Bluetooth with a real controller and control it over Wi-Fi /
Thread. `emu/play.sh` runs the same
image interactively in real time, with a local web page to work the inputs
and the modelled leaves by hand (`emu/interactive.py`/`.html`; only that
page's loop thread touches the emulator, the HTTP handlers queue commands). Gate *behaviour* still gets
its test in `gate-core`; add an emu test when the wiring (`main.rs`, `board.rs`), the
hardware path or the network path matters. See `emu/README.md`.

`cargo test-core` is an alias in `.cargo/config.toml`: plain `cargo test`
doesn't work because the default target is the ESP32-C6 and the global `build-std`
can only be extended (not cleared) from the CLI, so the alias builds for
`host-tuple` and adds `std`/`test` to `build-std`. Gate tests run on a simulated
clock (embassy-time `mock-driver`) via the harness in `gate-core/src/sim.rs`:
mock relay pins log every switch with its millisecond timestamp, so tests
assert exact relay sequences without real waiting. `app-core` tests drive a
real `Gate` from MQTT payloads, decode forms with picoserve's own decoder,
encode discovery configs with the real MQTT encoder (they must fit
`MQTT_BUFFER_SIZE`), and run the flash records on `sequential-storage`'s mock
flash, including power loss after every few written bytes. The MQTT client is
tested against a scripted transport that splits and merges packets like TCP.

**When adding logic, put it in one of these crates (with a test), not in
`src/`** — `src/` should only move data between them and the hardware.

The toolchain is pinned via `rust-toolchain.toml` to the `esp` channel
(installed with [`espup`](https://github.com/esp-rs/espup); a nightly is
needed for `impl_trait_in_assoc_type`, and it builds RISC-V via
`build-std` too), and the target (`riscv32imac-unknown-none-elf`) plus
`build-std` are set in `.cargo/config.toml` —
`cargo build` with no `--target` already does the right thing. CI
(`.github/workflows/rust_ci.yml`) runs build/fmt/clippy/test-core on
`esp-rs/xtensa-toolchain`, plus the `emu/` tests in esp-emu, for every push
to `main` and every PR.

## Architecture

### Local control first (`gate-board`)

Both firmwares start the same way, and local control never waits for, or
depends on, any network:

0. Very first thing after `esp_hal::init`: `gate_board::take_over_outputs`
   brings up I2C (GPIO8/10, 400 kHz) and takes over the output expander
   (output register 0, then all pins outputs), retrying until it answers.
   The expander is *not* reset with the chip, so until then whatever was
   on before the reset stays on. The panic handlers release every expander
   pin (`board::release_all_outputs`) before rebooting.
1. Heap, timers, `esp-rtos`; then the *one* `FlashStorage` for the process
   lifetime (`esp_storage::FlashStorage::new` panics if called twice):
   `gate_board::storage::share` wraps it in an async mutex (`SharedFlash`),
   `&'static`, shared by everything that touches flash.
2. `gate_board::start(pins, flash, hooks)`: restores position and wind lock
   from flash and starts the gate task, the warning light, the input task
   (all eight inputs) and the current sampling — **in a thread of its own,
   at the highest priority** (own `esp_rtos::embassy::Executor`, 12 KB
   stack). The Wi-Fi driver computes a network key for over a second when
   it connects, and Matter's crypto computes for long stretches; neither
   may delay a light barrier or an end stop (`test_network`/`test_matter`
   check the input latency during exactly that). Consequences: `Hooks` are
   called from that thread (never block); `Controls` is touched from two
   threads, so anything that checks and then commands
   (`send_unless_locked`) does it in one critical section.

Then each firmware does its networking. GPIO numbers are in the two
`main.rs` and `gate_board::start`, expander pins and what each input is in
`gate_board::board`; gate timing (per-leaf run times and initial delays,
end-stop overrun, reverse pause, relay settle time, which direction the
direction relay selects, current limits) in `gate_board::gate_config` as
compile-time constants.

### The MQTT firmware (`src/`)

Two-layer split, enforced by module docs (`src/app/mod.rs`,
`src/infra/mod.rs`) — keep new code on the correct side of it:

- **`infra/`** — talks to the outside world, knows nothing about gate
  semantics: Wi-Fi (AP + station), the provisioning HTTP server, DHCP server
  (AP mode only), and the MQTT transport.
- **`app/`** — what the device does with the MQTT connection `infra` provides:
  the central inbound message handler, HA discovery config publishing, and
  `app::gate` (the `Hooks` that publish the state, `execute` for commands).

`src/bin/main.rs` is the only place that owns peripherals and spawns every
task. After the steps above:

- BOOT (GPIO9) held 5 s at boot → erase the stored config → provisioning
  mode (`gate_board::boot_button`).
- No config (or blank SSID) → `run_provisioning_mode`: Wi-Fi AP + DHCP
  server + `picoserve` HTTP form (`infra::provisioning_http`), wait for a
  submitted config, save it, `esp_hal::system::software_reset()`.
- Config present → `run_station_mode`: configure the station, bring up
  `embassy-net`, spawn `wifi_sta::connection_task` (connects and reconnects
  forever), the MQTT client task, the MQTT handler and HA discovery.
  Failures are logged, never `expect`ed.

### MQTT: transport vs. meaning

`infra::mqtt_client` owns the *only* broker connection and knows nothing
about topic semantics:
- `mqtt_client::publish(...)` — any task may call this directly to send. It is
  synchronous and never blocks (drops the oldest queued message when full),
  so a dead broker can't stall the caller. `mqtt_client::wait_connected()`
  fires after every (re)connect; `app::discovery::task` uses it to republish
  discovery configs and the current state.
- `mqtt_client::receive()` — deliberately drained by exactly one task,
  `app::mqtt_handler::task`, which turns each message into an
  `app_core::mqtt::Command` and hands it to `app::gate::execute`. A new
  inbound command goes into `Command`/`Command::parse` (+ `COMMAND_TOPICS`,
  which the handler subscribes to), not into a new consumer of `receive()`.
- `mqtt_client::subscribe(...)` re-subscribes automatically on reconnect
  (subscriptions are tracked in a static list and replayed against the new
  connection).
- Topic/payload constants, `Command`, the published state
  (`state_messages`) and the HA discovery configs (`app_core::discovery`)
  live in `app-core`; its tests cross-check that every command/state HA is
  told about is actually understood/published.
- The MQTT client itself is a vendored, patched fork
  (`vendor/mqtt-async-embedded`) — crates.io's 1.0.0 can't send CONNECT
  credentials, has a stub/no-op `publish`/`decode`, and didn't frame packets
  in the TCP stream. See that crate's README for the exact diff from upstream
  before touching MQTT wire-level code.

### Gate control (`gate-core` crate + `gate_board::gate` glue)

All gate control logic lives in the `gate-core` workspace crate (no ESP32
dependencies, generic over `embedded_hal::digital::OutputPin`) so it can be
unit-tested on the host; **change gate behavior there and add a test in
`gate-core/src/gate/tests.rs`**. `gate-board/src/gate.rs` only holds the
firmware glue: the `static CONTROLS`, `fn()` wrappers for inputs,
`execute` for MQTT commands, `publish_state`, the warning light task and the
task that persists each settled `Snapshot` to flash.

- `gate_core::Controls` holds the shared state as atomics (current/last
  direction, coarse position, wind lock, two light-barrier flags) plus a
  latest-wins command `Signal` (sending never blocks or fails; a newer
  command replaces an unconsumed one). `gate_core::Gate::step` is driven from
  a single task loop — intentionally the only place that touches the two
  `Motor` instances, so there's one linear sequence of "start,
  wait-or-get-interrupted, settle" per command.
- `gate_core::Motor` switches its motor through `MotorRelays`
  (`gate_core::relays`): the board's `PowerDirection` (power relay + a
  changeover direction relay behind it) never switches the direction relay
  under load or within `RELAY_SETTLE` of the power relay opening, closes
  the power relay only `RELAY_SETTLE` after the direction relay switched,
  and releases the direction relay once the gate is idle (`tidy`, from the
  idle wait in `Gate::step`). Hence `Motor::try_start` may say "not yet,
  at t" and `Gate::drive` keeps that leaf `Waiting` until then; closing
  (direction relay energized) starts `RELAY_SETTLE` later.
  `OpenClose` (one relay per direction) is what most gate tests use.
  Relay sequences on the board's relays are in
  `gate-core/src/gate/relay_tests.rs`.
- `gate_core::Motor` tracks one leaf's position (0..255) as a
  time-based estimate (energize a relay, record `Instant`, derive travelled
  distance from elapsed time on `settle()`, separately for open/close run
  time) rather than reading a real position sensor — there is no feedback
  encoder. `END_STOP_OVERRUN` deliberately overruns the calculated target so
  the leaf reaches its physical end stop despite drift; `REVERSE_PAUSE`
  keeps a motor off for a moment before it may be energized again.
- `Gate::drive` moves both leaves in one direction: each leaf waits its own
  `open_initial_delay`/`close_initial_delay` (so e.g. A opens first, B closes
  first), then runs its remaining fraction of `open_duration`/`close_duration`
  plus overrun. Light barriers and the wind lock are re-checked by the task
  itself before and throughout every movement (`blocked`), not just when a
  command is sent.
- Public control entry points (`open`, `close`, `stop`, `impulse`,
  `wind_trigger`, `reset_wind_lock`, `barrier1_set`, `barrier2_set`) are
  called from both `app::mqtt_handler` and `gate_board::inputs` tasks (push
  button / radio remote / wind sensor / light barriers) — wind lock overrides
  everything except barrier 1; barrier 1 always stops; barrier 2 only blocks
  closing. `impulse` is resolved inside the gate task (moving → stop; closed
  → open; open → close; stopped mid-travel → opposite of last direction).
- Motor current monitoring (`gate_core::current`, enabled with
  `Gate::with_current_monitoring(gate_config::CURRENT_LIMITS)`): one
  ACS724 hall sensor per motor, divided to 1.25 V ± 50 mV/A, on GPIO0/1
  (ADC1). `gate_board::current` samples at
  500 Hz, makes an RMS value (`RmsWindow`) every 100 ms and feeds it to
  `Controls::current_sample`; while both motors are off it only measures
  one window per second (so the CPU can sleep). Inside `Gate::drive` a
  per-leaf `LeafGuard` ignores the inrush, learns the running current and
  trips on a sustained rise: in the last `end_zone_percent` of the travel
  that's the end stop (`Motor::reached_end` stops the leaf and sets its
  position to the exact end), elsewhere an obstacle (both stop, `obstacle`
  flag set, then `Gate::run` backs off once with `drive(opposite,
  Some(obstacle_reverse))`, where a leaf skips its initial delay if the
  other one doesn't move). `SensorCheck` distrusts a sensor that reads
  current with its motor off; that leaf then runs on time alone.
  Travel times are learned per leaf and direction (`Motor::learn`,
  `Gate::travel_times`). Only a whole travel counts: one that started at
  an end the current confirmed (`at_confirmed_end`, cleared by any other
  stop) and ended at the other, minus `hold + rms_window`, within
  60–140 % of the configured time, averaged in by a quarter. Learned times
  replace the configured ones everywhere (estimate, run time, end zone).
  Until a direction is learned, `uncalibrated_end_zone_percent` applies.
  A leaf whose time is up while samples still arrive looks
  `end_search_percent` longer. Interruptions: `Motor::stop` (a command,
  barrier, the other leaf's obstacle) never leaves a leaf at the end it
  was heading for (254/1, so the next command still drives it there) —
  only `finish` (run time up) or `reached_end` (current) set an end; an
  obstacle leaf is placed where it stalled (`stalled(hold + rms_window)`).
  Every run not ending at a confirmed end adds to the leaf's `drift`
  (10 % of the estimated distance, ⅔ before learning, +3 per run); the end
  zone widens by it (capped at `max_end_zone_percent`) and the end search
  by its time, until the next confirmed end resets it. The firmware keeps them in their own flash
  record (`LearnedTravelTimes`, key 3), so `GateState`'s format is
  unchanged. Gate
  scenarios with a physical leaf model are in
  `gate-core/src/gate/current_tests.rs`.
- `set_barrier_bypass` (MQTT switch, or a press on the IN7 input) arms a
  one-shot bypass: the next movement that energizes a motor ignores both
  light barriers, then the bypass clears itself. It is never persisted.
- `gate_core::warning_light` (own task, SSR1 = output expander P4) blinks
  while the gate moves (incl. initial delays) and as long as the bypass is
  armed. SSR2..SSR4 (P5..P7) are spare outputs, MQTT switches
  (`Command::SetOutput`, `gate_board::outputs`), off after every boot.
- After every command settles (completes or is interrupted), position and
  wind-lock state are re-derived, published to MQTT (retained), and persisted
  to flash if changed (`gate_board::storage`, record `GateState`) —
  so a power loss never loses track of leaf position or an engaged wind lock.

### The I/O expanders (`gate_core::expander`, `gate_board::board`)

Every relay/triac and input sits behind a TCA9554 on the one I2C bus
(`board::SharedI2c`: every transaction inside a critical section, so the
panic handler can still use the bus). `OutputBank` (the static
`board::OUTPUTS`) keeps a shadow of the output register and hands out
`ExpanderPin`s (`OutputPin<Error = Infallible>`); a write that fails three
times releases all pins (`RELEASE_ALL`) and panics, i.e. reboots.
`gate_board::inputs::task` reads the input port every 10 ms while anything
is being debounced, else waits for the expander's interrupt (GPIO3, or 1 s),
and feeds `gate_core::InputBank`, which turns samples into presses (edge
inputs, debounced: 5 stable samples) and level changes (light barriers,
undebounced), and makes the level inputs active (= barrier broken) after 5
failed reads in a row.

### Adding a new physical input

IN8 (expander P7) is free: give it an `InputKind` in `board::INPUT_KINDS`
(`Edge` for buttons/pulses, `Level` for continuously-monitored state) and
route it in `gate_board::inputs::{pressed, level}`. All inputs are active
while current flows (the optocoupler pulls the pin low).

### Flash storage (`gate_board::storage`, `gate_core::storage`)

`partitions.csv` (4 MB flash): `factory` app 3 MB, `matter` 128 KB (the
Matter firmware's store), `app_cfg` 64 KB (the records below). Records are
key-value entries in `app_cfg`, written via `sequential-storage`'s
log-structured map — wear-leveling and power-loss safety for free. The
format is `gate_core::storage::Store` (a `Record` has a `KEY`; tested on
a mock flash); its module docs hold the key table: 1 `AppConfig` (MQTT
firmware), 2 `GateState`, 3 `LearnedTravelTimes`, 4 `matter_core::setup::Setup`.
`gate_board::storage::{load, save, remove}` take `&mut FlashStorage`
(lock the `SharedFlash`) — never hold that lock across a real await.
`storage::Partition` gives a library a whole partition as async NOR flash,
locking the shared flash per operation.

### The Matter firmware (`matter/`)

A cargo workspace of its own (`exclude`d from the root one), so the MQTT
firmware gets none of its git dependencies and `[patch]`es: `rs-matter`
0.5.1, `rs-matter-embassy` at a pinned git revision, embassy from git. Its
`.cargo/config.toml` adds to the root one (runner with `../partitions.csv`,
`cargo test-matter`).

- `matter-core` is the node (table in `node.rs`): endpoint 1 Closure
  (device type 0x0230, ClosureControl: MoveTo open/closed, Stop), 2–4 the
  spare outputs, 5 the barrier bypass, 6 the wind lock (OnOffPlugInUnit
  each), 7 both motors (ElectricalSensor: Power Topology "whole node",
  ElectricalPowerMeasurement with the summed current and current × 230 V as
  power - there's no voltage sensor). 1–6 have Identify (blinks the warning
  light: `Controls::identify`, latest request wins) and Groups, 2–6 Scenes
  Management; only the outputs are registered as scenable
  (`Switch::scenable`), so a scene never arms the bypass or touches the
  wind lock. `node::Clusters` owns the handlers others borrow (Groups →
  Identify, Scenes → the outputs); the firmware keeps it and the
  `node::Scenes` table `'static`. Siblings get a
  manufacturer-namespace semantic tag with a label each: that's the name
  Home Assistant shows. `ClosureHandler::run` waits on the `Gate::changed`
  signal (the `Hooks`), diffs `Status` and reports every changed attribute of
  every endpoint plus the ClosureControl events. A light barrier or an
  obstacle is not MainState Error (that would forbid MoveTo) but
  `CurrentErrorList` + an `OperationalError` event; the wind lock is
  MainState Protected and MoveTo answers InvalidInState.
- `Setup` (flash record 4): passcode and discriminator, made up on the first
  boot. The pairing
  code and QR code are printed on the log at every uncommissioned boot.
- `src/main.rs`: features `wifi` / `thread` (exactly one, else
  `compile_error!`) pick the network: `EmbassyWifiNetwork` + `run_wifi`
  or `EmbassyThreadNetwork` + `run_thread`, each with Bluetooth for
  commissioning. (Both in one image would need esp-radio's private
  `__docs_build`.) BOOT held 5 s at boot erases the `matter`
  partition (= factory reset; position, travel times and the setup code
  stay). Its KV store reads with `KV_BUF_SIZE` buffers: a smaller one can't
  read the fabrics back after a reboot. Device attestation uses the
  test certificates (`TEST_DEV_ATT`): an "uncertified device".
- The RNG: the chip's TRNG needs ADC1, which the current sensors own, so it
  only seeds a ChaCha20 before the ADC is handed over.
- `emu-radio` feature (implies `thread`; `src/emu_radio.rs`): Thread over esp-emu's
  replacement of the 802.15.4 driver, for `emu/test_matter_thread.py` only;
  **never flash that build**. It also commissions without concurrent
  Bluetooth (`run_no_coex`): the emulator hangs with both at once.

## Notes

- `#![no_std]` throughout; `alloc` is available (`extern crate alloc`) but
  there's no OS underneath — no threads, no filesystem. The host-tested crates
  are `no_std` too, except under `cfg(test)`.
- `clippy::mem_forget` and `clippy::large_stack_frames` are hard denies at
  the crate root (`src/bin/main.rs`) — stack space and buffer lifetimes are
  scarce/safety-critical on this target. Local `#[allow(...)]`s in `main.rs`
  are intentional and explained inline (e.g. one-time large stack usage
  building `StackResources`), not something to silently propagate elsewhere.
