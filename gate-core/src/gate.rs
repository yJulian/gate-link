use core::cell::Cell;
use core::fmt::{self, Display, Formatter};
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, AtomicU32, Ordering};

use embassy_futures::select::{Either3, Either4, select3, select4};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use log::{info, warn};

use crate::current::{CurrentLimits, LeafGuard};
use crate::motor::{Direction, Learned, Motor};
use crate::relays::MotorRelays;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum GateCommand {
    Open,
    Close,
    Stop,
    /// Push button / radio remote. Resolved by the gate itself (see
    /// [`Controls::resolve_impulse`]), since only it knows reliably whether
    /// the gate is moving right now.
    Impulse,
}

/// The gate as Home Assistant's `cover` sees it. A partially open gate
/// counts as open.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum CoverState {
    Open,
    Opening,
    Closed,
    Closing,
}

/// Real travel times learned from the motor current (see
/// [`Gate::travel_times`]), per leaf and direction. Not part of the
/// [`Snapshot`]: the firmware persists them separately.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct TravelTimes {
    pub a_open: Option<Duration>,
    pub a_close: Option<Duration>,
    pub b_open: Option<Duration>,
    pub b_close: Option<Duration>,
}

/// One of the two gate leaves.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Leaf {
    A,
    B,
}

impl Leaf {
    fn index(self) -> usize {
        match self {
            Leaf::A => 0,
            Leaf::B => 1,
        }
    }
}

/// Leaf positions and wind lock after a command settled - what the firmware
/// persists to flash.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Snapshot {
    pub leaf_a_position: u8,
    pub leaf_b_position: u8,
    pub wind_locked: bool,
}

const DIR_IDLE: u8 = 0;
const DIR_OPENING: u8 = 1;
const DIR_CLOSING: u8 = 2;

const POS_CLOSED: u8 = 0;
const POS_PARTIAL: u8 = 1;
const POS_OPEN: u8 = 2;

/// Everything shared between the gate task and the rest of the system: the
/// command slot, safety inputs and the published state. All methods take
/// `&self` and never block, so they can be called from any task (input
/// watchers, MQTT handler) - the firmware keeps one `static` instance.
pub struct Controls {
    /// The pending command. Latest command wins: sending never blocks or
    /// fails, and a newer command (e.g. STOP) replaces one the gate hasn't
    /// picked up yet. Safety conditions are re-checked by the gate itself
    /// when it acts, so they can't be lost here.
    command: Signal<CriticalSectionRawMutex, GateCommand>,
    /// Wakes a running movement whenever a light barrier (or its bypass)
    /// changes or a new motor current sample arrives, so it re-checks
    /// whether it's still allowed to move.
    recheck: Signal<CriticalSectionRawMutex, ()>,
    /// Tells the gate the wind lock was reset, so it publishes/persists the
    /// new state - without interrupting a movement, unlike a command.
    wind_lock_reset: Signal<CriticalSectionRawMutex, ()>,
    /// What the gate is doing right now (including leaves still waiting out
    /// their initial delay). `DIR_IDLE` whenever no movement is in flight.
    current_direction: AtomicU8,
    /// The most recent non-idle direction, kept around after the motors go
    /// idle, so an impulse can continue in the opposite direction. Defaults
    /// to "closing" so the very first impulse at a partial position opens.
    last_direction: AtomicU8,
    /// Coarse classification of the leaf positions, refreshed after every
    /// settle: closed only when both leaves are fully closed, open only when
    /// both are fully open, partial otherwise.
    position: AtomicU8,
    /// Set by the wind guard, cleared by its reset input / MQTT button. While
    /// set, the gate is forced open and all normal open/close/stop/impulse
    /// inputs are ignored.
    wind_locked: AtomicBool,
    /// Light barrier 1: stops the gate regardless of direction, and blocks
    /// any movement while the beam stays broken.
    barrier1_active: AtomicBool,
    /// Light barrier 2: stops/blocks closing only, never opening.
    barrier2_active: AtomicBool,
    /// Both light barriers are ignored while set - a workaround for faulty
    /// barriers. One-shot: cleared again once the next movement ends.
    barrier_bypass: AtomicBool,
    /// Wakes the warning light whenever [`Controls::warning_light_active`]
    /// may have turned true.
    light_changed: Signal<CriticalSectionRawMutex, ()>,
    /// Until when the warning light blinks to show which device this is
    /// (Matter's Identify), if it does.
    identify_until: Mutex<CriticalSectionRawMutex, Cell<Option<Instant>>>,
    /// Latest motor current per leaf (mA RMS), and a sequence number that
    /// counts up with every sample, so the gate looks at each one once.
    current_ma: [AtomicU16; 2],
    current_seq: [AtomicU32; 2],
    /// Whether each leaf's motor is energized right now.
    energized: [AtomicBool; 2],
    /// Set when the motor current stopped the last movement short of an
    /// end (an obstacle); cleared when the next movement is commanded.
    obstacle: AtomicBool,
    /// Set when a light barrier stopped or refused the last movement;
    /// cleared when the next movement is commanded.
    barrier_stop: AtomicBool,
}

impl Default for Controls {
    fn default() -> Self {
        Self::new()
    }
}

impl Controls {
    pub const fn new() -> Self {
        Controls {
            command: Signal::new(),
            recheck: Signal::new(),
            wind_lock_reset: Signal::new(),
            current_direction: AtomicU8::new(DIR_IDLE),
            last_direction: AtomicU8::new(DIR_CLOSING),
            position: AtomicU8::new(POS_CLOSED),
            wind_locked: AtomicBool::new(false),
            barrier1_active: AtomicBool::new(false),
            barrier2_active: AtomicBool::new(false),
            barrier_bypass: AtomicBool::new(false),
            light_changed: Signal::new(),
            identify_until: Mutex::new(Cell::new(None)),
            current_ma: [AtomicU16::new(0), AtomicU16::new(0)],
            current_seq: [AtomicU32::new(0), AtomicU32::new(0)],
            energized: [AtomicBool::new(false), AtomicBool::new(false)],
            obstacle: AtomicBool::new(false),
            barrier_stop: AtomicBool::new(false),
        }
    }

    fn send(&self, command: GateCommand) {
        self.command.signal(command);
    }

    /// Check and command are one step: whoever calls this may be interrupted
    /// by the wind sensor, whose command must not be replaced by this one.
    fn send_unless_locked(&self, command: GateCommand, name: &str) {
        let sent = critical_section::with(|_| {
            let locked = self.wind_locked();
            if !locked {
                self.send(command);
            }
            !locked
        });
        if !sent {
            warn!("Gate locked by wind guard - ignoring {name}");
        }
    }

    pub fn wind_locked(&self) -> bool {
        self.wind_locked.load(Ordering::Relaxed)
    }

    pub fn open(&self) {
        self.send_unless_locked(GateCommand::Open, "open()");
    }

    pub fn close(&self) {
        self.send_unless_locked(GateCommand::Close, "close()");
    }

    pub fn stop(&self) {
        self.send_unless_locked(GateCommand::Stop, "stop()");
    }

    /// Local push button and radio remote: if the gate is moving, stop it.
    /// If it's idle and closed, open; idle and open, close. If it's idle
    /// mid-travel, go the opposite of the direction that was interrupted.
    pub fn impulse(&self) {
        self.send_unless_locked(GateCommand::Impulse, "impulse");
    }

    /// Wind guard tripped: latches the lock and forces the gate open,
    /// bypassing the normal gating - only light barrier 1 can still hold it
    /// back (and the open is retried once barrier 1 clears).
    pub fn wind_trigger(&self) {
        self.wind_locked.store(true, Ordering::Relaxed);
        self.send(GateCommand::Open);
    }

    /// Clears the wind lock. Never moves or stops the gate: a forced open
    /// still runs to the end, and so does any other movement in flight. The
    /// gate only republishes/persists the new state.
    pub fn reset_wind_lock(&self) {
        self.wind_locked.store(false, Ordering::Relaxed);
        self.wind_lock_reset.signal(());
    }

    /// Light barrier 1 (always stops, regardless of direction).
    pub fn barrier1_set(&self, active: bool) {
        self.barrier1_active.store(active, Ordering::Relaxed);
        self.recheck.signal(());
        if !active && self.wind_locked() {
            // Keep pursuing "always open" once the obstruction clears.
            self.send(GateCommand::Open);
        }
    }

    /// Light barrier 2 (only stops closing; opening is never affected).
    pub fn barrier2_set(&self, active: bool) {
        self.barrier2_active.store(active, Ordering::Relaxed);
        self.recheck.signal(());
    }

    /// Arms (or disarms) the light barrier bypass: the next open/close
    /// movement ignores both light barriers, and the bypass clears itself
    /// once that movement ends (completed or interrupted). Never moves the
    /// gate by itself.
    pub fn set_barrier_bypass(&self, active: bool) {
        self.barrier_bypass.store(active, Ordering::Relaxed);
        // A running movement re-checks whether it's still allowed to move.
        self.recheck.signal(());
        self.light_changed.signal(());
    }

    pub fn barrier_bypass(&self) -> bool {
        self.barrier_bypass.load(Ordering::Relaxed)
    }

    /// One motor current sample of `leaf` (mA RMS), from the firmware's
    /// current measurement. Never blocks.
    pub fn current_sample(&self, leaf: Leaf, ma: u16) {
        self.current_ma[leaf.index()].store(ma, Ordering::Relaxed);
        self.current_seq[leaf.index()].fetch_add(1, Ordering::Relaxed);
        self.recheck.signal(());
    }

    /// The latest motor current sample of `leaf`, in mA.
    pub fn current_ma(&self, leaf: Leaf) -> u16 {
        self.current_ma[leaf.index()].load(Ordering::Relaxed)
    }

    fn current(&self, leaf: Leaf) -> (u32, u16) {
        (
            self.current_seq[leaf.index()].load(Ordering::Relaxed),
            self.current_ma(leaf),
        )
    }

    /// Whether `leaf`'s motor is energized right now.
    pub fn energized(&self, leaf: Leaf) -> bool {
        self.energized[leaf.index()].load(Ordering::Relaxed)
    }

    fn set_energized(&self, leaf: Leaf, on: bool) {
        self.energized[leaf.index()].store(on, Ordering::Relaxed);
    }

    /// Whether the last movement was stopped by an obstacle (motor current
    /// rising away from the ends). Stays set until the next movement.
    pub fn obstacle(&self) -> bool {
        self.obstacle.load(Ordering::Relaxed)
    }

    /// Whether a light barrier stopped or refused the last movement. Stays
    /// set until the next movement.
    pub fn barrier_stop(&self) -> bool {
        self.barrier_stop.load(Ordering::Relaxed)
    }

    /// Whether the gate is at an end: `Some(true)` fully open, `Some(false)`
    /// fully closed, `None` in between. While it moves: where it started.
    pub fn at_end(&self) -> Option<bool> {
        match self.position.load(Ordering::Relaxed) {
            POS_CLOSED => Some(false),
            POS_OPEN => Some(true),
            _ => None,
        }
    }

    /// The warning light blinks while the gate moves (including initial
    /// delays), for as long as the light barrier bypass is armed, and while
    /// the device identifies itself.
    pub fn warning_light_active(&self) -> bool {
        self.current_direction.load(Ordering::Relaxed) != DIR_IDLE
            || self.barrier_bypass()
            || self.identifying()
    }

    /// Blinks the warning light for `duration` to show which device this is,
    /// whether or not the gate moves; [`Duration::MIN`] stops that again. A
    /// new call replaces the previous one. Moves nothing.
    pub fn identify(&self, duration: Duration) {
        let until = (duration > Duration::MIN).then(|| Instant::now() + duration);
        self.identify_until.lock(|cell| cell.set(until));
        self.light_changed.signal(());
    }

    /// Whether the warning light shows which device this is
    /// ([`Controls::identify`]).
    pub fn identifying(&self) -> bool {
        self.identify_until
            .lock(|cell| cell.get())
            .is_some_and(|until| Instant::now() < until)
    }

    pub(crate) async fn warning_light_changed(&self) {
        self.light_changed.wait().await;
    }

    pub fn cover_state(&self) -> CoverState {
        match self.current_direction.load(Ordering::Relaxed) {
            DIR_OPENING => CoverState::Opening,
            DIR_CLOSING => CoverState::Closing,
            _ if self.position.load(Ordering::Relaxed) == POS_CLOSED => CoverState::Closed,
            _ => CoverState::Open,
        }
    }

    /// Why the gate may not move in `direction` right now, if anything.
    /// Checked by the gate before and continuously during every movement.
    fn blocked(&self, direction: Direction) -> Option<Blocked> {
        let barriers_checked = !self.barrier_bypass();
        if barriers_checked && self.barrier1_active.load(Ordering::Relaxed) {
            Some(Blocked::Barrier1)
        } else if barriers_checked
            && direction == Direction::Closing
            && self.barrier2_active.load(Ordering::Relaxed)
        {
            Some(Blocked::Barrier2)
        } else if direction == Direction::Closing && self.wind_locked() {
            Some(Blocked::WindLock)
        } else {
            None
        }
    }

    /// The gate stopped, or didn't start, because of `reason`.
    fn note_blocked(&self, reason: Blocked) {
        if reason != Blocked::WindLock {
            self.barrier_stop.store(true, Ordering::Relaxed);
        }
    }

    /// Turns an impulse into a concrete command while the gate is idle.
    fn resolve_impulse(&self, command: GateCommand) -> GateCommand {
        if command != GateCommand::Impulse {
            return command;
        }
        match self.position.load(Ordering::Relaxed) {
            POS_CLOSED => GateCommand::Open,
            POS_OPEN => GateCommand::Close,
            _ => match self.last_direction.load(Ordering::Relaxed) {
                DIR_OPENING => GateCommand::Close,
                _ => GateCommand::Open,
            },
        }
    }

    fn set_direction(&self, direction: Direction) {
        let value = match direction {
            Direction::Opening => DIR_OPENING,
            Direction::Closing => DIR_CLOSING,
        };
        self.current_direction.store(value, Ordering::Relaxed);
        self.last_direction.store(value, Ordering::Relaxed);
        self.light_changed.signal(());
    }
}

/// Why the gate may not move (see [`Controls::blocked`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Blocked {
    Barrier1,
    Barrier2,
    WindLock,
}

impl Display for Blocked {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Blocked::Barrier1 => "light barrier 1 interrupted",
            Blocked::Barrier2 => "light barrier 2 interrupted",
            Blocked::WindLock => "wind lock engaged",
        })
    }
}

fn command_for(direction: Direction) -> GateCommand {
    match direction {
        Direction::Opening => GateCommand::Open,
        Direction::Closing => GateCommand::Close,
    }
}

/// How a movement ended.
enum Outcome {
    /// Completed, blocked or interrupted, with the command that interrupted
    /// it (to run next), if any.
    Done(Option<GateCommand>),
    /// A leaf's motor current rose away from its end: both leaves stopped.
    Obstacle,
}

/// Where one leaf is within the current movement.
#[derive(Clone, Copy)]
enum Phase {
    /// Waiting out its initial delay (and/or the reverse pause) until this instant.
    Waiting(Instant),
    /// Energized until this instant; `true` once that was extended to keep
    /// looking for an end stop the current didn't show yet.
    Running(Instant, bool),
    /// Finished, or never needed to move.
    Done,
}

/// The gate controller: the only owner of the two leaf motors, executing one
/// command at a time - "start, wait-or-get-interrupted, settle".
pub struct Gate<'c, R> {
    controls: &'c Controls,
    a: Motor<R>,
    b: Motor<R>,
    /// Called whenever [`Controls::cover_state`] may have changed (movement
    /// started, command settled) - the firmware publishes state from here.
    notify: fn(),
    /// A command that interrupted the previous movement, executed next.
    pending: Option<GateCommand>,
    /// Motor current monitoring, if enabled; one watch per leaf.
    limits: Option<CurrentLimits>,
    guards: [LeafGuard; 2],
}

impl<'c, R: MotorRelays> Gate<'c, R> {
    /// Takes over both motors and publishes the restored state once. If the
    /// wind lock was still engaged (restored from flash), the first
    /// [`step`](Self::step) pursues "always open" right away instead of
    /// waiting for the anemometer to trip again.
    pub fn new(
        controls: &'c Controls,
        a: Motor<R>,
        b: Motor<R>,
        initial_wind_locked: bool,
        notify: fn(),
    ) -> Self {
        controls
            .wind_locked
            .store(initial_wind_locked, Ordering::Relaxed);
        let mut gate = Gate {
            controls,
            a,
            b,
            notify,
            pending: initial_wind_locked.then_some(GateCommand::Open),
            limits: None,
            guards: [LeafGuard::new(), LeafGuard::new()],
        };
        gate.settle();
        gate
    }

    /// Watches the motor currents fed into
    /// [`Controls::current_sample`]: a rise near the end of the travel is
    /// the end stop (the leaf stops there, its position is set to that
    /// end), a rise anywhere else an obstacle (both leaves stop and back
    /// off for [`CurrentLimits::obstacle_reverse`]). Without it, or without
    /// samples, the leaves run on time alone.
    pub fn with_current_monitoring(mut self, limits: CurrentLimits) -> Self {
        self.limits = Some(limits);
        self
    }

    /// Restores travel times learned before a reboot (implausible ones,
    /// e.g. after the configured times changed a lot, are dropped).
    pub fn with_travel_times(mut self, times: TravelTimes) -> Self {
        let restore = |motor: &mut Motor<R>, direction, time: Option<Duration>| {
            if let Some(time) = time {
                motor.restore_learned_duration(direction, time);
            }
        };
        restore(&mut self.a, Direction::Opening, times.a_open);
        restore(&mut self.a, Direction::Closing, times.a_close);
        restore(&mut self.b, Direction::Opening, times.b_open);
        restore(&mut self.b, Direction::Closing, times.b_close);
        self
    }

    /// The real travel times learned so far: with current monitoring, every
    /// whole travel from one current-confirmed end stop to the other
    /// measures one. They replace the configured times for the position
    /// estimate, the run time and the end zone.
    pub fn travel_times(&self) -> TravelTimes {
        TravelTimes {
            a_open: self.a.learned_duration(Direction::Opening),
            a_close: self.a.learned_duration(Direction::Closing),
            b_open: self.b.learned_duration(Direction::Opening),
            b_close: self.b.learned_duration(Direction::Closing),
        }
    }

    pub fn snapshot(&self) -> Snapshot {
        Snapshot {
            leaf_a_position: self.a.position(),
            leaf_b_position: self.b.position(),
            wind_locked: self.controls.wind_locked(),
        }
    }

    /// Waits for the next command (unless one is pending), executes it until
    /// it completes or is interrupted, and returns the settled state. A wind
    /// lock reset while idle settles right away, without touching the motors.
    pub async fn step(&mut self) -> Snapshot {
        let controls = self.controls;
        let command = match self.pending.take() {
            Some(command) => command,
            None => loop {
                // Idle: meanwhile the relays may have something to tidy
                // up (release a direction relay once the motor is off).
                self.a.tidy();
                self.b.tidy();
                let tidy_at = match (self.a.tidy_at(), self.b.tidy_at()) {
                    (Some(a), Some(b)) => Some(a.min(b)),
                    (a, b) => a.or(b),
                };
                let tidy = async {
                    match tidy_at {
                        Some(at) => Timer::at(at).await,
                        None => core::future::pending().await,
                    }
                };
                match select3(
                    controls.command.wait(),
                    controls.wind_lock_reset.wait(),
                    tidy,
                )
                .await
                {
                    Either3::First(command) => break command,
                    Either3::Second(()) => {
                        info!("Wind lock reset");
                        return self.settle();
                    }
                    Either3::Third(()) => {}
                }
            },
        };
        let command = self.controls.resolve_impulse(command);
        info!("Gate command: {command:?}");
        self.pending = match command {
            GateCommand::Open => self.run(Direction::Opening).await,
            GateCommand::Close => self.run(Direction::Closing).await,
            GateCommand::Stop | GateCommand::Impulse => {
                self.a.stop();
                self.b.stop();
                None
            }
        };
        self.settle()
    }

    /// Re-classifies the leaf positions after a command and notifies.
    fn settle(&mut self) -> Snapshot {
        let controls = self.controls;
        controls
            .current_direction
            .store(DIR_IDLE, Ordering::Relaxed);
        let snapshot = self.snapshot();
        let position = match (snapshot.leaf_a_position, snapshot.leaf_b_position) {
            (0, 0) => POS_CLOSED,
            (255, 255) => POS_OPEN,
            _ => POS_PARTIAL,
        };
        controls.position.store(position, Ordering::Relaxed);
        (self.notify)();
        snapshot
    }

    /// An OPEN/CLOSE command: moves the gate, and if an obstacle stops it,
    /// backs off briefly - never again after that, so it can't oscillate.
    /// Backing off is an ordinary movement in the other direction: it obeys
    /// the light barriers and the wind lock (no closing while it holds) and
    /// any new command interrupts it.
    async fn run(&mut self, direction: Direction) -> Option<GateCommand> {
        self.controls.obstacle.store(false, Ordering::Relaxed);
        self.controls.barrier_stop.store(false, Ordering::Relaxed);
        match self.drive(direction, None).await {
            Outcome::Done(pending) => pending,
            Outcome::Obstacle => {
                // Announce the obstacle now, not only once the back-off ends.
                (self.notify)();
                let back_off = self.limits.map(|limits| limits.obstacle_reverse);
                match back_off {
                    Some(max_run) => match self.drive(direction.opposite(), Some(max_run)).await {
                        Outcome::Done(pending) => pending,
                        Outcome::Obstacle => None,
                    },
                    None => None,
                }
            }
        }
    }

    /// Moves both leaves in `direction`: each leaf waits its own initial
    /// delay, then runs until it reaches the end (plus overrun) - or, with
    /// current monitoring, until its motor current says it hit the end
    /// stop. Returns early - with both motors stopped - on a light
    /// barrier/wind lock block, on an obstacle, or on any command other
    /// than one for the same direction; a command for the opposite
    /// direction is handed back to be executed next. A movement that
    /// energized a motor uses up an armed barrier bypass.
    ///
    /// `back_off`: a short movement after an obstacle - each leaf runs at
    /// most this long, and a leaf only waits its initial delay if the other
    /// leaf moves too (the delays order the leaves; alone, there is nothing
    /// to order, and the leaf at the obstacle should back off at once).
    async fn drive(&mut self, direction: Direction, back_off: Option<Duration>) -> Outcome {
        let controls = self.controls;
        if let Some(reason) = controls.blocked(direction) {
            warn!("Not moving: {reason}");
            controls.note_blocked(reason);
            return Outcome::Done(None);
        }
        controls.set_direction(direction);
        (self.notify)();

        let now = Instant::now();
        let alone = |other: &Motor<R>| back_off.is_some() && other.run_time(direction).is_none();
        let a_phase = plan(&self.a, direction, now, alone(&self.b));
        let b_phase = plan(&self.b, direction, now, alone(&self.a));
        let limits = self.limits;
        let [guard_a, guard_b] = &mut self.guards;
        let mut leaves = [
            (Leaf::A, &mut self.a, a_phase, guard_a),
            (Leaf::B, &mut self.b, b_phase, guard_b),
        ];
        let mut moved = false;

        let result = loop {
            if let Some(reason) = controls.blocked(direction) {
                warn!("Stopping: {reason}");
                controls.note_blocked(reason);
                break Outcome::Done(None);
            }

            let now = Instant::now();
            // The motor currents first, before any leaf starts at this
            // instant: an obstacle must stop the gate without energizing
            // another motor for a moment.
            if let Some(limits) = &limits {
                let mut obstacle = false;
                for (leaf, motor, phase, guard) in leaves.iter_mut() {
                    let leaf = *leaf;
                    let Phase::Running(..) = *phase else {
                        continue;
                    };
                    let (seq, ma) = controls.current(leaf);
                    if !(guard.is_new(seq) && guard.sample(limits, ma, now)) {
                        continue;
                    }
                    guard.stop();
                    let end_zone = if motor.is_calibrated(direction) {
                        limits.end_zone_percent
                    } else {
                        limits.uncalibrated_end_zone_percent
                    };
                    if motor.in_end_zone(direction, end_zone, limits.max_end_zone_percent, now) {
                        info!("Leaf {leaf:?} reached its end stop ({ma} mA)");
                        if let Some(ran) = motor.reached_end(direction) {
                            // The current trips `hold` after the first window
                            // over the threshold, which ends about one window
                            // after the stall began (the window it began in
                            // counts once it's a third or so stalled).
                            let lag = limits.hold + limits.rms_window;
                            let travel = ran.checked_sub(lag).unwrap_or(ran);
                            match motor.learn(direction, travel) {
                                Learned::First(t) | Learned::Updated(t) => {
                                    info!(
                                        "Leaf {leaf:?} {direction:?}: travel time {} ms",
                                        t.as_millis()
                                    )
                                }
                                Learned::Implausible => warn!(
                                    "Leaf {leaf:?} {direction:?}: ignoring a travel time of {} ms, \
                                     too far from the configured one",
                                    travel.as_millis()
                                ),
                            }
                        }
                        controls.set_energized(leaf, false);
                        *phase = Phase::Done;
                    } else {
                        warn!("Obstacle at leaf {leaf:?}: motor current {ma} mA");
                        // It stalled about as long ago as an end stop takes
                        // to show (see above), and hasn't moved since.
                        motor.stalled(limits.hold + limits.rms_window);
                        controls.set_energized(leaf, false);
                        *phase = Phase::Done;
                        obstacle = true;
                    }
                }
                if obstacle {
                    controls.obstacle.store(true, Ordering::Relaxed);
                    break Outcome::Obstacle;
                }
            }

            let mut next_deadline: Option<Instant> = None;
            for (leaf, motor, phase, guard) in leaves.iter_mut() {
                let leaf = *leaf;
                if let Phase::Waiting(start_at) = *phase
                    && now >= start_at
                {
                    *phase = match motor.run_time(direction) {
                        Some(run_time) => match motor.try_start(direction) {
                            // The relays aren't ready for it yet (a direction
                            // relay settling): wait for them.
                            Err(at) => Phase::Waiting(at),
                            Ok(()) => {
                                controls.set_energized(leaf, true);
                                guard.start(direction, now);
                                // Samples from before the start don't count.
                                guard.is_new(controls.current(leaf).0);
                                moved = true;
                                Phase::Running(
                                    now + back_off.map_or(run_time, |max| run_time.min(max)),
                                    false,
                                )
                            }
                        },
                        None => Phase::Done,
                    };
                }
                if let Phase::Running(stop_at, false) = *phase
                    && now >= stop_at
                    && back_off.is_none()
                    && let Some(limits) = &limits
                    && guard.monitored(limits, now)
                {
                    // Time's up, but the current is watched and showed no
                    // end stop yet: the leaf is slower than its travel time.
                    // As far again as its estimate may have drifted.
                    let search = motor.travel_time(direction) * limits.end_search_percent as u32
                        / 100
                        + motor.drift_time(direction);
                    info!(
                        "Leaf {leaf:?}: no end stop yet, looking {} ms longer",
                        search.as_millis()
                    );
                    *phase = Phase::Running(stop_at + search, true);
                }
                if let Phase::Running(stop_at, _) = *phase
                    && now >= stop_at
                {
                    motor.finish();
                    guard.stop();
                    controls.set_energized(leaf, false);
                    *phase = Phase::Done;
                }
                let deadline = match *phase {
                    Phase::Waiting(at) | Phase::Running(at, _) => at,
                    Phase::Done => continue,
                };
                next_deadline = Some(next_deadline.map_or(deadline, |next| next.min(deadline)));
            }

            let Some(next_deadline) = next_deadline else {
                break Outcome::Done(None);
            };

            match select4(
                Timer::at(next_deadline),
                controls.command.wait(),
                controls.recheck.wait(),
                controls.wind_lock_reset.wait(),
            )
            .await
            {
                Either4::Second(command) if command == command_for(direction) => {}
                Either4::Second(GateCommand::Stop | GateCommand::Impulse) => {
                    break Outcome::Done(None);
                }
                Either4::Second(command) => break Outcome::Done(Some(command)),
                Either4::First(()) | Either4::Third(()) => {}
                // Keeps moving; just announce the cleared lock right away.
                Either4::Fourth(()) => (self.notify)(),
            }
        };

        for (leaf, motor, _, guard) in leaves.iter_mut() {
            motor.stop();
            guard.stop();
            controls.set_energized(*leaf, false);
        }
        if moved && controls.barrier_bypass.swap(false, Ordering::Relaxed) {
            info!("Light barrier bypass used up");
        }
        result
    }
}

fn plan<R: MotorRelays>(
    motor: &Motor<R>,
    direction: Direction,
    now: Instant,
    skip_initial_delay: bool,
) -> Phase {
    if motor.run_time(direction).is_none() {
        return Phase::Done;
    }
    let delay = if skip_initial_delay {
        Duration::from_ticks(0)
    } else {
        motor.initial_delay(direction)
    };
    Phase::Waiting((now + delay).max(motor.ready_at()))
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod current_tests;

#[cfg(test)]
mod relay_tests;
