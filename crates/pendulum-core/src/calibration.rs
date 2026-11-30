//! Calibration and system identification, run through the normal control loop
//! (so it behaves identically on the real pendulum and on the digital twin).
//!
//! Full calibration:
//! 1. **Settle**   motor off, wait for the rod to hang still -> raw hanging angle.
//! 2. **CartSign** short +PWM pulse -> sign between encoder counts and +x.
//! 3. **Range**    drive gently into both end blocks -> travel in counts,
//!                 counts/m, centre. (Skipped if `find_range = false`: the
//!                 cart is assumed to be centred by hand.)
//! 4. **Centre**   PD move to the middle.
//! 5. **Breakaway** slow PWM ramp each way -> PWM the cart needs to move; a stiff cart gets
//!                 that much more in steps 6 and 7.
//! 6. **CartId**   PWM steps/pulses -> actuator gain, lag, delay, viscous and
//!                 Coulomb friction (equation-error least squares over a grid
//!                 of lag/delay values).
//! 7. **RodExcite** cart shaken at the rod's nominal resonance -> sign of the
//!                 angle sensor relative to cart motion.
//! 8. **RodFree**  cart held, rod swings freely -> natural frequency and
//!                 damping -> rod inertia and pivot friction.
//!
//! "Home" runs only steps 3-4 (plus 2 if the cart sign is unknown).

use crate::config::{Calibration, CalibrationConfig, RailConfig, SensorConfig};
use crate::control::CartPositioner;
use crate::model::{wrap_pi, PlantModel, G};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CalKind {
    Full,
    Home,
}

#[derive(Debug, Clone, Copy)]
pub struct CalInput {
    /// Board sample time [s].
    pub t: f64,
    pub raw_angle: u16,
    /// Accumulated encoder counts.
    pub counts: i64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CalAction {
    Run { pwm: f64, enable: bool },
    Finished,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default, PartialEq)]
pub struct CalReport {
    pub ok: bool,
    pub kind: Option<CalKind>,
    pub message: String,
    pub notes: Vec<String>,
    pub warnings: Vec<String>,
    pub calibration: Option<Calibration>,
    /// Fit quality of the cart model (R² of acceleration).
    pub cart_r2: Option<f64>,
    pub rod_period_s: Option<f64>,
    pub rod_amplitude_rad: Option<f64>,
}

#[derive(Debug, Clone, Copy)]
struct Sample {
    t: f64,
    raw: u16,
    counts: i64,
    /// PWM acting from this sample time on (command applied at the board at `t`).
    pwm: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Phase {
    Settle,
    CartSign,
    SeekNeg,
    SeekPos,
    Centre,
    Breakaway,
    CartId,
    RodExcite,
    RodFree,
    Done,
}

impl Phase {
    pub fn name(&self) -> &'static str {
        match self {
            Phase::Settle => "waiting for rod to hang still",
            Phase::CartSign => "checking motor direction",
            Phase::SeekNeg => "seeking - end stop",
            Phase::SeekPos => "seeking + end stop",
            Phase::Centre => "moving to centre",
            Phase::Breakaway => "measuring starting force",
            Phase::CartId => "identifying cart dynamics",
            Phase::RodExcite => "exciting rod",
            Phase::RodFree => "recording free swing",
            Phase::Done => "done",
        }
    }
}

/// Cart identification program: (pwm, seconds) pulses, each followed by a coast and a re-centre.
const CART_PROGRAM: &[(f64, f64)] = &[
    (300.0, 0.20),
    (-300.0, 0.20),
    (500.0, 0.14),
    (-500.0, 0.14),
    (160.0, 0.45),
    (-160.0, 0.45),
    (700.0, 0.10),
    (-700.0, 0.10),
    (240.0, 0.30),
    (-240.0, 0.30),
];

pub struct Calibrator {
    kind: CalKind,
    cfg: CalibrationConfig,
    rail: RailConfig,
    nominal: PlantModel,
    sensors: SensorConfig,
    cart_sign_known: bool,
    phase: Phase,
    phase_start: f64,
    log: Vec<Sample>,
    last_cmd: (f64, bool),
    // working values
    hang_raw: Option<f64>,
    c_start: i64,
    stall_ref: (f64, i64),
    c_min: Option<i64>,
    c_max: Option<i64>,
    zero: i64,
    vel: f64,
    prev: Option<(f64, f64)>,
    arrived_since: Option<f64>,
    /// Extra PWM built up while the cart is stuck short of the centre.
    stuck_boost: f64,
    stuck_t: f64,
    stuck_x: f64,
    /// Encoder reading where the current end-stop search started, and its recent movement.
    seek_from: i64,
    seek_moved: i64,
    /// Consecutive 0.25 s windows without movement.
    seek_still: u32,
    /// End of the direction test pulse.
    pulse_end: Option<f64>,
    /// Direction of that pulse (-1 after a + pulse that could not move the cart).
    pulse_dir: f64,
    /// PWM needed to start the cart (worst direction), and what that adds to the pulses.
    breakaway: f64,
    extra: f64,
    prog_idx: usize,
    prog_stage: u8,
    stage_start: f64,
    /// The motor is off; fit on the next step.
    fit_pending: bool,
    /// Log index where each identification pulse starts.
    pulse_starts: Vec<usize>,
    cart_id_range: (usize, usize),
    excite_range: (usize, usize),
    free_range: (usize, usize),
    pub report: CalReport,
}

impl Calibrator {
    pub fn new(
        kind: CalKind,
        cfg: CalibrationConfig,
        rail: RailConfig,
        nominal: PlantModel,
        sensors: SensorConfig,
        cart_sign_known: bool,
        current_zero: i64,
    ) -> Self {
        let mut s = Self {
            kind,
            cfg,
            rail,
            nominal,
            sensors,
            cart_sign_known,
            phase: Phase::Settle,
            phase_start: f64::NAN,
            log: Vec::with_capacity(20_000),
            last_cmd: (0.0, false),
            hang_raw: None,
            c_start: 0,
            stall_ref: (0.0, 0),
            c_min: None,
            c_max: None,
            zero: current_zero,
            vel: 0.0,
            prev: None,
            arrived_since: None,
            stuck_boost: 0.0,
            stuck_t: f64::NAN,
            stuck_x: f64::NAN,
            seek_from: 0,
            seek_moved: 0,
            seek_still: 0,
            pulse_end: None,
            pulse_dir: 1.0,
            breakaway: 0.0,
            extra: 0.0,
            prog_idx: 0,
            prog_stage: 0,
            stage_start: 0.0,
            fit_pending: false,
            pulse_starts: vec![],
            cart_id_range: (0, 0),
            excite_range: (0, 0),
            free_range: (0, 0),
            report: CalReport { kind: Some(kind), ..Default::default() },
        };
        if kind == CalKind::Home {
            s.phase = if cart_sign_known { Phase::SeekNeg } else { Phase::CartSign };
            if !s.cfg.find_range && cart_sign_known {
                s.phase = Phase::Done;
            }
        }
        s
    }

    pub fn phase_name(&self) -> &'static str {
        self.phase.name()
    }

    pub fn progress(&self) -> f64 {
        let order = [
            Phase::Settle,
            Phase::CartSign,
            Phase::SeekNeg,
            Phase::SeekPos,
            Phase::Centre,
            Phase::Breakaway,
            Phase::CartId,
            Phase::RodExcite,
            Phase::RodFree,
            Phase::Done,
        ];
        let i = order.iter().position(|p| *p == self.phase).unwrap_or(0);
        i as f64 / (order.len() - 1) as f64
    }

    fn x_of(&self, counts: i64) -> f64 {
        self.sensors.cart_sign * (counts - self.zero) as f64 / self.sensors.cart_counts_per_m
    }

    /// Cart position for display while calibrating: (x, x_dot, measured from the rail centre?).
    /// `None` until the motor direction is known. Never used for control.
    pub fn display_position(&self, counts: i64) -> Option<(f64, f64, bool)> {
        if !self.cart_sign_known {
            return None;
        }
        let k = self.sensors.cart_sign / self.sensors.cart_counts_per_m;
        let (x, located) = match (self.c_min, self.c_max) {
            (Some(a), None) => (-self.rail.travel_m / 2.0 + k * (counts - a) as f64, true),
            (Some(_), Some(_)) => (self.x_of(counts), true),
            _ => (self.x_of(counts), false),
        };
        Some((x, self.vel, located))
    }

    fn goto(&mut self, p: Phase, t: f64) {
        self.phase = p;
        self.phase_start = t;
        self.arrived_since = None;
        self.stuck_boost = 0.0;
    }

    /// PWM toward the centre. `CartPositioner` only compensates nominal friction, so a stiffer
    /// cart stalls a few mm short; build up extra PWM while it is stuck. The boost never takes the
    /// output above `home_pwm` (known to move the cart: it found the end stops) unless the
    /// positioner alone already asks for more.
    fn centre_pwm(&mut self, t: f64, x: f64) -> f64 {
        let base = CartPositioner::default().step(&self.nominal, x, self.vel, 0.0);
        let dt = (t - self.stuck_t).clamp(0.0, 0.02);
        self.stuck_t = t;
        // Judged from position: one flickering encoder count reads as ~0.01 m/s.
        if x.abs() > 0.003 && (x - self.stuck_x).abs() < 0.0015 {
            self.stuck_boost += if dt.is_nan() { 0.0 } else { 80.0 * dt };
        } else {
            self.stuck_boost = 0.0;
            self.stuck_x = x;
        }
        let lim = base.abs().max(self.cfg.home_pwm);
        (base - self.stuck_boost * x.signum()).clamp(-lim, lim)
    }

    /// Near the centre for `hold` seconds. Position only, so encoder flicker cannot block it.
    fn centred(&mut self, t: f64, x: f64, hold: f64) -> bool {
        if x.abs() >= 0.004 {
            self.arrived_since = None;
            return false;
        }
        t - *self.arrived_since.get_or_insert(t) > hold
    }

    fn fail(&mut self, msg: String) -> CalAction {
        self.report.ok = false;
        self.report.message = msg;
        self.phase = Phase::Done;
        CalAction::Finished
    }

    fn run(&mut self, pwm: f64, enable: bool) -> CalAction {
        self.last_cmd = (pwm, enable);
        CalAction::Run { pwm, enable }
    }

    pub fn step(&mut self, inp: CalInput) -> CalAction {
        if self.phase_start.is_nan() {
            self.phase_start = inp.t;
            // Home can start directly in CartSign, without the Settle phase setting this.
            self.c_start = inp.counts;
            self.seek_from = inp.counts;
        }
        // The command we issued last tick is what is acting from this sample on.
        self.log.push(Sample {
            t: inp.t,
            raw: inp.raw_angle,
            counts: inp.counts,
            pwm: self.last_cmd.0,
        });
        let x = self.x_of(inp.counts);
        if let Some((tp, xp)) = self.prev {
            if inp.t > tp {
                let v = (x - xp) / (inp.t - tp);
                self.vel += 0.3 * (v - self.vel);
            }
        }
        self.prev = Some((inp.t, x));
        let el = inp.t - self.phase_start;
        let model = self.nominal;
        let pos = CartPositioner::default();

        match self.phase {
            Phase::Settle => {
                // Need ≥ 2 rod periods of data; settled when circular std < 0.01 rad,
                // or after the timeout use the mean over whole periods.
                let period = TAU / model.omega0();
                let win = (2.0 * period / 0.004) as usize;
                if el > 2.0 * period {
                    let n = self.log.len();
                    let recent = &self.log[n.saturating_sub(win)..];
                    let (mean, std) = circ_stats(recent.iter().map(|s| s.raw), self.sensors.angle_counts_per_rev);
                    let timeout = el > self.cfg.settle_timeout_s;
                    if std < 0.01 || timeout {
                        let mean = if timeout {
                            let w5 = (5.0 * period / 0.004) as usize;
                            circ_stats(self.log[n.saturating_sub(w5)..].iter().map(|s| s.raw), self.sensors.angle_counts_per_rev).0
                        } else {
                            mean
                        };
                        if timeout {
                            self.report.warnings.push(format!(
                                "rod did not settle within {:.0} s (std {:.3} rad); used the mean over 5 periods",
                                self.cfg.settle_timeout_s, std
                            ));
                        }
                        self.hang_raw = Some(mean);
                        self.report.notes.push(format!("hanging angle reading: {mean:.1} counts (std {std:.4} rad)"));
                        self.c_start = inp.counts;
                        self.goto(Phase::CartSign, inp.t);
                    }
                }
                self.run(0.0, false)
            }
            Phase::CartSign => {
                let d = inp.counts - self.c_start;
                // A stiff cart gets a longer pulse, until it has clearly moved.
                let Some(end) = self.pulse_end else {
                    if el < 0.12 || (d.abs() < 60 && el < 0.4) {
                        return self.run(250.0 * self.pulse_dir, true);
                    }
                    self.pulse_end = Some(el);
                    return self.run(0.0, true);
                };
                if el < end + 0.38 {
                    return self.run(0.0, true);
                }
                if d.abs() < 30 {
                    if self.pulse_dir > 0.0 {
                        // Probably at the + end already: try the other way.
                        self.pulse_dir = -1.0;
                        self.pulse_end = None;
                        self.c_start = inp.counts;
                        self.goto(Phase::CartSign, inp.t);
                        return self.run(0.0, true);
                    }
                    return self.fail(format!(
                        "cart did not move on a +250 or a -250 PWM pulse (Δ = {d} counts). Check motor power, \
                         and that reply fields are not swapped (sensors.swap_fields)."
                    ));
                }
                self.sensors.cart_sign = d.signum() as f64 * self.pulse_dir;
                self.cart_sign_known = true;
                self.report.notes.push(format!("cart sign {:+} ({} counts on test pulse)", self.sensors.cart_sign, d));
                if self.cfg.find_range {
                    self.stall_ref = (inp.t, inp.counts);
                    self.seek_from = inp.counts;
                    self.goto(Phase::SeekNeg, inp.t);
                } else {
                    self.zero = self.c_start;
                    self.report.notes.push("range search disabled: start position taken as centre".into());
                    let next = if self.kind == CalKind::Home { Phase::Done } else { Phase::Breakaway };
                    self.goto(next, inp.t);
                    self.stage_start = inp.t;
                }
                self.run(0.0, true)
            }
            Phase::SeekNeg | Phase::SeekPos => {
                let dir = if self.phase == Phase::SeekNeg { -1.0 } else { 1.0 };
                // A slow cart gets time as long as it keeps moving (no movement = end stop, below),
                // but it cannot move further than the rail is long.
                let total = (inp.counts - self.seek_from).abs();
                let rail = SensorConfig::default().cart_counts_per_m * self.rail.travel_m;
                if total as f64 > 1.4 * rail {
                    return self.fail(format!(
                        "no end stop after {total} encoder counts (whole rail: about {rail:.0}). If the cart is already \
                         at the end, the belt or a pulley is slipping; otherwise check rail.travel_m and sensors.swap_fields"
                    ));
                }
                if el > 30.0 {
                    return self.fail(format!(
                        "end stop not found within 30 s ({total} counts moved, {} in the last 0.25 s, PWM {:+.0}). \
                         Check for drag on the cart, or a slipping belt",
                        self.seek_moved, self.last_cmd.0
                    ));
                }
                if inp.t - self.stall_ref.0 >= 0.25 {
                    let moved = (inp.counts - self.stall_ref.1).abs();
                    self.seek_moved = moved;
                    // A sticking cart can pause on the way: only 1 s without movement is an end stop.
                    self.seek_still = if el > 0.5 && moved < 4 { self.seek_still + 1 } else { 0 };
                    if self.seek_still >= 4 {
                        self.seek_still = 0;
                        if self.phase == Phase::SeekNeg {
                            self.c_min = Some(inp.counts);
                            self.goto(Phase::SeekPos, inp.t);
                            self.seek_from = inp.counts;
                            self.stall_ref = (inp.t, inp.counts);
                            return self.run(0.0, true);
                        }
                        self.c_max = Some(inp.counts);
                        let (a, b) = (self.c_min.unwrap(), inp.counts);
                        let span = (b - a).abs() as f64;
                        let cpm = span / self.rail.travel_m;
                        let nominal = SensorConfig::default().cart_counts_per_m;
                        // Counts per metre are set by the pulley, so a short span means the cart stuck before
                        // an end: the centre, scale and rail limits would all be wrong.
                        if (cpm / nominal - 1.0).abs() < 0.09 {
                            self.sensors.cart_counts_per_m = cpm;
                            self.report.notes.push(format!(
                                "travel {:.0} counts -> {:.1} counts/m (for {:.3} m travel)",
                                span, cpm, self.rail.travel_m
                            ));
                        } else {
                            return self.fail(format!(
                                "end-to-end travel measured {span:.0} encoder counts, {:.3} m ({cpm:.0} counts/m for rail.travel_m = {:.3} m), \
                                 expected about {:.0} counts. Either the cart did not reach both end stops, rail.travel_m is wrong, \
                                 or the reply fields are swapped (sensors.swap_fields).",
                                span / nominal,
                                self.rail.travel_m,
                                nominal * self.rail.travel_m
                            ));
                        }
                        // Against the published counts/m: the fitted value is derived from travel_m.
                        self.report.notes.push(format!("measured travel {:.3} m", span / nominal));
                        self.zero = (a + b) / 2;
                        self.goto(Phase::Centre, inp.t);
                        return self.run(0.0, true);
                    }
                    self.stall_ref = (inp.t, inp.counts);
                }
                let pwm = dir * self.cfg.home_pwm;
                self.run(pwm, true)
            }
            Phase::Centre => {
                if el > 6.0 {
                    return self.fail(format!(
                        "could not reach the centre (x = {:+.1} mm, v = {:+.3} m/s, last PWM {:+.0})",
                        x * 1e3, self.vel, self.last_cmd.0
                    ));
                }
                let pwm = self.centre_pwm(inp.t, x);
                // The centre comes from the end stops, so stopping a little off it is harmless.
                let near = el > 4.0 && x.abs() < 0.015;
                let centred = self.centred(inp.t, x, 0.4);
                if centred || near {
                    if !centred {
                        self.report.notes.push(format!("stopped {:+.1} mm from the centre", x * 1e3));
                    }
                    let done = self.kind == CalKind::Home || self.free_range.1 > 0;
                    let next = if done { Phase::Done } else { Phase::Breakaway };
                    self.prog_stage = 0;
                    self.goto(next, inp.t);
                    self.stage_start = inp.t;
                    if next == Phase::Done {
                        // The fit takes a while: switch the motor off first.
                        self.fit_pending = true;
                        return self.run(0.0, false);
                    }
                    return self.run(0.0, true);
                }
                self.run(pwm, true)
            }
            Phase::Breakaway => {
                // Stage 0/2: rest. Stage 1/3: ramp +/- until the cart has moved 1 mm.
                let st = inp.t - self.stage_start;
                let ramping = self.prog_stage % 2 == 1;
                if !ramping {
                    if st >= 0.4 {
                        self.prog_stage += 1;
                        self.stage_start = inp.t;
                        self.c_start = inp.counts;
                    }
                    return self.run(0.0, true);
                }
                let dir = if self.prog_stage == 1 { 1.0 } else { -1.0 };
                let pwm = 150.0 * st;
                if (inp.counts - self.c_start).abs() >= 8 {
                    self.breakaway = self.breakaway.max(self.last_cmd.0.abs());
                    self.prog_stage += 1;
                    self.stage_start = inp.t;
                    if self.prog_stage == 4 {
                        // The pulse program suits a cart that starts at up to 90 PWM.
                        self.extra = (self.breakaway - 90.0).clamp(0.0, 200.0);
                        self.report.notes.push(format!(
                            "cart starts moving at {:.0} PWM (pulses raised by {:.0})",
                            self.breakaway, self.extra
                        ));
                        self.prog_stage = 0;
                        self.goto(Phase::CartId, inp.t);
                    }
                    return self.run(0.0, true);
                }
                if pwm > 300.0 {
                    return self.fail(format!(
                        "cart did not start moving at {:+.0} PWM near the centre: check for drag, the belt and the 12 V supply",
                        dir * 300.0
                    ));
                }
                self.run(dir * pwm, true)
            }
            Phase::CartId => {
                if self.cart_id_range.0 == 0 {
                    self.cart_id_range.0 = self.log.len();
                }
                if x.abs() > self.rail.hard_limit_m {
                    return self.fail(format!("cart left the safe range during identification (x = {x:.3} m)"));
                }
                let (pwm, dur) = CART_PROGRAM[self.prog_idx];
                let pwm = pwm + self.extra * pwm.signum();
                let st = inp.t - self.stage_start;
                let out = match self.prog_stage {
                    // At rest with no force left, so that the fit knows where each pulse starts.
                    0 => {
                        if st >= 0.3 {
                            self.prog_stage = 3;
                            self.stage_start = inp.t;
                            // This command acts from the sample just logged.
                            self.pulse_starts.push(self.log.len());
                            pwm
                        } else {
                            0.0
                        }
                    }
                    3 => {
                        if st >= dur {
                            self.prog_stage = 1;
                            self.stage_start = inp.t;
                        }
                        pwm
                    }
                    1 => {
                        if st >= 0.35 {
                            self.prog_stage = 2;
                            self.stage_start = inp.t;
                        }
                        0.0
                    }
                    _ => {
                        let done = self.centred(inp.t, x, 0.1) || st > 3.0;
                        if done && st > 0.2 {
                            self.prog_idx += 1;
                            self.arrived_since = None;
                            self.prog_stage = 0;
                            self.stage_start = inp.t;
                            if self.prog_idx >= CART_PROGRAM.len() {
                                self.cart_id_range.1 = self.log.len();
                                self.goto(Phase::RodExcite, inp.t);
                                self.excite_range.0 = self.log.len();
                                return self.run(0.0, true);
                            }
                        }
                        self.centre_pwm(inp.t, x)
                    }
                };
                self.run(out, true)
            }
            Phase::RodExcite => {
                if x.abs() > self.rail.hard_limit_m {
                    return self.fail(format!("cart left the safe range while exciting the rod (x = {x:.3} m)"));
                }
                let w = model.omega0();
                let period = TAU / w;
                // Excite at the nominal resonance until the rod really swings: a fixed-phase
                // drive can first cancel a swing left over from the cart identification.
                // Swing amplitude over the last period and the one before it.
                let amp_window = |from: f64, to: f64| -> f64 {
                    let hang = self.hang_raw.unwrap_or(0.0);
                    let cpr = self.sensors.angle_counts_per_rev;
                    self.log
                        .iter()
                        .rev()
                        .take_while(|s| s.t >= inp.t - to)
                        .filter(|s| s.t < inp.t - from)
                        .map(|s| wrap_pi((s.raw as f64 - hang) * TAU / cpr).abs())
                        .fold(0.0, f64::max)
                };
                let amp = amp_window(0.0, period);
                let amp_prev = amp_window(period, 2.0 * period);
                // The swing must be growing, i.e. locked in phase with the drive.
                // Stop at a whole drive period (drive near zero) once the swing is big and growing.
                let whole = (el / period).fract() < 0.004 / period * 1.5;
                let enough = el >= 2.0 * period && amp > 0.3 && amp > 1.05 * amp_prev && whole;
                if enough || el >= 10.0 * period {
                    if amp < 0.05 {
                        return self.fail(format!(
                            "rod did not respond to excitation (amplitude {amp:.3} rad); check the angle sensor"
                        ));
                    }
                    self.excite_range.1 = self.log.len();
                    self.free_range.0 = self.log.len();
                    self.goto(Phase::RodFree, inp.t);
                    return self.run(0.0, true);
                }
                // Ramp the amplitude (up to 2x) so high-friction units still get the rod going.
                let a = (self.cfg.excite_pwm * (1.0 + 0.15 * el / period)).min(2.0 * self.cfg.excite_pwm);
                let drive = (w * el).sin();
                // A stiff cart needs its extra starting force here too, or it hardly moves.
                let pwm = a * drive + self.extra * (5.0 * drive).clamp(-1.0, 1.0) + 0.3 * pos.step(&model, x, self.vel, 0.0);
                self.run(pwm, true)
            }
            Phase::RodFree => {
                if el >= 6.0 {
                    self.free_range.1 = self.log.len();
                    // Finish with the cart back in the middle.
                    self.goto(Phase::Centre, inp.t);
                    return self.run(0.0, true);
                }
                // Hold the cart (enabled, zero PWM: back-EMF + friction hold it in place).
                self.run(0.0, true)
            }
            Phase::Done => {
                if self.fit_pending {
                    if el < 0.1 {
                        return self.run(0.0, false);
                    }
                    self.fit_pending = false;
                    return self.finish();
                }
                CalAction::Finished
            }
        }
    }

    fn finish(&mut self) -> CalAction {
        self.phase = Phase::Done;
        let mut model = self.nominal;
        if self.kind == CalKind::Full {
            if let Err(e) = self.fit_cart(&mut model) {
                // Never balance on published numbers: the controllers use what was measured on this unit.
                self.report.ok = false;
                self.report.message = format!("cart identification failed: {e}");
                return CalAction::Finished;
            }
            match self.fit_rod(&mut model) {
                Ok(()) => {}
                Err(e) => {
                    self.report.ok = false;
                    self.report.message = format!("rod identification failed: {e}");
                    return CalAction::Finished;
                }
            }
            if let Some(h) = self.hang_raw {
                self.sensors.angle_hang_raw = h;
            }
        }
        self.report.ok = true;
        self.report.message = match self.kind {
            CalKind::Full => "calibration complete".into(),
            CalKind::Home => "homed".into(),
        };
        let travel = match (self.c_min, self.c_max) {
            (Some(a), Some(b)) => Some((b - a).abs() as f64 / self.sensors.cart_counts_per_m),
            _ => None,
        };
        self.report.calibration =
            Some(Calibration { sensors: self.sensors, model, cart_zero_counts: self.zero, travel_measured_m: travel });
        CalAction::Finished
    }

    /// Cart model from the pulse responses: simulate the cart (lag, viscous and Coulomb friction,
    /// the measured starting force) and fit its position. No differentiation, so encoder
    /// resolution and flicker hardly matter.
    fn fit_cart(&mut self, model: &mut PlantModel) -> Result<(), String> {
        struct Pulse {
            /// (dt to next sample, commanded PWM, measured x - x0, effective mass, rod force)
            s: Vec<(f64, f64, f64, f64, f64)>,
            v0: f64,
        }
        let nom = self.nominal;
        // Hanging rod at φ (as measured; sign unknown yet), any amplitude:
        // (M - ml²cos²φ/J)·a = F - friction - ml·sinφ·(φ̇² + ω0²·cosφ)
        let ml = nom.m_pend * nom.l_com;
        let (m_tot, m_rod, w02) = (nom.m_cart + nom.m_pend, ml * ml / nom.j_pivot(), nom.omega0().powi(2));
        let hang = self.hang_raw.unwrap_or(0.0);
        let cpr = self.sensors.angle_counts_per_rev;
        let late = (nom.angle_delay / 0.004).round() as usize;
        let k_x = self.sensors.cart_sign / self.sensors.cart_counts_per_m;
        let mut pulses = vec![];
        for (n, &i0) in self.pulse_starts.iter().enumerate() {
            let dur = CART_PROGRAM[n].1 + 0.35;
            let i1 = (i0..self.log.len()).find(|&i| self.log[i].t - self.log[i0].t > dur).unwrap_or(self.log.len());
            if i1 < i0 + 30 || i0 < 5 {
                continue;
            }
            let l = &self.log;
            let v0 = k_x * (l[i0].counts - l[i0 - 5].counts) as f64 / (l[i0].t - l[i0 - 5].t);
            let s = (i0..i1 - 1)
                .map(|i| {
                    let phi = |n: usize| wrap_pi((l[n.min(l.len() - 1)].raw as f64 - hang) * TAU / cpr);
                    let n = i + late;
                    let (n0, n1) = (n.saturating_sub(4), (n + 4).min(l.len() - 1));
                    let w = wrap_pi(phi(n1) - phi(n0)) / (l[n1].t - l[n0].t).max(1e-3);
                    let (sn, c) = phi(n).sin_cos();
                    (
                        l[i + 1].t - l[i].t,
                        l[i].pwm,
                        k_x * (l[i].counts - l[i0].counts) as f64,
                        m_tot - m_rod * c * c,
                        -ml * sn * (w * w + w02 * c),
                    )
                })
                .collect();
            pulses.push(Pulse { s, v0: if v0.abs() < 0.03 { 0.0 } else { v0 } });
        }
        if pulses.len() < 6 {
            return Err("not enough pulses".into());
        }
        let brk = self.breakaway;
        // Well-determined quantities first, so that the search is not one long valley:
        // p = ln(speed per PWM / nominal), PWM lost to friction +/- [100], ln(drag/nominal), ln(lag/nominal)
        let unpack = |p: &[f64; 5]| {
            let b = nom.b_cart * p[3].exp();
            let g = nom.force_per_pwm / nom.b_cart * p[0].exp() * b;
            (g, b, g * 100.0 * p[1].abs(), g * 100.0 * p[2].abs(), nom.act_tau * p[4].exp())
        };
        let run = |p: &[f64; 5], rod: f64, mut f: Option<&mut dyn FnMut(f64, f64)>| -> f64 {
            let (g, b, fp, fn_, tau) = unpack(p);
            let fs = (g * brk).max(fp.max(fn_));
            let mut sse = 0.0;
            let mut n = 0.0;
            for pu in &pulses {
                let (mut x, mut v, mut fo) = (0.0f64, pu.v0, 0.0f64);
                for &(dt, pwm, xm, m_eff, f_rod) in &pu.s {
                    sse += (x - xm).powi(2);
                    n += 1.0;
                    if let Some(cb) = f.as_mut() {
                        cb(x, xm);
                    }
                    let k = (dt / 0.001).ceil().max(1.0);
                    let h = dt / k;
                    let lag = 1.0 - (-h / tau).exp();
                    for _ in 0..k as usize {
                        fo += (g * pwm - fo) * lag;
                        let fa = fo + rod * f_rod;
                        if v == 0.0 && fa.abs() <= fs {
                            continue;
                        }
                        let dir = if v != 0.0 { v.signum() } else { fa.signum() };
                        let fc = if dir > 0.0 { fp } else { fn_ };
                        // Implicit in the viscous term.
                        let vn = (v + h * (fa - fc * dir) / m_eff) / (1.0 + h * b / m_eff);
                        v = if v != 0.0 && vn * v < 0.0 { 0.0 } else { vn };
                        x += h * v;
                    }
                }
            }
            // Weak pull to the nominal lag and drag, which position data separate poorly.
            let prior = 0.02 * (p[3].powi(2) + p[4].powi(2));
            (sse / n).sqrt() * 1e3 + prior
        };
        let mut best: Option<([f64; 5], f64, f64)> = None;
        for (lost, b, t) in [(0.4, 0.0, 0.0), (1.3, 0.0, 0.0), (0.4, 0.0, -1.5), (1.3, 0.0, -1.5), (0.8, 0.6, -0.7), (0.8, -0.6, -0.7)] {
            for rod in [1.0, -1.0] {
                let p = nelder_mead(|q| run(q, rod, None), [0.0, lost, lost, b, t], [0.2, 0.3, 0.3, 0.4, 0.5], 200);
                let c = run(&p, rod, None);
                if best.as_ref().map_or(true, |b| c < b.1) {
                    best = Some((p, c, rod));
                }
            }
        }
        // Restart from the best point until it stops improving.
        if let Some((p, c, rod)) = best.as_mut() {
            let rod = *rod;
            for k in 0..8 {
                let s = if k % 2 == 0 { 1.0 } else { -0.5 };
                let q = nelder_mead(|q| run(q, rod, None), *p, [0.1 * s, 0.1 * s, 0.1 * s, 0.3 * s, 0.3 * s], 200);
                let cq = run(&q, rod, None);
                let done = cq > *c - 1e-4 && k > 1;
                if cq < *c {
                    (*p, *c) = (q, cq);
                }
                if done {
                    break;
                }
            }
        }
        let (p, _, rod) = best.ok_or("no fit")?;
        let (g, b, fp, fn_, tau) = unpack(&p);
        let (mut e2, mut t2, mut worst) = (0.0, 0.0, 0.0f64);
        run(&p, rod, Some(&mut |x, xm| {
            e2 += (x - xm).powi(2);
            t2 += xm * xm;
            worst = worst.max((x - xm).abs());
        }));
        let r2 = 1.0 - e2 / t2;
        if r2 < 0.95 {
            return Err(format!("poor fit (force/pwm {g:.4}, viscous {b:.1}, R² {r2:.2})"));
        }
        if !(0.2..3.0).contains(&(g / nom.force_per_pwm)) || !(4.0..150.0).contains(&b) {
            return Err(format!("implausible fit (force/pwm {g:.4}, viscous {b:.1}, R² {r2:.2})"));
        }
        model.force_per_pwm = g;
        model.b_cart = b;
        model.fc_pos = fp;
        model.fc_neg = fn_;
        model.f_static = (g * brk).max(fp.max(fn_));
        model.act_tau = tau;
        self.report.cart_r2 = Some(r2);
        self.report.notes.push(format!(
            "cart: {g:.4} N/PWM, viscous {b:.1} N·s/m, Coulomb +{fp:.2}/-{fn_:.2} N, lag {:.1} ms, worst error {:.1} mm (R² {r2:.3})",
            tau * 1e3, worst * 1e3
        ));
        Ok(())
    }

    fn fit_rod(&mut self, model: &mut PlantModel) -> Result<(), String> {
        let hang = self.hang_raw.ok_or("no hanging reference")?;
        let cpr = self.sensors.angle_counts_per_rev;
        let phi_of = |raw: u16| wrap_pi((raw as f64 - hang) * TAU / cpr);

        // --- Free swing: frequency and damping (sign-independent).
        let (f0, f1) = self.free_range;
        let free = &self.log[f0.min(f1)..f1];
        if free.len() < 500 {
            return Err("free-swing record too short".into());
        }
        let skip = 75; // let the cart settle
        let t: Vec<f64> = free[skip..].iter().map(|s| s.t).collect();
        let mut ph: Vec<f64> = free[skip..].iter().map(|s| phi_of(s.raw)).collect();
        let mean = ph.iter().sum::<f64>() / ph.len() as f64;
        ph.iter_mut().for_each(|p| *p -= mean);
        let sm = moving_avg(&ph, 5);
        let mut crossings = vec![];
        for k in 1..sm.len() {
            if (sm[k - 1] < 0.0) != (sm[k] < 0.0) {
                let a = sm[k - 1] / (sm[k - 1] - sm[k]);
                crossings.push(t[k - 1] + a * (t[k] - t[k - 1]));
            }
        }
        if crossings.len() < 6 {
            return Err(format!(
                "rod barely swung ({} zero crossings); is the angle sensor connected? (raw range {}..{})",
                crossings.len(),
                free.iter().map(|s| s.raw).min().unwrap_or(0),
                free.iter().map(|s| s.raw).max().unwrap_or(0)
            ));
        }
        // Half-period = slope of crossing time vs index.
        let n = crossings.len() as f64;
        let mi = (n - 1.0) / 2.0;
        let mt = crossings.iter().sum::<f64>() / n;
        let mut num = 0.0;
        let mut den = 0.0;
        for (i, c) in crossings.iter().enumerate() {
            num += (i as f64 - mi) * (c - mt);
            den += (i as f64 - mi).powi(2);
        }
        let period = 2.0 * num / den;
        // Peak amplitudes per half-cycle.
        let mut peaks = vec![];
        let mut j = 0;
        for w in crossings.windows(2) {
            let mut best = 0.0f64;
            let mut bt = 0.0;
            while j < t.len() && t[j] < w[1] {
                if t[j] > w[0] && sm[j].abs() > best {
                    best = sm[j].abs();
                    bt = t[j];
                }
                j += 1;
            }
            if best > 0.0 {
                peaks.push((bt, best));
            }
        }
        let amp = peaks.iter().map(|p| p.1).sum::<f64>() / peaks.len().max(1) as f64;
        // log-amplitude slope -> decay rate σ
        let sigma = {
            let n = peaks.len() as f64;
            let mx = peaks.iter().map(|p| p.0).sum::<f64>() / n;
            let my = peaks.iter().map(|p| p.1.ln()).sum::<f64>() / n;
            let (mut a, mut b) = (0.0, 0.0);
            for p in &peaks {
                a += (p.0 - mx) * (p.1.ln() - my);
                b += (p.0 - mx).powi(2);
            }
            (-a / b).max(0.0)
        };
        if amp < 0.04 {
            return Err(format!("free swing too small to measure ({amp:.3} rad)"));
        }
        let wd = TAU / period;
        // Large-amplitude correction: T(A) ≈ T0(1 + A²/16).
        let w0 = (wd * wd + sigma * sigma).sqrt() * (1.0 + amp * amp / 16.0);
        let w_nom = self.nominal.omega0();
        if (w0 / w_nom - 1.0).abs() > 0.35 {
            return Err(format!(
                "measured rod frequency {w0:.2} rad/s is implausible (nominal {w_nom:.2}); check the rod and angle sensor"
            ));
        }
        let jp = model.m_pend * G * model.l_com / (w0 * w0);
        let jcom = jp - model.m_pend * model.l_com * model.l_com;
        if jcom <= 0.0 {
            return Err(format!(
                "measured ω0 {w0:.3} rad/s implies J_pivot {jp:.5} < m·l²: model.m_pend / l_com do not match this rod"
            ));
        }
        model.j_com = jcom;
        model.b_pivot = 2.0 * sigma * model.j_pivot();
        // Coulomb pivot friction is lumped into the viscous term by this fit.
        model.tc_pivot = 0.0;
        self.report.rod_period_s = Some(TAU / w0);
        self.report.rod_amplitude_rad = Some(amp);
        self.report.notes.push(format!(
            "rod: small-angle period {:.4} s (ω0 {:.3} rad/s), decay {:.4} 1/s at {:.2} rad amplitude -> J_com {:.5} kg·m², pivot damping {:.5}",
            TAU / w0,
            w0,
            sigma,
            amp,
            model.j_com,
            model.b_pivot
        ));

        // --- Angle sign: how the rod answers the measured cart acceleration, over the pulses and the
        // excitation. Short windows from measured initial states, full pendulum equation, so large or
        // left-over swings do not matter: φ'' = -w0²·sinφ - 2σ·φ' ± κ·ẍ·cosφ.
        let e0 = if self.cart_id_range.0 > 0 { self.cart_id_range.0 } else { self.excite_range.0 };
        let seg = &self.log[e0..(self.free_range.0 + 200).min(self.log.len())];
        let ts: Vec<f64> = seg.iter().map(|s| s.t).collect();
        let xs: Vec<f64> = seg.iter().map(|s| self.x_of(s.counts)).collect();
        let (_, acc) = sg_derivs(&ts, &xs, 7);
        let mut meas: Vec<f64> = seg.iter().map(|s| phi_of(s.raw)).collect();
        let late = (self.nominal.angle_delay / 0.004).round() as usize;
        meas.drain(..late.min(meas.len()));
        let (w_meas, _) = sg_derivs(&ts[..meas.len()], &meas, 7);
        let kappa = w0 * w0 / G;
        const WIN: usize = 100;
        let (mut num, mut den) = (0.0, 0.0);
        let mut k0 = 10;
        while k0 + WIN + 10 < meas.len() {
            let sim = |u: f64| {
                let (mut p, mut pd) = (meas[k0], w_meas[k0]);
                let mut out = [0.0; WIN];
                for (n, o) in out.iter_mut().enumerate() {
                    *o = p;
                    let k = k0 + n;
                    let hh = (ts[k + 1] - ts[k]) / 4.0;
                    for _ in 0..4 {
                        pd += hh * (-w0 * w0 * p.sin() - 2.0 * sigma * pd + u * kappa * acc[k] * p.cos());
                        p += hh * pd;
                    }
                }
                out
            };
            let (free, pushed) = (sim(0.0), sim(1.0));
            let pulled = sim(-1.0);
            for n in 0..WIN {
                let d = 0.5 * (pushed[n] - pulled[n]);
                num += (meas[k0 + n] - free[n]) * d;
                den += d * d;
            }
            k0 += WIN / 2;
        }
        let gain = if den > 0.0 { num / den } else { 0.0 };
        self.report.notes.push(format!("angle sign {:+} (forced-response gain {gain:.2}, ideal ±1)", gain.signum()));
        // A wrong sign makes every controller push the wrong way, into the end blocks.
        if !(0.5..2.0).contains(&gain.abs()) {
            return Err(format!(
                "the direction of the angle sensor is not clear (forced-response gain {gain:.2}, must be 0.5 to 2); \
                 check the sensor and that the cart moves during identification"
            ));
        }
        self.sensors.angle_sign = gain.signum();
        Ok(())
    }
}

/// Circular mean (in counts) and std (rad) of raw angle readings.
fn circ_stats(raw: impl Iterator<Item = u16>, cpr: f64) -> (f64, f64) {
    let (mut c, mut s, mut n) = (0.0, 0.0, 0.0);
    for r in raw {
        let a = r as f64 * TAU / cpr;
        c += a.cos();
        s += a.sin();
        n += 1.0;
    }
    if n == 0.0 {
        return (0.0, f64::INFINITY);
    }
    let rlen = ((c / n).powi(2) + (s / n).powi(2)).sqrt().min(1.0);
    let mean = s.atan2(c).rem_euclid(TAU) * cpr / TAU;
    let std = (-2.0 * rlen.max(1e-12).ln()).sqrt();
    (mean, std)
}

fn moving_avg(v: &[f64], w: usize) -> Vec<f64> {
    let h = w / 2;
    (0..v.len())
        .map(|i| {
            let a = i.saturating_sub(h);
            let b = (i + h + 1).min(v.len());
            v[a..b].iter().sum::<f64>() / (b - a) as f64
        })
        .collect()
}

/// Local quadratic least-squares fit (Savitzky-Golay style, non-uniform-time
/// safe): first and second derivative at each sample, window 2h+1.
fn sg_derivs(t: &[f64], x: &[f64], h: usize) -> (Vec<f64>, Vec<f64>) {
    let n = t.len();
    let mut v = vec![0.0; n];
    let mut a = vec![0.0; n];
    for i in 0..n {
        let lo = i.saturating_sub(h);
        let hi = (i + h + 1).min(n);
        let mut ata = [[0.0; 3]; 3];
        let mut atb = [0.0; 3];
        for k in lo..hi {
            let d = t[k] - t[i];
            let row = [1.0, d, d * d];
            for p in 0..3 {
                for q in 0..3 {
                    ata[p][q] += row[p] * row[q];
                }
                atb[p] += row[p] * x[k];
            }
        }
        if let Some(c) = solve3(ata, atb) {
            v[i] = c[1];
            a[i] = 2.0 * c[2];
        }
    }
    (v, a)
}

fn solve3(a: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let m = nalgebra::Matrix3::from_fn(|i, j| a[i][j]);
    let r = m.lu().solve(&nalgebra::Vector3::from(b))?;
    Some([r[0], r[1], r[2]])
}

/// Minimise `f` from `x0` (Nelder-Mead).
fn nelder_mead<const N: usize>(f: impl Fn(&[f64; N]) -> f64, x0: [f64; N], step: [f64; N], iters: usize) -> [f64; N] {
    let mut s: Vec<([f64; N], f64)> = vec![(x0, f(&x0))];
    for i in 0..N {
        let mut p = x0;
        p[i] += step[i];
        s.push((p, f(&p)));
    }
    for _ in 0..iters {
        s.sort_by(|a, b| a.1.total_cmp(&b.1));
        if s[N].1 - s[0].1 < 1e-7 {
            break;
        }
        let mut c = [0.0; N];
        for (p, _) in &s[..N] {
            for j in 0..N {
                c[j] += p[j] / N as f64;
            }
        }
        let at = |k: f64| {
            let mut q = [0.0; N];
            for j in 0..N {
                q[j] = c[j] + k * (s[N].0[j] - c[j]);
            }
            (q, f(&q))
        };
        let r = at(-1.0);
        if r.1 < s[0].1 {
            let e = at(-2.0);
            s[N] = if e.1 < r.1 { e } else { r };
        } else if r.1 < s[N - 1].1 {
            s[N] = r;
        } else {
            let k = if r.1 < s[N].1 { at(-0.5) } else { at(0.5) };
            if k.1 < s[N].1.min(r.1) {
                s[N] = k;
            } else {
                let b = s[0].0;
                for q in s.iter_mut().skip(1) {
                    for j in 0..N {
                        q.0[j] = b[j] + 0.5 * (q.0[j] - b[j]);
                    }
                    q.1 = f(&q.0);
                }
            }
        }
    }
    s.sort_by(|a, b| a.1.total_cmp(&b.1));
    s[0].0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn circular_mean_across_wrap() {
        let v = [4090u16, 4094, 2, 6];
        let (m, s) = circ_stats(v.into_iter(), 4096.0);
        assert!((m - 4096.0).abs() < 1.0 || m < 1.0, "mean {m}");
        assert!(s < 0.01);
    }

    #[test]
    fn sg_derivative_of_parabola() {
        let t: Vec<f64> = (0..50).map(|k| k as f64 * 0.004).collect();
        let x: Vec<f64> = t.iter().map(|t| 0.5 * 3.0 * t * t + 0.2 * t).collect();
        let (v, a) = sg_derivs(&t, &x, 5);
        assert!((a[25] - 3.0).abs() < 1e-6);
        assert!((v[25] - (3.0 * t[25] + 0.2)).abs() < 1e-6);
    }
}
