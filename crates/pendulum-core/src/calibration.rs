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
//! 5. **CartId**   PWM steps/pulses -> actuator gain, lag, delay, viscous and
//!                 Coulomb friction (equation-error least squares over a grid
//!                 of lag/delay values).
//! 6. **RodExcite** cart shaken at the rod's nominal resonance -> sign of the
//!                 angle sensor relative to cart motion.
//! 7. **RodFree**  cart held, rod swings freely -> natural frequency and
//!                 damping -> rod inertia and pivot friction.
//!
//! "Home" runs only steps 3-4 (plus 2 if the cart sign is unknown).

use crate::config::{Calibration, CalibrationConfig, RailConfig, SensorConfig};
use crate::control::CartPositioner;
use crate::model::{wrap_pi, PlantModel, G};
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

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
    enabled: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Phase {
    Settle,
    CartSign,
    SeekNeg,
    SeekPos,
    Centre,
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
    prog_idx: usize,
    prog_stage: u8,
    stage_start: f64,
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
            prog_idx: 0,
            prog_stage: 0,
            stage_start: 0.0,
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
            enabled: self.last_cmd.1,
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
                        return self.run(250.0, true);
                    }
                    self.pulse_end = Some(el);
                    return self.run(0.0, true);
                };
                if el < end + 0.38 {
                    return self.run(0.0, true);
                }
                if d.abs() < 30 {
                    return self.fail(format!(
                        "cart did not move on a +250 PWM pulse (Δ = {d} counts). Check motor power, \
                         and that reply fields are not swapped (sensors.swap_fields)."
                    ));
                }
                self.sensors.cart_sign = d.signum() as f64;
                self.cart_sign_known = true;
                self.report.notes.push(format!("cart sign {:+} ({} counts on test pulse)", self.sensors.cart_sign, d));
                if self.cfg.find_range {
                    self.stall_ref = (inp.t, inp.counts);
                    self.seek_from = inp.counts;
                    self.goto(Phase::SeekNeg, inp.t);
                } else {
                    self.zero = self.c_start;
                    self.report.notes.push("range search disabled: start position taken as centre".into());
                    let next = if self.kind == CalKind::Home { Phase::Done } else { Phase::CartId };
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
                                "end-to-end travel measured {span:.0} encoder counts ({cpm:.0} counts/m for rail.travel_m = {:.3} m), \
                                 expected about {:.0} counts. Either the cart did not reach both end stops, rail.travel_m is wrong, \
                                 or the reply fields are swapped (sensors.swap_fields).",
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
                    let next = if done { Phase::Done } else { Phase::CartId };
                    self.goto(next, inp.t);
                    self.stage_start = inp.t;
                    if next == Phase::Done {
                        return self.finish();
                    }
                    return self.run(0.0, true);
                }
                self.run(pwm, true)
            }
            Phase::CartId => {
                if self.cart_id_range.0 == 0 {
                    self.cart_id_range.0 = self.log.len();
                }
                if x.abs() > self.rail.hard_limit_m {
                    return self.fail(format!("cart left the safe range during identification (x = {x:.3} m)"));
                }
                let (pwm, dur) = CART_PROGRAM[self.prog_idx];
                let st = inp.t - self.stage_start;
                let out = match self.prog_stage {
                    0 => {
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
                let pwm = a * (w * el).sin() + 0.3 * pos.step(&model, x, self.vel, 0.0);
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
            Phase::Done => CalAction::Finished,
        }
    }

    fn finish(&mut self) -> CalAction {
        self.phase = Phase::Done;
        let mut model = self.nominal;
        if self.kind == CalKind::Full {
            if let Err(e) = self.fit_cart(&mut model) {
                self.report.warnings.push(format!("cart fit failed, kept nominal cart model: {e}"));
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

    /// Cart: a = α·u_f − β·v − γ⁺·[v>0] + γ⁻·[v<0], u_f = lag(delay(pwm)).
    fn fit_cart(&mut self, model: &mut PlantModel) -> Result<(), String> {
        let (i0, i1) = self.cart_id_range;
        if i1 <= i0 + 200 {
            return Err("not enough data".into());
        }
        let seg = &self.log[i0..i1];
        let t: Vec<f64> = seg.iter().map(|s| s.t).collect();
        let x: Vec<f64> = seg.iter().map(|s| self.x_of(s.counts)).collect();
        let (v, a) = sg_derivs(&t, &x, 7);
        let mut best: Option<(f64, f64, f64, [f64; 4], f64)> = None;
        let mut tau = 0.005;
        while tau <= 0.090 {
            for &delay in &[0.0, 0.001, 0.002, 0.004, 0.006, 0.008, 0.010] {
                let uf = lagged_input(seg, tau, delay);
                // Normal equations over moving samples.
                let mut ata = [[0.0; 4]; 4];
                let mut atb = [0.0; 4];
                let mut n = 0;
                for k in 4..seg.len() - 4 {
                    if v[k].abs() < 0.02 || !seg[k].enabled {
                        continue;
                    }
                    let row = [uf[k], -v[k], if v[k] > 0.0 { -1.0 } else { 0.0 }, if v[k] < 0.0 { 1.0 } else { 0.0 }];
                    for i in 0..4 {
                        for j in 0..4 {
                            ata[i][j] += row[i] * row[j];
                        }
                        atb[i] += row[i] * a[k];
                    }
                    n += 1;
                }
                if n < 100 {
                    continue;
                }
                let Some(p) = solve4(ata, atb) else { continue };
                let mut sse = 0.0;
                let mut sst = 0.0;
                let mut mean = 0.0;
                let mut cnt = 0.0;
                for k in 4..seg.len() - 4 {
                    if v[k].abs() >= 0.02 && seg[k].enabled {
                        mean += a[k];
                        cnt += 1.0;
                    }
                }
                mean /= cnt;
                for k in 4..seg.len() - 4 {
                    if v[k].abs() < 0.02 || !seg[k].enabled {
                        continue;
                    }
                    let pred = p[0] * uf[k] - p[1] * v[k] - if v[k] > 0.0 { p[2] } else { 0.0 } + if v[k] < 0.0 { p[3] } else { 0.0 };
                    sse += (a[k] - pred).powi(2);
                    sst += (a[k] - mean).powi(2);
                }
                let r2 = 1.0 - sse / sst;
                if best.map_or(true, |b| sse < b.0) {
                    best = Some((sse, tau, delay, p, r2));
                }
            }
            tau += 0.0025;
        }
        let (_, mut tau, delay, mut p, r2) = best.ok_or("no valid fit")?;
        // The two cart poles (1/τ_actuator and B/M) are interchangeable in the
        // PWM→velocity response, so the data cannot say which is which. Keep
        // the DC gain and friction/viscous ratio, and pick the assignment that
        // is closer to the nominal model.
        let m_eff = self.nominal.m_cart + self.nominal.m_pend;
        {
            let beta_nom = self.nominal.b_cart / m_eff;
            let tau_nom = self.nominal.act_tau;
            let cost = |tau: f64, beta: f64| (tau / tau_nom).ln().abs() + (beta / beta_nom).ln().abs();
            let (beta_s, tau_s) = (1.0 / tau, 1.0 / p[1]);
            if p[1] > 0.0 && cost(tau_s, beta_s) < cost(tau, p[1]) {
                let scale = beta_s / p[1];
                p = [p[0] * scale, beta_s, p[2] * scale, p[3] * scale];
                tau = tau_s;
                self.report.notes.push(
                    "cart poles swapped to match the nominal model (actuator lag vs. M/B are not separable from cart data)".into(),
                );
            }
        }
        let fpp = p[0] * m_eff;
        if !(0.3..3.0).contains(&(fpp / self.nominal.force_per_pwm)) || p[1] <= 0.0 {
            return Err(format!("implausible fit (force/pwm {fpp:.4}, β {:.2})", p[1]));
        }
        model.force_per_pwm = fpp;
        model.b_cart = p[1] * m_eff;
        model.fc_pos = (p[2] * m_eff).max(0.0);
        model.fc_neg = (p[3] * m_eff).max(0.0);
        model.act_tau = tau;
        model.act_delay = delay;
        self.report.cart_r2 = Some(r2);
        self.report.notes.push(format!(
            "cart: {:.4} N/PWM, viscous {:.1} N·s/m, Coulomb +{:.2}/-{:.2} N, lag {:.1} ms, delay {:.1} ms (R² {:.3})",
            fpp,
            model.b_cart,
            model.fc_pos,
            model.fc_neg,
            tau * 1e3,
            delay * 1e3,
            r2
        ));
        if r2 < 0.8 {
            self.report.warnings.push(format!("cart model fit is poor (R² {r2:.2})"));
        }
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
            self.report.warnings.push(format!(
                "measured ω0 {w0:.3} rad/s implies J_pivot {jp:.5} < m·l²; check model.m_pend / l_com. Kept nominal J_com."
            ));
        } else {
            model.j_com = jcom;
        }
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

        // --- Angle sign from the forced response during excitation.
        let (e0, e1) = (self.excite_range.0, self.free_range.0 + 200);
        let seg = &self.log[e0..e1.min(self.log.len())];
        let ts: Vec<f64> = seg.iter().map(|s| s.t).collect();
        let xs: Vec<f64> = seg.iter().map(|s| self.x_of(s.counts)).collect();
        let (_, acc) = sg_derivs(&ts, &xs, 7);
        let kappa = w0 * w0 / G;
        // Forced response φ_f'' = -w0² φ_f - 2σ φ_f' + κ ẍ from rest.
        let mut pf = vec![0.0; seg.len()];
        let (mut p, mut pd) = (0.0, 0.0);
        for k in 1..seg.len() {
            let h = ts[k] - ts[k - 1];
            let sub = 4;
            for _ in 0..sub {
                let hh = h / sub as f64;
                let pdd = -w0 * w0 * p - 2.0 * sigma * pd + kappa * acc[k];
                pd += hh * pdd;
                p += hh * pd;
            }
            pf[k] = p;
        }
        // Regress measured φ on [φ_f, e^{-σt}cos, e^{-σt}sin, 1].
        let meas: Vec<f64> = seg.iter().map(|s| phi_of(s.raw)).collect();
        let mut ata = [[0.0; 4]; 4];
        let mut atb = [0.0; 4];
        for k in 0..seg.len() {
            let tt = ts[k] - ts[0];
            let e = (-sigma * tt).exp();
            let row = [pf[k], e * (w0 * tt).cos(), e * (w0 * tt).sin(), 1.0];
            for i in 0..4 {
                for j in 0..4 {
                    ata[i][j] += row[i] * row[j];
                }
                atb[i] += row[i] * meas[k];
            }
        }
        let coef = solve4(ata, atb).ok_or("singular sign regression")?;
        let gain = coef[0];
        if gain.abs() < 0.3 {
            self.report.warnings.push(format!(
                "angle-sign regression is weak (gain {gain:.2}); verify the sign by tilting the rod by hand"
            ));
        }
        self.sensors.angle_sign = if gain >= 0.0 { 1.0 } else { -1.0 };
        self.report.notes.push(format!(
            "angle sign {:+} (forced-response gain {:.2}, ideal ±1)",
            self.sensors.angle_sign, gain
        ));
        let _ = PI;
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

/// First-order lag + delay applied to the logged PWM (piecewise constant).
fn lagged_input(seg: &[Sample], tau: f64, delay: f64) -> Vec<f64> {
    let mut out = vec![0.0; seg.len()];
    let mut y = 0.0;
    let input_at = |t: f64| -> f64 {
        // last command whose apply time + delay <= t
        let mut u = 0.0;
        let idx = seg.partition_point(|s| s.t + delay <= t);
        if idx > 0 {
            let s = seg[idx - 1];
            u = if s.enabled { s.pwm } else { 0.0 };
        }
        u
    };
    for k in 1..seg.len() {
        let t0 = seg[k - 1].t;
        let h = (seg[k].t - t0) / 8.0;
        for j in 0..8 {
            let u = input_at(t0 + (j as f64 + 0.5) * h);
            y += h / tau * (u - y);
        }
        out[k] = y;
    }
    out
}

fn solve3(a: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let m = nalgebra::Matrix3::from_fn(|i, j| a[i][j]);
    let r = m.lu().solve(&nalgebra::Vector3::from(b))?;
    Some([r[0], r[1], r[2]])
}

fn solve4(a: [[f64; 4]; 4], b: [f64; 4]) -> Option<[f64; 4]> {
    let m = nalgebra::Matrix4::from_fn(|i, j| a[i][j]);
    let r = m.lu().solve(&nalgebra::Vector4::from(b))?;
    Some([r[0], r[1], r[2], r[3]])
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
