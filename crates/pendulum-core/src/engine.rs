//! The control engine: one board exchange per tick, estimation, supervisor
//! state machine, controllers, safety, telemetry.
//!
//! The engine only sees a [`Board`] (over some [`ByteLink`]) and a [`Clock`],
//! so the identical code drives the real pendulum on the Pi and the digital
//! twin on a desktop.
//!
//! Timing per tick k (period dt, default 4 ms):
//! ```text
//!  t_k: send command u_k (computed in tick k-1) ──9 B──▶ board applies u_k, samples sensors
//!                                       ◀──10 B── reply y_k
//!       estimate (EKF at t_k - angle_delay, predict to t_{k+1} + tx) → u_{k+1}
//! ```

use crate::calibration::{CalAction, CalInput, CalKind, Calibrator};
use crate::clock::SharedClock;
use crate::config::{Calibration, Config};
use crate::control::{damp_hanging, Balance, CartPositioner, SwingUp};
use crate::estimator::{Decoder, Estimator};
use crate::link::{Board, ByteLink};
use crate::lqr::{self, LqrDesign};
use crate::model::{wrap_pi, PlantModel};
use crate::net::{Command, Hub, Level, ModeKind, ServerMsg, Status, Telemetry};
use crate::protocol::{BoardInfo, CommandFrame, ReplyFrame};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::Receiver;
use std::sync::Arc;
use std::time::Duration;

enum Mode {
    Disabled,
    Hold,
    Jog { pwm: f64, until: f64 },
    Cal(Box<Calibrator>),
    Moving { target: f64 },
    DampDown { quiet_since: Option<f64> },
    SwingUp,
    /// Catch abandoned: stop and re-centre the cart (rod falls), then swing up again.
    Recover,
    Catch,
    Balance { from_swing: bool },
    Fault(String),
}

impl Mode {
    fn kind(&self) -> ModeKind {
        match self {
            Mode::Disabled => ModeKind::Disabled,
            Mode::Hold => ModeKind::Hold,
            Mode::Jog { .. } => ModeKind::Jog,
            Mode::Cal(c) if c.report.kind == Some(CalKind::Home) => ModeKind::Homing,
            Mode::Cal(_) => ModeKind::Calibrating,
            Mode::Moving { .. } => ModeKind::Moving,
            Mode::DampDown { .. } => ModeKind::DampDown,
            Mode::SwingUp | Mode::Recover => ModeKind::SwingUp,
            Mode::Catch => ModeKind::Catch,
            Mode::Balance { .. } => ModeKind::Balance,
            Mode::Fault(_) => ModeKind::Fault,
        }
    }
}

pub struct Engine {
    pub cfg: Config,
    clock: SharedClock,
    board: Board,
    decoder: Decoder,
    pub est: Estimator,
    pub model: PlantModel,
    balance: Option<Balance>,
    design: Option<LqrDesign>,
    swing: SwingUp,
    mode: Mode,
    calibrated: bool,
    homed: bool,
    hub: Hub,
    cmd_rx: Receiver<Command>,
    next: CommandFrame,
    seq: u64,
    t_next: f64,
    t_last_tick: f64,
    overruns: u64,
    missed: u32,
    last_reply: Option<ReplyFrame>,
    board_info: Option<BoardInfo>,
    backend: String,
    push: Option<(f64, f64)>,
    last_status: f64,
    calibration_path: Option<PathBuf>,
    /// The calibration on disk; the upright correction is added to it.
    saved_cal: Option<Calibration>,
    trim_unsaved: bool,
    /// Steady balancing: start time, sum and number of angle readings.
    upright: (f64, f64, u32),
    pub shutdown: Arc<AtomicBool>,
    exchange_ms: f64,
}

impl Engine {
    pub fn new(
        cfg: Config,
        link: Box<dyn ByteLink>,
        clock: SharedClock,
        hub: Hub,
        cmd_rx: Receiver<Command>,
        calibration: Option<Calibration>,
        calibration_path: Option<PathBuf>,
    ) -> Self {
        let backend = link.describe();
        let board = Board::new(link, Duration::from_secs_f64(cfg.link.reply_timeout_ms * 1e-3));
        let mut sensors = cfg.sensors;
        let mut model = cfg.model;
        let calibrated = calibration.is_some();
        if let Some(c) = &calibration {
            sensors = c.sensors;
            model = c.model;
        }
        let decoder = Decoder::new(sensors);
        let est = Estimator::new(model, cfg.estimator);
        let swing = SwingUp::new(cfg.swingup, cfg.rail.swing_limit_m);
        let mut e = Self {
            clock,
            board,
            decoder,
            est,
            model,
            balance: None,
            design: None,
            swing,
            mode: Mode::Disabled,
            calibrated,
            homed: false,
            hub,
            cmd_rx,
            next: CommandFrame::disabled(),
            seq: 0,
            t_next: 0.0,
            t_last_tick: 0.0,
            overruns: 0,
            missed: 0,
            last_reply: None,
            board_info: None,
            backend,
            push: None,
            last_status: -1.0,
            calibration_path,
            saved_cal: calibration,
            trim_unsaved: false,
            upright: (f64::NAN, 0.0, 0),
            shutdown: Arc::new(AtomicBool::new(false)),
            exchange_ms: 0.0,
            cfg,
        };
        e.redesign();
        e
    }

    pub fn backend(&self) -> &str {
        &self.backend
    }

    fn dt(&self) -> f64 {
        self.cfg.dt()
    }

    fn now(&self) -> f64 {
        self.clock.now()
    }

    fn event(&self, level: Level, text: impl Into<String>) {
        let text = text.into();
        if level != Level::Info {
            eprintln!("[{:?}] {}", level, text);
        }
        self.hub.publish(ServerMsg::Event { t: self.now(), level, text });
    }

    fn redesign(&mut self) {
        match lqr::design(&self.model, &self.cfg.lqr, self.dt()) {
            Ok(d) => {
                let mut b = Balance::new(d.clone(), self.cfg.lqr);
                if let Some(old) = &self.balance {
                    b.x_ref = old.x_ref;
                    b.target = old.target;
                    b.integ = old.integ;
                }
                self.balance = Some(b);
                self.design = Some(d);
            }
            Err(e) => {
                self.event(Level::Error, format!("LQR design failed: {e}"));
            }
        }
    }

    /// Probe the board before starting the loop.
    pub fn startup(&mut self) {
        let ok = self.board.ping();
        self.board_info = self.board.board_info();
        match (&self.board_info, ok) {
            (Some(bi), _) => self.event(
                Level::Info,
                format!("board found: firmware {} hardware {} ({})", bi.software_version, bi.hardware_version, self.backend),
            ),
            (None, true) => self.event(Level::Info, format!("board answers ping ({})", self.backend)),
            (None, false) => self.event(
                Level::Warn,
                format!("board did not answer ping/info on {}; continuing, pendulum frames may still work", self.backend),
            ),
        }
        if self.calibrated {
            self.event(Level::Info, "loaded calibration; home the cart before running");
        } else {
            self.event(Level::Warn, "no calibration loaded; run Calibrate first");
        }
        self.t_next = self.now();
        self.t_last_tick = self.t_next;
    }

    pub fn status(&self) -> Status {
        let (phase, progress) = match &self.mode {
            Mode::Cal(c) => (Some(c.phase_name().to_string()), Some(c.progress())),
            _ => (None, None),
        };
        Status {
            backend: self.backend.clone(),
            mode: self.mode.kind(),
            fault: if let Mode::Fault(f) = &self.mode { Some(f.clone()) } else { None },
            homed: self.homed,
            calibrated: self.calibrated,
            phase,
            progress,
            rate_hz: self.cfg.control.rate_hz,
            link: self.board.stats,
            board: self.board_info.clone(),
            model: self.model,
            lqr: self.cfg.lqr,
            swingup: self.cfg.swingup,
            design: self.design.clone(),
            overruns: self.overruns,
            estimator_resets: self.est.resets,
        }
    }

    fn publish_status(&mut self) {
        self.last_status = self.now();
        self.hub.publish(ServerMsg::Status(Box::new(self.status())));
    }

    fn set_mode(&mut self, m: Mode) {
        let changed = std::mem::discriminant(&m) != std::mem::discriminant(&self.mode);
        if changed && matches!(self.mode, Mode::Balance { .. }) {
            self.learn_upright();
        }
        self.mode = m;
        if changed {
            self.upright = (f64::NAN, 0.0, 0);
            // Writing the file can stall the loop: only with the motor off.
            if self.trim_unsaved && matches!(self.mode, Mode::Disabled | Mode::Fault(_)) {
                self.trim_unsaved = false;
                self.save_calibration();
            }
            self.publish_status();
        }
    }

    /// Balancing has ended: on average the rod was truly upright, so the mean reading is the sensor's
    /// error there. Applied now, not while balancing, where the estimate would jump.
    fn learn_upright(&mut self) {
        let (_, sum, n) = self.upright;
        if n < (10.0 * self.cfg.control.rate_hz) as u32 {
            return;
        }
        let mean = sum / n as f64;
        let trim = (self.decoder.sensors.angle_upright_trim - mean).clamp(-0.1, 0.1);
        if mean.abs() < 0.002 {
            return;
        }
        self.decoder.sensors.angle_upright_trim = trim;
        if let Some(c) = &mut self.saved_cal {
            c.sensors.angle_upright_trim = trim;
            self.trim_unsaved = true;
        }
        self.event(
            Level::Info,
            format!("upright read {:+.2}° off; corrected (total {:+.2}°)", mean.to_degrees(), trim.to_degrees()),
        );
    }

    /// Swing-up is tuned for the configured motor; its friction is the measured one (same PWM).
    fn swing_model(&self) -> PlantModel {
        let mut m = self.cfg.model;
        let k = m.force_per_pwm / self.model.force_per_pwm;
        m.fc_pos = self.model.fc_pos * k;
        m.fc_neg = self.model.fc_neg * k;
        m.f_static = self.model.f_static * k;
        m
    }

    fn save_calibration(&mut self) {
        if let (Some(p), Some(c)) = (&self.calibration_path, &self.saved_cal) {
            match c.save(p) {
                Ok(()) => self.event(Level::Info, format!("calibration saved to {}", p.display())),
                Err(e) => self.event(Level::Error, format!("could not save calibration: {e}")),
            }
        }
    }

    pub fn fault(&mut self, why: impl Into<String>) {
        let why = why.into();
        self.event(Level::Error, format!("FAULT: {why} (motor disabled)"));
        self.set_mode(Mode::Fault(why));
    }

    fn refuse(&self, what: &str, why: &str) {
        self.event(Level::Warn, format!("{what} refused: {why}"));
    }

    fn handle(&mut self, cmd: Command) {
        let t = self.now();
        let faulted = matches!(self.mode, Mode::Fault(_));
        let lim = self.cfg.rail.hard_limit_m;
        match cmd {
            Command::Stop => {
                if !faulted {
                    self.set_mode(Mode::Disabled);
                }
            }
            Command::ResetFault => {
                if faulted {
                    self.event(Level::Info, "fault cleared");
                    self.set_mode(Mode::Disabled);
                }
            }
            Command::GetStatus => self.publish_status(),
            Command::SetCartRef { x } => {
                if let Some(b) = &mut self.balance {
                    b.target = x.clamp(-lim + 0.08, lim - 0.08);
                }
            }
            Command::Push { pwm, duration } => {
                if matches!(self.mode, Mode::Balance { .. }) {
                    self.push = Some((pwm.clamp(-1000.0, 1000.0), t + duration.clamp(0.0, 0.5)));
                } else {
                    self.refuse("push", "only while balancing");
                }
            }
            Command::SetLqr { lqr } => {
                let old = self.cfg.lqr;
                self.cfg.lqr = lqr;
                match lqr::design(&self.model, &lqr, self.dt()) {
                    Ok(_) => {
                        self.redesign();
                        self.event(Level::Info, format!("LQR redesigned: K = {:?}", self.design.as_ref().map(|d| &d.k)));
                    }
                    Err(e) => {
                        self.cfg.lqr = old;
                        self.event(Level::Error, format!("LQR weights rejected: {e}"));
                    }
                }
                self.publish_status();
            }
            Command::SetSwingUp { swingup } => {
                self.cfg.swingup = swingup;
                self.swing.cfg = swingup;
                self.publish_status();
            }
            Command::SetModel { model } => {
                self.model = model;
                self.est.model = model;
                self.redesign();
                self.publish_status();
            }
            _ if faulted => self.refuse("command", "fault active; reset it first"),
            Command::Hold => self.set_mode(Mode::Hold),
            Command::Jog { pwm, duration } => {
                self.set_mode(Mode::Jog { pwm: pwm.clamp(-600.0, 600.0), until: t + duration.clamp(0.0, 2.0) })
            }
            Command::Calibrate => {
                self.est.reset();
                let c = Calibrator::new(
                    CalKind::Full,
                    self.cfg.calibration.clone(),
                    self.cfg.rail,
                    self.cfg.model,
                    self.cfg.sensors,
                    false,
                    self.decoder.cart_zero,
                );
                self.event(Level::Info, "calibration started");
                self.set_mode(Mode::Cal(Box::new(c)));
            }
            Command::Home => {
                let c = Calibrator::new(
                    CalKind::Home,
                    self.cfg.calibration.clone(),
                    self.cfg.rail,
                    self.model,
                    self.decoder.sensors,
                    self.calibrated,
                    self.decoder.cart_zero,
                );
                self.event(Level::Info, "homing started");
                self.set_mode(Mode::Cal(Box::new(c)));
            }
            Command::ZeroCartHere => {
                self.decoder.cart_zero = self.decoder.cart_counts;
                self.homed = true;
                self.est.reset();
                self.event(Level::Info, "cart zeroed at current position");
                self.publish_status();
            }
            _ if !self.homed => self.refuse("command", "cart not homed (run Home or Calibrate)"),
            Command::MoveTo { x } => self.set_mode(Mode::Moving { target: x.clamp(-lim + 0.05, lim - 0.05) }),
            Command::DampDown => self.set_mode(Mode::DampDown { quiet_since: None }),
            Command::SwingUp => {
                if self.balance.is_none() {
                    return self.refuse("swing-up", "no valid LQR design");
                }
                if !self.calibrated {
                    self.event(Level::Warn, "swinging up with the nominal (uncalibrated) model");
                }
                self.set_mode(Mode::SwingUp);
            }
            Command::Catch => {
                if self.balance.is_none() {
                    return self.refuse("catch", "no valid LQR design");
                }
                self.event(Level::Info, "catch armed: bring the rod up by hand");
                self.set_mode(Mode::Catch);
            }
        }
    }

    fn apply_calibration(&mut self, c: Calibration, full: bool) {
        self.decoder.sensors = c.sensors;
        self.decoder.cart_zero = c.cart_zero_counts;
        if full {
            self.model = c.model;
            self.est.model = c.model;
            self.calibrated = true;
            self.redesign();
            self.saved_cal = Some(c);
            self.trim_unsaved = false;
            self.save_calibration();
        }
        self.homed = true;
        self.est.reset();
    }

    /// Run until `shutdown` is set. Always leaves the motor disabled.
    pub fn run(&mut self) {
        self.startup();
        while !self.shutdown.load(Ordering::SeqCst) {
            self.tick();
        }
        self.disable_motor();
    }

    /// Run ticks until clock time `t_end` (tests, batch simulation).
    pub fn run_until(&mut self, t_end: f64) {
        while self.now() < t_end && !self.shutdown.load(Ordering::SeqCst) {
            self.tick();
        }
    }

    pub fn disable_motor(&mut self) {
        for _ in 0..3 {
            let _ = self.board.transact(&CommandFrame::disabled());
        }
        self.event(Level::Info, "motor disabled");
    }

    /// One control period.
    pub fn tick(&mut self) {
        let dt = self.dt();
        self.clock.sleep_until(self.t_next);
        let t_tick = self.now();
        if t_tick - self.t_next > 0.5 * dt {
            self.overruns += 1;
            if t_tick - self.t_next > 3.0 * dt {
                self.t_next = t_tick; // resync after a long stall
            }
        }
        let loop_dt = t_tick - self.t_last_tick;
        self.t_last_tick = t_tick;
        self.t_next += dt;

        while let Ok(c) = self.cmd_rx.try_recv() {
            self.handle(c);
        }

        // ---- exchange
        let frame = self.next;
        let t_w = self.now();
        let res = self.board.transact(&frame);
        self.exchange_ms = (self.now() - t_w) * 1e3;
        let tx = self.cfg.link.command_tx_time();
        let ts = t_w + tx;
        self.est.timeline.push(ts, if frame.enable { frame.motor as f64 } else { 0.0 }, frame.enable);
        if frame.reset_encoder && res.is_ok() {
            self.decoder.encoder_was_reset();
        }
        self.next.reset_encoder = false;

        let mut fresh = None;
        match res {
            Ok(r) => {
                if self.missed >= 3 {
                    self.event(Level::Info, format!("link recovered after {} missed frames", self.missed));
                }
                self.missed = 0;
                let (ra, re) = self.decoder.fields(r.position, r.encoder);
                if ra as f64 >= self.decoder.sensors.angle_counts_per_rev && !matches!(self.mode, Mode::Fault(_)) {
                    self.fault(format!(
                        "rod-angle reading {ra} is outside the 12-bit sensor range: the reply fields look swapped \
                         (set sensors.swap_fields in the config) or the angle sensor is miswired"
                    ));
                }
                self.decoder.feed_encoder(re);
                let x = self.decoder.x();
                let th = self.decoder.angle(ra);
                let m = if matches!(self.mode, Mode::SwingUp) { self.swing_model() } else { self.model };
                self.est.set_model(m);
                if matches!(self.mode, Mode::Balance { .. }) {
                    let t0 = self.upright.0;
                    if t0.is_nan() {
                        self.upright.0 = ts;
                    } else if ts - t0 > 5.0 && wrap_pi(th).abs() < 0.15 {
                        self.upright.1 += wrap_pi(th);
                        self.upright.2 += 1;
                    }
                }
                self.est.update(ts, x, th);
                self.last_reply = Some(r);
                fresh = Some((ra, re));
            }
            Err(e) => {
                self.missed += 1;
                if self.missed == 3 {
                    self.event(Level::Warn, format!("link: {e}"));
                }
                if self.missed >= self.cfg.control.max_missed_frames && !matches!(self.mode, Mode::Fault(_) | Mode::Disabled) {
                    self.fault(format!("lost contact with the board ({e})"));
                }
            }
        }

        // ---- decide the next command
        let t_eff = self.t_next + tx;
        let s = if self.est.is_initialized() { self.est.predict_to(t_eff) } else { [0.0; 5] };
        let (pwm, enable) = self.supervise(&s, ts, fresh);
        self.next.motor = pwm.round().clamp(-1000.0, 1000.0) as i16;
        self.next.enable = enable;
        if !enable {
            self.next.motor = 0;
        }

        // ---- telemetry
        self.seq += 1;
        let (ra, re) = self.last_reply.map(|r| self.decoder.fields(r.position, r.encoder)).unwrap_or((0, 0));
        // While calibrating, show what calibration has found so far (display only).
        let cal_pos = match &self.mode {
            Mode::Cal(c) => c.display_position(self.decoder.cart_counts),
            _ => None,
        };
        let (x, x_dot, x_meas) = match cal_pos {
            Some((x, v, located)) if located || !self.homed => (x, v, x),
            _ => (s[0], s[2], self.decoder.x()),
        };
        let tel = Telemetry {
            seq: self.seq,
            t: ts,
            mode: self.mode.kind(),
            raw_angle: ra,
            raw_encoder: re,
            x,
            theta: wrap_pi(s[1]),
            x_dot,
            theta_dot: s[3],
            force: s[4],
            x_meas,
            theta_meas: wrap_pi(self.decoder.angle(ra)),
            pwm: self.next.motor as f64,
            enabled: self.next.enable,
            energy: self.model.energy(s[1], s[3]) / self.model.mgl(),
            x_ref: self.balance.as_ref().map(|b| b.x_ref).unwrap_or(0.0),
            loop_dt_ms: loop_dt * 1e3,
            exchange_ms: self.exchange_ms,
            link_ok: self.missed == 0,
        };
        self.hub.publish(ServerMsg::Telemetry(tel));
        let status_period = if matches!(self.mode, Mode::Cal(_)) { 0.25 } else { 1.0 };
        if self.now() - self.last_status > status_period {
            self.publish_status();
        }
    }

    /// Supervisor: returns (pwm, enable) for the next tick.
    fn supervise(&mut self, s: &[f64; 5], ts: f64, fresh: Option<(u16, u16)>) -> (f64, bool) {
        let t = ts;
        let dt = self.dt();
        let lim = self.cfg.rail.hard_limit_m;
        let x_meas = self.decoder.x();
        if !self.est.is_initialized() {
            return (0.0, false);
        }
        // Rail safety for every closed-loop mode once the cart position is known.
        let closed_loop = matches!(
            self.mode,
            Mode::Moving { .. } | Mode::DampDown { .. } | Mode::SwingUp | Mode::Recover | Mode::Balance { .. }
        );
        if self.homed && closed_loop && x_meas.abs() > lim {
            self.fault(format!("cart beyond hard limit (x = {x_meas:+.3} m, limit ±{lim:.3})"));
            return (0.0, false);
        }
        let model = self.model;
        let sm = self.swing_model();
        match &mut self.mode {
            Mode::Disabled | Mode::Fault(_) => (0.0, false),
            Mode::Hold => (0.0, true),
            Mode::Jog { pwm, until } => {
                let (p, u) = (*pwm, *until);
                if t >= u {
                    self.set_mode(Mode::Hold);
                    return (0.0, true);
                }
                if self.homed && x_meas.abs() > lim && p * x_meas > 0.0 {
                    self.event(Level::Warn, "jog stopped at the rail limit");
                    self.set_mode(Mode::Hold);
                    return (0.0, true);
                }
                (p, true)
            }
            Mode::Cal(cal) => {
                let Some((ra, _)) = fresh else {
                    return (self.next.motor as f64, self.next.enable);
                };
                match cal.step(CalInput { t, raw_angle: ra, counts: self.decoder.cart_counts }) {
                    CalAction::Run { pwm, enable } => (pwm, enable),
                    CalAction::Finished => {
                        let report = cal.report.clone();
                        let full = report.kind == Some(CalKind::Full);
                        if report.ok {
                            if let Some(c) = report.calibration.clone() {
                                self.apply_calibration(c, full);
                            }
                            for n in &report.notes {
                                self.event(Level::Info, n.clone());
                            }
                            for w in &report.warnings {
                                self.event(Level::Warn, w.clone());
                            }
                            self.event(Level::Info, report.message.clone());
                            self.hub.publish(ServerMsg::Calibration(Box::new(report)));
                            self.set_mode(Mode::Disabled);
                        } else {
                            for n in &report.notes {
                                self.event(Level::Info, n.clone());
                            }
                            let msg = report.message.clone();
                            self.hub.publish(ServerMsg::Calibration(Box::new(report)));
                            self.fault(format!("calibration failed: {msg}"));
                        }
                        (0.0, false)
                    }
                }
            }
            Mode::Moving { target } => {
                let target = *target;
                (CartPositioner::default().step(&model, s[0], s[2], target), true)
            }
            Mode::DampDown { quiet_since } => {
                let phi = wrap_pi(s[1] - std::f64::consts::PI);
                let quiet = phi.abs() < 0.03 && s[3].abs() < 0.1 && s[0].abs() < 0.01 && s[2].abs() < 0.02;
                if quiet {
                    let q = *quiet_since.get_or_insert(t);
                    if t - q > 1.0 {
                        self.event(Level::Info, "rod at rest");
                        self.set_mode(Mode::Hold);
                        return (0.0, true);
                    }
                } else {
                    *quiet_since = None;
                }
                if phi.abs() > 1.2 {
                    // Not hanging: just park the cart.
                    return (CartPositioner::default().step(&model, s[0], s[2], 0.0), true);
                }
                (damp_hanging(&model, s, 2.0), true)
            }
            Mode::SwingUp => {
                // Brake while there is still rail: where would the cart stop at ~6 m/s²?
                let x_stop = s[0] + s[2] * s[2].abs() / (2.0 * 6.0);
                if x_stop.abs() > lim - 0.02 {
                    self.event(Level::Warn, "swing-up too close to the end: re-centring");
                    self.set_mode(Mode::Recover);
                    return (self.recover_step(s), true);
                }
                if self.swing.can_catch(&model, s) {
                    if let Some(b) = &mut self.balance {
                        b.reset_at(s[0]);
                    }
                    self.event(Level::Info, "caught: balancing");
                    self.set_mode(Mode::Balance { from_swing: true });
                    return self.balance_step(s, dt);
                }
                (self.swing.step(&sm, s).0, true)
            }
            Mode::Recover => {
                if s[0].abs() < 0.03 && s[2].abs() < 0.05 {
                    self.set_mode(Mode::SwingUp);
                }
                (self.recover_step(s), true)
            }
            Mode::Catch => {
                if self.swing.can_catch(&model, s) && wrap_pi(s[1]).abs() < 0.15 {
                    if let Some(b) = &mut self.balance {
                        b.reset_at(s[0]);
                    }
                    self.event(Level::Info, "caught: balancing");
                    self.set_mode(Mode::Balance { from_swing: false });
                    return self.balance_step(s, dt);
                }
                (0.0, false)
            }
            Mode::Balance { from_swing } => {
                let from_swing = *from_swing;
                // Where would the cart stop if we braked now (~6 m/s²)?
                let x_stop = s[0] + s[2] * s[2].abs() / (2.0 * 6.0);
                if from_swing && x_stop.abs() > lim - 0.02 {
                    self.event(Level::Warn, "catch failed (cart would reach the end): re-centring, then swinging up again");
                    self.set_mode(Mode::Recover);
                    return (self.recover_step(s), true);
                }
                if wrap_pi(s[1]).abs() > self.cfg.swingup.drop_angle {
                    if from_swing {
                        self.event(Level::Warn, "rod dropped: re-centring, then swinging up again");
                        self.set_mode(Mode::Recover);
                        return (self.recover_step(s), true);
                    }
                    self.fault("rod fell");
                    return (0.0, false);
                }
                self.balance_step(s, dt)
            }
        }
    }

    fn recover_step(&self, s: &[f64; 5]) -> f64 {
        let p = CartPositioner { kp: 300.0, kd: 25.0, pwm_limit: 800.0 };
        p.step(&self.model, s[0], s[2], 0.0)
    }

    fn balance_step(&mut self, s: &[f64; 5], dt: f64) -> (f64, bool) {
        let t = self.now();
        let push = match self.push {
            Some((p, until)) if t < until => p,
            Some(_) => {
                self.push = None;
                0.0
            }
            None => 0.0,
        };
        let model = self.model;
        match &mut self.balance {
            Some(b) => (b.step(&model, s, dt, push).0, true),
            None => (0.0, false),
        }
    }
}
