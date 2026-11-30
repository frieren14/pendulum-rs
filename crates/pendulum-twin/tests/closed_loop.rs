//! End-to-end: the real engine (estimator, calibration, swing-up, LQR) driving
//! the twin through the byte-level board emulation, on virtual time.

use pendulum_core::calibration::CalReport;
use pendulum_core::clock::{Clock, VirtualClock};
use pendulum_core::model::wrap_pi;
use pendulum_core::net::{Command, Hub, ModeKind, ServerMsg};
use pendulum_core::{Config, Engine};
use pendulum_twin::{make, SharedTwin, TwinParams};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::Arc;

struct Rig {
    engine: Engine,
    twin: SharedTwin,
    clock: Arc<VirtualClock>,
    cmd: Sender<Command>,
    rx: Receiver<Arc<ServerMsg>>,
}

fn rig(p: TwinParams) -> Rig {
    rig_cfg(p, Config::default())
}

fn rig_cfg(p: TwinParams, cfg: Config) -> Rig {
    let clock = Arc::new(VirtualClock::new());
    let (twin, link) = make(p, clock.clone());
    let hub = Hub::new();
    let rx = hub.subscribe(1, 1_000_000);
    let (cmd, cmd_rx) = mpsc::channel();
    let mut engine = Engine::new(cfg, Box::new(link), clock.clone(), hub, cmd_rx, None, None);
    engine.startup();
    Rig { engine, twin, clock, cmd, rx }
}

impl Rig {
    fn run(&mut self, secs: f64) {
        let t = self.clock.now() + secs;
        self.engine.run_until(t);
    }

    fn drain(&self) -> Vec<Arc<ServerMsg>> {
        self.rx.try_iter().collect()
    }

    fn calibrate(&mut self) -> CalReport {
        self.cmd.send(Command::Calibrate).unwrap();
        for _ in 0..240 {
            self.run(0.5);
            for m in self.drain() {
                if let ServerMsg::Calibration(r) = &*m {
                    return (**r).clone();
                }
            }
        }
        panic!("calibration did not finish");
    }

    fn mode(&self) -> ModeKind {
        self.engine.status().mode
    }
}

fn print_report(r: &CalReport) {
    for n in &r.notes {
        eprintln!("  note: {n}");
    }
    for w in &r.warnings {
        eprintln!("  WARN: {w}");
    }
}

#[test]
fn calibration_recovers_hidden_parameters() {
    let p = TwinParams::default();
    let mut r = rig(p);
    let rep = r.calibrate();
    print_report(&rep);
    assert!(rep.ok, "{}", rep.message);
    let c = rep.calibration.unwrap();
    assert_eq!(c.sensors.angle_sign, p.angle.sign, "angle sign");
    assert_eq!(c.sensors.cart_sign, p.encoder.sign, "cart sign");
    // Hanging reading within noise + drift (σ_drift 6 mrad ≈ 4 counts).
    assert!((c.sensors.angle_hang_raw - p.angle.hang_raw).abs() < 12.0, "hang {}", c.sensors.angle_hang_raw);
    assert!((c.sensors.cart_counts_per_m / p.encoder.counts_per_m - 1.0).abs() < 0.03);
    let truth = p.plant;
    let rel = |a: f64, b: f64| (a / b - 1.0).abs();
    assert!(rel(c.model.omega0(), truth.omega0()) < 0.02, "ω0 {} vs {}", c.model.omega0(), truth.omega0());
    assert!(rel(c.model.force_per_pwm, truth.force_per_pwm) < 0.2, "gain {}", c.model.force_per_pwm);
    assert!(rel(c.model.b_cart, truth.b_cart) < 0.25, "B {}", c.model.b_cart);
    // Cart must be centred afterwards.
    let x = r.twin.lock().unwrap().phys.s.x;
    assert!(x.abs() < 0.02, "cart at {x}");
}

fn swing_up_and_hold(r: &mut Rig, label: &str) {
    r.cmd.send(Command::SwingUp).unwrap();
    // Wait for a sustained (2 s) balance; aborted catches and retries are allowed.
    let mut since: Option<f64> = None;
    let mut t_caught = None;
    for i in 0..400 {
        r.run(0.1);
        let t = i as f64 * 0.1;
        assert!(r.mode() != ModeKind::Fault, "{label}: fault {:?}", r.engine.status().fault);
        if r.mode() == ModeKind::Balance {
            let s0 = *since.get_or_insert(t);
            if t - s0 >= 2.0 {
                t_caught = Some(s0);
                break;
            }
        } else {
            since = None;
        }
    }
    let t_caught = t_caught.unwrap_or_else(|| panic!("{label}: never held the rod up"));
    // Balance for 10 s and measure.
    let mut max_th: f64 = 0.0;
    let mut max_x: f64 = 0.0;
    let mut sum2 = 0.0;
    let n = 1000;
    for _ in 0..n {
        r.run(0.01);
        let s = r.twin.lock().unwrap().phys.s;
        let th = wrap_pi(s.theta);
        max_th = max_th.max(th.abs());
        max_x = max_x.max(s.x.abs());
        sum2 += th * th;
        assert_eq!(r.mode(), ModeKind::Balance, "{label}: dropped out of balance");
    }
    let rms = (sum2 / n as f64).sqrt();
    eprintln!("{label}: caught after {t_caught:.1} s, θ rms {:.2}° peak {:.2}°, |x| max {:.0} mm", rms.to_degrees(), max_th.to_degrees(), max_x * 1e3);
    assert!(rms < 0.035, "{label}: θ rms {rms}");
    assert!(max_x < 0.2, "{label}: cart wandered {max_x}");
}

#[test]
fn swing_up_and_balance_after_calibration() {
    let mut r = rig(TwinParams::default());
    let rep = r.calibrate();
    assert!(rep.ok, "{}", rep.message);
    swing_up_and_hold(&mut r, "default twin");
    // Programmed push (thesis protocol: 500 PWM for 0.1 s) must be rejected.
    r.cmd.send(Command::Push { pwm: 500.0, duration: 0.1 }).unwrap();
    r.run(3.0);
    assert_eq!(r.mode(), ModeKind::Balance);
    let th = wrap_pi(r.twin.lock().unwrap().phys.s.theta);
    assert!(th.abs() < 0.1);
}

#[test]
fn integral_action_centres_cart_despite_angle_offset() {
    // The rod sensor zero drifts after calibration: LQR without integral parks the cart
    // off-centre (hardware: ~80 mm per 20 mrad); LQI must bring it back.
    let mut p = TwinParams::default();
    p.angle.drift_std = 0.0;
    let mut r = rig(p);
    assert!(r.calibrate().ok);
    {
        let mut tw = r.twin.lock().unwrap();
        let mut q = *tw.params();
        q.angle.hang_raw += 0.02 * 4096.0 / std::f64::consts::TAU * q.angle.sign; // +20 mrad offset
        tw.set_params(q);
    }
    swing_up_and_hold(&mut r, "20 mrad offset");
    // Let the integrator converge, then average over 25 s (the cart wanders
    // ±10 mm on short windows from stiction and disturbances, as on hardware).
    r.run(20.0);
    let mut mean = 0.0;
    for _ in 0..2500 {
        r.run(0.01);
        mean += r.twin.lock().unwrap().phys.s.x / 2500.0;
    }
    eprintln!("mean cart position with offset: {:.1} mm", mean * 1e3);
    assert!(mean.abs() < 0.015, "cart parked at {mean}");
}

#[test]
fn randomized_units_calibrate_and_balance() {
    for seed in 11..15 {
        let p = TwinParams::default().randomized(0.15, seed);
        let mut r = rig(p);
        let rep = r.calibrate();
        print_report(&rep);
        assert!(rep.ok, "seed {seed}: {}", rep.message);
        let c = rep.calibration.unwrap();
        assert_eq!(c.sensors.angle_sign, p.angle.sign, "seed {seed}");
        assert_eq!(c.sensors.cart_sign, p.encoder.sign, "seed {seed}");
        swing_up_and_hold(&mut r, &format!("seed {seed}"));
    }
}

#[test]
fn survives_lossy_link() {
    let mut p = TwinParams::default();
    p.board.drop_prob = 0.02;
    p.board.corrupt_prob = 0.01;
    let mut r = rig(p);
    assert!(r.calibrate().ok);
    swing_up_and_hold(&mut r, "lossy link");
}

#[test]
fn stop_disables_motor_immediately() {
    let mut r = rig(TwinParams::default());
    assert!(r.calibrate().ok);
    r.cmd.send(Command::SwingUp).unwrap();
    r.run(1.0);
    r.cmd.send(Command::Stop).unwrap();
    r.run(0.02);
    assert!(!r.twin.lock().unwrap().view().enabled);
}

#[test]
fn swapped_reply_fields_are_detected_and_fixable_by_config() {
    let mut p = TwinParams::default();
    p.board.swap_fields = true;
    // At rest a swap is undetectable (the encoder powers up at 0, a valid 12-bit value);
    // calibration moves the cart and must stop with a pointer to the fix.
    let mut r = rig(p);
    r.cmd.send(Command::Calibrate).unwrap();
    r.run(60.0);
    let st = r.engine.status();
    assert_eq!(st.mode, ModeKind::Fault);
    let f = st.fault.unwrap();
    assert!(f.contains("swap"), "fault should point at swap_fields: {f}");
    // With the documented fix it calibrates normally.
    let mut cfg = Config::default();
    cfg.sensors.swap_fields = true;
    let mut r = rig_cfg(p, cfg);
    let rep = r.calibrate();
    assert!(rep.ok, "{}", rep.message);
}

fn assert_homes(r: &mut Rig, label: &str) {
    r.cmd.send(Command::Home).unwrap();
    r.run(20.0);
    let st = r.engine.status();
    assert_eq!(st.mode, ModeKind::Disabled, "{label}: {:?}", st.fault);
    assert!(st.homed, "{label}: not homed");
    let x = r.twin.lock().unwrap().view().state.x;
    assert!(x.abs() < 0.02, "{label}: cart not centred (x = {x:.3})");
}

/// Home on an uncalibrated unit finds the motor direction itself; it must compare the test
/// pulse with the encoder reading when it starts, not with 0.
#[test]
fn uncalibrated_home_after_jog() {
    for sign in [1.0, -1.0] {
        for pwm in [300.0, -300.0] {
            let mut p = TwinParams::default();
            p.encoder.sign = sign;
            p.x0 = 0.0;
            let mut r = rig(p); // counter powers up at 0
            r.run(0.5);
            r.cmd.send(Command::Jog { pwm, duration: 0.4 }).unwrap();
            r.run(1.0);
            r.cmd.send(Command::Stop).unwrap();
            r.run(0.5);
            assert_homes(&mut r, &format!("encoder sign {sign:+}, jog {pwm:+}"));
        }
    }
}

#[test]
fn uncalibrated_home_with_nonzero_encoder() {
    for sign in [1.0, -1.0] {
        for initial in [0u16, 500, 5000, 60_000, 65_300] {
            let mut p = TwinParams::default();
            p.encoder.sign = sign;
            p.encoder.initial_counts = initial;
            let mut r = rig(p);
            r.run(0.5);
            assert_homes(&mut r, &format!("encoder sign {sign:+}, initial count {initial}"));
        }
    }
}

/// A stiff cart used to stall 4-8 mm short of the centre until calibration timed out.
#[test]
fn stiff_cart_still_reaches_centre() {
    for friction in [4.0, 4.5, 5.0, 5.5, 6.0] {
        for sign in [1.0, -1.0] {
            let mut p = TwinParams::default();
            p.plant.fc_pos = friction;
            p.plant.fc_neg = friction;
            p.plant.f_static = friction;
            p.encoder.sign = sign;
            let mut r = rig(p);
            let rep = r.calibrate();
            assert!(rep.ok, "friction {friction} N, sign {sign:+}: {}", rep.message);
            let x = r.twin.lock().unwrap().view().state.x;
            assert!(x.abs() < 0.006, "friction {friction} N: x = {x:.4}");
        }
    }
}

fn friction(p: &mut TwinParams, f: f64) {
    p.plant.fc_pos = f;
    p.plant.fc_neg = f;
    p.plant.f_static = f;
}

/// A slow cart used to run out of the fixed 10 s before reaching the far end stop.
#[test]
fn slow_cart_still_finds_both_end_stops() {
    let mut p = TwinParams::default();
    friction(&mut p, 6.75);
    let mut r = rig(p);
    let rep = r.calibrate();
    assert!(rep.ok, "high friction: {}", rep.message);
    let mut p = TwinParams::default();
    friction(&mut p, 4.5);
    p.plant.force_per_pwm *= 0.75;
    let mut r = rig(p);
    let rep = r.calibrate();
    assert!(rep.ok, "weak motor: {}", rep.message);
}

/// If the encoder keeps counting without an end stop (slipping belt), stop and say so.
#[test]
fn endless_travel_is_reported() {
    let mut p = TwinParams::default();
    p.travel = 3.0;
    let mut r = rig(p);
    let rep = r.calibrate();
    assert!(!rep.ok);
    assert!(rep.message.contains("slip"), "{}", rep.message);
}

/// Encoder flicker of about one count kept a motionless, centred cart from ever counting as
/// arrived; stiff and oscillating carts must not fail on a few millimetres either.
#[test]
fn centring_survives_encoder_flicker() {
    for flicker in [0.75, 1.0, 2.0, 3.0] {
        for f in [1.5, 5.0, 6.0] {
            let mut p = TwinParams::default();
            p.encoder.flicker = flicker;
            friction(&mut p, f);
            let mut r = rig(p);
            let rep = r.calibrate();
            assert!(rep.ok, "flicker {flicker}, friction {f}: {}", rep.message);
            let x = r.twin.lock().unwrap().view().state.x;
            assert!(x.abs() < 0.016, "flicker {flicker}, friction {f}: x = {x:.4}");
        }
    }
    let mut p = TwinParams::default();
    p.plant.b_cart = 10.0;
    p.plant.act_tau = 0.08;
    let mut r = rig(p);
    r.cmd.send(Command::Home).unwrap();
    r.run(25.0);
    assert!(r.engine.status().homed, "oscillating cart: {:?}", r.engine.status().fault);
}

/// Calibrate with extra friction [N] beyond `from` m on the + side (a tight spot on the rail).
fn calibrate_with_tight_side(from: f64, hold: f64, release_after: Option<f64>) -> CalReport {
    let p = TwinParams::default();
    let mut r = rig(p);
    r.cmd.send(Command::Calibrate).unwrap();
    let mut since = None;
    for _ in 0..6000 {
        r.run(0.02);
        let now = r.clock.now();
        {
            let mut tw = r.twin.lock().unwrap();
            let s = tw.view().state;
            let mut q = p;
            if s.x > from && s.x < from + 0.02 {
                let t0 = *since.get_or_insert(now);
                if release_after.map_or(true, |d| now - t0 < d) {
                    friction(&mut q, hold);
                }
            }
            tw.set_params(q);
        }
        for m in r.drain() {
            if let ServerMsg::Calibration(rep) = &*m {
                return (**rep).clone();
            }
        }
    }
    panic!("calibration did not finish");
}

/// A cart stuck short of the end block must not be taken for the end of the rail: centre,
/// scale and every rail limit would be wrong.
#[test]
fn cart_stuck_short_of_the_end_is_refused() {
    for from in [0.12, 0.18, 0.22, 0.25] {
        let rep = calibrate_with_tight_side(from, 20.0, None);
        assert!(!rep.ok, "accepted a false end stop at x = {from}: {:?}", rep.notes);
        assert!(rep.message.contains("did not reach both end stops"), "{}", rep.message);
    }
}

/// A brief hang-up on the way is not the end.
#[test]
fn brief_sticking_is_not_an_end_stop() {
    let rep = calibrate_with_tight_side(0.2, 20.0, Some(0.6));
    assert!(rep.ok, "{}", rep.message);
    let cpm = rep.calibration.unwrap().sensors.cart_counts_per_m;
    assert!((cpm / TwinParams::default().encoder.counts_per_m - 1.0).abs() < 0.03, "{cpm}");
}

/// A stiff but otherwise normal cart must get up and balance most of the time (it may drop and retry).
#[test]
fn stiff_cart_swings_up_after_calibration() {
    let mut p = TwinParams::default();
    friction(&mut p, 6.4);
    p.encoder.flicker = 0.7;
    let mut r = rig(p);
    assert!(r.calibrate().ok);
    r.cmd.send(Command::SwingUp).unwrap();
    let mut balanced = 0;
    for _ in 0..400 {
        r.run(0.1);
        balanced += (r.mode() == ModeKind::Balance) as u32;
    }
    assert!(balanced > 250, "balanced only {:.0} s of 40", balanced as f64 * 0.1);
}

fn deployed_config() -> Config {
    Config::load(std::path::Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../deploy/pendulum.toml"))).unwrap()
}

/// An ordinary motor carrying the rod of deploy/pendulum.toml (weight at the end).
fn weighted_rig(seed: u64, f: f64) -> TwinParams {
    let mut p = TwinParams::default();
    let rod = deployed_config().model;
    (p.plant.m_pend, p.plant.l_com, p.plant.j_com) = (rod.m_pend, rod.l_com, rod.j_com);
    friction(&mut p, f);
    p.encoder.flicker = 0.7;
    p.seed = seed;
    p.angle.hang_raw = 1348.0;
    p
}

/// Swing-up and balance with exactly what is deployed (config and weighted rod).
#[test]
fn deployed_config_swings_up() {
    for f in [1.5, 4.0] {
        for seed in 1..=4 {
            let mut r = rig_cfg(weighted_rig(seed, f), deployed_config());
            let rep = r.calibrate();
            assert!(rep.ok, "friction {f} seed {seed}: {}", rep.message);
            r.cmd.send(Command::SwingUp).unwrap();
            let mut balanced = 0;
            for _ in 0..400 {
                r.run(0.1);
                balanced += (r.mode() == ModeKind::Balance) as u32;
            }
            assert!(balanced > 250, "friction {f} seed {seed}: balanced only {:.0} s of 40", balanced as f64 * 0.1);
        }
    }
}

/// Identification on a stiff cart: the pulses must be strong enough to move it.
#[test]
fn stiff_cart_is_identified() {
    for f in [1.5, 4.0, 6.0, 7.5] {
        let mut p = TwinParams::default();
        friction(&mut p, f);
        p.encoder.flicker = 0.7;
        let mut r = rig(p);
        let rep = r.calibrate();
        print_report(&rep);
        assert!(rep.ok && rep.warnings.is_empty(), "friction {f}: {} {:?}", rep.message, rep.warnings);
        let m = rep.calibration.unwrap().model;
        // What decides how it moves: top speed per PWM, and the PWM lost to friction.
        let (gain, lost) = (m.force_per_pwm / m.b_cart, m.fc_pos / m.force_per_pwm);
        let (gain0, lost0) = (p.plant.force_per_pwm / p.plant.b_cart, f / p.plant.force_per_pwm);
        assert!((gain / gain0 - 1.0).abs() < 0.15, "friction {f}: speed/PWM {gain:.5} vs {gain0:.5}");
        assert!((lost - lost0).abs() < 20.0, "friction {f}: lost PWM {lost:.0} vs {lost0:.0}");
        assert!((m.force_per_pwm / p.plant.force_per_pwm - 1.0).abs() < 0.3, "friction {f}: gain {}", m.force_per_pwm);
    }
}

/// The real unit as calibrated: light, fast, 160 PWM lost to friction.
fn light_rig(seed: u64) -> TwinParams {
    let mut p = TwinParams::default();
    let m = &mut p.plant;
    (m.force_per_pwm, m.b_cart, m.fc_pos, m.fc_neg, m.f_static, m.act_tau) = (0.0136, 8.6, 2.2, 2.29, 2.53, 0.0038);
    p.encoder.flicker = 0.7;
    p.seed = seed;
    p.angle.sign = if seed % 2 == 0 { 1.0 } else { -1.0 };
    p.encoder.sign = if seed % 3 == 0 { 1.0 } else { -1.0 };
    p
}

/// Big rod swings during calibration used to give the wrong angle sign (4 of 12 units like this
/// one): the controllers then push the wrong way, into the end blocks.
#[test]
fn angle_sign_is_right_on_a_light_rig() {
    for seed in 1..=12 {
        let p = light_rig(seed);
        let mut r = rig(p);
        let rep = r.calibrate();
        assert!(rep.ok, "seed {seed}: {}", rep.message);
        assert_eq!(rep.calibration.unwrap().sensors.angle_sign, p.angle.sign, "seed {seed}");
    }
}

/// Told about the end weight, calibration finds the real motor, and a hand catch holds.
#[test]
fn weighted_rod_is_identified_and_caught() {
    for f in [1.5, 3.0, 5.0] {
        for seed in 1..=3 {
            let p = weighted_rig(seed, f);
            let mut r = rig_cfg(p, deployed_config());
            let rep = r.calibrate();
            assert!(rep.ok, "friction {f} seed {seed}: {}", rep.message);
            let g = rep.calibration.unwrap().model.force_per_pwm;
            assert!((g / p.plant.force_per_pwm - 1.0).abs() < 0.2, "friction {f} seed {seed}: gain {g}");
            let hits = r.twin.lock().unwrap().view().endstop_hits;
            r.cmd.send(Command::Catch).unwrap();
            r.twin.lock().unwrap().phys.hand = Some(0.0);
            for _ in 0..200 {
                r.run(0.02);
                if r.mode() == ModeKind::Balance {
                    break;
                }
            }
            r.twin.lock().unwrap().phys.hand = None;
            r.run(10.0);
            assert_eq!(r.mode(), ModeKind::Balance, "friction {f} seed {seed}");
            assert_eq!(r.twin.lock().unwrap().view().endstop_hits, hits, "touched an end");
        }
    }
}

/// The deployed setup with a sensor glitch and upright reading 1.5° off: balances and learns the correction.
#[test]
fn upright_error_is_learned_while_balancing() {
    for err in [-0.026, 0.026] {
        let mut p = weighted_rig(1, 1.5);
        p.angle.wrap_glitch = 100.0;
        p.angle.upright_error = err;
        p.angle.drift_std = 0.0;
        let mut r = rig_cfg(p, deployed_config());
        assert!(r.calibrate().ok);
        r.cmd.send(Command::Catch).unwrap();
        r.twin.lock().unwrap().phys.hand = Some(0.0);
        for _ in 0..200 {
            r.run(0.02);
            if r.mode() == ModeKind::Balance {
                break;
            }
        }
        r.twin.lock().unwrap().phys.hand = None;
        r.run(40.0);
        assert_eq!(r.mode(), ModeKind::Balance, "err {err}");
        r.cmd.send(Command::Stop).unwrap();
        r.run(0.1);
        let said = r.drain().iter().find_map(|m| match &**m {
            ServerMsg::Event { text, .. } if text.starts_with("upright read") => Some(text.clone()),
            _ => None,
        });
        let said = said.unwrap_or_else(|| panic!("err {err}: nothing learned"));
        let trim: f64 = said.split("total ").nth(1).unwrap().trim_end_matches("°)").parse().unwrap();
        assert!((trim.to_radians() + err).abs() < 0.008, "err {err}: {said}");
    }
}

/// Near the + end the first direction pulse cannot move the cart: Home and Calibrate must try the
/// other way instead of failing.
#[test]
fn homing_works_from_anywhere_on_the_rail() {
    for x0 in [-0.329, -0.327, -0.31, 0.0, 0.31, 0.32, 0.323, 0.325, 0.327, 0.328, 0.329] {
        for sign in [1.0, -1.0] {
            for full in [false, true] {
                let mut p = TwinParams::our_rig(&deployed_config());
                p.x0 = x0;
                p.encoder.sign = sign;
                let mut r = rig_cfg(p, deployed_config());
                let label = format!("x0 {x0}, encoder sign {sign:+}, full {full}");
                if full {
                    let rep = r.calibrate();
                    assert!(rep.ok, "{label}: {}", rep.message);
                    assert_eq!(rep.calibration.unwrap().sensors.cart_sign, sign, "{label}");
                } else {
                    assert_homes(&mut r, &label);
                }
            }
        }
    }
}

/// Homing again after a calibration (direction known), from right at either end.
#[test]
fn calibrated_home_from_the_ends() {
    for pwm in [400.0, -400.0] {
        let mut r = rig_cfg(TwinParams::our_rig(&deployed_config()), deployed_config());
        assert!(r.calibrate().ok);
        for _ in 0..4 {
            r.cmd.send(Command::Jog { pwm, duration: 0.5 }).unwrap();
            r.run(0.8);
        }
        r.cmd.send(Command::Stop).unwrap();
        r.run(0.3);
        assert_homes(&mut r, &format!("jog {pwm}"));
    }
}

/// With the motor unpowered both direction pulses do nothing: still refused.
#[test]
fn unpowered_motor_is_still_refused() {
    let mut p = TwinParams::default();
    p.plant.force_per_pwm = 0.0;
    let mut r = rig(p);
    let rep = r.calibrate();
    assert!(!rep.ok && rep.message.contains("did not move"), "{}", rep.message);
}
