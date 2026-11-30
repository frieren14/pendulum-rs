//! Sensor decoding and state estimation.
//!
//! The rod-angle reading lags reality by ~20 ms on the real hardware, and the
//! command sent in a tick only acts on the motor one tick later (one exchange
//! per tick: the reply to a command is the measurement the next command is
//! computed from). The estimator therefore:
//!
//! 1. runs an EKF on the full nonlinear model *in the past*, at the time the
//!    angle sample actually describes (cart samples are buffered and
//!    interpolated to the same instant), driven by the exact command timeline;
//! 2. predicts forward from there through the commands already in flight to
//!    the moment the next command will start acting.
//!
//! This is a Smith-predictor-style delay compensation built on the model the
//! calibration identifies.

use crate::config::{EstimatorConfig, SensorConfig};
use crate::model::{PlantModel, State5};
use nalgebra::{SMatrix, SVector};
use std::collections::VecDeque;
use std::f64::consts::{PI, TAU};

type M5 = SMatrix<f64, 5, 5>;
type V5 = SVector<f64, 5>;

/// Converts raw reply fields to physical units; tracks encoder wrap-around.
#[derive(Debug, Clone)]
pub struct Decoder {
    pub sensors: SensorConfig,
    prev_enc: Option<u16>,
    /// Accumulated (unwrapped) encoder counts.
    pub cart_counts: i64,
    /// Accumulated count at x = 0.
    pub cart_zero: i64,
}

impl Decoder {
    pub fn new(sensors: SensorConfig) -> Self {
        Self { sensors, prev_enc: None, cart_counts: 0, cart_zero: 0 }
    }

    /// Returns (raw_angle, raw_encoder) honouring `swap_fields`.
    pub fn fields(&self, position: u16, encoder: u16) -> (u16, u16) {
        if self.sensors.swap_fields {
            (encoder, position)
        } else {
            (position, encoder)
        }
    }

    pub fn feed_encoder(&mut self, raw: u16) -> i64 {
        match self.prev_enc {
            None => self.cart_counts = raw as i16 as i64,
            Some(p) => self.cart_counts += raw.wrapping_sub(p) as i16 as i64,
        }
        self.prev_enc = Some(raw);
        self.cart_counts
    }

    /// Call after the board reset its encoder (counter jumps to 0).
    pub fn encoder_was_reset(&mut self) {
        self.prev_enc = Some(0);
        self.cart_counts = 0;
    }

    pub fn x(&self) -> f64 {
        self.sensors.cart_sign * (self.cart_counts - self.cart_zero) as f64 / self.sensors.cart_counts_per_m
    }

    /// Angle (not wrapped): π at the calibrated hanging reading.
    pub fn angle(&self, raw: u16) -> f64 {
        let a = PI + self.sensors.angle_sign * (raw as f64 - self.sensors.angle_hang_raw) * TAU
            / self.sensors.angle_counts_per_rev;
        // Zero correction hanging (measured there), full correction upright.
        a + self.sensors.angle_upright_trim * 0.5 * (1.0 + a.cos())
    }
}

#[derive(Debug, Clone, Copy)]
struct CommandEvent {
    t: f64,
    pwm: f64,
    enabled: bool,
}

/// Commands as applied at the board, with their apply times.
#[derive(Debug, Clone, Default)]
pub struct Timeline {
    ev: VecDeque<CommandEvent>,
}

impl Timeline {
    pub fn push(&mut self, t: f64, pwm: f64, enabled: bool) {
        self.ev.push_back(CommandEvent { t, pwm, enabled });
        while self.ev.len() > 2 && self.ev[1].t < t - 1.0 {
            self.ev.pop_front();
        }
    }

    /// Input acting at time `t` given an actuator delay.
    pub fn at(&self, t: f64, delay: f64) -> (f64, bool) {
        let mut out = (0.0, false);
        for e in &self.ev {
            if e.t + delay <= t + 1e-12 {
                out = (e.pwm, e.enabled);
            } else {
                break;
            }
        }
        out
    }

    /// Times in (t0, t1) where the delayed input changes.
    fn breaks(&self, t0: f64, t1: f64, delay: f64) -> impl Iterator<Item = f64> + '_ {
        self.ev.iter().map(move |e| e.t + delay).filter(move |&t| t > t0 && t < t1)
    }
}

/// Integrate the model from t0 to t1 following the timeline.
pub fn propagate(model: &PlantModel, tl: &Timeline, s: State5, t0: f64, t1: f64, max_step: f64) -> State5 {
    if t1 <= t0 {
        return s;
    }
    let mut pts: Vec<f64> = tl.breaks(t0, t1, model.act_delay).collect();
    pts.push(t1);
    let mut s = s;
    let mut t = t0;
    for &tb in &pts {
        let (pwm, en) = tl.at(t + 1e-9, model.act_delay);
        let span = tb - t;
        if span <= 0.0 {
            continue;
        }
        let n = (span / max_step).ceil().max(1.0) as usize;
        let h = span / n as f64;
        for _ in 0..n {
            s = model.step(&s, pwm, en, h, true);
        }
        t = tb;
    }
    s
}

#[derive(Debug, Clone)]
pub struct Estimator {
    pub model: PlantModel,
    pub cfg: EstimatorConfig,
    pub timeline: Timeline,
    s: V5,
    p: M5,
    t_est: f64,
    initialized: bool,
    cart_hist: VecDeque<(f64, f64)>,
    pub last_innovation: [f64; 2],
    pub resets: u64,
    /// Consecutive angle readings far from the prediction, and the last of them.
    outliers: u32,
    last_outlier: f64,
}

impl Estimator {
    pub fn new(model: PlantModel, cfg: EstimatorConfig) -> Self {
        Self {
            model,
            cfg,
            timeline: Timeline::default(),
            s: V5::zeros(),
            p: M5::identity(),
            t_est: 0.0,
            initialized: false,
            cart_hist: VecDeque::new(),
            last_innovation: [0.0; 2],
            resets: 0,
            outliers: 0,
            last_outlier: 0.0,
        }
    }

    pub fn reset(&mut self) {
        self.initialized = false;
        self.cart_hist.clear();
    }

    pub fn is_initialized(&self) -> bool {
        self.initialized
    }

    fn cart_at(&self, t: f64) -> f64 {
        let h = &self.cart_hist;
        if h.is_empty() {
            return 0.0;
        }
        if t <= h[0].0 {
            return h[0].1;
        }
        for i in 1..h.len() {
            if h[i].0 >= t {
                let (t0, x0) = h[i - 1];
                let (t1, x1) = h[i];
                let a = if t1 > t0 { (t - t0) / (t1 - t0) } else { 1.0 };
                return x0 + a * (x1 - x0);
            }
        }
        h[h.len() - 1].1
    }

    fn qd(&self, dt: f64) -> M5 {
        let mut q = M5::zeros();
        let pair = |q: &mut M5, i: usize, j: usize, s2: f64| {
            q[(i, i)] += s2 * dt.powi(3) / 3.0;
            q[(i, j)] += s2 * dt.powi(2) / 2.0;
            q[(j, i)] += s2 * dt.powi(2) / 2.0;
            q[(j, j)] += s2 * dt;
        };
        pair(&mut q, 0, 2, self.cfg.q_cart_acc.powi(2));
        pair(&mut q, 1, 3, self.cfg.q_rod_acc.powi(2));
        q[(4, 4)] += self.cfg.q_force.powi(2) * dt;
        q
    }

    /// Feed one measurement sampled at board time `ts`.
    /// `x_meas` [m] is the cart position, `theta_meas` [rad] the decoded (unwrapped-to-anything) angle.
    pub fn update(&mut self, ts: f64, x_meas: f64, theta_meas: f64) {
        self.cart_hist.push_back((ts, x_meas));
        while self.cart_hist.len() > 2 && self.cart_hist[0].0 < ts - 0.5 {
            self.cart_hist.pop_front();
        }
        let tau = ts - self.model.angle_delay;
        if !self.initialized {
            self.s = V5::from([self.cart_at(tau), theta_meas, 0.0, 0.0, 0.0]);
            self.p = M5::from_diagonal(&V5::from([1e-6, 1e-3, 1e-2, 1.0, 4.0]));
            self.t_est = tau;
            self.initialized = true;
            return;
        }
        let dt = tau - self.t_est;
        if dt <= 0.0 {
            return;
        }
        let step = 1e-3;
        let s0: State5 = self.s.into();
        let pred = propagate(&self.model, &self.timeline, s0, self.t_est, tau, step);
        // Numerical Jacobian of the transition over [t_est, tau].
        let mut f = M5::zeros();
        let eps = [1e-6, 1e-6, 1e-5, 1e-5, 1e-4];
        for j in 0..5 {
            let mut sp = s0;
            sp[j] += eps[j];
            let pj = propagate(&self.model, &self.timeline, sp, self.t_est, tau, step);
            for i in 0..5 {
                f[(i, j)] = (pj[i] - pred[i]) / eps[j];
            }
        }
        let mut s = V5::from(pred);
        let mut p = f * self.p * f.transpose() + self.qd(dt);

        // Measurements: cart (interpolated to tau) and angle (unwrapped near prediction).
        let zx = self.cart_at(tau);
        let k = ((s[1] - theta_meas) / TAU).round();
        let zt = theta_meas + k * TAU;
        let innov_t = zt - s[1];
        // A potentiometer reads garbage where it wraps (0/4095): skip readings that are far off, and
        // only believe them once several in a row agree with each other (the rod was moved by hand).
        let outlier = innov_t.abs() > self.cfg.reset_innovation;
        if outlier {
            let agrees = crate::model::wrap_pi(theta_meas - self.last_outlier).abs() < 0.2;
            self.outliers = if agrees { self.outliers + 1 } else { 1 };
            self.last_outlier = theta_meas;
        } else {
            self.outliers = 0;
        }
        let skip_angle = outlier && self.outliers < 12;
        if outlier && !skip_angle {
            self.outliers = 0;
            s[1] = zt;
            s[3] = 0.0;
            for i in 0..5 {
                p[(1, i)] = 0.0;
                p[(i, 1)] = 0.0;
                p[(3, i)] = 0.0;
                p[(i, 3)] = 0.0;
            }
            p[(1, 1)] = 1e-3;
            p[(3, 3)] = 4.0;
            self.resets += 1;
        }
        let y = SVector::<f64, 2>::new(zx - s[0], if skip_angle { 0.0 } else { zt - s[1] });
        let mut h = SMatrix::<f64, 2, 5>::zeros();
        h[(0, 0)] = 1.0;
        h[(1, 1)] = 1.0;
        let r = SMatrix::<f64, 2, 2>::from_diagonal(&SVector::<f64, 2>::new(
            self.cfg.r_cart.powi(2),
            if skip_angle { 1e6 } else { self.cfg.r_angle.powi(2) },
        ));
        let sm = h * p * h.transpose() + r;
        if let Some(si) = sm.try_inverse() {
            let kg = p * h.transpose() * si;
            s += kg * y;
            let ikh = M5::identity() - kg * h;
            p = ikh * p * ikh.transpose() + kg * r * kg.transpose();
        }
        self.last_innovation = [y[0], y[1]];
        self.s = s;
        self.p = p;
        self.t_est = tau;
    }

    /// Change the model; the estimated motor force keeps standing for the same PWM.
    pub fn set_model(&mut self, m: PlantModel) {
        let k = m.force_per_pwm / self.model.force_per_pwm;
        if k != 1.0 {
            self.s[4] *= k;
            for i in 0..5 {
                self.p[(4, i)] *= k;
                self.p[(i, 4)] *= k;
            }
        }
        self.model = m;
    }

    /// Estimated state at the (delayed) estimation time.
    pub fn delayed_state(&self) -> (f64, State5) {
        (self.t_est, self.s.into())
    }

    /// State predicted to time `t` through the commands already sent.
    pub fn predict_to(&self, t: f64) -> State5 {
        propagate(&self.model, &self.timeline, self.s.into(), self.t_est, t, 1e-3)
    }

    pub fn angle_std(&self) -> f64 {
        self.p[(1, 1)].max(0.0).sqrt()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encoder_unwraps_across_u16_boundary() {
        let mut d = Decoder::new(SensorConfig::default());
        d.feed_encoder(65530);
        d.feed_encoder(4);
        assert_eq!(d.cart_counts, -6 + 10);
        d.feed_encoder(65000);
        assert_eq!(d.cart_counts, 4 - 540);
    }

    #[test]
    fn angle_decoding() {
        let mut s = SensorConfig::default();
        s.angle_hang_raw = 1000.0;
        s.angle_sign = -1.0;
        let d = Decoder::new(s);
        assert!((d.angle(1000) - PI).abs() < 1e-12);
        // half a revolution away from hanging is upright (mod 2π)
        let up = crate::model::wrap_pi(d.angle(1000 + 2048));
        assert!(up.abs() < 1e-9);
    }

    #[test]
    fn timeline_delay() {
        let mut tl = Timeline::default();
        tl.push(0.0, 0.0, true);
        tl.push(1.0, 100.0, true);
        assert_eq!(tl.at(1.0005, 0.001).0, 0.0);
        assert_eq!(tl.at(1.0011, 0.001).0, 100.0);
    }

    #[test]
    fn tracks_free_swing_with_delay_and_noise() {
        // Simulate the model hanging and swinging, measure with delay + noise, check the
        // predicted current state matches truth.
        let m = PlantModel::default();
        let mut est = Estimator::new(m, EstimatorConfig::default());
        let mut truth: State5 = [0.0, PI + 0.3, 0.0, 0.0, 0.0];
        let dt = 0.004;
        let mut hist: VecDeque<(f64, State5)> = VecDeque::new();
        let mut rng = 1u64;
        let mut noise = || {
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            ((rng % 10_000) as f64 / 10_000.0 - 0.5) * 0.01
        };
        for k in 0..1500 {
            let t = k as f64 * dt;
            est.timeline.push(t, 0.0, true);
            hist.push_back((t, truth));
            let delayed = hist.iter().rev().find(|(th, _)| *th <= t - m.angle_delay).map(|h| h.1).unwrap_or(hist[0].1);
            est.update(t, truth[0], delayed[1] + noise());
            truth = m.step(&truth, 0.0, true, dt, true);
        }
        let t = 1500.0 * dt;
        let p = est.predict_to(t);
        assert!((p[1] - truth[1]).abs() < 0.02, "angle {} vs {}", p[1], truth[1]);
        assert!((p[3] - truth[3]).abs() < 0.15, "rate {} vs {}", p[3], truth[3]);
    }
}
