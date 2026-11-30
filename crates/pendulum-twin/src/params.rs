//! Ground-truth parameters of the twin. Defaults are the hardware-identified
//! values of a real ACROME unit (see `pendulum_core::model`), plus sensor,
//! board and UART characteristics.

use crate::rng::Rng;
use pendulum_core::model::PlantModel;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct AngleSensorParams {
    pub counts_per_rev: f64,
    /// +1/-1 between θ and raw counts.
    pub sign: f64,
    /// Raw reading when hanging (the installation's mechanical zero).
    pub hang_raw: f64,
    /// White reading noise [rad] (hardware: 3.8-4.5 mrad above 15 Hz).
    pub noise_std: f64,
    /// Slow zero drift (Ornstein-Uhlenbeck): stationary std [rad] and time constant [s].
    pub drift_std: f64,
    pub drift_tau: f64,
    /// Measurement delay [s] (hardware fit: 19.9 ms).
    pub delay: f64,
    /// Dead band of a continuous-rotation potentiometer [deg]; reads full scale inside it.
    pub dead_zone_deg: f64,
    /// Readings within this many counts of the 0/4095 wrap are garbage (potentiometer gap).
    #[serde(default)]
    pub wrap_glitch: f64,
    /// Extra reading upright [rad], fading to 0 hanging (nonlinear sensor).
    #[serde(default)]
    pub upright_error: f64,
}

impl Default for AngleSensorParams {
    fn default() -> Self {
        Self {
            counts_per_rev: 4096.0,
            sign: -1.0,
            hang_raw: 1187.0,
            noise_std: 0.0042,
            drift_std: 0.006,
            drift_tau: 240.0,
            delay: 0.0199,
            dead_zone_deg: 0.0,
            wrap_glitch: 0.0,
            upright_error: 0.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct EncoderParams {
    pub counts_per_m: f64,
    /// +1/-1 between x and counts.
    pub sign: f64,
    /// Counter value at power-up (the cart is wherever it is).
    pub initial_counts: u16,
    /// Reading flicker (± counts, uniform) while the driver is on: vibration, PWM ripple.
    #[serde(default)]
    pub flicker: f64,
}

impl Default for EncoderParams {
    fn default() -> Self {
        Self { counts_per_m: 5268.0 / 0.658, sign: -1.0, initial_counts: 0, flicker: 0.0 }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct BoardParams {
    pub baud: u32,
    /// Firmware time from last command byte to sampling/applying [µs].
    pub latency_us: f64,
    /// Extra random host-side latency per write (Linux UART driver) [µs], uniform 0..jitter.
    pub jitter_us: f64,
    /// Probability a reply is lost / has a corrupted byte.
    pub drop_prob: f64,
    pub corrupt_prob: f64,
    /// Disable the motor if no valid command arrives for this long [ms]; 0 = no watchdog
    /// (the real firmware's behaviour is not documented, so the safe assumption is none).
    pub watchdog_ms: f64,
    pub firmware: [u8; 3],
    pub hardware: [u8; 3],
    /// Emulate a board that reports the two reply fields the other way round.
    pub swap_fields: bool,
}

impl Default for BoardParams {
    fn default() -> Self {
        Self {
            baud: 115_200,
            latency_us: 50.0,
            jitter_us: 150.0,
            drop_prob: 0.0,
            corrupt_prob: 0.0,
            watchdog_ms: 0.0,
            firmware: [1, 0, 0],
            hardware: [1, 1, 0],
            swap_fields: false,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TwinParams {
    /// Physical truth (masses, friction, actuator).
    pub plant: PlantModel,
    /// Rod length (tip distance from pivot) [m].
    pub rod_length: f64,
    /// Free cart travel between the end blocks [m].
    pub travel: f64,
    pub endstop_k: f64,
    pub endstop_c: f64,
    /// Rod angular-acceleration disturbance [rad/s²], held for `disturbance_hold` s
    /// (hardware fit: 4.08 rad/s² at 4 ms).
    pub rod_disturbance: f64,
    pub disturbance_hold: f64,
    pub angle: AngleSensorParams,
    pub encoder: EncoderParams,
    pub board: BoardParams,
    /// Initial cart position [m] and rod angle [rad] (π = hanging).
    pub x0: f64,
    pub theta0: f64,
    pub seed: u64,
}

impl Default for TwinParams {
    fn default() -> Self {
        Self {
            plant: PlantModel::default(),
            rod_length: 0.425,
            travel: 0.658,
            endstop_k: 2.0e5,
            endstop_c: 300.0,
            rod_disturbance: 4.08,
            disturbance_hold: 0.004,
            angle: AngleSensorParams::default(),
            encoder: EncoderParams::default(),
            board: BoardParams::default(),
            x0: 0.07,
            theta0: std::f64::consts::PI,
            seed: 1,
        }
    }
}

impl TwinParams {
    /// An "ideal" twin: no noise, drift or disturbance (for debugging controllers).
    pub fn ideal() -> Self {
        let mut p = Self::default();
        p.rod_disturbance = 0.0;
        p.angle.noise_std = 0.0;
        p.angle.drift_std = 0.0;
        p.board.jitter_us = 0.0;
        p
    }

    /// Our rig: the rod of the config, and the motor as calibrated on 2026-11-30 (friction takes about
    /// 160 PWM, so small commands hardly move the cart). That calibration assumed the bare rod, so
    /// prefer a newer one (GUI: "Simulate this rig").
    pub fn our_rig(cfg: &pendulum_core::Config) -> Self {
        let mut p = Self::default();
        let m = &mut p.plant;
        (m.m_cart, m.m_pend, m.l_com, m.j_com) = (cfg.model.m_cart, cfg.model.m_pend, cfg.model.l_com, cfg.model.j_com);
        (m.force_per_pwm, m.b_cart, m.act_tau) = (0.0136, 8.6, 0.0038);
        (m.fc_pos, m.fc_neg, m.f_static) = (2.2, 2.29, 2.53);
        p.angle.hang_raw = 1348.0;
        p.encoder.flicker = 0.7;
        p
    }

    /// Unit-to-unit variation: scale physical parameters by up to ±`spread` (0.1 = ±10 %),
    /// and randomise the installation (sensor zero, signs, start position).
    pub fn randomized(&self, spread: f64, seed: u64) -> Self {
        let mut r = Rng::new(seed);
        let mut f = |v: &mut f64| *v *= 1.0 + spread * (2.0 * r.uniform() - 1.0);
        let mut p = *self;
        let m = &mut p.plant;
        f(&mut m.m_cart);
        f(&mut m.m_pend);
        f(&mut m.j_com);
        f(&mut m.b_cart);
        f(&mut m.b_cart_off);
        f(&mut m.fc_pos);
        f(&mut m.fc_neg);
        f(&mut m.f_static);
        f(&mut m.fc_off);
        f(&mut m.f_static_off);
        f(&mut m.force_per_pwm);
        f(&mut m.act_tau);
        f(&mut m.b_pivot);
        f(&mut m.tc_pivot);
        f(&mut p.angle.delay);
        let mut r = Rng::new(seed ^ 0x9E37_79B9);
        p.angle.hang_raw = (r.uniform() * 4096.0).floor();
        p.angle.sign = if r.uniform() < 0.5 { -1.0 } else { 1.0 };
        p.encoder.sign = if r.uniform() < 0.5 { -1.0 } else { 1.0 };
        p.encoder.initial_counts = (r.uniform() * 65536.0) as u16;
        p.x0 = (r.uniform() - 0.5) * 0.4;
        p.seed = seed;
        p
    }
}
