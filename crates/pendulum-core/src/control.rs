//! Controllers. All take the predicted state [x, θ, ẋ, θ̇, F] (θ unwrapped) and return PWM.

use crate::config::{LqrConfig, SwingUpConfig};
use crate::lqr::LqrDesign;
use crate::model::{wrap_pi, PlantModel, State5, G};

/// Convert a desired actuator force to PWM, inverting the steady-state actuator gain.
pub fn force_to_pwm(model: &PlantModel, f: f64, limit: f64) -> f64 {
    (f / model.force_per_pwm).clamp(-limit, limit)
}

/// Force needed for a cart acceleration, cancelling viscous + Coulomb friction.
pub fn force_for_accel(model: &PlantModel, s: &State5, a: f64) -> f64 {
    let v = s[2];
    (model.m_cart + model.m_pend) * a + model.b_cart * v + model.cart_friction(v)
}

/// LQR with optional integral of cart position error (LQI).
#[derive(Debug, Clone)]
pub struct Balance {
    pub design: LqrDesign,
    pub cfg: LqrConfig,
    /// Reference actually tracked (ramps toward `target`).
    pub x_ref: f64,
    /// Requested cart position.
    pub target: f64,
    /// Max reference slew [m/s].
    pub ref_rate: f64,
    pub integ: f64,
    pub saturated: bool,
}

impl Balance {
    pub fn new(design: LqrDesign, cfg: LqrConfig) -> Self {
        Self { design, cfg, x_ref: 0.0, target: 0.0, ref_rate: 0.08, integ: 0.0, saturated: false }
    }

    /// Bumpless start: track the cart where it is, then ramp to `target`.
    pub fn reset_at(&mut self, x: f64) {
        self.integ = 0.0;
        self.saturated = false;
        self.x_ref = x;
    }

    /// Returns (pwm, commanded force).
    pub fn step(&mut self, model: &PlantModel, s: &State5, dt: f64, push_pwm: f64) -> (f64, f64) {
        let d = self.target - self.x_ref;
        self.x_ref += d.clamp(-self.ref_rate * dt, self.ref_rate * dt);
        let ex = s[0] - self.x_ref;
        let z = [ex, wrap_pi(s[1]), s[2], s[3], s[4], self.integ];
        let n = self.design.k.len();
        let mut f = 0.0;
        for i in 0..n {
            f -= self.design.k[i] * z[i];
        }
        // Coulomb feed-forward in the direction of commanded motion (helps the
        // small corrections that would otherwise sit inside the stiction band).
        let dir = (f / 2.0).tanh();
        let fc = if dir >= 0.0 { model.fc_pos } else { model.fc_neg };
        f += self.cfg.friction_comp * fc * dir;
        let raw = f / model.force_per_pwm;
        let pwm = raw.clamp(-self.cfg.pwm_limit, self.cfg.pwm_limit);
        self.saturated = (raw - pwm).abs() > 1e-9;
        // Integrate with anti-windup: freeze while saturated.
        if self.design.integral && !self.saturated {
            self.integ = (self.integ + ex * dt).clamp(-self.cfg.integral_limit, self.cfg.integral_limit);
        }
        ((pwm + push_pwm).clamp(-1000.0, 1000.0), f)
    }
}

/// Energy-based swing-up (Åström & Furuta) with a cart-centring term that keeps
/// the cart on the 800 mm rail.
#[derive(Debug, Clone)]
pub struct SwingUp {
    pub cfg: SwingUpConfig,
    pub rail_limit: f64,
}

impl SwingUp {
    pub fn new(cfg: SwingUpConfig, rail_limit: f64) -> Self {
        Self { cfg, rail_limit }
    }

    /// Normalised energy error: 0 at the upright target, ~2 when hanging still.
    pub fn energy_error(&self, model: &PlantModel, s: &State5) -> f64 {
        let e = model.energy(s[1], s[3]) / model.mgl();
        self.cfg.energy_margin * 2.0 - e
    }

    pub fn step(&self, model: &PlantModel, s: &State5) -> (f64, f64) {
        let th = s[1];
        let w = s[3];
        let de = self.energy_error(model, s);
        let x = s[0];
        // dE/dt = -m l ẍ θ̇ cosθ: accelerate against θ̇·cosθ to add energy.
        // Soft sign (saturating at 1.5 rad/s) so small swings get gentle pushes;
        // a rod at rest gets a small seed kick toward the rail centre.
        let mut sw = w * th.cos();
        if sw.abs() < 0.3 && de > 1.5 {
            sw = if x > 0.0 { 0.3 } else { -0.3 };
        }
        let soft = (sw / 1.5).clamp(-1.0, 1.0);
        // Inside a small band around the target energy: coast (stop pumping).
        let de_eff = if de.abs() < 0.03 { 0.0 } else { de - 0.03 * de.signum() };
        let mut pump = (-self.cfg.k_energy * de_eff * soft).clamp(-self.cfg.a_max, self.cfg.a_max);
        // Pushing outward: fade out as the cart approaches the allowed travel.
        if pump * x > 0.0 {
            pump *= (1.0 - (x / self.rail_limit).powi(2)).max(0.0);
        }
        // Centring: spring/damper, stiffening near the ends of the allowed travel.
        let edge = (x.abs() / self.rail_limit).min(1.5);
        let stiff = 1.0 + self.cfg.edge_stiffening * edge.powi(4);
        let mut centre = -self.cfg.k_x * stiff * x - self.cfg.k_v * s[2];
        // Cart speed limit (0.8 m/s).
        let vmax = 0.8;
        if s[2].abs() > vmax {
            centre -= 20.0 * (s[2] - vmax * s[2].signum());
        }
        let mut a = pump + centre;
        // Never accelerate further toward an end once close to it.
        if x.abs() > self.rail_limit && a * x > 0.0 {
            a = 0.0;
        }
        let a = a.clamp(-1.6 * self.cfg.a_max, 1.6 * self.cfg.a_max);
        let f = force_for_accel(model, s, a);
        (force_to_pwm(model, f, self.cfg.pwm_limit), a)
    }

    /// Close enough to upright to hand over to the LQR.
    pub fn can_catch(&self, model: &PlantModel, s: &State5) -> bool {
        let e = model.energy(s[1], s[3]) / model.mgl();
        wrap_pi(s[1]).abs() < self.cfg.catch_angle
            && s[3].abs() < self.cfg.catch_rate
            && e.abs() < self.cfg.catch_energy
            && s[2].abs() < self.cfg.catch_cart_speed
            && (s[0] + 0.3 * s[2]).abs() < self.rail_limit
    }
}

/// PD position control of the cart, ignoring the rod (homing, centring, calibration).
#[derive(Debug, Clone, Copy)]
pub struct CartPositioner {
    pub kp: f64,
    pub kd: f64,
    pub pwm_limit: f64,
}

impl Default for CartPositioner {
    fn default() -> Self {
        Self { kp: 300.0, kd: 10.0, pwm_limit: 450.0 }
    }
}

impl CartPositioner {
    pub fn step(&self, model: &PlantModel, x: f64, v: f64, target: f64) -> f64 {
        let e = target - x;
        let mut f = self.kp * e - self.kd * v;
        if v.abs() < 0.02 && e.abs() > 0.0015 {
            // Stuck short of the target: the P term alone is below static friction there.
            f += model.f_static * 1.1 * e.signum();
        } else {
            let fc = if f >= 0.0 { model.fc_pos } else { model.fc_neg };
            f += fc * f.tanh();
        }
        force_to_pwm(model, f, self.pwm_limit)
    }

    pub fn arrived(x: f64, v: f64, target: f64) -> bool {
        (x - target).abs() < 0.004 && v.abs() < 0.01
    }
}

/// Active damping of the hanging rod (cart moves with the swing to drain energy).
pub fn damp_hanging(model: &PlantModel, s: &State5, gain: f64) -> f64 {
    // At θ = π + φ: φ̈ = -ω0²φ + (ω0²/g)ẍ. Choose ẍ = -c·φ̇ to add damping, plus centring.
    let a = -gain * s[3] * G / model.omega0().powi(2) - 20.0 * s[0] - 6.0 * s[2];
    let f = force_for_accel(model, s, a.clamp(-6.0, 6.0));
    force_to_pwm(model, f, 500.0)
}
