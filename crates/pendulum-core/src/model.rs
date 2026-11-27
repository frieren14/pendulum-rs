//! Controller-side plant model of the ACROME linear inverted pendulum.
//!
//! Conventions (used everywhere in this workspace):
//! * `x`  cart position [m], positive in the direction a positive PWM drives the cart.
//! * `θ`  rod angle [rad], 0 = upright, positive tilts the rod tip toward +x, π = hanging.
//! * `F`  actuator (belt) force on the cart [N], a lagged version of `force_per_pwm * pwm`.
//!
//! Default numbers are the hardware-identified values published for a real
//! ACROME unit (NUS sim-to-real project, `calibrated_sim/v1_params.m`, 2026):
//! cart 0.4719 kg, rod 0.1679 kg (8 mm steel, 425 mm), COM 0.2125 m,
//! J_com 0.00238 kg m² (free-swing period 1.060 s), cart viscous 34.04 N s/m,
//! Coulomb 1.445/1.532 N, static 2.0 N, actuator 1.647/42 N per PWM unit with
//! a 4.57 Hz first-order lag. They agree with ACROME's spec sheet: full PWM
//! gives ~(39.2-1.5)/34 ≈ 1.1 m/s, vs. the listed 1000 mm/s max speed.

use serde::{Deserialize, Serialize};

pub const G: f64 = 9.81;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PlantModel {
    /// Cart (carriage + pivot hub) mass [kg].
    pub m_cart: f64,
    /// Rod mass [kg].
    pub m_pend: f64,
    /// Pivot to rod centre of mass [m].
    pub l_com: f64,
    /// Rod inertia about its centre of mass [kg m²].
    pub j_com: f64,
    /// Cart viscous friction with the driver enabled (includes motor back-EMF) [N s/m].
    pub b_cart: f64,
    /// Cart viscous friction with the driver disabled or unpowered [N s/m].
    pub b_cart_off: f64,
    /// Cart Coulomb and static friction with the driver disabled or unpowered [N]: the
    /// cart then has to back-drive the belt, gearbox and motor. Not measured; chosen so a
    /// freely swinging rod (peak sideways force ≈3.8 N when falling from upright) does not
    /// move the cart, as observed on the real unit.
    pub fc_off: f64,
    pub f_static_off: f64,
    /// Coulomb friction moving in +x / -x [N].
    pub fc_pos: f64,
    pub fc_neg: f64,
    /// Static (breakaway) friction [N].
    pub f_static: f64,
    /// Steady-state actuator force per PWM unit (PWM is ±1000) [N].
    pub force_per_pwm: f64,
    /// Actuator first-order lag time constant [s].
    pub act_tau: f64,
    /// Actuator pure delay inside the board/motor, NOT counting the host's
    /// one-tick command pipeline and UART time (the engine accounts for those) [s].
    pub act_delay: f64,
    /// Pivot viscous friction [N m s/rad].
    pub b_pivot: f64,
    /// Pivot Coulomb friction [N m].
    pub tc_pivot: f64,
    /// Delay of the rod-angle measurement [s].
    pub angle_delay: f64,
}

impl Default for PlantModel {
    fn default() -> Self {
        Self {
            m_cart: 0.4719,
            m_pend: 0.1679,
            l_com: 0.2125,
            j_com: 0.00238,
            b_cart: 34.04,
            b_cart_off: 9.2,
            fc_off: 3.5,
            f_static_off: 5.0,
            fc_pos: 1.445,
            fc_neg: 1.532,
            // Published fit hit its 2.0 N bound; their slow-ramp breakaway was 60-120 PWM (2.4-4.7 N).
            f_static: 3.0,
            force_per_pwm: 1.647 / 42.0,
            act_tau: 1.0 / (2.0 * std::f64::consts::PI * 4.57),
            act_delay: 0.001,
            b_pivot: 0.0006,
            tc_pivot: 0.00095,
            angle_delay: 0.019,
        }
    }
}

/// State used by estimator and controllers: [x, θ, ẋ, θ̇, F].
pub type State5 = [f64; 5];

impl PlantModel {
    pub fn j_pivot(&self) -> f64 {
        self.j_com + self.m_pend * self.l_com * self.l_com
    }

    /// Small-angle natural frequency of the hanging rod with the cart held still.
    pub fn omega0(&self) -> f64 {
        (self.m_pend * G * self.l_com / self.j_pivot()).sqrt()
    }

    /// Mechanical energy of the rod relative to upright-at-rest (0 = upright, -2mgl = hanging).
    pub fn energy(&self, theta: f64, omega: f64) -> f64 {
        0.5 * self.j_pivot() * omega * omega + self.m_pend * G * self.l_com * (theta.cos() - 1.0)
    }

    pub fn mgl(&self) -> f64 {
        self.m_pend * G * self.l_com
    }

    /// Smooth Coulomb cart friction used for estimation and linear design (driver on).
    pub fn cart_friction(&self, v: f64) -> f64 {
        self.cart_friction_mode(v, true)
    }

    pub fn cart_friction_mode(&self, v: f64, enabled: bool) -> f64 {
        let s = (v / 0.01).tanh();
        if !enabled {
            return self.fc_off * s;
        }
        if s >= 0.0 {
            self.fc_pos * s
        } else {
            self.fc_neg * s
        }
    }

    /// Continuous dynamics. `pwm_eff` is the PWM currently acting on the
    /// actuator (after delays); `enabled` selects the friction model.
    /// `coulomb` = include Coulomb terms (off for linearisation).
    pub fn deriv(&self, s: &State5, pwm_eff: f64, enabled: bool, coulomb: bool) -> State5 {
        let [_x, th, v, w, f] = *s;
        let (sn, c) = th.sin_cos();
        let ml = self.m_pend * self.l_com;
        let m11 = self.m_cart + self.m_pend;
        let m12 = ml * c;
        let m22 = self.j_com + ml * self.l_com;
        let b = if enabled { self.b_cart } else { self.b_cart_off };
        let fric = if coulomb { self.cart_friction_mode(v, enabled) } else { 0.0 };
        let tpiv = if coulomb { self.tc_pivot * (w / 0.01).tanh() } else { 0.0 };
        let force = if enabled { f } else { 0.0 };
        let f1 = force - b * v - fric + ml * w * w * sn;
        let f2 = ml * G * sn - self.b_pivot * w - tpiv;
        let det = m11 * m22 - m12 * m12;
        let xdd = (m22 * f1 - m12 * f2) / det;
        let tdd = (m11 * f2 - m12 * f1) / det;
        let target = if enabled { self.force_per_pwm * pwm_eff } else { 0.0 };
        let fd = (target - f) / self.act_tau.max(1e-4);
        [v, w, xdd, tdd, fd]
    }

    /// RK4 step of length `dt` with constant input.
    pub fn step(&self, s: &State5, pwm_eff: f64, enabled: bool, dt: f64, coulomb: bool) -> State5 {
        let add = |a: &State5, k: &State5, h: f64| -> State5 {
            let mut o = *a;
            for i in 0..5 {
                o[i] += h * k[i];
            }
            o
        };
        let k1 = self.deriv(s, pwm_eff, enabled, coulomb);
        let k2 = self.deriv(&add(s, &k1, dt / 2.0), pwm_eff, enabled, coulomb);
        let k3 = self.deriv(&add(s, &k2, dt / 2.0), pwm_eff, enabled, coulomb);
        let k4 = self.deriv(&add(s, &k3, dt), pwm_eff, enabled, coulomb);
        let mut o = *s;
        for i in 0..5 {
            o[i] += dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        }
        o
    }

    /// Linearisation about upright equilibrium. Input is the *commanded force*
    /// `F_cmd = force_per_pwm * pwm` [N] so LQR weights read in physical units.
    /// Returns (A 5x5, B 5x1) row-major.
    pub fn linearize_upright(&self) -> ([[f64; 5]; 5], [f64; 5]) {
        let eps = 1e-6;
        let s0 = [0.0; 5];
        let f0 = self.deriv(&s0, 0.0, true, false);
        let mut a = [[0.0; 5]; 5];
        for j in 0..5 {
            let mut s = s0;
            s[j] += eps;
            let fj = self.deriv(&s, 0.0, true, false);
            for i in 0..5 {
                a[i][j] = (fj[i] - f0[i]) / eps;
            }
        }
        let du = 1.0; // 1 N commanded
        let fu = self.deriv(&s0, du / self.force_per_pwm, true, false);
        let mut b = [0.0; 5];
        for i in 0..5 {
            b[i] = (fu[i] - f0[i]) / du;
        }
        (a, b)
    }
}

/// Wrap to (-π, π].
pub fn wrap_pi(a: f64) -> f64 {
    let tau = std::f64::consts::TAU;
    let mut r = (a + std::f64::consts::PI).rem_euclid(tau) - std::f64::consts::PI;
    if r <= -std::f64::consts::PI {
        r += tau;
    }
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn free_swing_period_matches_hardware() {
        // Published free-swing period of the real rod: 1.060 s.
        let m = PlantModel::default();
        let period = 2.0 * std::f64::consts::PI / m.omega0();
        assert!((period - 1.060).abs() < 0.01, "period {period}");
    }

    #[test]
    fn max_speed_matches_spec_sheet() {
        // ACROME spec: max speed 1000 mm/s. Steady state at full PWM:
        let m = PlantModel::default();
        let v = (m.force_per_pwm * 1000.0 - m.fc_pos) / m.b_cart;
        assert!((0.95..1.25).contains(&v), "v_max {v}");
    }

    #[test]
    fn upright_is_unstable_hanging_is_stable() {
        let m = PlantModel::default();
        let d = m.deriv(&[0.0, 0.01, 0.0, 0.0, 0.0], 0.0, true, false);
        assert!(d[3] > 0.0);
        let d = m.deriv(&[0.0, std::f64::consts::PI + 0.01, 0.0, 0.0, 0.0], 0.0, true, false);
        assert!(d[3] < 0.0);
    }

    #[test]
    fn pushing_cart_tilts_rod_backwards() {
        let m = PlantModel::default();
        let d = m.deriv(&[0.0, 0.0, 0.0, 0.0, 10.0], 0.0, true, false);
        assert!(d[2] > 0.0 && d[3] < 0.0);
    }

    #[test]
    fn wrap() {
        assert!((wrap_pi(3.0 * std::f64::consts::PI) - std::f64::consts::PI).abs() < 1e-12);
        assert!((wrap_pi(-0.5) + 0.5).abs() < 1e-12);
    }
}
