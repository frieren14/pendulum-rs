//! Ground-truth physics of the cart-pole with stick-slip friction, actuator
//! lag/delay, end stops, a hand that can hold the rod, and random disturbances.

use crate::params::TwinParams;
use crate::rng::Rng;
use pendulum_core::model::G;
use std::collections::VecDeque;

/// Fixed integration step (10 kHz).
pub const H: f64 = 1e-4;

#[derive(Debug, Clone, Copy, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PhysState {
    pub x: f64,
    pub v: f64,
    pub theta: f64,
    pub omega: f64,
    /// Actuator force [N].
    pub force: f64,
}

#[derive(Debug, Clone, Copy)]
struct Cmd {
    t: f64,
    pwm: f64,
    enabled: bool,
}

/// External interaction (GUI pokes, a hand holding the rod).
#[derive(Debug, Clone, Copy)]
pub enum External {
    /// Horizontal force at the rod tip [N] until time `until`.
    TipForce { force: f64, until: f64 },
    /// Horizontal force on the cart [N] until `until`.
    CartForce { force: f64, until: f64 },
}

pub struct Physics {
    pub p: TwinParams,
    pub s: PhysState,
    pub t: f64,
    pub stuck: bool,
    cmds: VecDeque<Cmd>,
    hist: VecDeque<(f64, f64)>,
    dist_value: f64,
    dist_until: f64,
    pub externals: Vec<External>,
    /// Rod held by a hand at this angle (spring-damper), if any.
    pub hand: Option<f64>,
    pub endstop_hits: u64,
    in_contact: bool,
}

impl Physics {
    pub fn new(p: TwinParams, s: PhysState) -> Self {
        let mut ph = Self {
            p,
            s,
            t: 0.0,
            stuck: true,
            cmds: VecDeque::new(),
            hist: VecDeque::new(),
            dist_value: 0.0,
            dist_until: 0.0,
            externals: vec![],
            hand: None,
            endstop_hits: 0,
            in_contact: false,
        };
        ph.cmds.push_back(Cmd { t: 0.0, pwm: 0.0, enabled: false });
        ph.hist.push_back((0.0, s.theta));
        ph
    }

    /// Board applied a new command at time `t`.
    pub fn command(&mut self, t: f64, pwm: f64, enabled: bool) {
        self.cmds.push_back(Cmd { t, pwm, enabled });
        let keep = self.t - 1.0;
        while self.cmds.len() > 2 && self.cmds[1].t + self.p.plant.act_delay < keep {
            self.cmds.pop_front();
        }
    }

    fn input(&self, t: f64) -> (f64, bool) {
        let mut out = (0.0, false);
        for c in &self.cmds {
            if c.t + self.p.plant.act_delay <= t {
                out = (c.pwm, c.enabled);
            } else {
                break;
            }
        }
        out
    }

    /// Rod angle as it was `delay` seconds ago (linear interpolation).
    pub fn theta_at(&self, t: f64) -> f64 {
        let h = &self.hist;
        if t <= h[0].0 {
            return h[0].1;
        }
        let i = h.partition_point(|e| e.0 < t);
        if i >= h.len() {
            return h[h.len() - 1].1;
        }
        let (t0, a0) = h[i - 1];
        let (t1, a1) = h[i];
        a0 + (a1 - a0) * (t - t0) / (t1 - t0)
    }

    pub fn advance_to(&mut self, t_end: f64, rng: &mut Rng) {
        let mut k = 0u32;
        while self.t + H <= t_end + 1e-12 {
            self.substep(rng);
            k += 1;
            if k % 5 == 0 {
                self.hist.push_back((self.t, self.s.theta));
            }
        }
        if self.hist.back().map_or(true, |b| b.0 < self.t) {
            self.hist.push_back((self.t, self.s.theta));
        }
        while self.hist.len() > 2 && self.hist[0].0 < self.t - 0.2 {
            self.hist.pop_front();
        }
        self.externals.retain(|e| match e {
            External::TipForce { until, .. } | External::CartForce { until, .. } => *until > self.t,
        });
    }

    fn substep(&mut self, rng: &mut Rng) {
        let p = &self.p;
        let m = &p.plant;
        let (pwm, en) = self.input(self.t);
        // Actuator: first-order lag toward the PWM force; with the driver off the
        // current (and force) collapses within ~1 ms.
        let target = if en { m.force_per_pwm * pwm } else { 0.0 };
        let tau = if en { m.act_tau } else { 1e-3 };
        self.s.force += H / tau * (target - self.s.force);
        let b = if en { m.b_cart } else { m.b_cart_off };

        // Disturbance on the rod (hardware-fitted process noise, held per interval).
        // It was fitted on balancing data, i.e. with the drive running (PWM ripple,
        // belt/gear vibration); a hanging rod with the driver off does not swing by itself.
        if self.t >= self.dist_until {
            self.dist_value = if en { p.rod_disturbance * rng.normal() } else { 0.0 };
            self.dist_until = self.t + p.disturbance_hold;
        }

        let PhysState { x, v, theta, omega, force } = self.s;
        let (sn, c) = theta.sin_cos();
        let ml = m.m_pend * m.l_com;
        let jp = m.j_com + ml * m.l_com;
        let m11 = m.m_cart + m.m_pend;

        // External forces.
        let mut f_cart_ext = 0.0;
        let mut tau_ext = jp * self.dist_value;
        for e in &self.externals {
            match *e {
                External::TipForce { force, .. } => tau_ext += force * p.rod_length * c,
                External::CartForce { force, .. } => f_cart_ext += force,
            }
        }
        if let Some(target) = self.hand {
            // A firm hand: ~6 Hz, well damped.
            let k = jp * (2.0 * std::f64::consts::PI * 6.0f64).powi(2);
            let err = pendulum_core::model::wrap_pi(theta - target);
            tau_ext += -k * err - 2.0 * 0.8 * (k * jp).sqrt() * omega;
        }
        // End stops (stiff spring-damper beyond the free travel).
        let lim = p.travel / 2.0;
        let mut f_stop = 0.0;
        if x > lim {
            f_stop = -p.endstop_k * (x - lim) - p.endstop_c * v.max(0.0);
        } else if x < -lim {
            f_stop = -p.endstop_k * (x + lim) - p.endstop_c * v.min(0.0);
        }
        let contact = f_stop != 0.0;
        if contact && !self.in_contact {
            self.endstop_hits += 1;
        }
        self.in_contact = contact;

        // Pivot friction: viscous + Coulomb (smoothed over 1 mrad/s).
        let tau_rod = ml * G * sn - m.b_pivot * omega - m.tc_pivot * (omega / 1e-3).tanh() + tau_ext;
        let f_applied = force - b * v + f_stop + f_cart_ext + ml * omega * omega * sn;

        let solve = |f1: f64| -> (f64, f64) {
            let m12 = ml * c;
            let det = m11 * jp - m12 * m12;
            ((jp * f1 - m12 * tau_rod) / det, (m11 * tau_rod - m12 * f1) / det)
        };

        let (xdd, tdd);
        if self.stuck || v.abs() < 1e-5 {
            // Would the cart stay put? Friction needed for ẍ = 0:
            let tdd0 = tau_rod / jp;
            let f_req = f_applied - ml * c * tdd0;
            let breakaway = if en { m.f_static } else { m.f_static_off };
            if f_req.abs() <= breakaway {
                self.stuck = true;
                self.s.v = 0.0;
                xdd = 0.0;
                tdd = tdd0;
            } else {
                self.stuck = false;
                let fc = if !en { m.fc_off } else if f_req > 0.0 { m.fc_pos } else { m.fc_neg };
                let r = solve(f_applied - fc * f_req.signum());
                xdd = r.0;
                tdd = r.1;
            }
        } else {
            let fc = if !en { m.fc_off * v.signum() } else if v > 0.0 { m.fc_pos } else { -m.fc_neg };
            let r = solve(f_applied - fc);
            xdd = r.0;
            tdd = r.1;
        }

        let v_new = self.s.v + H * xdd;
        if !self.stuck && self.s.v != 0.0 && v_new * self.s.v < 0.0 {
            // Velocity crossed zero inside the step: stop and re-test stiction next step.
            self.s.v = 0.0;
            self.stuck = true;
        } else {
            self.s.v = v_new;
        }
        self.s.x += H * self.s.v;
        self.s.omega += H * tdd;
        self.s.theta += H * self.s.omega;
        self.t += H;
    }

    pub fn applied(&self) -> (f64, bool) {
        self.input(self.t)
    }

    /// Normalised rod energy (0 upright, -2 hanging).
    pub fn energy(&self) -> f64 {
        let m = &self.p.plant;
        m.energy(self.s.theta, self.s.omega) / m.mgl()
    }
}
