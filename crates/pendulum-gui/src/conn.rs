//! Where the GUI's data comes from: a pendulum server on the Pi (TCP) or the
//! in-process simulation (the same engine against the digital twin). Both are
//! a `Session`; the simulation additionally exposes the twin's ground truth.

use pendulum_core::config::Config;
use pendulum_core::net::{Session, TcpSession};
use pendulum_twin::local::LocalSim;
use pendulum_twin::{External, SharedTwin, TwinParams, TwinView};

pub enum Conn {
    Sim(LocalSim),
    Remote(TcpSession),
}

impl Conn {
    pub fn start_sim(params: TwinParams) -> Conn {
        Conn::Sim(LocalSim::start(params, Config::default(), None, 2))
    }

    pub fn connect(host: &str) -> Result<Conn, String> {
        TcpSession::connect(host).map(Conn::Remote).map_err(|e| format!("{host}: {e}"))
    }

    pub fn session(&self) -> &dyn Session {
        match self {
            Conn::Sim(s) => &s.session,
            Conn::Remote(r) => r,
        }
    }

    pub fn twin(&self) -> Option<&SharedTwin> {
        match self {
            Conn::Sim(s) => Some(&s.twin),
            Conn::Remote(_) => None,
        }
    }

    pub fn truth(&self) -> Option<TwinView> {
        self.twin().map(|t| t.lock().unwrap().view())
    }

    pub fn is_sim(&self) -> bool {
        matches!(self, Conn::Sim(_))
    }

    /// Sim only: change the twin's physics live.
    pub fn set_twin_params(&self, p: TwinParams) {
        if let Some(t) = self.twin() {
            t.lock().unwrap().set_params(p);
        }
    }

    /// Sim only: external pokes and the hand.
    pub fn poke(&self, e: External) {
        if let Some(t) = self.twin() {
            let mut tw = t.lock().unwrap();
            let now = tw.phys.t;
            let e = match e {
                External::TipForce { force, until } => External::TipForce { force, until: now + until },
                External::CartForce { force, until } => External::CartForce { force, until: now + until },
            };
            tw.phys.externals.push(e);
        }
    }

    pub fn set_hand(&self, hold: Option<f64>) {
        if let Some(t) = self.twin() {
            t.lock().unwrap().phys.hand = hold;
        }
    }

    /// Sim only: put the rod hanging at rest (cart stays where it is, as if steadied by hand).
    pub fn settle_rod(&self) {
        if let Some(t) = self.twin() {
            let mut tw = t.lock().unwrap();
            let th = tw.phys.s.theta;
            let k = ((th - std::f64::consts::PI) / std::f64::consts::TAU).round();
            tw.phys.s.theta = std::f64::consts::PI + k * std::f64::consts::TAU;
            tw.phys.s.omega = 0.0;
        }
    }
}
