//! pendulum-gui: live view and control of the ACROME linear inverted pendulum,
//! connected to the Pi server or running a full simulation (same engine,
//! digital twin of board + rig) with calibration.
//!
//! Headless: `pendulum-gui --snap out.png --scene demo` renders the balancing
//! demo scene (see `demo.rs`).

mod conn;
mod demo;
mod draw;
mod view;

use conn::Conn;
use pendulum_core::client::ClientState;
use pendulum_core::config::LqrConfig;
use pendulum_core::net::{Command, ModeKind};
use pendulum_twin::{TwinParams, TwinView};
use rune::{AppSpec, KeyEvent, Tx, Waker};

pub struct App {
    pub dark: bool,
    /// 0 = simulation, 1 = Raspberry Pi.
    pub source: usize,
    pub host: rune::TextEdit,
    pub conn: Option<Conn>,
    pub client: ClientState,
    pub error: Option<String>,
    /// Our rig: what the simulation and its sliders start from.
    pub base: TwinParams,
    /// Physical truth of the simulated unit (editable).
    pub twin: TwinParams,
    pub spread: f32,
    pub unit: u64,
    pub truth: Option<TwinView>,
    pub hand: bool,
    pub lqr: LqrConfig,
    pub lqr_dirty: bool,
    pub cart_ref: f32,
    pub window_s: f64,
    /// Twin parameters at the time of the last calibration (for the comparison table).
    pub calibrated_against: Option<TwinParams>,
    pub demo: Option<&'static str>,
    /// Collapsible panels (closed by default so the common controls fit on screen).
    pub show_lqr: bool,
    pub show_physics: bool,
}

impl Default for App {
    fn default() -> Self {
        let base = conn::load_rig();
        Self {
            base,
            dark: true,
            source: 0,
            host: rune::TextEdit::new("raspberrypi.local:7878"),
            conn: None,
            client: ClientState::default(),
            error: None,
            twin: base,
            spread: 0.15,
            unit: 1,
            truth: None,
            hand: false,
            lqr: LqrConfig::default(),
            lqr_dirty: false,
            cart_ref: 0.0,
            window_s: 10.0,
            calibrated_against: None,
            demo: None,
            show_lqr: false,
            show_physics: false,
        }
    }
}

impl App {
    pub fn send(&mut self, c: Command) {
        if matches!(c, Command::Calibrate) {
            self.calibrated_against = Some(self.twin);
        }
        if let Some(conn) = &self.conn {
            if let Err(e) = conn.session().send(c) {
                self.error = Some(format!("send failed: {e}"));
            }
        }
    }

    pub fn start_sim(&mut self) {
        self.conn = None; // drop (and stop) any previous engine first
        self.client = ClientState::default();
        self.hand = false;
        self.calibrated_against = None;
        self.error = None;
        self.demo = None;
        self.conn = Some(Conn::start_sim(self.twin));
    }

    /// The connected rig's identified physics, if its calibration was really measured (a server that
    /// could not identify the cart reports the published motor).
    pub fn rig_physics(&self) -> Option<TwinParams> {
        let st = self.client.status.as_ref()?;
        let nominal = pendulum_core::PlantModel::default().force_per_pwm;
        if self.source != 1 || self.conn.is_none() || !st.calibrated || (st.model.force_per_pwm / nominal - 1.0).abs() < 1e-9 {
            return None;
        }
        let mut p = TwinParams::our_rig(&conn::deployed_config());
        p.plant = st.model;
        // Breakaway friction cannot be below the running friction.
        p.plant.f_static = p.plant.f_static.max(p.plant.fc_pos).max(p.plant.fc_neg);
        Some(p)
    }

    /// Simulate the connected rig, now and the next time the GUI starts. Motor off only: this
    /// disconnects, taking this window's STOP button with it.
    pub fn simulate_rig(&mut self) {
        if self.mode() != ModeKind::Disabled {
            return;
        }
        if let Some(p) = self.rig_physics() {
            conn::save_rig(&p.plant);
            self.base = p;
            self.twin = p;
            self.source = 0;
            self.start_sim();
        }
    }

    pub fn new_unit(&mut self) {
        self.unit += 1;
        self.twin = self.base.randomized(self.spread as f64, self.unit);
        self.start_sim();
    }

    pub fn connect(&mut self) {
        self.conn = None;
        self.client = ClientState::default();
        self.demo = None;
        match Conn::connect(self.host.text.trim()) {
            Ok(c) => {
                self.error = None;
                self.conn = Some(c);
            }
            Err(e) => self.error = Some(e),
        }
    }

    pub fn disconnect(&mut self) {
        self.conn = None;
        self.client = ClientState::default();
        self.truth = None;
    }

    pub fn mode(&self) -> ModeKind {
        self.client.last.as_ref().map(|t| t.mode).or(self.client.status.as_ref().map(|s| s.mode)).unwrap_or(ModeKind::Disabled)
    }
}

fn poll(s: &mut App, _t: f64, _tx: &mut Tx) -> bool {
    let Some(c) = &s.conn else { return false };
    let n = s.client.poll(c.session());
    let truth = c.truth();
    let changed = n > 0 || truth != s.truth;
    s.truth = truth;
    if let (false, Some(st)) = (s.lqr_dirty, &s.client.status) {
        s.lqr = st.lqr;
    }
    if !c.session().is_connected() {
        s.error = Some("connection lost".into());
        s.conn = None;
        return true;
    }
    changed
}

fn setup(_s: &mut App, waker: Waker) {
    // Telemetry arrives continuously (125 Hz); wake the UI at display rate.
    std::thread::Builder::new()
        .name("ui-pump".into())
        .spawn(move || loop {
            std::thread::sleep(std::time::Duration::from_millis(16));
            waker();
        })
        .expect("spawn pump");
}

fn on_key(s: &mut App, ev: &KeyEvent, tx: &mut Tx) -> bool {
    use rune::Key;
    if tx.focused().is_some() {
        return false; // typing in a field
    }
    let cmd = match &ev.key {
        Key::Escape => Command::Stop,
        Key::Text(t) if t == " " => Command::Stop,
        Key::Text(t) if t == "s" => Command::SwingUp,
        Key::Text(t) if t == "c" => Command::Catch,
        Key::Text(t) if t == "d" => Command::DampDown,
        Key::Left => Command::Jog { pwm: -250.0, duration: 0.15 },
        Key::Right => Command::Jog { pwm: 250.0, duration: 0.15 },
        _ => return false,
    };
    s.send(cmd);
    true
}

fn init() -> App {
    let mut a = App::default();
    a.start_sim();
    a
}

fn main() {
    rune::run(AppSpec::<App> {
        scenes: &[("demo", demo::balancing), ("swing", demo::swinging), ("calibrated", demo::calibrated), ("light", demo::light), ("uncalibrated", demo::uncalibrated), ("stop_right", demo::stop_right), ("stop_left", demo::stop_left)],
        min_size: Some((1100.0, 720.0)),
        setup: Some(setup),
        poll: Some(poll),
        on_key: Some(on_key),
        ..AppSpec::new("Pendulum", (1440.0, 900.0), init, view::view)
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use pendulum_core::net::ServerMsg;
    use rune::{Env, Runtime};
    use std::time::Duration;

    #[test]
    fn simulate_rig_needs_a_measured_idle_rig() {
        let mut app = init();
        std::thread::sleep(Duration::from_millis(400));
        app.client.poll(app.conn.as_ref().unwrap().session());
        let mut st = app.client.status.clone().expect("status");
        app.source = 1;
        assert!(app.rig_physics().is_none(), "uncalibrated");
        st.calibrated = true;
        st.model.force_per_pwm = pendulum_core::PlantModel::default().force_per_pwm;
        app.client.ingest(&ServerMsg::Status(Box::new(st.clone())));
        assert!(app.rig_physics().is_none(), "published motor, not measured");
        st.model.force_per_pwm = 0.02;
        st.model.fc_pos = 5.2;
        app.client.ingest(&ServerMsg::Status(Box::new(st)));
        assert_eq!(app.rig_physics().expect("measured").plant.f_static, 5.2);
        let mut t = app.client.last.clone().expect("telemetry");
        t.mode = ModeKind::Balance;
        app.client.ingest(&ServerMsg::Telemetry(t.clone()));
        app.simulate_rig();
        assert_eq!(app.source, 1, "motor on");
        t.mode = ModeKind::Disabled;
        app.client.ingest(&ServerMsg::Telemetry(t));
        app.simulate_rig();
        assert_eq!((app.source, app.twin.plant.fc_pos, app.base.plant.fc_pos), (0, 5.2, 5.2));
    }

    /// The real GUI state and view against a live, real-time simulation:
    /// telemetry flows in through `poll`, and pressing STOP reaches the engine.
    #[test]
    fn live_simulation_and_stop_button() {
        let mut app = init();
        app.send(Command::Hold);
        std::thread::sleep(Duration::from_millis(600));
        let n = app.client.poll(app.conn.as_ref().unwrap().session());
        assert!(n > 20, "only {n} messages after 0.6 s");
        assert_eq!(app.mode(), ModeKind::Hold);
        let env = Env { system_dark: true, scale: 1.0 };
        let mut rt = Runtime::new(app, view::view, (1440.0, 900.0), env);
        rt.frame(0.0);
        let (x, y) = rt.find("stop").expect("stop button");
        rt.pointer_down(x, y);
        rt.pointer_up(x, y);
        rt.frame(1.0 / 60.0);
        std::thread::sleep(Duration::from_millis(200));
        let s = &mut rt.state;
        s.client.poll(s.conn.as_ref().unwrap().session());
        assert_eq!(s.mode(), ModeKind::Disabled, "STOP did not reach the engine");
        assert!(s.conn.as_ref().unwrap().truth().is_some_and(|t| !t.enabled));
    }
}
