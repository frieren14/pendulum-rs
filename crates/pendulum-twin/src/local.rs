//! Run the engine against the twin in-process, in real time, behind a
//! [`LocalSession`] — the simulation mode used by the GUI and CLI. It is the
//! same engine the Pi runs; only the byte link is the emulated board.

use crate::{make, SharedTwin, TwinParams};
use pendulum_core::clock::{RealClock, SharedClock};
use pendulum_core::config::{Calibration, Config};
use pendulum_core::net::{Hub, LocalSession, ServerMsg, PROTOCOL_VERSION};
use pendulum_core::Engine;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc};
use std::thread::JoinHandle;

pub struct LocalSim {
    pub session: LocalSession,
    pub twin: SharedTwin,
    pub clock: SharedClock,
    shutdown: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl LocalSim {
    /// Start a real-time simulation. `calibration` lets a GUI keep its
    /// calibration across twin restarts (pass `None` to start uncalibrated).
    pub fn start(params: TwinParams, cfg: Config, calibration: Option<Calibration>, decimation: u32) -> Self {
        let clock: SharedClock = Arc::new(RealClock::new());
        let (twin, link) = make(params, clock.clone());
        let hub = Hub::new();
        let rx = hub.subscribe(decimation, 8192);
        let (cmd_tx, cmd_rx) = mpsc::channel();
        let label = format!("simulation (twin seed {})", params.seed);
        hub.publish(ServerMsg::Hello { protocol: PROTOCOL_VERSION, server: "in-process engine".into(), backend: label.clone() });
        let mut engine = Engine::new(cfg, Box::new(link), clock.clone(), hub, cmd_rx, calibration, None);
        let shutdown = engine.shutdown.clone();
        let thread = std::thread::Builder::new()
            .name("sim-engine".into())
            .spawn(move || engine.run())
            .expect("spawn engine");
        Self { session: LocalSession { cmd: cmd_tx, rx, label }, twin, clock, shutdown, thread: Some(thread) }
    }
}

impl Drop for LocalSim {
    fn drop(&mut self) {
        self.shutdown.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}
