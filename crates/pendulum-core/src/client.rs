//! Client-side state shared by the CLI and GUI: everything a UI needs to show,
//! rebuilt from the server message stream.

use crate::calibration::CalReport;
use crate::net::{Level, ServerMsg, Session, Status, Telemetry};
use std::collections::VecDeque;

#[derive(Debug, Clone)]
pub struct EventLine {
    pub t: f64,
    pub level: Level,
    pub text: String,
}

pub struct ClientState {
    pub server: Option<String>,
    pub backend: Option<String>,
    pub status: Option<Status>,
    pub last: Option<Telemetry>,
    /// Telemetry history (bounded by `history_secs`).
    pub history: VecDeque<Telemetry>,
    pub history_secs: f64,
    pub events: VecDeque<EventLine>,
    pub calibration: Option<CalReport>,
    pub received: u64,
}

impl Default for ClientState {
    fn default() -> Self {
        Self {
            server: None,
            backend: None,
            status: None,
            last: None,
            history: VecDeque::new(),
            history_secs: 20.0,
            events: VecDeque::new(),
            calibration: None,
            received: 0,
        }
    }
}

impl ClientState {
    pub fn ingest(&mut self, m: &ServerMsg) {
        self.received += 1;
        match m {
            ServerMsg::Hello { server, backend, .. } => {
                self.server = Some(server.clone());
                self.backend = Some(backend.clone());
            }
            ServerMsg::Telemetry(t) => {
                // A restarted engine resets time: drop stale history.
                if self.last.as_ref().is_some_and(|l| t.t + 1.0 < l.t) {
                    self.history.clear();
                }
                self.history.push_back(t.clone());
                while self.history.front().is_some_and(|f| f.t < t.t - self.history_secs) {
                    self.history.pop_front();
                }
                self.last = Some(t.clone());
            }
            ServerMsg::Status(s) => {
                self.backend.get_or_insert_with(|| s.backend.clone());
                self.status = Some((**s).clone());
            }
            ServerMsg::Event { t, level, text } => {
                self.events.push_back(EventLine { t: *t, level: *level, text: text.clone() });
                while self.events.len() > 200 {
                    self.events.pop_front();
                }
            }
            ServerMsg::Calibration(r) => self.calibration = Some((**r).clone()),
        }
    }

    /// Drain everything pending on a session. Returns how many messages arrived.
    pub fn poll(&mut self, s: &dyn Session) -> usize {
        let mut n = 0;
        while let Some(m) = s.try_recv() {
            self.ingest(&m);
            n += 1;
        }
        n
    }

    /// Measured telemetry rate over the history window [Hz].
    pub fn rate(&self) -> f64 {
        match (self.history.front(), self.history.back()) {
            (Some(a), Some(b)) if b.t > a.t => (self.history.len() - 1) as f64 / (b.t - a.t),
            _ => 0.0,
        }
    }
}
