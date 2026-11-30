//! Messages between the engine (server) and clients, a fan-out hub, a TCP
//! server, and a `Session` abstraction that CLI and GUI use regardless of
//! whether the engine runs on the Pi (TCP) or in-process (simulation).
//!
//! Wire format: newline-delimited JSON over TCP (default port 7878).

use crate::calibration::CalReport;
use crate::config::{LqrConfig, SwingUpConfig};
use crate::link::LinkStats;
use crate::lqr::LqrDesign;
use crate::model::PlantModel;
use crate::protocol::BoardInfo;
use serde::{Deserialize, Serialize};
use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream, ToSocketAddrs};
use std::sync::mpsc::{self, Receiver, Sender, SyncSender, TrySendError};
use std::sync::{Arc, Mutex};
use std::time::Duration;

pub const DEFAULT_PORT: u16 = 7878;
pub const PROTOCOL_VERSION: u32 = 1;

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "cmd", rename_all = "snake_case")]
pub enum Command {
    /// Disable the motor driver immediately. Always accepted.
    Stop,
    /// Clear a fault (motor stays disabled).
    ResetFault,
    /// Enable the driver and hold zero PWM.
    Hold,
    /// Open-loop PWM for a duration (manual jog).
    Jog { pwm: f64, duration: f64 },
    /// Full calibration / system identification.
    Calibrate,
    /// Find the end stops and the centre (needed after every power cycle).
    Home,
    /// Declare the current cart position to be the centre.
    ZeroCartHere,
    /// Move the cart to a position (rod ignored).
    MoveTo { x: f64 },
    /// Swing the rod up and balance it.
    SwingUp,
    /// Balance once the rod is brought near upright (e.g. by hand).
    Catch,
    /// Gently damp the hanging rod and park the cart in the centre.
    DampDown,
    /// Cart set-point while balancing [m].
    SetCartRef { x: f64 },
    /// Open-loop PWM added on top of the balance controller for a duration (disturbance test).
    Push { pwm: f64, duration: f64 },
    SetLqr { lqr: LqrConfig },
    SetSwingUp { swingup: SwingUpConfig },
    /// Overwrite the controller's model (e.g. from the GUI) and redesign the LQR.
    SetModel { model: PlantModel },
    /// Ask for a full status message now.
    GetStatus,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ModeKind {
    Disabled,
    Hold,
    Jog,
    Calibrating,
    Homing,
    Moving,
    DampDown,
    SwingUp,
    Catch,
    Balance,
    Fault,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Telemetry {
    pub seq: u64,
    pub t: f64,
    pub mode: ModeKind,
    pub raw_angle: u16,
    pub raw_encoder: u16,
    /// Predicted state at command-effect time.
    pub x: f64,
    pub theta: f64,
    pub x_dot: f64,
    pub theta_dot: f64,
    pub force: f64,
    /// Measured cart position (no prediction).
    pub x_meas: f64,
    /// Decoded angle measurement, wrapped (no prediction, includes sensor delay).
    pub theta_meas: f64,
    pub pwm: f64,
    pub enabled: bool,
    /// Rod energy, normalised: 0 upright, -2 hanging.
    pub energy: f64,
    pub x_ref: f64,
    /// `x` is measured from the rail centre (homed, or an end stop was found while calibrating).
    #[serde(default)]
    pub located: bool,
    pub loop_dt_ms: f64,
    pub exchange_ms: f64,
    pub link_ok: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Status {
    pub backend: String,
    pub mode: ModeKind,
    pub fault: Option<String>,
    pub homed: bool,
    pub calibrated: bool,
    pub phase: Option<String>,
    pub progress: Option<f64>,
    pub rate_hz: f64,
    pub link: LinkStats,
    pub board: Option<BoardInfo>,
    pub model: PlantModel,
    pub lqr: LqrConfig,
    pub swingup: SwingUpConfig,
    pub design: Option<LqrDesign>,
    pub overruns: u64,
    pub estimator_resets: u64,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Level {
    Info,
    Warn,
    Error,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ServerMsg {
    Hello { protocol: u32, server: String, backend: String },
    Telemetry(Telemetry),
    Status(Box<Status>),
    Event { t: f64, level: Level, text: String },
    Calibration(Box<CalReport>),
}

impl ServerMsg {
    pub fn is_telemetry(&self) -> bool {
        matches!(self, ServerMsg::Telemetry(_))
    }
}

// ---------------------------------------------------------------- hub

struct Sub {
    tx: SyncSender<Arc<ServerMsg>>,
    decimation: u32,
    counter: u32,
}

/// Fan-out of engine messages. Never blocks the control loop: a slow
/// subscriber just loses telemetry samples.
#[derive(Clone, Default)]
pub struct Hub {
    subs: Arc<Mutex<Vec<Sub>>>,
}

impl Hub {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn subscribe(&self, decimation: u32, capacity: usize) -> Receiver<Arc<ServerMsg>> {
        let (tx, rx) = mpsc::sync_channel(capacity);
        self.subs.lock().unwrap().push(Sub { tx, decimation: decimation.max(1), counter: 0 });
        rx
    }

    pub fn publish(&self, msg: ServerMsg) {
        let msg = Arc::new(msg);
        let tele = msg.is_telemetry();
        let mut subs = self.subs.lock().unwrap();
        subs.retain_mut(|s| {
            if tele {
                s.counter += 1;
                if s.counter < s.decimation {
                    return true;
                }
                s.counter = 0;
            }
            !matches!(s.tx.try_send(msg.clone()), Err(TrySendError::Disconnected(_)))
        });
    }

    pub fn subscriber_count(&self) -> usize {
        self.subs.lock().unwrap().len()
    }
}

// ---------------------------------------------------------------- sessions

/// What CLI and GUI talk to.
pub trait Session: Send {
    fn send(&self, cmd: Command) -> Result<(), String>;
    /// Next message, if any (non-blocking).
    fn try_recv(&self) -> Option<Arc<ServerMsg>>;
    fn recv_timeout(&self, d: Duration) -> Option<Arc<ServerMsg>>;
    fn describe(&self) -> String;
    fn is_connected(&self) -> bool;
}

/// In-process session (GUI simulation mode, tests).
pub struct LocalSession {
    pub cmd: Sender<Command>,
    pub rx: Receiver<Arc<ServerMsg>>,
    pub label: String,
}

impl Session for LocalSession {
    fn send(&self, cmd: Command) -> Result<(), String> {
        self.cmd.send(cmd).map_err(|e| e.to_string())
    }
    fn try_recv(&self) -> Option<Arc<ServerMsg>> {
        self.rx.try_recv().ok()
    }
    fn recv_timeout(&self, d: Duration) -> Option<Arc<ServerMsg>> {
        self.rx.recv_timeout(d).ok()
    }
    fn describe(&self) -> String {
        self.label.clone()
    }
    fn is_connected(&self) -> bool {
        true
    }
}

/// TCP session to a remote server.
pub struct TcpSession {
    writer: Mutex<TcpStream>,
    rx: Receiver<Arc<ServerMsg>>,
    addr: String,
    alive: Arc<std::sync::atomic::AtomicBool>,
}

impl TcpSession {
    pub fn connect(addr: &str) -> std::io::Result<Self> {
        let addr_s = if addr.contains(':') { addr.to_string() } else { format!("{addr}:{DEFAULT_PORT}") };
        let sa = addr_s
            .to_socket_addrs()?
            .next()
            .ok_or_else(|| std::io::Error::new(std::io::ErrorKind::NotFound, "no address"))?;
        let stream = TcpStream::connect_timeout(&sa, Duration::from_secs(3))?;
        stream.set_nodelay(true)?;
        let reader = stream.try_clone()?;
        let (tx, rx) = mpsc::sync_channel(4096);
        let alive = Arc::new(std::sync::atomic::AtomicBool::new(true));
        let alive2 = alive.clone();
        std::thread::Builder::new().name("tcp-session-rx".into()).spawn(move || {
            let r = BufReader::new(reader);
            for line in r.lines() {
                let Ok(line) = line else { break };
                if let Ok(m) = serde_json::from_str::<ServerMsg>(&line) {
                    // Drop telemetry if the UI is behind; keep everything else.
                    let m = Arc::new(m);
                    if tx.try_send(m.clone()).is_err() && !m.is_telemetry() && tx.send(m).is_err() {
                        break;
                    }
                }
            }
            alive2.store(false, std::sync::atomic::Ordering::SeqCst);
        })?;
        Ok(Self { writer: Mutex::new(stream), rx, addr: addr_s, alive })
    }
}

impl Session for TcpSession {
    fn send(&self, cmd: Command) -> Result<(), String> {
        let mut line = serde_json::to_string(&cmd).map_err(|e| e.to_string())?;
        line.push('\n');
        self.writer.lock().unwrap().write_all(line.as_bytes()).map_err(|e| e.to_string())
    }
    fn try_recv(&self) -> Option<Arc<ServerMsg>> {
        self.rx.try_recv().ok()
    }
    fn recv_timeout(&self, d: Duration) -> Option<Arc<ServerMsg>> {
        self.rx.recv_timeout(d).ok()
    }
    fn describe(&self) -> String {
        format!("tcp://{}", self.addr)
    }
    fn is_connected(&self) -> bool {
        self.alive.load(std::sync::atomic::Ordering::SeqCst)
    }
}

// ---------------------------------------------------------------- tcp server

/// Accept clients forever: stream hub messages out, forward commands in.
/// `hello` is sent first to each client.
pub fn serve_tcp(bind: &str, hub: Hub, cmd_tx: Sender<Command>, hello: ServerMsg, decimation: u32) -> std::io::Result<()> {
    let listener = TcpListener::bind(bind)?;
    for stream in listener.incoming() {
        let Ok(stream) = stream else { continue };
        let _ = stream.set_nodelay(true);
        let hub = hub.clone();
        let cmd_tx = cmd_tx.clone();
        let hello = hello.clone();
        std::thread::spawn(move || {
            let peer = stream.peer_addr().map(|a| a.to_string()).unwrap_or_default();
            let rx = hub.subscribe(decimation, 2048);
            let Ok(reader) = stream.try_clone() else { return };
            let _ = cmd_tx.send(Command::GetStatus);
            // reader thread
            let cmd_tx2 = cmd_tx.clone();
            std::thread::spawn(move || {
                for line in BufReader::new(reader).lines() {
                    let Ok(line) = line else { break };
                    match serde_json::from_str::<Command>(&line) {
                        Ok(c) => {
                            if cmd_tx2.send(c).is_err() {
                                break;
                            }
                        }
                        Err(e) => eprintln!("[{peer}] bad command {line:?}: {e}"),
                    }
                }
            });
            let mut w = std::io::BufWriter::new(stream);
            let send = |w: &mut std::io::BufWriter<TcpStream>, m: &ServerMsg| -> std::io::Result<()> {
                serde_json::to_writer(&mut *w, m)?;
                w.write_all(b"\n")
            };
            if send(&mut w, &hello).is_err() {
                return;
            }
            while let Ok(m) = rx.recv() {
                if send(&mut w, &m).is_err() {
                    break;
                }
                // Flush when the queue is drained to batch bursts.
                let mut ok = true;
                while let Ok(m) = rx.try_recv() {
                    if send(&mut w, &m).is_err() {
                        ok = false;
                        break;
                    }
                }
                if !ok || w.flush().is_err() {
                    break;
                }
            }
        });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn command_json_shape() {
        let s = serde_json::to_string(&Command::Jog { pwm: 100.0, duration: 0.5 }).unwrap();
        assert_eq!(s, r#"{"cmd":"jog","pwm":100.0,"duration":0.5}"#);
        let c: Command = serde_json::from_str(r#"{"cmd":"swing_up"}"#).unwrap();
        assert_eq!(c, Command::SwingUp);
    }

    #[test]
    fn hub_decimates_telemetry_only() {
        let hub = Hub::new();
        let rx = hub.subscribe(3, 100);
        let t = Telemetry {
            seq: 0,
            t: 0.0,
            mode: ModeKind::Disabled,
            raw_angle: 0,
            raw_encoder: 0,
            x: 0.0,
            theta: 0.0,
            x_dot: 0.0,
            theta_dot: 0.0,
            force: 0.0,
            x_meas: 0.0,
            theta_meas: 0.0,
            pwm: 0.0,
            enabled: false,
            energy: 0.0,
            x_ref: 0.0,
            located: false,
            loop_dt_ms: 0.0,
            exchange_ms: 0.0,
            link_ok: true,
        };
        for _ in 0..9 {
            hub.publish(ServerMsg::Telemetry(t.clone()));
        }
        hub.publish(ServerMsg::Event { t: 0.0, level: Level::Info, text: "x".into() });
        let n = rx.try_iter().count();
        assert_eq!(n, 4);
    }
}
