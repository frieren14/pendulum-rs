//! Digital twin of the ACROME linear inverted pendulum + controller board.
//!
//! The twin is exposed to the engine as a [`ByteLink`]: it receives the same
//! 9-byte command frames the real board does, parses them like firmware
//! (header resync, CRC check, enable / encoder-reset bits, PWM clamp), and
//! answers with 10-byte replies whose bytes become readable at the instants
//! 115200-baud 8N1 would deliver them. Between frames, physics is integrated
//! at 10 kHz on the shared clock. Sensor readings are generated the way the
//! hardware does: delayed, noisy, drifting, quantised 12-bit rod angle and a
//! wrapping 16-bit cart encoder.

pub mod params;
pub mod physics;
pub mod rng;

pub use params::TwinParams;
pub use physics::{External, PhysState, Physics};

use pendulum_core::clock::SharedClock;
use pendulum_core::link::ByteLink;
use pendulum_core::protocol::{self, CommandFrame, ReplyFrame};
use rng::Rng;
use std::collections::VecDeque;
use std::io;
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// Snapshot for visualisation ("ground truth").
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TwinView {
    pub t: f64,
    pub state: PhysState,
    pub pwm: f64,
    pub enabled: bool,
    pub energy: f64,
    pub angle_drift: f64,
    pub raw_angle: u16,
    pub raw_encoder: u16,
    pub hand: Option<f64>,
    pub frames: u64,
    pub endstop_hits: u64,
}

pub struct Twin {
    pub phys: Physics,
    rng: Rng,
    // board state
    enc_offset: i64,
    rx: Vec<u8>,
    tx: VecDeque<(f64, u8)>,
    drift: f64,
    drift_t: f64,
    last_valid_cmd: f64,
    enabled: bool,
    pwm: f64,
    frames: u64,
    last_raw: (u16, u16),
}

impl Twin {
    pub fn new(p: TwinParams) -> Self {
        let s = PhysState { x: p.x0, v: 0.0, theta: p.theta0, omega: 0.0, force: 0.0 };
        let mut rng = Rng::new(p.seed);
        let drift = p.angle.drift_std * rng.normal();
        // Choose the encoder offset so the counter reads `initial_counts` at power-up.
        let raw0 = (p.encoder.sign * p.x0 * p.encoder.counts_per_m).round() as i64;
        let enc_offset = p.encoder.initial_counts as i64 - raw0;
        Self {
            phys: Physics::new(p, s),
            rng,
            enc_offset,
            rx: vec![],
            tx: VecDeque::new(),
            drift,
            drift_t: 0.0,
            last_valid_cmd: 0.0,
            enabled: false,
            pwm: 0.0,
            frames: 0,
            last_raw: (0, 0),
        }
    }

    pub fn params(&self) -> &TwinParams {
        &self.phys.p
    }

    /// Change physical parameters on the fly (keeps state and installation).
    pub fn set_params(&mut self, p: TwinParams) {
        self.phys.p = p;
    }

    pub fn view(&self) -> TwinView {
        TwinView {
            t: self.phys.t,
            state: self.phys.s,
            pwm: self.pwm,
            enabled: self.enabled,
            energy: self.phys.energy(),
            angle_drift: self.drift,
            raw_angle: self.last_raw.0,
            raw_encoder: self.last_raw.1,
            hand: self.phys.hand,
            frames: self.frames,
            endstop_hits: self.phys.endstop_hits,
        }
    }

    fn advance(&mut self, t: f64) {
        let wd = self.phys.p.board.watchdog_ms;
        if wd > 0.0 && self.enabled && t - self.last_valid_cmd > wd * 1e-3 {
            let tw = self.last_valid_cmd + wd * 1e-3;
            self.phys.advance_to(tw, &mut self.rng);
            self.enabled = false;
            self.phys.command(tw, 0.0, false);
        }
        self.phys.advance_to(t, &mut self.rng);
    }

    fn sample(&mut self, t: f64) -> ReplyFrame {
        let a = self.phys.p.angle;
        // Angle-zero drift (OU process).
        let dt = (t - self.drift_t).max(0.0);
        if a.drift_tau > 0.0 && dt > 0.0 {
            let k = (-dt / a.drift_tau).exp();
            self.drift = self.drift * k + a.drift_std * (1.0 - k * k).sqrt() * self.rng.normal();
        }
        self.drift_t = t;
        let theta = self.phys.theta_at(t - a.delay);
        let meas = theta - std::f64::consts::PI + self.drift + 0.5 * (1.0 + theta.cos()) * a.upright_error + a.noise_std * self.rng.normal();
        let cpr = a.counts_per_rev;
        let mut raw = (a.hang_raw + a.sign * meas * cpr / std::f64::consts::TAU).round().rem_euclid(cpr);
        if a.dead_zone_deg > 0.0 {
            // Dead band centred on the reading opposite the hanging position's wiper start.
            let dz = a.dead_zone_deg / 360.0 * cpr;
            if raw > cpr - dz {
                raw = cpr - 1.0;
            }
        }
        if a.wrap_glitch > 0.0 && (raw < a.wrap_glitch || raw > cpr - a.wrap_glitch) {
            raw = (cpr * self.rng.uniform()).floor();
        }
        let e = self.phys.p.encoder;
        let flicker = if self.enabled && e.flicker > 0.0 { e.flicker * (2.0 * self.rng.uniform() - 1.0) } else { 0.0 };
        let counts = (e.sign * self.phys.s.x * e.counts_per_m + flicker).round() as i64 + self.enc_offset;
        let pos = (raw as u16).min(4095);
        let enc = counts.rem_euclid(65536) as u16;
        self.last_raw = (pos, enc);
        if self.phys.p.board.swap_fields {
            return ReplyFrame { position: enc, encoder: pos };
        }
        ReplyFrame { position: pos, encoder: enc }
    }

    fn queue_reply(&mut self, t: f64, bytes: &[u8]) {
        let bt = 10.0 / self.phys.p.board.baud as f64;
        let start = self.tx.back().map_or(t, |b| b.0.max(t));
        let corrupt = self.rng.uniform() < self.phys.p.board.corrupt_prob;
        let which = (self.rng.uniform() * bytes.len() as f64) as usize;
        for (i, &b) in bytes.iter().enumerate() {
            let b = if corrupt && i == which { b ^ 0x5A } else { b };
            self.tx.push_back((start + (i + 1) as f64 * bt, b));
        }
    }

    /// Bytes from the host; the last one arrives at `t_end`.
    fn receive(&mut self, data: &[u8], t_end: f64) {
        self.rx.extend_from_slice(data);
        let lat = self.phys.p.board.latency_us * 1e-6;
        loop {
            let Some(pos) = self.rx.iter().position(|&b| b == protocol::HEADER) else {
                self.rx.clear();
                return;
            };
            self.rx.drain(..pos);
            if self.rx.len() < 2 {
                return;
            }
            let len = match self.rx[1] {
                protocol::DEVID_PENDULUM => protocol::COMMAND_LEN,
                protocol::DEVID_PING => protocol::PING_LEN,
                protocol::DEVID_CONFIG => protocol::BOARD_INFO_REQ_LEN,
                _ => {
                    self.rx.drain(..1);
                    continue;
                }
            };
            if self.rx.len() < len {
                return;
            }
            let frame: Vec<u8> = self.rx[..len].to_vec();
            if !protocol::crc_ok(&frame) {
                self.rx.drain(..1);
                continue;
            }
            self.rx.drain(..len);
            let tp = t_end + lat;
            self.advance(tp);
            let drop = self.rng.uniform() < self.phys.p.board.drop_prob;
            match frame[1] {
                protocol::DEVID_PENDULUM => {
                    let c = CommandFrame::decode(&frame).expect("crc checked");
                    self.frames += 1;
                    self.last_valid_cmd = tp;
                    if c.reset_encoder {
                        let e = self.phys.p.encoder;
                        let raw = (e.sign * self.phys.s.x * e.counts_per_m).round() as i64;
                        self.enc_offset = -raw;
                    }
                    self.enabled = c.enable;
                    self.pwm = c.motor.clamp(-1000, 1000) as f64;
                    self.phys.command(tp, self.pwm, self.enabled);
                    let r = self.sample(tp);
                    if !drop {
                        self.queue_reply(tp, &r.encode());
                    }
                }
                protocol::DEVID_PING => {
                    if !drop {
                        self.queue_reply(tp, &frame);
                    }
                }
                _ => {
                    let b = self.phys.p.board;
                    let r = protocol::encode_board_info(b.firmware, b.hardware, 0x01);
                    if !drop {
                        self.queue_reply(tp, &r);
                    }
                }
            }
        }
    }
}

pub type SharedTwin = Arc<Mutex<Twin>>;

/// The twin as seen by the engine: a serial port.
pub struct TwinLink {
    twin: SharedTwin,
    clock: SharedClock,
    rng: Rng,
}

impl TwinLink {
    pub fn new(twin: SharedTwin, clock: SharedClock) -> Self {
        let seed = twin.lock().unwrap().phys.p.seed ^ 0xABCD;
        Self { twin, clock, rng: Rng::new(seed) }
    }
}

impl ByteLink for TwinLink {
    fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
        let mut tw = self.twin.lock().unwrap();
        let b = tw.phys.p.board;
        let jitter = b.jitter_us * 1e-6 * self.rng.uniform();
        let t_end = self.clock.now() + jitter + data.len() as f64 * 10.0 / b.baud as f64;
        tw.receive(data, t_end);
        Ok(())
    }

    fn read_some(&mut self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
        let now = self.clock.now();
        let deadline = now + timeout.as_secs_f64();
        // When does the pending burst finish (bounded by the deadline)?
        let wait_until = {
            let tw = self.twin.lock().unwrap();
            match tw.tx.front() {
                None => None,
                Some(&(t0, _)) => {
                    if t0 > deadline {
                        None
                    } else {
                        let bt = 10.0 / tw.phys.p.board.baud as f64;
                        let mut last = t0;
                        for &(t, _) in tw.tx.iter().take(buf.len()) {
                            if t - last > 1.5 * bt || t > deadline {
                                break;
                            }
                            last = t;
                        }
                        Some(last)
                    }
                }
            }
        };
        match wait_until {
            None => {
                self.clock.sleep_until(deadline);
                Ok(0)
            }
            Some(t) => {
                self.clock.sleep_until(t);
                let now = self.clock.now().max(t);
                let mut tw = self.twin.lock().unwrap();
                let mut n = 0;
                while n < buf.len() {
                    match tw.tx.front() {
                        Some(&(tb, b)) if tb <= now + 1e-12 => {
                            buf[n] = b;
                            n += 1;
                            tw.tx.pop_front();
                        }
                        _ => break,
                    }
                }
                Ok(n)
            }
        }
    }

    fn discard_input(&mut self) -> io::Result<()> {
        let now = self.clock.now();
        let mut tw = self.twin.lock().unwrap();
        while tw.tx.front().is_some_and(|b| b.0 <= now) {
            tw.tx.pop_front();
        }
        Ok(())
    }

    fn describe(&self) -> String {
        format!("digital twin (seed {})", self.twin.lock().unwrap().phys.p.seed)
    }
}

/// Convenience: twin + link on a clock.
pub fn make(p: TwinParams, clock: SharedClock) -> (SharedTwin, TwinLink) {
    let twin = Arc::new(Mutex::new(Twin::new(p)));
    let link = TwinLink::new(twin.clone(), clock);
    (twin, link)
}

pub mod local;

#[cfg(test)]
mod tests;
