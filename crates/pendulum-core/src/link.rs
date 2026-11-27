//! Byte transport + board driver.
//!
//! [`ByteLink`] is the only thing that differs between the real pendulum and
//! the digital twin: the real one is `/dev/serial0` on the Pi, the twin one is
//! an emulated controller board. Everything above it -- framing, resync, CRC,
//! timeouts, the control loop -- is the same code in both cases.

use crate::protocol::{self, BoardInfo, CommandFrame, ReplyFrame};
use std::io;
use std::time::Duration;

pub trait ByteLink: Send {
    /// Write all bytes (blocking until queued to the UART).
    fn write_all(&mut self, data: &[u8]) -> io::Result<()>;
    /// Read up to `buf.len()` bytes, waiting at most `timeout` for the first one.
    /// Returns 0 on timeout.
    fn read_some(&mut self, buf: &mut [u8], timeout: Duration) -> io::Result<usize>;
    /// Drop anything sitting in the receive buffer.
    fn discard_input(&mut self) -> io::Result<()>;
    /// Human-readable description ("serial /dev/serial0 @115200", "twin").
    fn describe(&self) -> String;
}

#[derive(Debug, thiserror::Error)]
pub enum LinkError {
    #[error("io error: {0}")]
    Io(#[from] io::Error),
    #[error("timeout waiting for reply ({got} of {want} bytes)")]
    Timeout { got: usize, want: usize },
    #[error("bad CRC or framing")]
    Corrupt,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LinkStats {
    pub frames_ok: u64,
    pub timeouts: u64,
    pub crc_errors: u64,
    pub resyncs: u64,
    pub io_errors: u64,
}

/// Driver for the ACROME controller board in pendulum mode.
pub struct Board {
    link: Box<dyn ByteLink>,
    pub reply_timeout: Duration,
    pub stats: LinkStats,
    rx: Vec<u8>,
}

impl Board {
    pub fn new(link: Box<dyn ByteLink>, reply_timeout: Duration) -> Self {
        Self { link, reply_timeout, stats: LinkStats::default(), rx: Vec::with_capacity(64) }
    }

    pub fn describe(&self) -> String {
        self.link.describe()
    }

    /// One command/reply exchange.
    pub fn transact(&mut self, cmd: &CommandFrame) -> Result<ReplyFrame, LinkError> {
        let res = self.exchange(&cmd.encode(), protocol::REPLY_LEN, protocol::DEVID_PENDULUM);
        match res {
            Ok(frame) => {
                self.stats.frames_ok += 1;
                Ok(ReplyFrame::decode(&frame).expect("validated frame"))
            }
            Err(e) => {
                self.count(&e);
                Err(e)
            }
        }
    }

    pub fn ping(&mut self) -> bool {
        self.exchange(&protocol::ping_frame(), protocol::PING_LEN, protocol::DEVID_PING).is_ok()
    }

    pub fn board_info(&mut self) -> Option<BoardInfo> {
        let f = self
            .exchange(
                &protocol::board_info_request(protocol::CMD_NULL),
                protocol::BOARD_INFO_REPLY_LEN,
                protocol::DEVID_CONFIG,
            )
            .ok()?;
        protocol::decode_board_info(&f)
    }

    fn count(&mut self, e: &LinkError) {
        match e {
            LinkError::Io(_) => self.stats.io_errors += 1,
            LinkError::Timeout { .. } => self.stats.timeouts += 1,
            LinkError::Corrupt => self.stats.crc_errors += 1,
        }
    }

    /// Write a request and collect a reply of `len` bytes from device `devid`.
    /// Resynchronises on the header byte and validates the CRC, so a stray or
    /// partial frame from a previous timed-out exchange cannot be mistaken for
    /// the current reply.
    fn exchange(&mut self, req: &[u8], len: usize, devid: u8) -> Result<Vec<u8>, LinkError> {
        self.link.discard_input()?;
        self.rx.clear();
        self.link.write_all(req)?;
        let mut buf = [0u8; 64];
        let mut saw_corrupt = false;
        // Deadline expressed as a budget of read waits; each read_some waits at
        // most the remaining budget (a real or virtual clock lives behind the link).
        let mut remaining = self.reply_timeout;
        let step_start = std::time::Instant::now();
        loop {
            // Try to extract a frame from what we have.
            while let Some(pos) = self.rx.iter().position(|&b| b == protocol::HEADER) {
                if pos > 0 {
                    self.rx.drain(..pos);
                    self.stats.resyncs += 1;
                }
                if self.rx.len() < len {
                    break;
                }
                let cand = &self.rx[..len];
                if cand[1] == devid && protocol::crc_ok(cand) {
                    return Ok(cand.to_vec());
                }
                // Not a valid frame starting here: skip this header byte.
                saw_corrupt = true;
                self.rx.drain(..1);
            }
            if self.rx.iter().all(|&b| b != protocol::HEADER) {
                self.rx.clear();
            }
            let n = self.link.read_some(&mut buf, remaining)?;
            if n == 0 {
                return Err(if saw_corrupt {
                    LinkError::Corrupt
                } else {
                    LinkError::Timeout { got: self.rx.len(), want: len }
                });
            }
            self.rx.extend_from_slice(&buf[..n]);
            // Wall-clock budget only matters for real links; virtual links
            // account for time themselves and return 0 when the budget lapses.
            let spent = step_start.elapsed();
            remaining = self.reply_timeout.saturating_sub(spent).max(Duration::from_micros(200));
        }
    }
}
