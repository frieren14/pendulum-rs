//! Time sources. The engine and the twin share one clock so that the twin's
//! UART timing and physics line up exactly with the control loop.
//!
//! * [`RealClock`]: wall time (used on the Pi and for the live GUI simulation).
//! * [`VirtualClock`]: simulated time that jumps forward on `sleep_until`, so a
//!   minute of closed-loop behaviour runs in a fraction of a second (tests, batch runs).

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

pub trait Clock: Send + Sync {
    /// Seconds since the clock's epoch.
    fn now(&self) -> f64;
    /// Block (or, for virtual time, jump) until `t`.
    fn sleep_until(&self, t: f64);
    /// True when time only advances through `sleep_until` / explicit advances.
    fn is_virtual(&self) -> bool {
        false
    }
}

pub type SharedClock = Arc<dyn Clock>;

pub struct RealClock {
    epoch: Instant,
}

impl RealClock {
    pub fn new() -> Self {
        Self { epoch: Instant::now() }
    }
}

impl Default for RealClock {
    fn default() -> Self {
        Self::new()
    }
}

impl Clock for RealClock {
    fn now(&self) -> f64 {
        self.epoch.elapsed().as_secs_f64()
    }

    /// Coarse sleep, then spin for the last ~300 µs for sub-100 µs tick accuracy.
    fn sleep_until(&self, t: f64) {
        const SPIN: f64 = 300e-6;
        loop {
            let rem = t - self.now();
            if rem <= 0.0 {
                return;
            }
            if rem > SPIN {
                std::thread::sleep(Duration::from_secs_f64(rem - SPIN));
            } else {
                std::hint::spin_loop();
            }
        }
    }
}

/// Simulated time with nanosecond resolution. Monotonic: `advance_to` never goes back.
#[derive(Default)]
pub struct VirtualClock {
    ns: AtomicU64,
}

impl VirtualClock {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn advance_to(&self, t: f64) {
        let target = (t.max(0.0) * 1e9).round() as u64;
        self.ns.fetch_max(target, Ordering::SeqCst);
    }
}

impl Clock for VirtualClock {
    fn now(&self) -> f64 {
        self.ns.load(Ordering::SeqCst) as f64 * 1e-9
    }

    fn sleep_until(&self, t: f64) {
        self.advance_to(t);
    }

    fn is_virtual(&self) -> bool {
        true
    }
}
