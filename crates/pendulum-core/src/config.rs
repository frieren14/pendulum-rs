//! Server configuration (TOML) and persisted calibration.

use crate::model::PlantModel;
use serde::{Deserialize, Serialize};
use std::path::Path;

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct Config {
    pub link: LinkConfig,
    pub control: LoopConfig,
    pub sensors: SensorConfig,
    pub rail: RailConfig,
    pub model: PlantModel,
    pub lqr: LqrConfig,
    pub swingup: SwingUpConfig,
    pub estimator: EstimatorConfig,
    pub calibration: CalibrationConfig,
    pub server: ServerConfig,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct LinkConfig {
    /// Serial device. ACROME's library defaults to the Pi's GPIO UART.
    pub port: String,
    pub baud: u32,
    /// Max wait for the 10-byte reply [ms]. A reply takes ~1.7 ms on the wire at 115200.
    pub reply_timeout_ms: f64,
    /// Board processing time between receiving a command and sampling/replying [µs].
    pub board_latency_us: f64,
}

impl Default for LinkConfig {
    fn default() -> Self {
        Self { port: "/dev/serial0".into(), baud: 115_200, reply_timeout_ms: 3.0, board_latency_us: 50.0 }
    }
}

impl LinkConfig {
    /// Time for the 9-byte command to arrive at the board (8N1 = 10 bits/byte).
    pub fn command_tx_time(&self) -> f64 {
        crate::protocol::COMMAND_LEN as f64 * 10.0 / self.baud as f64 + self.board_latency_us * 1e-6
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct LoopConfig {
    /// Control rate. 250 Hz is what ACROME's Simulink deployment on the Pi runs at.
    pub rate_hz: f64,
    /// Consecutive failed exchanges before the engine faults and disables the motor.
    pub max_missed_frames: u32,
    /// Try SCHED_FIFO for the control thread (needs CAP_SYS_NICE / root).
    pub realtime: bool,
}

impl Default for LoopConfig {
    fn default() -> Self {
        Self { rate_hz: 250.0, max_missed_frames: 25, realtime: true }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SensorConfig {
    /// Rod angle sensor: 12-bit absolute (0..4095 per revolution).
    pub angle_counts_per_rev: f64,
    /// +1/-1: sign between raw counts and θ. Found by calibration.
    pub angle_sign: f64,
    /// Raw angle reading with the rod hanging straight down. Found by calibration.
    pub angle_hang_raw: f64,
    /// Added to θ near upright [rad]: the sensor is not exactly linear, so half a turn from hanging
    /// is not exactly upright. Learned while balancing (on average the rod is then truly upright).
    pub angle_upright_trim: f64,
    /// Cart encoder counts per metre (published: 5268 counts over 0.658 m).
    pub cart_counts_per_m: f64,
    /// +1/-1: sign between encoder counts and x (x is + where +PWM drives). Found by calibration;
    /// counts fall as +PWM drives the cart in the published Simulink model (x = −counts).
    pub cart_sign: f64,
    /// Swap the two reply fields if a board revision reports them the other way round.
    pub swap_fields: bool,
}

impl Default for SensorConfig {
    fn default() -> Self {
        Self {
            angle_counts_per_rev: 4096.0,
            angle_sign: 1.0,
            angle_hang_raw: 2048.0,
            angle_upright_trim: 0.0,
            cart_counts_per_m: 5268.0 / 0.658,
            cart_sign: -1.0,
            swap_fields: false,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(default)]
pub struct RailConfig {
    /// Endstop-to-endstop travel of the cart [m]. ACROME lists an 800 mm workspace
    /// (rail length); the published hardware calibration measured 0.658 m of
    /// cart travel (5268 encoder counts) and aborts at |x| > 0.33 m.
    /// Homing measures the real value.
    pub travel_m: f64,
    /// Balance/swing-up abort if |x| exceeds this [m].
    pub hard_limit_m: f64,
    /// Swing-up keeps the cart within this [m].
    pub swing_limit_m: f64,
}

impl Default for RailConfig {
    fn default() -> Self {
        Self { travel_m: 0.658, hard_limit_m: 0.30, swing_limit_m: 0.20 }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LqrConfig {
    /// State weights for [x, θ, ẋ, θ̇, F, ∫x].
    pub q: [f64; 6],
    /// Weight on commanded force [1/N²].
    pub r: f64,
    /// Integral action on cart position (cancels angle-zero drift, which otherwise parks the cart off-centre).
    pub integral: bool,
    /// |∫x| clamp [m s].
    pub integral_limit: f64,
    /// Fraction of identified Coulomb friction fed forward.
    pub friction_comp: f64,
    /// PWM limit while balancing.
    pub pwm_limit: f64,
}

impl Default for LqrConfig {
    fn default() -> Self {
        Self {
            q: [100.0, 300.0, 5.0, 2.0, 0.0, 200.0],
            r: 0.5,
            integral: true,
            integral_limit: 0.5,
            friction_comp: 0.6,
            pwm_limit: 1000.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SwingUpConfig {
    /// Energy-pumping gain [m/s² per normalised energy error].
    pub k_energy: f64,
    /// Cart acceleration limit during pumping [m/s²].
    pub a_max: f64,
    /// Cart centring gains (spring/damper on the cart while pumping).
    pub k_x: f64,
    pub k_v: f64,
    /// Extra centring stiffness at the travel limit (multiplier on k_x at |x| = swing limit).
    pub edge_stiffening: f64,
    /// Target energy above upright, as a fraction of 2mgl (a slight surplus helps reach the top).
    pub energy_margin: f64,
    /// Hand over to LQR when |θ| and |θ̇| are below these.
    pub catch_angle: f64,
    pub catch_rate: f64,
    /// ...and the rod energy is within this of upright (normalised, 2 = hanging)...
    pub catch_energy: f64,
    /// ...and the cart is slower than this [m/s] (room for the LQR to work).
    pub catch_cart_speed: f64,
    /// Fall back to swing-up if |θ| exceeds this while balancing.
    pub drop_angle: f64,
    pub pwm_limit: f64,
}

impl Default for SwingUpConfig {
    fn default() -> Self {
        Self {
            k_energy: 60.0,
            a_max: 12.0,
            k_x: 12.0,
            k_v: 3.0,
            edge_stiffening: 3.0,
            energy_margin: 0.02,
            catch_angle: 0.6,
            catch_rate: 7.0,
            catch_energy: 0.15,
            catch_cart_speed: 0.4,
            drop_angle: 0.8,
            pwm_limit: 900.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct EstimatorConfig {
    /// Process noise densities: cart acceleration [m/s²/√Hz], rod angular acceleration [rad/s²/√Hz],
    /// actuator force [N/√s]. The hardware-fitted rod disturbance (σ≈4 rad/s² held per 4 ms step)
    /// is ≈0.25 rad/s²/√Hz; the default leaves margin for model error.
    pub q_cart_acc: f64,
    pub q_rod_acc: f64,
    pub q_force: f64,
    /// Measurement noise: cart [m], rod angle [rad] (hardware: ~4 mrad).
    pub r_cart: f64,
    pub r_angle: f64,
    /// Re-initialise the angle if the innovation exceeds this [rad] (e.g. rod moved by hand while disabled).
    pub reset_innovation: f64,
}

impl Default for EstimatorConfig {
    fn default() -> Self {
        Self { q_cart_acc: 2.0, q_rod_acc: 1.0, q_force: 20.0, r_cart: 1e-4, r_angle: 4.5e-3, reset_innovation: 0.6 }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct CalibrationConfig {
    /// Drive into both endstops to measure travel and find the centre.
    /// If false, the cart is assumed to be centred by hand when calibration starts.
    pub find_range: bool,
    /// PWM used when seeking the endstops (keep low: the cart hits the end blocks).
    pub home_pwm: f64,
    /// Max time to wait for the rod to stop swinging before reading its rest position [s].
    pub settle_timeout_s: f64,
    /// Excitation amplitude for the rod identification [PWM].
    pub excite_pwm: f64,
    /// Where calibration results are saved.
    pub file: String,
}

impl Default for CalibrationConfig {
    fn default() -> Self {
        Self {
            find_range: true,
            home_pwm: 300.0,
            settle_timeout_s: 90.0,
            excite_pwm: 160.0,
            file: "calibration.toml".into(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct ServerConfig {
    pub bind: String,
    /// Send every Nth sample to network clients.
    pub telemetry_decimation: u32,
}

impl Default for ServerConfig {
    fn default() -> Self {
        Self { bind: "0.0.0.0:7878".into(), telemetry_decimation: 2 }
    }
}

/// What a successful calibration produces and what is persisted.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Calibration {
    pub sensors: SensorConfig,
    pub model: PlantModel,
    /// Cart encoder count (accumulated, signed) at x = 0. Only valid while the
    /// board stays powered; the server re-homes after a restart.
    pub cart_zero_counts: i64,
    pub travel_measured_m: Option<f64>,
}

#[derive(Debug, thiserror::Error)]
pub enum ConfigError {
    #[error("io: {0}")]
    Io(#[from] std::io::Error),
    #[error("parse: {0}")]
    Parse(#[from] toml::de::Error),
    #[error("serialize: {0}")]
    Ser(#[from] toml::ser::Error),
}

impl Config {
    pub fn load(path: &Path) -> Result<Self, ConfigError> {
        Ok(toml::from_str(&std::fs::read_to_string(path)?)?)
    }

    pub fn save(&self, path: &Path) -> Result<(), ConfigError> {
        std::fs::write(path, toml::to_string_pretty(self)?)?;
        Ok(())
    }

    pub fn dt(&self) -> f64 {
        1.0 / self.control.rate_hz
    }
}

impl Calibration {
    pub fn load(path: &Path) -> Result<Self, ConfigError> {
        Ok(toml::from_str(&std::fs::read_to_string(path)?)?)
    }

    pub fn save(&self, path: &Path) -> Result<(), ConfigError> {
        std::fs::write(path, toml::to_string_pretty(self)?)?;
        Ok(())
    }
}
