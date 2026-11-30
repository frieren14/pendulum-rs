//! Shared core for the ACROME linear inverted pendulum: wire protocol, board
//! driver, plant model, estimator, LQR / swing-up control, calibration,
//! control engine and the client/server message layer.

pub mod calibration;
pub mod client;
pub mod clock;
pub mod config;
pub mod control;
pub mod engine;
pub mod estimator;
pub mod link;
pub mod lqr;
pub mod model;
pub mod net;
pub mod protocol;

/// Git commit this was built from ("-dirty" = with uncommitted changes).
pub const BUILD: &str = env!("PENDULUM_BUILD");

pub use config::Config;
pub use engine::Engine;
pub use model::PlantModel;
