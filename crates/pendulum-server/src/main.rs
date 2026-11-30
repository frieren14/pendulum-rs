//! pendulum-server: runs on the Raspberry Pi, drives the ACROME pendulum over
//! the controller board's UART and serves live state/telemetry/commands over TCP.
//!
//! `--twin` runs the same engine against the digital twin instead (for
//! testing the CLI/GUI on a desktop without hardware).

use anyhow::{Context, Result};
use clap::Parser;
use pendulum_core::clock::{RealClock, SharedClock};
use pendulum_core::config::{Calibration, Config};
use pendulum_core::link::ByteLink;
use pendulum_core::net::{self, Hub, ServerMsg, PROTOCOL_VERSION};
use pendulum_core::Engine;
use pendulum_server::{emergency_disable, try_realtime, SerialLink};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc};
use std::time::Duration;

#[derive(Parser, Debug)]
#[command(version, about = "ACROME linear inverted pendulum control server")]
struct Args {
    /// Config file (TOML). Missing file = built-in defaults.
    #[arg(short, long, default_value = "/etc/pendulum/pendulum.toml")]
    config: PathBuf,
    /// Calibration file (overrides `calibration.file` from the config).
    #[arg(long)]
    calibration: Option<PathBuf>,
    /// Serial device (overrides config).
    #[arg(long)]
    port: Option<String>,
    /// TCP bind address (overrides config).
    #[arg(long)]
    bind: Option<String>,
    /// Use the digital twin instead of the serial port.
    #[arg(long)]
    twin: bool,
    /// Twin: randomise the physical parameters by this fraction (unit-to-unit variation).
    #[arg(long, default_value_t = 0.0)]
    twin_spread: f64,
    #[arg(long, default_value_t = 1)]
    twin_seed: u64,
    /// Write the default configuration to this path and exit.
    #[arg(long)]
    write_default_config: Option<PathBuf>,
}

static STOP: AtomicBool = AtomicBool::new(false);

extern "C" fn on_signal(_: libc::c_int) {
    STOP.store(true, Ordering::SeqCst);
}

fn main() -> Result<()> {
    let args = Args::parse();
    if let Some(p) = &args.write_default_config {
        Config::default().save(p).with_context(|| format!("writing {}", p.display()))?;
        println!("wrote {}", p.display());
        return Ok(());
    }
    let mut cfg = if args.config.exists() {
        Config::load(&args.config).with_context(|| format!("loading {}", args.config.display()))?
    } else {
        eprintln!("config {} not found, using defaults", args.config.display());
        Config::default()
    };
    if let Some(p) = args.port {
        cfg.link.port = p;
    }
    if let Some(b) = args.bind {
        cfg.server.bind = b;
    }
    let cal_path = args.calibration.unwrap_or_else(|| {
        let p = PathBuf::from(&cfg.calibration.file);
        if p.is_relative() && args.config.exists() {
            args.config.parent().map(|d| d.join(&p)).unwrap_or(p)
        } else {
            p
        }
    });
    let calibration = match Calibration::load(&cal_path) {
        Ok(c) => {
            eprintln!("loaded calibration {}", cal_path.display());
            Some(c)
        }
        Err(e) => {
            eprintln!("no calibration at {} ({e})", cal_path.display());
            None
        }
    };

    unsafe {
        libc::signal(libc::SIGINT, on_signal as *const () as libc::sighandler_t);
        libc::signal(libc::SIGTERM, on_signal as *const () as libc::sighandler_t);
    }

    let clock: SharedClock = Arc::new(RealClock::new());
    let link: Box<dyn ByteLink> = if args.twin {
        let mut p = pendulum_twin::TwinParams::default();
        if args.twin_spread > 0.0 {
            p = p.randomized(args.twin_spread, args.twin_seed);
        }
        p.seed = args.twin_seed;
        let (_twin, link) = pendulum_twin::make(p, clock.clone());
        Box::new(link)
    } else {
        Box::new(
            SerialLink::open(&cfg.link.port, cfg.link.baud)
                .with_context(|| format!("opening {} (is the UART enabled and are you in the dialout group?)", cfg.link.port))?,
        )
    };
    let backend = link.describe();

    let hub = Hub::new();
    let (cmd_tx, cmd_rx) = mpsc::channel();
    let hello = ServerMsg::Hello {
        protocol: PROTOCOL_VERSION,
        server: format!("pendulum-server {} ({})", env!("CARGO_PKG_VERSION"), pendulum_core::BUILD),
        backend: backend.clone(),
    };
    {
        let (hub, bind, dec) = (hub.clone(), cfg.server.bind.clone(), cfg.server.telemetry_decimation);
        std::thread::Builder::new().name("tcp".into()).spawn(move || {
            if let Err(e) = net::serve_tcp(&bind, hub, cmd_tx, hello, dec) {
                eprintln!("TCP server on {bind} failed: {e}");
                STOP.store(true, Ordering::SeqCst);
            }
        })?;
    }
    eprintln!("pendulum-server {} ({})", env!("CARGO_PKG_VERSION"), pendulum_core::BUILD);
    eprintln!("serving on {} ({backend}), {} Hz", cfg.server.bind, cfg.control.rate_hz);

    let realtime = cfg.control.realtime && !args.twin;
    let port = cfg.link.port.clone();
    let baud = cfg.link.baud;
    let is_serial = !args.twin;
    let engine_thread = std::thread::Builder::new().name("control".into()).spawn(move || {
        if realtime {
            match try_realtime(80) {
                Ok(()) => eprintln!("control thread: SCHED_FIFO 80, memory locked"),
                Err(e) => eprintln!("control thread: no realtime scheduling ({e}); timing jitter will be higher"),
            }
        }
        let mut engine = Engine::new(cfg, link, clock, hub, cmd_rx, calibration, Some(cal_path));
        let flag = engine.shutdown.clone();
        std::thread::spawn(move || {
            while !STOP.load(Ordering::SeqCst) {
                std::thread::sleep(Duration::from_millis(20));
            }
            flag.store(true, Ordering::SeqCst);
        });
        engine.run();
    })?;

    match engine_thread.join() {
        Ok(()) => eprintln!("stopped cleanly"),
        Err(_) => {
            eprintln!("control thread panicked: sending emergency motor disable");
            if is_serial {
                emergency_disable(&port, baud);
            }
            std::process::exit(2);
        }
    }
    Ok(())
}
