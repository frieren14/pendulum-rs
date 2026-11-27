//! pendulum-cli: live state/telemetry and commands for the pendulum server,
//! or for an in-process simulation (`--sim`).

mod tui;

use anyhow::{anyhow, bail, Result};
use clap::{Parser, Subcommand};
use pendulum_core::client::ClientState;
use pendulum_core::config::Config;
use pendulum_core::net::{Command, ServerMsg, Session, TcpSession};
use pendulum_twin::local::LocalSim;
use pendulum_twin::TwinParams;
use std::io::Write;
use std::time::{Duration, Instant};

#[derive(Parser)]
#[command(version, about = "ACROME pendulum: live view and control")]
struct Cli {
    /// Server address (host or host:port). Env: PENDULUM_HOST.
    #[arg(long, env = "PENDULUM_HOST", default_value = "127.0.0.1:7878", global = true)]
    host: String,
    /// Run against an in-process digital twin instead of a server.
    #[arg(long, global = true)]
    sim: bool,
    /// Simulation: unit-to-unit parameter spread (0.1 = ±10 %).
    #[arg(long, default_value_t = 0.0, global = true)]
    spread: f64,
    #[arg(long, default_value_t = 1, global = true)]
    seed: u64,
    #[command(subcommand)]
    cmd: Option<Cmd>,
}

#[derive(Subcommand)]
enum Cmd {
    /// Live terminal dashboard with keyboard control (default).
    Watch,
    /// Print the server status.
    Status,
    /// Record telemetry to CSV.
    Record {
        #[arg(short, long)]
        out: String,
        #[arg(short, long, default_value_t = 10.0)]
        secs: f64,
    },
    /// Disable the motor.
    Stop,
    /// Enable the driver at zero PWM.
    Hold,
    /// Clear a fault.
    Reset,
    /// Full calibration / system identification (moves the cart to both ends!).
    Calibrate {
        /// Wait for the result and print it.
        #[arg(long)]
        wait: bool,
    },
    /// Find the end stops and centre (after every power cycle).
    Home,
    /// Declare the current cart position the centre.
    Zero,
    /// Swing up and balance.
    SwingUp,
    /// Balance once the rod is lifted near upright by hand.
    Catch,
    /// Damp the hanging rod and park the cart.
    Damp,
    /// Open-loop PWM for a short time.
    Jog {
        #[arg(allow_hyphen_values = true)]
        pwm: f64,
        #[arg(default_value_t = 0.2)]
        secs: f64,
    },
    /// Move the cart to a position [m].
    Move {
        #[arg(allow_hyphen_values = true)]
        x: f64,
    },
    /// Cart set-point while balancing [m].
    Ref {
        #[arg(allow_hyphen_values = true)]
        x: f64,
    },
    /// Disturbance push while balancing.
    Push {
        #[arg(allow_hyphen_values = true)]
        pwm: f64,
        #[arg(default_value_t = 0.1)]
        secs: f64,
    },
    /// Print the default server configuration (TOML).
    DefaultConfig,
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    let cmd = cli.cmd.unwrap_or(Cmd::Watch);
    if let Cmd::DefaultConfig = cmd {
        print!("{}", toml::to_string_pretty(&Config::default())?);
        return Ok(());
    }
    // The simulation (if any) must outlive the session borrowed from it.
    let sim: Option<LocalSim>;
    let tcp: Option<TcpSession>;
    let session: &dyn Session = if cli.sim {
        let mut p = if cli.spread > 0.0 { TwinParams::default().randomized(cli.spread, cli.seed) } else { TwinParams::default() };
        p.seed = cli.seed;
        sim = Some(LocalSim::start(p, Config::default(), None, 2));
        &sim.as_ref().unwrap().session
    } else {
        tcp = Some(TcpSession::connect(&cli.host).map_err(|e| anyhow!("cannot connect to {}: {e}", cli.host))?);
        tcp.as_ref().unwrap()
    };

    let simple = |c: Command| -> Result<()> {
        session.send(c).map_err(|e| anyhow!(e))?;
        // Give the server a moment to report refusals/faults.
        let until = Instant::now() + Duration::from_millis(300);
        while Instant::now() < until {
            if let Some(m) = session.recv_timeout(Duration::from_millis(50)) {
                if let ServerMsg::Event { text, level, .. } = &*m {
                    println!("[{level:?}] {text}");
                }
            }
        }
        Ok(())
    };

    match cmd {
        Cmd::Watch => tui::run(session),
        Cmd::Status => {
            session.send(Command::GetStatus).map_err(|e| anyhow!(e))?;
            let until = Instant::now() + Duration::from_secs(3);
            while Instant::now() < until {
                if let Some(m) = session.recv_timeout(Duration::from_millis(100)) {
                    if let ServerMsg::Status(s) = &*m {
                        print_status(s);
                        return Ok(());
                    }
                }
            }
            bail!("no status received")
        }
        Cmd::Record { out, secs } => record(session, &out, secs),
        Cmd::Stop => simple(Command::Stop),
        Cmd::Hold => simple(Command::Hold),
        Cmd::Reset => simple(Command::ResetFault),
        Cmd::Calibrate { wait } => {
            session.send(Command::Calibrate).map_err(|e| anyhow!(e))?;
            if !wait {
                return simple(Command::GetStatus);
            }
            let mut st = ClientState::default();
            loop {
                let Some(m) = session.recv_timeout(Duration::from_secs(5)) else { continue };
                st.ingest(&m);
                match &*m {
                    ServerMsg::Event { text, level, .. } => println!("[{level:?}] {text}"),
                    ServerMsg::Calibration(r) => {
                        println!("{}", serde_json::to_string_pretty(&r.calibration)?);
                        if r.ok {
                            return Ok(());
                        }
                        bail!("calibration failed: {}", r.message);
                    }
                    _ => {}
                }
            }
        }
        Cmd::Home => simple(Command::Home),
        Cmd::Zero => simple(Command::ZeroCartHere),
        Cmd::SwingUp => simple(Command::SwingUp),
        Cmd::Catch => simple(Command::Catch),
        Cmd::Damp => simple(Command::DampDown),
        Cmd::Jog { pwm, secs } => simple(Command::Jog { pwm, duration: secs }),
        Cmd::Move { x } => simple(Command::MoveTo { x }),
        Cmd::Ref { x } => simple(Command::SetCartRef { x }),
        Cmd::Push { pwm, secs } => simple(Command::Push { pwm, duration: secs }),
        Cmd::DefaultConfig => unreachable!(),
    }
}

fn print_status(s: &pendulum_core::net::Status) {
    println!("backend     {}", s.backend);
    println!("mode        {:?}{}", s.mode, s.fault.as_ref().map(|f| format!("  ({f})")).unwrap_or_default());
    println!("homed       {}   calibrated {}", s.homed, s.calibrated);
    println!("loop        {} Hz, overruns {}", s.rate_hz, s.overruns);
    println!(
        "link        ok {} timeouts {} crc {} resyncs {} io {}",
        s.link.frames_ok, s.link.timeouts, s.link.crc_errors, s.link.resyncs, s.link.io_errors
    );
    if let Some(b) = &s.board {
        println!("board       firmware {} hardware {}", b.software_version, b.hardware_version);
    }
    let m = &s.model;
    println!(
        "model       {:.4} N/PWM, B {:.1} N·s/m, Coulomb +{:.2}/-{:.2} N, lag {:.1} ms, rod ω0 {:.3} rad/s",
        m.force_per_pwm,
        m.b_cart,
        m.fc_pos,
        m.fc_neg,
        m.act_tau * 1e3,
        m.omega0()
    );
    if let Some(d) = &s.design {
        println!("LQR K       {:?}", d.k.iter().map(|k| (k * 100.0).round() / 100.0).collect::<Vec<_>>());
    }
}

fn record(session: &dyn Session, out: &str, secs: f64) -> Result<()> {
    let mut f = std::io::BufWriter::new(std::fs::File::create(out)?);
    writeln!(f, "t,mode,x,theta,x_dot,theta_dot,force,x_meas,theta_meas,pwm,enabled,energy,raw_angle,raw_encoder,loop_dt_ms,exchange_ms")?;
    let start = Instant::now();
    let mut n = 0;
    while start.elapsed().as_secs_f64() < secs {
        if let Some(m) = session.recv_timeout(Duration::from_millis(100)) {
            if let ServerMsg::Telemetry(t) = &*m {
                writeln!(
                    f,
                    "{:.5},{:?},{:.5},{:.5},{:.4},{:.4},{:.3},{:.5},{:.5},{},{},{:.4},{},{},{:.3},{:.3}",
                    t.t, t.mode, t.x, t.theta, t.x_dot, t.theta_dot, t.force, t.x_meas, t.theta_meas, t.pwm, t.enabled as u8,
                    t.energy, t.raw_angle, t.raw_encoder, t.loop_dt_ms, t.exchange_ms
                )?;
                n += 1;
            }
        }
    }
    println!("wrote {n} samples to {out}");
    Ok(())
}
