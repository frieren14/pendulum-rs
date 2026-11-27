//! Headless closed-loop run on virtual time, CSV trace to stdout.
//!   cargo run -p pendulum-twin --example trace --release -- [seconds_after_swingup] [seed] [spread]
use pendulum_core::clock::{Clock, VirtualClock};
use pendulum_core::net::{Command, Hub, ServerMsg};
use pendulum_core::{Config, Engine};
use pendulum_twin::{make, TwinParams};
use std::sync::{mpsc, Arc};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let secs: f64 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(20.0);
    let seed: u64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(0);
    let spread: f64 = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(0.15);
    let p = if seed == 0 { TwinParams::default() } else { TwinParams::default().randomized(spread, seed) };
    let clock = Arc::new(VirtualClock::new());
    let (twin, link) = make(p, clock.clone());
    let hub = Hub::new();
    let rx = hub.subscribe(1, 10_000_000);
    let (tx, crx) = mpsc::channel();
    let mut cfg = Config::default();
    if let Ok(v) = std::env::var("SWING") {
        let v: Vec<f64> = v.split(',').map(|x| x.parse().unwrap()).collect();
        cfg.swingup.k_energy = v[0];
        cfg.swingup.a_max = v[1];
        cfg.swingup.k_x = v[2];
        cfg.swingup.k_v = v[3];
        if v.len() > 4 { cfg.swingup.edge_stiffening = v[4]; }
    }
    if let Ok(v) = std::env::var("LQR") {
        let v: Vec<f64> = v.split(',').map(|x| x.parse().unwrap()).collect();
        for i in 0..6 { cfg.lqr.q[i] = v[i]; }
        cfg.lqr.r = v[6];
        if let Ok(d) = pendulum_core::lqr::design(&cfg.model, &cfg.lqr, cfg.dt()) { eprintln!("K = {:?}", d.k); }
    }
    if let Ok(v) = std::env::var("CATCH") {
        let v: Vec<f64> = v.split(',').map(|x| x.parse().unwrap()).collect();
        cfg.swingup.catch_angle = v[0];
        cfg.swingup.catch_rate = v[1];
        if v.len() > 2 { cfg.swingup.catch_energy = v[2]; cfg.swingup.catch_cart_speed = v[3]; }
    }
    let mut e = Engine::new(cfg, Box::new(link), clock.clone(), hub, crx, None, None);
    e.startup();
    tx.send(Command::Calibrate).unwrap();
    let mut done = false;
    let cal_trace = std::env::var("TRACE_CAL").is_ok();
    while !done && clock.now() < 300.0 {
        if cal_trace {
            e.run_until(clock.now() + 0.02);
            let tv = twin.lock().unwrap().view();
            eprintln!("CAL,{:.3},{:.4},{:.4},{:.0},{}", tv.t, tv.state.x, tv.state.theta - std::f64::consts::PI, tv.pwm, tv.raw_angle);
        } else {
            e.run_until(clock.now() + 0.5);
        }
        for m in rx.try_iter() {
            match &*m {
                ServerMsg::Calibration(r) => { eprintln!("calibration ok={} {}", r.ok, r.message); for n in &r.notes { eprintln!("  {n}"); } done = true; }
                ServerMsg::Event { text, .. } => eprintln!("[{:.2}] {text}", clock.now()),
                _ => {}
            }
        }
    }
    tx.send(Command::SwingUp).unwrap();
    println!("t,mode,x,theta,xd,thd,energy,pwm,true_x,true_theta,true_thd");
    let t_end = clock.now() + secs;
    while clock.now() < t_end {
        e.run_until(clock.now() + 0.02);
        let tv = twin.lock().unwrap().view();
        let mut last = None;
        for m in rx.try_iter() {
            match &*m {
                ServerMsg::Telemetry(t) => last = Some(t.clone()),
                ServerMsg::Event { text, .. } => eprintln!("[{:.2}] {text}", clock.now()),
                _ => {}
            }
        }
        if let Some(t) = last {
            println!("{:.3},{:?},{:.4},{:.4},{:.3},{:.3},{:.3},{:.0},{:.4},{:.4},{:.3}", t.t, t.mode, t.x, t.theta, t.x_dot, t.theta_dot, t.energy, t.pwm, tv.state.x, pendulum_core::model::wrap_pi(tv.state.theta), tv.state.omega);
        }
    }
}
