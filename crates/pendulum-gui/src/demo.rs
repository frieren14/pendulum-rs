//! Deterministic scenes for headless snapshots: run the real engine against
//! the twin on virtual time and load the resulting telemetry into the UI state.

use crate::App;
use pendulum_core::clock::{Clock, VirtualClock};
use pendulum_core::config::Config;
use pendulum_core::net::{Command, Hub, ServerMsg};
use pendulum_core::Engine;
use pendulum_twin::{make, TwinParams};
use std::sync::{mpsc, Arc};

fn run(s: &mut App, after_swing: f64) {
    s.conn = None;
    let p = TwinParams::default();
    let clock = Arc::new(VirtualClock::new());
    let (twin, link) = make(p, clock.clone());
    let hub = Hub::new();
    let rx = hub.subscribe(2, 10_000_000);
    let (tx, crx) = mpsc::channel();
    let mut e = Engine::new(Config::default(), Box::new(link), clock.clone(), hub, crx, None, None);
    e.startup();
    s.client = Default::default();
    s.client.ingest(&ServerMsg::Hello { protocol: 1, server: "demo".into(), backend: "simulation (twin seed 1)".into() });
    tx.send(Command::Calibrate).unwrap();
    let mut calibrated = false;
    while !calibrated && clock.now() < 200.0 {
        e.run_until(clock.now() + 0.5);
        for m in rx.try_iter() {
            calibrated |= matches!(&*m, ServerMsg::Calibration(_));
            s.client.ingest(&m);
        }
    }
    s.calibrated_against = Some(p);
    if after_swing > 0.0 {
        tx.send(Command::SwingUp).unwrap();
        e.run_until(clock.now() + after_swing);
    } else {
        e.run_until(clock.now() + 1.0);
    }
    tx.send(Command::GetStatus).unwrap();
    e.run_until(clock.now() + 0.02);
    for m in rx.try_iter() {
        s.client.ingest(&m);
    }
    s.truth = Some(twin.lock().unwrap().view());
    s.twin = p;
    s.demo = Some("demo scene: recorded on virtual time");
}

pub fn balancing(s: &mut App) {
    run(s, 14.0);
}

pub fn swinging(s: &mut App) {
    run(s, 1.3);
}

pub fn calibrated(s: &mut App) {
    run(s, 0.0);
}

pub fn light(s: &mut App) {
    run(s, 14.0);
    s.dark = false;
}

/// Before calibration: the cart was jogged toward −x. The estimate uses default sensor
/// signs/zeros, so it disagrees with the ghost (twin truth) until Calibrate runs.
pub fn uncalibrated(s: &mut App) {
    s.conn = None;
    let p = TwinParams::default();
    let clock = Arc::new(VirtualClock::new());
    let (twin, link) = make(p, clock.clone());
    let hub = Hub::new();
    let rx = hub.subscribe(2, 10_000_000);
    let (tx, crx) = mpsc::channel();
    let mut e = Engine::new(Config::default(), Box::new(link), clock.clone(), hub, crx, None, None);
    e.startup();
    s.client = Default::default();
    for _ in 0..8 {
        tx.send(Command::Jog { pwm: -250.0, duration: 0.15 }).unwrap();
        e.run_until(clock.now() + 0.4);
    }
    tx.send(Command::GetStatus).unwrap();
    e.run_until(clock.now() + 0.05);
    for m in rx.try_iter() {
        s.client.ingest(&m);
    }
    s.truth = Some(twin.lock().unwrap().view());
    s.twin = p;
    s.demo = Some("demo scene: before calibration");
}

fn jog_to_end(s: &mut App, pwm: f64) {
    run(s, 0.0);
    // `run` drops its engine; replay calibration + jog on a fresh one for this scene.
    let p = TwinParams::default();
    let clock = Arc::new(VirtualClock::new());
    let (twin, link) = make(p, clock.clone());
    let hub = Hub::new();
    let rx = hub.subscribe(2, 10_000_000);
    let (tx, crx) = mpsc::channel();
    let mut e = Engine::new(Config::default(), Box::new(link), clock.clone(), hub, crx, None, None);
    e.startup();
    s.client = Default::default();
    tx.send(Command::Calibrate).unwrap();
    let mut done = false;
    while !done && clock.now() < 200.0 {
        e.run_until(clock.now() + 0.5);
        for m in rx.try_iter() {
            done |= matches!(&*m, ServerMsg::Calibration(_));
            s.client.ingest(&m);
        }
    }
    for _ in 0..6 {
        tx.send(Command::Jog { pwm, duration: 0.5 }).unwrap();
        e.run_until(clock.now() + 0.5);
    }
    tx.send(Command::GetStatus).unwrap();
    e.run_until(clock.now() + 0.05);
    for m in rx.try_iter() {
        s.client.ingest(&m);
    }
    s.truth = Some(twin.lock().unwrap().view());
    s.demo = Some("demo scene: jogged into an end stop");
}

pub fn stop_right(s: &mut App) {
    jog_to_end(s, 500.0);
}

pub fn stop_left(s: &mut App) {
    jog_to_end(s, -500.0);
}
