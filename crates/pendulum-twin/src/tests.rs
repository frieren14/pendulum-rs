use super::*;
use pendulum_core::clock::{Clock, VirtualClock};
use pendulum_core::link::Board;
use std::f64::consts::PI;

fn quiet() -> TwinParams {
    TwinParams::ideal()
}

fn run_open_loop(tw: &mut Twin, pwm: f64, seconds: f64) {
    let t0 = tw.phys.t;
    tw.phys.command(t0, pwm, true);
    let mut r = Rng::new(3);
    tw.phys.advance_to(t0 + seconds, &mut r);
}

#[test]
fn free_swing_period_is_hardware_period() {
    let mut p = quiet();
    p.theta0 = PI + 0.1;
    p.plant.b_pivot = 0.0;
    p.plant.tc_pivot = 0.0;
    let mut tw = Twin::new(p);
    let mut r = Rng::new(1);
    // Count zero crossings of θ-π over 10 s with the cart held (driver enabled, stiction holds it).
    tw.phys.command(0.0, 0.0, true);
    let mut last = tw.phys.s.theta - PI;
    let mut crossings = vec![];
    for k in 1..=10_000 {
        tw.phys.advance_to(k as f64 * 1e-3, &mut r);
        let now = tw.phys.s.theta - PI;
        if (now < 0.0) != (last < 0.0) {
            crossings.push(tw.phys.t);
        }
        last = now;
    }
    let period = 2.0 * (crossings[crossings.len() - 1] - crossings[0]) / (crossings.len() - 1) as f64;
    // Small-amplitude 1.060 s, +0.06 % for 0.1 rad amplitude.
    assert!((period - 1.0606).abs() < 0.005, "period {period}");
    assert!((tw.phys.s.x - 0.07).abs() < 1e-9, "cart should stay stuck, x = {}", tw.phys.s.x);
}

#[test]
fn full_pwm_speed_matches_spec() {
    let mut p = quiet();
    p.x0 = -0.3;
    p.travel = 10.0; // no end stops for this test
    let mut tw = Twin::new(p);
    run_open_loop(&mut tw, 1000.0, 0.4);
    let v = tw.phys.s.v;
    assert!((1.0..1.2).contains(&v), "v = {v}");
}

#[test]
fn stiction_holds_small_pwm() {
    let mut tw = Twin::new(quiet());
    // 60 PWM ≈ 2.35 N < 3.0 N static friction.
    run_open_loop(&mut tw, 60.0, 1.0);
    assert!((tw.phys.s.x - 0.07).abs() < 1e-9);
    // 120 PWM ≈ 4.7 N breaks away (published breakaway range 60-120 PWM).
    run_open_loop(&mut tw, 120.0, 0.5);
    assert!(tw.phys.s.x > 0.08);
}

#[test]
fn end_stops_stop_the_cart() {
    let mut tw = Twin::new(quiet());
    run_open_loop(&mut tw, 600.0, 2.0);
    let lim = tw.phys.p.travel / 2.0;
    assert!(tw.phys.s.x > lim - 0.001 && tw.phys.s.x < lim + 0.002, "x = {}", tw.phys.s.x);
    assert!(tw.phys.s.v.abs() < 0.01);
}

#[test]
fn byte_level_exchange_and_timing() {
    let clock = Arc::new(VirtualClock::new());
    let mut p = quiet();
    p.board.jitter_us = 0.0;
    let (twin, link) = make(p, clock.clone());
    let mut board = Board::new(Box::new(link), Duration::from_millis(3));
    assert!(board.ping());
    let bi = board.board_info().unwrap();
    assert_eq!(bi.hardware_version, "1.1.0");
    let t0 = clock.now();
    let r = board.transact(&CommandFrame { enable: true, reset_encoder: false, motor: 100 }).unwrap();
    let dt = clock.now() - t0;
    // 9 + 10 bytes at 115200 8N1 + 50 µs firmware latency.
    let expect = 19.0 * 10.0 / 115200.0 + 50e-6;
    assert!((dt - expect).abs() < 20e-6, "exchange took {dt}");
    // Hanging rod reads the configured hanging count (±noise-free rounding).
    assert_eq!(r.position as f64, twin.lock().unwrap().params().angle.hang_raw);
    assert!(twin.lock().unwrap().view().enabled);
}

#[test]
fn encoder_reset_and_wrap() {
    let clock = Arc::new(VirtualClock::new());
    let (_twin, link) = make(quiet(), clock.clone());
    let mut board = Board::new(Box::new(link), Duration::from_millis(3));
    board.transact(&CommandFrame { enable: false, reset_encoder: true, motor: 0 }).unwrap();
    let r = board.transact(&CommandFrame::disabled()).unwrap();
    assert_eq!(r.encoder, 0);
    // Drive toward -x for a while: with sign -1 the counter counts up; drive +x: wraps below 0 to 65xxx.
    for _ in 0..100 {
        clock.advance_to(clock.now() + 0.004);
        board.transact(&CommandFrame { enable: true, reset_encoder: false, motor: 300 }).unwrap();
    }
    let r = board.transact(&CommandFrame::disabled()).unwrap();
    assert!(r.encoder > 60000, "encoder {}", r.encoder);
}

#[test]
fn corrupted_replies_are_rejected_by_driver() {
    let clock = Arc::new(VirtualClock::new());
    let mut p = quiet();
    p.board.corrupt_prob = 1.0;
    let (_twin, link) = make(p, clock.clone());
    let mut board = Board::new(Box::new(link), Duration::from_millis(3));
    assert!(board.transact(&CommandFrame::disabled()).is_err());
    assert!(board.stats.crc_errors + board.stats.timeouts == 1);
}

/// Observed on the real unit: with the motor off, a swinging rod does not move the cart.
/// Worst case is the rod falling from upright and swinging through (peak ≈3.8 N sideways).
#[test]
fn swinging_rod_does_not_move_cart_with_motor_off() {
    let mut p = TwinParams::default(); // includes drive vibration (only active when enabled)
    p.theta0 = 0.02; // just off upright: falls and swings through full circles
    let mut tw = Twin::new(p);
    let mut r = Rng::new(5);
    let x0 = tw.phys.s.x;
    let mut max_omega: f64 = 0.0;
    for k in 1..=10_000 {
        tw.phys.advance_to(k as f64 * 1e-3, &mut r);
        max_omega = max_omega.max(tw.phys.s.omega.abs());
    }
    assert!(max_omega > 10.0, "rod should swing hard (max ω {max_omega})");
    assert!((tw.phys.s.x - x0).abs() < 1e-6, "cart moved {:.4} m with the motor off", tw.phys.s.x - x0);
}
