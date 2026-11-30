//! Live terminal dashboard.

use anyhow::Result;
use pendulum_core::client::ClientState;
use pendulum_core::net::{Command, Level, ModeKind, Session};
use ratatui::crossterm::event::{self, Event, KeyCode, KeyEventKind};
use ratatui::layout::{Constraint, Direction, Layout, Rect};
use ratatui::style::{Color, Modifier, Style};
use ratatui::symbols::Marker;
use ratatui::text::{Line, Span};
use ratatui::widgets::canvas::{Canvas, Circle, Line as CLine, Rectangle};
use ratatui::widgets::{Axis, Block, Borders, Chart, Dataset, GraphType, Paragraph, Wrap};
use ratatui::Frame;
use std::time::{Duration, Instant};

const HELP: &str = "SPACE stop · s swing-up · c catch · d damp · k calibrate · h home · z zero · o hold · r reset · ←/→ jog · [/] cart ref · p/P push · q quit";

pub fn run(session: &dyn Session) -> Result<()> {
    let mut terminal = ratatui::init();
    let mut st = ClientState::default();
    st.history_secs = 10.0;
    let mut cart_ref = 0.0f64;
    let mut last_draw = Instant::now() - Duration::from_secs(1);
    let res: Result<()> = (|| loop {
        st.poll(session);
        if last_draw.elapsed() >= Duration::from_millis(40) {
            terminal.draw(|f| draw(f, &st, session))?;
            last_draw = Instant::now();
        }
        if event::poll(Duration::from_millis(10))? {
            if let Event::Key(k) = event::read()? {
                if k.kind != KeyEventKind::Press {
                    continue;
                }
                let c = match k.code {
                    KeyCode::Char('q') => return Ok(()),
                    KeyCode::Char(' ') | KeyCode::Esc => Some(Command::Stop),
                    KeyCode::Char('s') => Some(Command::SwingUp),
                    KeyCode::Char('c') => Some(Command::Catch),
                    KeyCode::Char('d') => Some(Command::DampDown),
                    KeyCode::Char('k') => Some(Command::Calibrate),
                    KeyCode::Char('h') => Some(Command::Home),
                    KeyCode::Char('z') => Some(Command::ZeroCartHere),
                    KeyCode::Char('o') => Some(Command::Hold),
                    KeyCode::Char('r') => Some(Command::ResetFault),
                    KeyCode::Left => Some(Command::Jog { pwm: -250.0, duration: 0.15 }),
                    KeyCode::Right => Some(Command::Jog { pwm: 250.0, duration: 0.15 }),
                    KeyCode::Char('[') => {
                        cart_ref = (cart_ref - 0.02).max(-0.2);
                        Some(Command::SetCartRef { x: cart_ref })
                    }
                    KeyCode::Char(']') => {
                        cart_ref = (cart_ref + 0.02).min(0.2);
                        Some(Command::SetCartRef { x: cart_ref })
                    }
                    KeyCode::Char('p') => Some(Command::Push { pwm: 300.0, duration: 0.1 }),
                    KeyCode::Char('P') => Some(Command::Push { pwm: -300.0, duration: 0.1 }),
                    _ => None,
                };
                if let Some(c) = c {
                    let _ = session.send(c);
                }
            }
        }
        if !session.is_connected() {
            return Err(anyhow::anyhow!("connection lost"));
        }
    })();
    // Leave the motor as it is: quitting the viewer must not change the experiment.
    ratatui::restore();
    res
}

fn mode_color(m: ModeKind) -> Color {
    match m {
        ModeKind::Fault => Color::Red,
        ModeKind::Balance => Color::Green,
        ModeKind::SwingUp | ModeKind::Catch => Color::Yellow,
        ModeKind::Calibrating | ModeKind::Homing => Color::Cyan,
        ModeKind::Disabled => Color::DarkGray,
        _ => Color::White,
    }
}

fn draw(f: &mut Frame, st: &ClientState, session: &dyn Session) {
    let outer = Layout::default()
        .direction(Direction::Vertical)
        .constraints([Constraint::Length(3), Constraint::Min(10), Constraint::Length(9), Constraint::Length(1)])
        .split(f.area());
    header(f, outer[0], st, session);
    let mid = Layout::default()
        .direction(Direction::Horizontal)
        .constraints([Constraint::Percentage(40), Constraint::Percentage(60)])
        .split(outer[1]);
    cartpole(f, mid[0], st);
    let plots = Layout::default()
        .direction(Direction::Vertical)
        .constraints([Constraint::Ratio(1, 3); 3])
        .split(mid[1]);
    chart(f, plots[0], st, "rod angle θ [deg]", |t| t.theta.to_degrees(), Color::Yellow, None);
    chart(f, plots[1], st, "cart x [mm]", |t| t.x * 1e3, Color::Cyan, Some((-330.0, 330.0)));
    chart(f, plots[2], st, "PWM", |t| t.pwm, Color::Magenta, Some((-1000.0, 1000.0)));
    let bottom = Layout::default()
        .direction(Direction::Horizontal)
        .constraints([Constraint::Percentage(40), Constraint::Percentage(60)])
        .split(outer[2]);
    numbers(f, bottom[0], st);
    events(f, bottom[1], st);
    f.render_widget(Paragraph::new(HELP).style(Style::default().fg(Color::DarkGray)), outer[3]);
}

fn header(f: &mut Frame, area: Rect, st: &ClientState, session: &dyn Session) {
    let (mode, fault, homed, cal, phase) = match &st.status {
        Some(s) => (s.mode, s.fault.clone(), s.homed, s.calibrated, s.phase.clone()),
        None => (ModeKind::Disabled, None, false, false, None),
    };
    let mode = st.last.as_ref().map(|t| t.mode).unwrap_or(mode);
    let mut spans = vec![
        Span::styled(format!(" {:?} ", mode).to_uppercase(), Style::default().fg(Color::Black).bg(mode_color(mode)).add_modifier(Modifier::BOLD)),
        Span::raw("  "),
        Span::raw(st.backend.clone().unwrap_or_else(|| session.describe())),
        Span::raw(format!("   homed: {}  calibrated: {}", yes(homed), yes(cal))),
        Span::raw(format!("   telemetry {:.0} Hz", st.rate())),
    ];
    if let Some(p) = phase {
        spans.push(Span::styled(format!("   calibration: {p}"), Style::default().fg(Color::Cyan)));
    }
    if let Some(fl) = fault {
        spans.push(Span::styled(format!("   FAULT: {fl}"), Style::default().fg(Color::Red).add_modifier(Modifier::BOLD)));
    }
    f.render_widget(Paragraph::new(Line::from(spans)).block(Block::default().borders(Borders::ALL).title(" ACROME linear inverted pendulum ")), area);
}

fn yes(b: bool) -> &'static str {
    if b { "yes" } else { "no" }
}

fn cartpole(f: &mut Frame, area: Rect, st: &ClientState) {
    let (x, th, pwm) = st.last.as_ref().map(|t| (t.x, t.theta, t.pwm)).unwrap_or((0.0, std::f64::consts::PI, 0.0));
    let half = 0.329;
    let rod = 0.425;
    let canvas = Canvas::default()
        .block(Block::default().borders(Borders::ALL).title(" cart-pole "))
        .marker(Marker::Braille)
        .x_bounds([-0.45, 0.45])
        .y_bounds([-0.5, 0.5])
        .paint(move |ctx| {
            ctx.draw(&CLine { x1: -half - 0.03, y1: 0.0, x2: half + 0.03, y2: 0.0, color: Color::DarkGray });
            ctx.draw(&Rectangle { x: -half - 0.06, y: -0.03, width: 0.03, height: 0.06, color: Color::Gray });
            ctx.draw(&Rectangle { x: half + 0.03, y: -0.03, width: 0.03, height: 0.06, color: Color::Gray });
            ctx.draw(&Rectangle { x: x - 0.04, y: -0.02, width: 0.08, height: 0.04, color: Color::White });
            let (tx, ty) = (x + rod * th.sin(), rod * th.cos());
            ctx.draw(&CLine { x1: x, y1: 0.0, x2: tx, y2: ty, color: Color::Yellow });
            ctx.draw(&Circle { x: tx, y: ty, radius: 0.01, color: Color::Yellow });
            let fx = pwm / 1000.0 * 0.15;
            ctx.draw(&CLine { x1: x, y1: -0.06, x2: x + fx, y2: -0.06, color: Color::Magenta });
        });
    f.render_widget(canvas, area);
}

fn chart(f: &mut Frame, area: Rect, st: &ClientState, title: &str, val: impl Fn(&pendulum_core::net::Telemetry) -> f64, color: Color, fixed: Option<(f64, f64)>) {
    let Some(last) = st.last.as_ref() else {
        f.render_widget(Block::default().borders(Borders::ALL).title(format!(" {title} ")), area);
        return;
    };
    let t1 = last.t;
    let t0 = t1 - st.history_secs;
    let pts: Vec<(f64, f64)> = st.history.iter().map(|t| (t.t - t1, val(t))).collect();
    let (lo, hi) = fixed.unwrap_or_else(|| {
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for p in &pts {
            lo = lo.min(p.1);
            hi = hi.max(p.1);
        }
        if !lo.is_finite() {
            (-1.0, 1.0)
        } else {
            let pad = ((hi - lo) * 0.1).max(0.5);
            (lo - pad, hi + pad)
        }
    });
    let ds = Dataset::default().marker(Marker::Braille).graph_type(GraphType::Line).style(Style::default().fg(color)).data(&pts);
    let ch = Chart::new(vec![ds])
        .block(Block::default().borders(Borders::ALL).title(format!(" {title}: {:.2} ", val(last))))
        .x_axis(Axis::default().bounds([t0 - t1, 0.0]))
        .y_axis(Axis::default().bounds([lo, hi]).labels(vec![Span::raw(format!("{lo:.0}")), Span::raw(format!("{hi:.0}"))]));
    f.render_widget(ch, area);
}

fn numbers(f: &mut Frame, area: Rect, st: &ClientState) {
    let mut lines = vec![];
    if let Some(t) = &st.last {
        lines.push(Line::from(format!("x {:+8.1} mm   ẋ {:+7.3} m/s", t.x * 1e3, t.x_dot)));
        lines.push(Line::from(format!("θ {:+8.2} °    θ̇ {:+7.2} rad/s", t.theta.to_degrees(), t.theta_dot)));
        lines.push(Line::from(format!("energy {:+6.3} (0 = upright)   PWM {:+5.0}", t.energy, t.pwm)));
        lines.push(Line::from(format!("raw angle {:4}   raw encoder {:5}", t.raw_angle, t.raw_encoder)));
        lines.push(Line::from(format!("loop {:.2} ms   exchange {:.2} ms   link {}", t.loop_dt_ms, t.exchange_ms, if t.link_ok { "ok" } else { "MISSED" })));
    }
    if let Some(s) = &st.status {
        lines.push(Line::from(format!(
            "frames {}  timeouts {}  crc {}  overruns {}",
            s.link.frames_ok, s.link.timeouts, s.link.crc_errors, s.overruns
        )));
    }
    f.render_widget(Paragraph::new(lines).block(Block::default().borders(Borders::ALL).title(" state ")), area);
}

fn events(f: &mut Frame, area: Rect, st: &ClientState) {
    let n = area.height.saturating_sub(2) as usize;
    let lines: Vec<Line> = st
        .events
        .iter()
        .rev()
        .take(n)
        .rev()
        .map(|e| {
            let c = match e.level {
                Level::Info => Color::Gray,
                Level::Warn => Color::Yellow,
                Level::Error => Color::Red,
            };
            Line::from(Span::styled(format!("{:7.1} {}", e.t, e.text), Style::default().fg(c)))
        })
        .collect();
    f.render_widget(Paragraph::new(lines).wrap(Wrap { trim: true }).block(Block::default().borders(Borders::ALL).title(" events ")), area);
}

#[cfg(test)]
mod tests {
    use super::*;
    use pendulum_core::net::{LocalSession, ServerMsg, Telemetry};
    use ratatui::backend::TestBackend;
    use ratatui::Terminal;

    #[test]
    fn renders_dashboard() {
        let (cmd, _crx) = std::sync::mpsc::channel();
        let (_tx, rx) = std::sync::mpsc::sync_channel(1);
        let session = LocalSession { cmd, rx, label: "test".into() };
        let mut st = ClientState::default();
        for k in 0..500 {
            let t = k as f64 * 0.008;
            st.ingest(&ServerMsg::Telemetry(Telemetry {
                seq: k,
                t,
                mode: ModeKind::Balance,
                raw_angle: 3235,
                raw_encoder: 120,
                x: 0.05 * (t * 0.7).sin(),
                theta: 0.02 * (t * 3.0).sin(),
                x_dot: 0.0,
                theta_dot: 0.1,
                force: 1.0,
                x_meas: 0.0,
                theta_meas: 0.0,
                pwm: 200.0 * (t * 5.0).sin(),
                enabled: true,
                energy: -0.001,
                x_ref: 0.0,
                located: true,
                loop_dt_ms: 4.0,
                exchange_ms: 1.7,
                link_ok: true,
            }));
        }
        st.ingest(&ServerMsg::Event { t: 3.0, level: Level::Info, text: "caught: balancing".into() });
        let mut term = Terminal::new(TestBackend::new(130, 36)).unwrap();
        term.draw(|f| draw(f, &st, &session)).unwrap();
        let buf = term.backend().buffer().clone();
        let mut out = String::new();
        for y in 0..buf.area.height {
            for x in 0..buf.area.width {
                out.push_str(buf[(x, y)].symbol());
            }
            out.push('\n');
        }
        println!("{out}");
        assert!(out.contains("BALANCE"));
        assert!(out.contains("caught: balancing"));
    }
}
