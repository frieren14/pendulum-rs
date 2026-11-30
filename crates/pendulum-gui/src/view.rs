//! Layout: top bar, controls column, rig + plots, and the simulation/connection column.

use crate::draw::{self, Palette};
use crate::App;
use pendulum_core::net::{Command, Level, ModeKind};
use pendulum_twin::{External, TwinParams};
use rune::tok::{self, type_};
use rune::{canvas, col, el, row, text, Color, Cx, El, TextStyle};
use rune_kit::{Button, ButtonVariant, Kit, ScrollBar, ScrollBarStyle, SegmentedControl, Slider, TextInput};

const MONO: TextStyle = TextStyle::new(12.0, 450.0).features("'tnum' 1");
const BIG: TextStyle = TextStyle::new(20.0, 650.0);

fn label(s: impl Into<String>, c: Color) -> El {
    text(s.into()).font(type_::LABEL).color(c)
}

fn section(title: &str, _k: &Kit, t: &tok::Theme, body: Vec<El>) -> El {
    col()
        .w_full()
        .min_w(0.0)
        .gap(8.0)
        .padding(12.0)
        .radius(10.0)
        .fill(t.card)
        .border(1.0, t.card_border)
        .key(format!("section-{title}"))
        .child(text(title.to_uppercase()).font(type_::SECTION).color(t.text_secondary))
        .children(body)
}

/// A slider with its name and current value drawn above it (Rune's `value_text` is for
/// assistive technology only).
fn valued(name: &str, value: String, t: &tok::Theme, slider: El) -> El {
    col()
        .w_full()
        .gap(2.0)
        .child(row().w_full().justify_between().child(label(name.to_string(), t.text)).child(text(value).font(MONO).color(t.text_secondary)))
        .child(slider)
}

/// A column that scrolls when its content is taller than the window, with a visible bar.
fn scroller(key: &str, k: &Kit, c: El) -> El {
    c.key(key).min_h(0.0).scroll(rune::ScrollSpec::default()).scroll_bar_styled(ScrollBarStyle::from_kit(k).always_visible())
}

/// A section whose body can be folded away; the header is the toggle.
fn foldable(title: &str, open: bool, t: &tok::Theme, toggle: fn(&mut App), body: Vec<El>) -> El {
    let header = row()
        .w_full()
        .justify_between()
        .items_center()
        .key(format!("fold-{title}"))
        .role("button")
        .label(format!("{} {title}", if open { "Hide" } else { "Show" }))
        .focusable(true)
        .on_press(toggle)
        .child(text(title.to_uppercase()).font(type_::SECTION).color(t.text_secondary))
        .child(text(if open { "▾ hide" } else { "▸ show" }).font(type_::LABEL).color(t.text_secondary));
    let mut c = col()
        .w_full()
        .min_w(0.0)
        .gap(8.0)
        .padding(12.0)
        .radius(10.0)
        .fill(t.card)
        .border(1.0, t.card_border)
        .key(format!("section-{title}"))
        .child(header);
    if open {
        c = c.children(body);
    }
    c
}

fn button(k: &Kit, l: &str, v: ButtonVariant, f: impl Fn(&mut App) + 'static) -> El {
    Button::new(l).variant(v).on_press(f).build(k)
}

fn cmd(k: &Kit, l: &str, v: ButtonVariant, c: Command, enabled: bool) -> El {
    Button::new(l).variant(v).disabled(!enabled).on_press(move |s: &mut App| s.send(c.clone())).build(k)
}

const RED: Color = Color { r: 0.78, g: 0.06, b: 0.04, a: 1.0 };
const GREEN: Color = Color { r: 0.25, g: 0.78, b: 0.45, a: 1.0 };
const AMBER: Color = Color { r: 0.98, g: 0.68, b: 0.2, a: 1.0 };
const BLUE: Color = Color { r: 0.35, g: 0.62, b: 1.0, a: 1.0 };
const GREY: Color = Color { r: 0.55, g: 0.57, b: 0.6, a: 1.0 };

/// Accent colours are tuned for dark backgrounds; deepen them on light ones.
fn ink(c: Color, dark: bool) -> Color {
    if dark { c } else { c.mix(Color::BLACK, 0.45) }
}

/// A small coloured status pill.
fn pill(label: impl Into<String>, c: Color, strong: bool, dark: bool) -> El {
    el().px(9.0)
        .py(3.0)
        .radius(7.0)
        .fill(c.alpha(if strong { 0.9 } else { 0.18 }))
        .child(text(label.into()).font(type_::LABEL).color(if strong { Color::WHITE } else { ink(c, dark) }))
}

fn mode_color(m: ModeKind) -> Color {
    match m {
        ModeKind::Fault => RED,
        ModeKind::Balance => GREEN,
        ModeKind::SwingUp | ModeKind::Catch => AMBER,
        ModeKind::Calibrating | ModeKind::Homing => BLUE,
        _ => GREY,
    }
}

pub fn view(s: &App, cx: &mut Cx<App>) -> El {
    let t = tok::theme(s.dark);
    let k = Kit::neutral(s.dark);
    let p = Palette::new(s.dark);
    let body = row()
        .w_full()
        .grow(1.0)
        .min_h(0.0)
        .gap(12.0)
        .padding(12.0)
        .child(controls(s, &k, &t))
        .child(centre(s, &k, &t, &p, cx.layout_size("rig-box").map(|z| z[0])))
        .child(side(s, &k, &t));
    col().w_full().h_full().fill(t.bg).child(top_bar(s, &k, &t)).child(body)
}

fn top_bar(s: &App, k: &Kit, t: &tok::Theme) -> El {
    let source = SegmentedControl::new(&["Simulation", "Raspberry Pi"], Some(s.source))
        .label("Data source")
        .on_pick(|s: &mut App, i: usize, _tx: &mut rune::Tx| {
            if s.source != i {
                s.source = i;
                if i == 0 {
                    s.start_sim();
                } else {
                    s.disconnect();
                }
            }
        })
        .build(k);
    let mut left = row().items_center().gap(12.0).child(text("Pendulum").font(BIG).color(t.text)).child(source);
    if s.source == 1 {
        let connected = s.conn.is_some();
        left = left
            .child(
                TextInput::new(&s.host)
                    .label("Server address")
                    .placeholder("raspberrypi.local:7878")
                    .width(Some(220.0))
                    .on_edit(|s: &mut App| &mut s.host)
                    .on_submit(|s: &mut App, _tx: &mut rune::Tx| s.connect())
                    .build(k),
            )
            .child(if connected {
                button(k, "Disconnect", ButtonVariant::Outline, |s: &mut App| s.disconnect())
            } else {
                button(k, "Connect", ButtonVariant::Submit, |s: &mut App| s.connect())
            });
    }
    let mut right = row().items_center().gap(8.0);
    if let Some(e) = &s.error {
        right = right.child(pill(e.clone(), RED, false, s.dark));
    }
    if let Some(d) = s.demo {
        right = right.child(pill(d, GREY, false, s.dark));
    }
    let st = &s.client;
    let m = s.mode();
    right = right.child(pill(format!("{m:?}").to_uppercase(), mode_color(m), true, s.dark));
    if let Some(status) = &st.status {
        right = right
            .child(pill(if status.homed { "homed" } else { "not homed" }, if status.homed { GREEN } else { AMBER }, false, s.dark))
            .child(pill(if status.calibrated { "calibrated" } else { "uncalibrated" }, if status.calibrated { GREEN } else { AMBER }, false, s.dark));
    }
    right = right.child(label(format!("{:.0} Hz", st.rate()), t.text_secondary));
    right = right.child(
        el().key("stop")
            .role("button")
            .label("Stop: disable the motor (Space or Esc)")
            .focusable(true)
            .px(22.0)
            .py(7.0)
            .radius(8.0)
            .fill(RED)
            .press_scale(0.96)
            .on_press(|s: &mut App| s.send(Command::Stop))
            .child(text("STOP").font(TextStyle::new(14.0, 750.0)).color(Color::WHITE)),
    );
    row()
        .w_full()
        .items_center()
        .justify_between()
        .px(16.0)
        .py(10.0)
        .fill(t.card)
        .border_sides([0.0, 0.0, 1.0, 0.0], t.card_border)
        .child(left)
        .child(right)
}

fn controls(s: &App, k: &Kit, t: &tok::Theme) -> El {
    let st = s.client.status.as_ref();
    let live = s.conn.is_some();
    let homed = st.is_some_and(|x| x.homed);
    let fault = st.and_then(|x| x.fault.clone());
    let mut run = vec![
        cmd(k, "Swing up & balance", ButtonVariant::Submit, Command::SwingUp, live && homed),
        cmd(k, "Catch (lift by hand)", ButtonVariant::Neutral, Command::Catch, live && homed),
        cmd(k, "Damp & park", ButtonVariant::Neutral, Command::DampDown, live && homed),
        cmd(k, "Hold (driver on)", ButtonVariant::Ghost, Command::Hold, live),
    ];
    if let Some(f) = fault {
        run.insert(0, text(format!("Fault: {f}")).font(type_::LABEL).color(RED).wrap());
        run.insert(1, cmd(k, "Reset fault", ButtonVariant::Warning, Command::ResetFault, live));
    }
    let setup = vec![
        cmd(k, "Calibrate", ButtonVariant::Contrast, Command::Calibrate, live),
        cmd(k, "Home (find end stops)", ButtonVariant::Neutral, Command::Home, live),
        cmd(k, "Zero cart here", ButtonVariant::Ghost, Command::ZeroCartHere, live),
        match st.and_then(|x| x.phase.clone()) {
            Some(ph) => label(format!("{ph} ({:.0} %)", 100.0 * st.and_then(|x| x.progress).unwrap_or(0.0)), t.text_secondary).wrap(),
            None => el(),
        },
    ];
    let jog = row()
        .gap(6.0)
        .child(cmd(k, "◀ Jog", ButtonVariant::Outline, Command::Jog { pwm: -250.0 * s.dir(), duration: 0.15 }, live))
        .child(cmd(k, "Jog ▶", ButtonVariant::Outline, Command::Jog { pwm: 250.0 * s.dir(), duration: 0.15 }, live));
    let push = row()
        .gap(6.0)
        .child(cmd(k, "◀ Push", ButtonVariant::Outline, Command::Push { pwm: -500.0 * s.dir(), duration: 0.1 }, live))
        .child(cmd(k, "Push ▶", ButtonVariant::Outline, Command::Push { pwm: 500.0 * s.dir(), duration: 0.1 }, live));
    let cart_ref = valued(
        "Cart set-point",
        format!("{:+.0} mm", s.cart_ref * 1000.0),
        t,
        Slider::new("cart-ref", s.cart_ref)
            .range(-0.15..=0.15)
            .label("Cart set-point")
            .hide_label()
            .width(220.0)
            .on_change(|s: &mut App, v: f32, _done: bool| {
                s.cart_ref = v;
                s.send(Command::SetCartRef { x: v as f64 });
            })
            .build(k),
    );
    let lqr = if s.show_lqr { lqr_panel(s, k, t) } else { vec![] };
    scroller(
        "col-controls",
        k,
        col()
            .w(262.0)
            .gap(12.0)
            .pr(12.0)
            .child(section("Run", k, t, run))
            .child(section("Setup", k, t, setup))
            .child(section("Manual", k, t, vec![jog, push, cart_ref]))
            .child(section("Swing-up settings", k, t, swingup_panel(s, k, t)))
            .child(foldable("LQR tuning", s.show_lqr, t, |s: &mut App| s.show_lqr = !s.show_lqr, lqr)),
    )
}

/// The swing-up settings the server is using now.
fn swingup_panel(s: &App, k: &Kit, t: &tok::Theme) -> Vec<El> {
    let Some(c) = s.client.status.as_ref().map(|x| x.swingup) else {
        return vec![label("no status yet", t.text_secondary)];
    };
    let idle = s.conn.is_some() && s.mode() == ModeKind::Disabled;
    let set = |l: &'static str, f: fn(pendulum_core::config::SwingUpConfig) -> pendulum_core::config::SwingUpConfig| {
        Button::new(l).variant(ButtonVariant::Outline).disabled(!idle).on_press(move |s: &mut App| s.set_swingup(f)).build(k)
    };
    vec![
        text(format!("a_max {:.1}  k_x {:.1}  k_v {:.1}\nk_energy {:.0}  pwm_limit {:.0}", c.a_max, c.k_x, c.k_v, c.k_energy, c.pwm_limit)).font(MONO).color(t.text).wrap(),
        row()
            .gap(6.0)
            .child(set("Weighted rod", App::weighted_swingup))
            .child(set("Defaults", |now| pendulum_core::config::SwingUpConfig { pwm_limit: now.pwm_limit, ..Default::default() })),
        label("Until the server restarts. Motor must be disabled.", t.text_secondary).wrap(),
    ]
}

fn lqr_panel(s: &App, k: &Kit, t: &tok::Theme) -> Vec<El> {
    let names = ["x", "θ", "v", "ω", "F", "∫x"];
    let mut v = vec![];
    for i in [0usize, 1, 2, 3, 5] {
        let val = s.lqr.q[i].max(1e-3);
        v.push(valued(
            &format!("Q {}", names[i]),
            format!("{val:.3}"),
            t,
            Slider::new(format!("q{i}"), val.log10() as f32)
                .range(-1.0..=4.0)
                .label(format!("Q {}", names[i]))
                .hide_label()
                .width(220.0)
                .control_size(rune_kit::ControlSize::Small)
                .on_change(move |s: &mut App, v: f32, _d: bool| {
                    s.lqr.q[i] = 10f64.powf(v as f64);
                    s.lqr_dirty = true;
                })
                .build(k),
        ));
    }
    v.push(valued(
        "R (force)",
        format!("{:.4}", s.lqr.r),
        t,
        Slider::new("r", s.lqr.r.log10() as f32)
            .range(-3.0..=1.0)
            .label("R (force)")
            .hide_label()
            .width(220.0)
            .control_size(rune_kit::ControlSize::Small)
            .on_change(|s: &mut App, v: f32, _d: bool| {
                s.lqr.r = 10f64.powf(v as f64);
                s.lqr_dirty = true;
            })
            .build(k),
    ));
    v.push(
        row()
            .gap(6.0)
            .child(Button::new("Apply").variant(ButtonVariant::Submit).disabled(!s.lqr_dirty).on_press(|s: &mut App| {
                let lqr = s.lqr;
                s.lqr_dirty = false;
                s.send(Command::SetLqr { lqr });
            }).build(k))
            .child(Button::new("Defaults").variant(ButtonVariant::Ghost).on_press(|s: &mut App| {
                s.lqr = Default::default();
                s.lqr_dirty = true;
            }).build(k)),
    );
    if let Some(d) = s.client.status.as_ref().and_then(|x| x.design.as_ref()) {
        let ks: Vec<String> = d.k.iter().map(|x| format!("{x:.1}")).collect();
        v.push(text(format!("K = [{}]", ks.join(", "))).font(MONO).color(t.text_secondary).wrap());
        let worst = d.pole_mags.iter().cloned().fold(0.0, f64::max);
        v.push(label(format!("slowest closed-loop pole |z| = {worst:.4}"), t.text_secondary));
    }
    v
}

fn centre(s: &App, k: &Kit, t: &tok::Theme, p: &Palette, box_w: Option<f32>) -> El {
    let last = s.client.last.as_ref();
    let (x, th, pwm) = last.map(|t| (t.x, t.theta, t.pwm)).unwrap_or((0.0, std::f64::consts::PI, 0.0));
    // The rig at a fixed pixel size so the part labels can be placed exactly.
    // Scale the drawing to the column width (measured last frame), at most 500 px tall.
    #[allow(non_snake_case)]
    let RIG_H: f32 = box_w.map(|w| ((w - 8.0) * draw::SCENE_H / draw::SCENE_W).clamp(260.0, 500.0)).unwrap_or(500.0);
    let rig_w = RIG_H * draw::SCENE_W / draw::SCENE_H;
    let k_px = RIG_H / draw::SCENE_H;
    let st = s.client.status.as_ref();
    let homed = st.is_some_and(|x| x.homed);
    let located = last.map_or(homed, |l| l.located);
    // The flipped view mirrors everything that is measured; numbers keep their sign.
    let d = s.dir();
    let (x, th, pwm) = (x * d, th * d, pwm * d);
    let truth = s.truth.clone().map(|mut t| {
        t.state.x *= d;
        t.state.theta *= d;
        t
    });
    let marks = draw::RailMarks {
        homed: located,
        calibrated: st.is_some_and(|x| x.calibrated),
        x_ref: last.map(|l| l.x_ref * d),
        hard_limit: 0.30,
        swing_limit: 0.20,
    };
    let mut stage = el()
        .w(rig_w)
        .h(RIG_H)
        .child(canvas(draw::rig(p, x, th, pwm, truth.as_ref(), s.hand, &marks)).w(rig_w).h(RIG_H).absolute(0.0, 0.0).key("rig"));
    for (name, at) in draw::part_labels(x, th, located) {
        stage = stage.child(
            text(name).font(TextStyle::new(10.0, 500.0)).color(t.text_secondary).absolute(at[0] * k_px, at[1] * k_px),
        );
    }
    for (name, xm, c) in [("−hard", -0.30, RED), ("−swing", -0.20, AMBER), ("centre", 0.0, t.text_secondary), ("+swing", 0.20, AMBER), ("+hard", 0.30, RED)] {
        stage = stage.child(
            text(name).font(TextStyle::new(9.0, 500.0)).color(ink(c, s.dark)).absolute(draw::scene_x(xm * d) * k_px - 12.0, draw::RAIL_LABEL_Y * k_px),
        );
    }
    let calibrated = st.is_some_and(|x| x.calibrated);
    let banner = if s.conn.is_none() && s.demo.is_none() {
        None
    } else if !calibrated {
        Some("Not calibrated: rod angle and cart position are not trusted. Run Calibrate.")
    } else if !located {
        Some("Cart position unknown (encoder is relative): run Home.")
    } else {
        None
    };
    if let Some(msg) = banner {
        stage = stage.child(
            el().absolute(rig_w * 0.5 - 230.0, RIG_H * 0.86)
                .w(460.0)
                .px(10.0)
                .py(6.0)
                .radius(8.0)
                .fill(AMBER.alpha(0.2))
                .child(text(msg).font(type_::LABEL).color(ink(AMBER, s.dark))),
        );
    }
    let rig = el().w_full().h(RIG_H).center().key("rig-box").child(stage);
    let mut legend = row().gap(16.0).child(label("estimate (what the controller sees)", t.text_secondary));
    if s.truth.is_some() {
        legend = legend.child(label("ghost: twin ground truth", ink(p.ghost, s.dark)));
    }
    legend = legend.child(button(k, if s.flip { "Unflip view" } else { "Flip view" }, ButtonVariant::Ghost, |s: &mut App| s.flip = !s.flip));
    let readout = match last {
        Some(tl) => row()
            .gap(18.0)
            .child(text(format!("x {:+7.1} mm", tl.x * 1e3)).font(MONO).color(t.text))
            .child(text(format!("θ {:+7.2}°", tl.theta.to_degrees())).font(MONO).color(t.text))
            .child(text(format!("v {:+6.3} m/s", tl.x_dot)).font(MONO).color(t.text))
            .child(text(format!("ω {:+6.2} rad/s", tl.theta_dot)).font(MONO).color(t.text))
            .child(text(format!("PWM {:+5.0}", tl.pwm)).font(MONO).color(t.text))
            .child(text(format!("loop {:.2} ms · exch {:.2} ms", tl.loop_dt_ms, tl.exchange_ms)).font(MONO).color(t.text_secondary)),
        None => row().child(label("no data yet", t.text_secondary)),
    };
    let w = s.window_s;
    let plot = |title: &str, color: Color, range: Option<(f64, f64)>, f: fn(&pendulum_core::net::Telemetry) -> f64, unit: &str, reference: Option<f64>| -> El {
        let (shape, _range) = draw::plot(p, &s.client, w, range, color, f, reference);
        let now = last.map(f).unwrap_or(0.0);
        col()
            .w_full()
            .gap(2.0)
            .child(
                row()
                    .w_full()
                    .justify_between()
                    .child(label(title, ink(color, s.dark)))
                    .child(text(format!("{now:+.2} {unit}")).font(MONO).color(t.text_secondary)),
            )
            .child(canvas(shape).w_full().h(70.0))
    };
    let deg = |t: &pendulum_core::net::Telemetry| t.theta.to_degrees();
    let mm = |t: &pendulum_core::net::Telemetry| t.x * 1e3;
    let pw = |t: &pendulum_core::net::Telemetry| t.pwm;
    let en = |t: &pendulum_core::net::Telemetry| t.energy;
    // Negative pairs = symmetric auto-zoom between the two half-spans.
    let pair = |a: El, b: El| row().w_full().gap(16.0).child(a.grow(1.0).min_w(0.0)).child(b.grow(1.0).min_w(0.0));
    let plots = col()
        .w_full()
        .gap(10.0)
        .padding(12.0)
        .radius(10.0)
        .fill(t.card)
        .border(1.0, t.card_border)
        .child(pair(
            plot("rod angle θ", draw::rgb(250, 200, 70), Some((-3.0, -180.0)), deg, "°", None),
            plot("cart position x", draw::rgb(90, 180, 255), Some((-40.0, -330.0)), mm, "mm", last.map(|l| l.x_ref * 1e3)),
        ))
        .child(pair(
            plot("motor PWM", draw::rgb(230, 90, 160), Some((-1000.0, 1000.0)), pw, "", None),
            plot("rod energy (0 upright, −2 hanging)", draw::rgb(120, 220, 140), Some((-2.2, 0.4)), en, "", Some(0.0)),
        ));
    scroller(
        "col-centre",
        k,
        col()
        .grow(1.0)
        .min_w(0.0)
        .gap(12.0)
        .child(
            col()
                .w_full()
                .gap(8.0)
                .padding(12.0)
                .radius(10.0)
                .fill(t.card)
                .border(1.0, t.card_border)
                .child(rig)
                .child(legend)
                .child(readout),
        )
        .child(plots),
    )
}

fn side(s: &App, k: &Kit, t: &tok::Theme) -> El {
    // Top part scrolls; the event log keeps a fixed slot at the bottom so it is always visible.
    let mut upper = col().w_full().gap(12.0).pr(12.0).child(section("Versions", k, t, versions_panel(s, t)));
    if s.source == 0 {
        upper = upper.child(section("Digital twin", k, t, twin_panel(s, k, t)));
        let physics = if s.show_physics { physics_panel(s, k, t) } else { vec![] };
        upper = upper.child(foldable("Hidden physics", s.show_physics, t, |s: &mut App| s.show_physics = !s.show_physics, physics));
    } else {
        upper = upper.child(section("Connection", k, t, conn_panel(s, k, t)));
    }
    upper = upper.child(section("Calibration", k, t, calibration_panel(s, t)));
    let log = col()
        .w_full()
        .h(230.0)
        .gap(8.0)
        .padding(12.0)
        .radius(10.0)
        .fill(t.card)
        .border(1.0, t.card_border)
        .key("section-Events")
        .child(text("EVENTS (newest first)").font(type_::SECTION).color(t.text_secondary))
        .child(scroller("events-list", k, col().w_full().grow(1.0).gap(4.0).pr(10.0).children(events(s, t))));
    col()
        .w(342.0)
        .h_full()
        .min_h(0.0)
        .gap(12.0)
        .child(scroller("col-side", k, col().w_full().grow(1.0).child(upper)))
        .child(log)
}

fn scaled(t: &tok::Theme, key: &str, labeltxt: &str, value: f64, range: std::ops::RangeInclusive<f32>, shown: String, k: &Kit, set: fn(&mut TwinParams, f64)) -> El {
    valued(
        labeltxt,
        shown,
        t,
        Slider::new(key, value as f32)
            .range(range)
            .label(labeltxt)
            .hide_label()
            .width(290.0)
            .control_size(rune_kit::ControlSize::Small)
            .on_change(move |s: &mut App, v: f32, _d: bool| {
                set(&mut s.twin, v as f64);
                if let Some(c) = &s.conn {
                    c.set_twin_params(s.twin);
                }
            })
            .build(k),
    )
}

fn twin_panel(s: &App, k: &Kit, t: &tok::Theme) -> Vec<El> {
    let mut v = vec![label(
        "The same control engine as on the Pi, talking byte-for-byte to an emulated ACROME board. Change the hidden physics below, then Calibrate to see what the controller identifies.",
        t.text_secondary,
    )
    .wrap()];
    v.push(
        row()
            .gap(6.0)
            .child(button(k, "New unit (±15 %)", ButtonVariant::Contrast, |s: &mut App| s.new_unit()))
            .child(button(k, "Restart", ButtonVariant::Outline, |s: &mut App| s.start_sim())),
    );
    v.push(
        row()
            .gap(6.0)
            .child(button(k, "◀ Tap rod", ButtonVariant::Outline, |s: &mut App| {
                if let Some(c) = &s.conn {
                    c.poke(External::TipForce { force: -1.5 * s.dir(), until: 0.05 })
                }
            }))
            .child(button(k, "Tap rod ▶", ButtonVariant::Outline, |s: &mut App| {
                if let Some(c) = &s.conn {
                    c.poke(External::TipForce { force: 1.5 * s.dir(), until: 0.05 })
                }
            })),
    );
    v.push(
        row()
            .gap(6.0)
            .child(button(k, if s.hand { "Release rod" } else { "Hold rod upright" }, ButtonVariant::Neutral, |s: &mut App| {
                s.hand = !s.hand;
                if let Some(c) = &s.conn {
                    c.set_hand(if s.hand { Some(0.0) } else { None });
                }
            }))
            .child(button(k, "Still the rod", ButtonVariant::Ghost, |s: &mut App| {
                if let Some(c) = &s.conn {
                    c.settle_rod()
                }
            })),
    );
    if let Some(tv) = &s.truth {
        v.push(
            text(format!(
                "truth: x {:+.1} mm  θ {:+.2}°  E {:+.3}\nangle-zero drift {:+.1} mrad  end-stop hits {}",
                tv.state.x * 1e3,
                pendulum_core::model::wrap_pi(tv.state.theta).to_degrees(),
                tv.energy,
                tv.angle_drift * 1e3,
                tv.endstop_hits
            ))
            .font(MONO)
            .color(t.text_secondary)
            .wrap(),
        );
    }
    v
}

fn physics_panel(s: &App, k: &Kit, t: &tok::Theme) -> Vec<El> {
    let d = TwinParams::default();
    let p = &s.twin;
    let mut v = vec![label("Changes apply live. Recalibrate after big changes.", t.text_secondary).wrap()];
    v.push(scaled(t, "tw-gain", "Actuator force", p.plant.force_per_pwm / d.plant.force_per_pwm, 0.5..=1.5, format!("{:.4} N/PWM", p.plant.force_per_pwm), k, |p, x| p.plant.force_per_pwm = x * TwinParams::default().plant.force_per_pwm));
    v.push(scaled(t, "tw-fric", "Cart Coulomb friction", p.plant.fc_pos / d.plant.fc_pos, 0.0..=3.0, format!("{:.2} / {:.2} N", p.plant.fc_pos, p.plant.fc_neg), k, |p, x| {
        let d = TwinParams::default().plant;
        p.plant.fc_pos = x * d.fc_pos;
        p.plant.fc_neg = x * d.fc_neg;
        p.plant.f_static = x * d.f_static;
        p.plant.fc_off = x * d.fc_off;
        p.plant.f_static_off = x * d.f_static_off;
    }));
    v.push(scaled(t, "tw-mass", "Rod mass", p.plant.m_pend / d.plant.m_pend, 0.6..=1.6, format!("{:.0} g", p.plant.m_pend * 1e3), k, |p, x| {
        let d = TwinParams::default().plant;
        p.plant.m_pend = x * d.m_pend;
        p.plant.j_com = x * d.j_com;
    }));
    v.push(scaled(t, "tw-noise", "Angle sensor noise", p.angle.noise_std * 1e3, 0.0..=12.0, format!("{:.1} mrad", p.angle.noise_std * 1e3), k, |p, x| p.angle.noise_std = x * 1e-3));
    v.push(scaled(t, "tw-delay", "Angle sensor delay", p.angle.delay * 1e3, 0.0..=40.0, format!("{:.1} ms", p.angle.delay * 1e3), k, |p, x| p.angle.delay = x * 1e-3));
    v.push(scaled(t, "tw-dist", "Drive vibration", p.rod_disturbance, 0.0..=10.0, format!("{:.1} rad/s²", p.rod_disturbance), k, |p, x| p.rod_disturbance = x));
    v.push(scaled(t, "tw-drop", "Lost replies", p.board.drop_prob * 100.0, 0.0..=10.0, format!("{:.1} %", p.board.drop_prob * 100.0), k, |p, x| p.board.drop_prob = x / 100.0));
    v
}

/// Build id in "pendulum-server 0.1.0 (abc1234)"; servers before this feature have none.
fn build_of(server: &str) -> Option<&str> {
    server.strip_suffix(')')?.rsplit_once('(').map(|x| x.1)
}

fn versions_panel(s: &App, t: &tok::Theme) -> Vec<El> {
    let gui = pendulum_core::BUILD;
    let line = |x: String| text(x).font(MONO).color(t.text).wrap();
    let mut v = vec![line(format!("GUI     {} ({gui})", env!("CARGO_PKG_VERSION")))];
    if s.source != 1 || s.conn.is_none() {
        return v;
    }
    match &s.client.server {
        None => v.push(line("server  waiting…".into())),
        Some(sv) => {
            v.push(line(format!("server  {}", sv.strip_prefix("pendulum-server ").unwrap_or(sv))));
            match build_of(sv) {
                None => v.push(label("⚠ The server reports no build id: it is an older build. Redeploy it.", ink(AMBER, s.dark)).wrap()),
                Some(b) if b != gui => v.push(label("⚠ The server and the GUI are different builds.", ink(AMBER, s.dark)).wrap()),
                Some(_) => {}
            }
        }
    }
    v
}

fn conn_panel(s: &App, k: &Kit, t: &tok::Theme) -> Vec<El> {
    let mut v = vec![];
    match (&s.conn, &s.client.status) {
        (Some(c), Some(st)) => {
            v.push(label(c.session().describe(), t.text));
            v.push(label(format!("backend: {}", st.backend), t.text_secondary));
            if let Some(b) = &st.board {
                v.push(label(format!("board firmware {} · hardware {}", b.software_version, b.hardware_version), t.text_secondary));
            }
            v.push(
                text(format!(
                    "frames {} · timeouts {} · CRC {} · resyncs {}\nloop {} Hz · overruns {} · estimator resets {}",
                    st.link.frames_ok, st.link.timeouts, st.link.crc_errors, st.link.resyncs, st.rate_hz, st.overruns, st.estimator_resets
                ))
                .font(MONO)
                .color(t.text_secondary)
                .wrap(),
            );
            v.push(
                Button::new("Simulate this rig")
                    .variant(ButtonVariant::Outline)
                    .disabled(s.rig_physics().is_none())
                    .on_press(|s: &mut App| s.simulate_rig())
                    .build(k),
            );
            v.push(label("Switches to the simulation with this rig's calibrated physics. Needs a calibrated rig with the motor disabled.", t.text_secondary).wrap());
        }
        (Some(c), None) => v.push(label(format!("{} — waiting for status…", c.session().describe()), t.text_secondary)),
        _ => v.push(label("Not connected. Start pendulum-server on the Pi (deploy/deploy.sh) and connect to it.", t.text_secondary).wrap()),
    }
    v
}

fn calibration_panel(s: &App, t: &tok::Theme) -> Vec<El> {
    let mut v = vec![];
    let Some(st) = &s.client.status else {
        v.push(label("no status yet", t.text_secondary));
        return v;
    };
    let m = &st.model;
    let truth = if s.source == 0 { s.calibrated_against.as_ref().map(|p| p.plant) } else { None };
    let rows: Vec<(&str, f64, Option<f64>, &str)> = vec![
        ("force / PWM", m.force_per_pwm * 1e3, truth.map(|p| p.force_per_pwm * 1e3), "mN"),
        ("viscous", m.b_cart, truth.map(|p| p.b_cart), "N·s/m"),
        ("Coulomb +", m.fc_pos, truth.map(|p| p.fc_pos), "N"),
        ("Coulomb −", m.fc_neg, truth.map(|p| p.fc_neg), "N"),
        ("actuator lag", m.act_tau * 1e3, truth.map(|p| p.act_tau * 1e3), "ms"),
        ("rod period", std::f64::consts::TAU / m.omega0(), truth.map(|p| std::f64::consts::TAU / p.omega0()), "s"),
    ];
    v.push(label(if truth.is_some() { "identified  ·  twin truth" } else { "controller model" }, t.text_secondary));
    for (n, idv, tv, unit) in rows {
        let err = tv.map(|tv| format!("{:>8.3}  ({:+.0} %)", tv, (idv / tv - 1.0) * 100.0)).unwrap_or_default();
        v.push(text(format!("{n:<13}{idv:>8.3} {unit:<6}{err}")).font(MONO).color(t.text));
    }
    if let Some(r) = &s.client.calibration {
        let c = r.calibration.as_ref();
        if let (Some(c), Some(p)) = (c, s.calibrated_against.as_ref()) {
            let ok = |b: bool| if b { "✓" } else { "✗" };
            v.push(
                text(format!(
                    "angle sign {:+} {}  cart sign {:+} {}\nhanging raw {:.1} (truth {:.0})",
                    c.sensors.angle_sign,
                    ok(c.sensors.angle_sign == p.angle.sign),
                    c.sensors.cart_sign,
                    ok(c.sensors.cart_sign == p.encoder.sign),
                    c.sensors.angle_hang_raw,
                    p.angle.hang_raw
                ))
                .font(MONO)
                .color(t.text_secondary),
            );
        }
        for w in &r.warnings {
            v.push(label(format!("⚠ {w}"), AMBER).wrap());
        }
        if !r.ok {
            v.push(label(format!("failed: {}", r.message), RED).wrap());
        }
    }
    v
}

fn events(s: &App, t: &tok::Theme) -> Vec<El> {
    let mut v: Vec<El> = s
        .client
        .events
        .iter()
        .rev()
        .take(14)
        .map(|e| {
            let c = match e.level {
                Level::Info => t.text_secondary,
                Level::Warn => AMBER,
                Level::Error => RED,
            };
            text(format!("{:7.1}  {}", e.t, e.text)).font(type_::LABEL).color(c).wrap()
        })
        .collect();
    if v.is_empty() {
        v.push(label("—", t.text_secondary));
    }
    v
}

#[cfg(test)]
mod tests {
    use super::build_of;

    #[test]
    fn server_build_id() {
        assert_eq!(build_of("pendulum-server 0.1.0 (cae0b5b)"), Some("cae0b5b"));
        assert_eq!(build_of("pendulum-server 0.1.0 (cae0b5b-dirty)"), Some("cae0b5b-dirty"));
        assert_eq!(build_of("pendulum-server 0.1.0"), None);
    }
}
