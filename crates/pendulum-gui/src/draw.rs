//! Vector drawings: the rig in side elevation and the live plots.

use pendulum_core::client::ClientState;
use pendulum_core::net::Telemetry;
use pendulum_twin::TwinView;
use rune::{Color, LineCap, Path, Shape};

pub fn rgb(r: u8, g: u8, b: u8) -> Color {
    Color { r: r as f32 / 255.0, g: g as f32 / 255.0, b: b as f32 / 255.0, a: 1.0 }
}

pub struct Palette {
    pub plate: Color,
    pub plate_edge: Color,
    pub block: Color,
    pub rail: Color,
    pub belt: Color,
    pub cart: Color,
    pub rod: Color,
    pub hub: Color,
    pub motor: Color,
    pub chain: Color,
    pub force: Color,
    pub ghost: Color,
    pub grid: Color,
    pub ink: Color,
}

impl Palette {
    pub fn new(dark: bool) -> Self {
        // Colours taken from the photo of the rig: anodised aluminium plate, black end
        // blocks and drag chain, silver rails, steel rod, red ACROME board accent.
        Self {
            plate: if dark { rgb(74, 78, 86) } else { rgb(205, 208, 213) },
            plate_edge: if dark { rgb(100, 104, 112) } else { rgb(170, 174, 180) },
            block: rgb(43, 45, 49),
            rail: if dark { rgb(160, 165, 172) } else { rgb(150, 154, 160) },
            belt: rgb(24, 24, 26),
            cart: if dark { rgb(190, 194, 200) } else { rgb(222, 224, 228) },
            rod: if dark { rgb(200, 204, 210) } else { rgb(120, 125, 132) },
            hub: rgb(60, 62, 68),
            motor: if dark { rgb(175, 180, 188) } else { rgb(190, 193, 198) },
            chain: rgb(32, 33, 36),
            force: rgb(230, 72, 60),
            ghost: Color { r: 0.35, g: 0.75, b: 1.0, a: 0.55 },
            grid: if dark { Color { r: 1.0, g: 1.0, b: 1.0, a: 0.08 } } else { Color { r: 0.0, g: 0.0, b: 0.0, a: 0.08 } },
            ink: if dark { rgb(230, 232, 236) } else { rgb(40, 42, 46) },
        }
    }
}

/// Scene coordinates: 1000 × 850 units, 1 m = 900 units, pivot line at y = 420 (y down).
pub const SCENE_W: f32 = 1000.0;
pub const SCENE_H: f32 = 850.0;
/// Scene units per metre: the rod must fit a full circle above and below the pivot.
const M: f32 = 900.0;
const CX: f32 = 500.0;
const PIVOT_Y: f32 = 420.0;
const HALF_TRAVEL: f32 = 0.329;
const ROD: f32 = 0.425;
/// Half the drawn cart width: the end-block faces sit exactly where the cart touches them.
const CART_HALF: f32 = 70.0;

fn rect(x: f32, y: f32, w: f32, h: f32) -> Vec<[f32; 2]> {
    vec![[x, y], [x + w, y], [x + w, y + h], [x, y + h]]
}

fn circle(cx: f32, cy: f32, r: f32) -> Vec<[f32; 2]> {
    (0..28).map(|i| {
        let a = i as f32 * std::f32::consts::TAU / 28.0;
        [cx + r * a.cos(), cy + r * a.sin()]
    }).collect()
}

/// What the controller knows about the rail, drawn on the rig.
pub struct RailMarks {
    /// Cart position known (homed)? If not, the cart is drawn faded.
    pub homed: bool,
    /// Sensor signs/zeros identified? If not, the rod estimate is drawn faded.
    pub calibrated: bool,
    pub x_ref: Option<f64>,
    pub hard_limit: f64,
    pub swing_limit: f64,
}

/// Scene-coordinate anchors for the part labels (they follow the cart).
pub fn part_labels(x: f64, theta: f64, homed: bool) -> Vec<(&'static str, [f32; 2])> {
    let cx = CX + draw_x(x) * M;
    let stop_l = CX - HALF_TRAVEL * M - CART_HALF;
    let stop_r = CX + HALF_TRAVEL * M + CART_HALF;
    let th = theta as f32;
    // Put the rod label beside the rod's midpoint, on the outside of the swing.
    let mid = [cx + 0.5 * ROD * M * th.sin(), PIVOT_Y - 0.5 * ROD * M * th.cos()];
    let mut v = vec![
        ("motor + encoder", [stop_l - 112.0, PIVOT_Y + 64.0]),
        ("end stop", [stop_l - 52.0, PIVOT_Y - 32.0]),
        ("end stop", [stop_r - 6.0, PIVOT_Y - 32.0]),
        ("belt + rails", [stop_r - 40.0, PIVOT_Y + 64.0]),
        (if homed { "cart · angle sensor" } else { "cart: position unknown" }, [cx - 74.0, PIVOT_Y - 64.0]),
        ("rod 425 mm", [mid[0] + 18.0, mid[1] - 8.0]),
    ];
    // The drag chain label follows the chain and is hidden when the chain is short.
    let (start, anchor) = (cx + 30.0, stop_r + 20.0);
    if anchor - start > 220.0 {
        v.push(("drag chain", [(start + anchor) / 2.0 - 30.0, PIVOT_Y - 10.0 - (0.12 * (anchor - start)).clamp(12.0, 45.0) - 30.0]));
    }
    v
}

/// The cart physically cannot leave the end stops; an untrusted estimate can. Draw it on the rail.
fn draw_x(x: f64) -> f32 {
    (x as f32).clamp(-HALF_TRAVEL, HALF_TRAVEL)
}

/// Scene x of a cart position (for markers drawn in the view).
pub fn scene_x(x: f64) -> f32 {
    CX + x as f32 * M
}
pub const RAIL_LABEL_Y: f32 = PIVOT_Y + 84.0;

/// The rig in side elevation. `x` [m], `theta` [rad, 0 up, + tilts toward +x], `pwm`.
pub fn rig(p: &Palette, x: f64, theta: f64, pwm: f64, truth: Option<&TwinView>, hand: bool, marks: &RailMarks) -> Shape {
    let mut s = Shape::new();
    let base_y = PIVOT_Y + 46.0;
    // Base plate and table edge.
    s = s.fill(rect(CX - 470.0, base_y, 940.0, 14.0), p.plate).line(
        [CX - 470.0, base_y],
        [CX + 470.0, base_y],
        1.0,
        LineCap::Butt,
        p.plate_edge,
    );
    // Travel ticks every 10 cm.
    for i in -3..=3 {
        let tx = CX + i as f32 * 0.1 * M;
        s = s.line([tx, base_y + 16.0], [tx, base_y + 22.0], 1.5, LineCap::Butt, p.grid.alpha(0.6));
    }
    // Centre, swing-up limits (amber) and hard limits (red) on the rail scale.
    let mark = |s: Shape, xm: f32, c: Color, h: f32| s.line([CX + xm * M, base_y + 14.0], [CX + xm * M, base_y + 14.0 + h], 2.5, LineCap::Butt, c);
    s = mark(s, 0.0, p.ink.alpha(0.7), 16.0);
    for sgn in [-1.0f32, 1.0] {
        s = mark(s, sgn * marks.swing_limit as f32, rgb(240, 170, 40), 12.0);
        s = mark(s, sgn * marks.hard_limit as f32, rgb(220, 50, 40), 16.0);
    }
    if let (Some(r), true) = (marks.x_ref, marks.homed) {
        let rx = CX + r as f32 * M;
        s = s.fill(vec![[rx, base_y + 14.0], [rx - 8.0, base_y + 28.0], [rx + 8.0, base_y + 28.0]], rgb(90, 170, 255));
    }
    // End blocks (the stops) and the motor with gearbox on the left.
    let stop_l = CX - HALF_TRAVEL * M - CART_HALF;
    let stop_r = CX + HALF_TRAVEL * M + CART_HALF;
    s = s.fill(rect(stop_l - 40.0, PIVOT_Y - 6.0, 40.0, 52.0), p.block);
    s = s.fill(rect(stop_r, PIVOT_Y - 6.0, 40.0, 52.0), p.block);
    s = s.fill(rect(stop_l - 110.0, PIVOT_Y + 2.0, 70.0, 30.0), p.motor);
    s = s.fill(rect(stop_l - 70.0, PIVOT_Y - 2.0, 30.0, 38.0), p.motor.mix(p.block, 0.3));
    for k in 0..4 {
        let fx = stop_l - 104.0 + k as f32 * 12.0;
        s = s.line([fx, PIVOT_Y + 4.0], [fx, PIVOT_Y + 30.0], 1.0, LineCap::Butt, p.block.alpha(0.35));
    }
    // Two rails and the belt between the pulleys.
    s = s.fill(rect(stop_l, PIVOT_Y + 30.0, stop_r - stop_l, 6.0), p.rail);
    s = s.fill(rect(stop_l, PIVOT_Y + 38.0, stop_r - stop_l, 5.0), p.rail.mix(p.plate, 0.4));
    s = s.line([stop_l - 10.0, PIVOT_Y + 14.0], [stop_r + 10.0, PIVOT_Y + 14.0], 3.0, LineCap::Round, p.belt);
    s = s.line([stop_l - 10.0, PIVOT_Y + 24.0], [stop_r + 10.0, PIVOT_Y + 24.0], 3.0, LineCap::Round, p.belt);
    s = s.fill(circle(stop_l - 10.0, PIVOT_Y + 19.0, 7.0), p.hub).fill(circle(stop_r + 10.0, PIVOT_Y + 19.0, 7.0), p.hub);

    let cx = CX + draw_x(x) * M;
    // Drag chain from the cart to the right end block (a slack loop, as in the photo).
    // Fixed end on top of the right end block; the cart end is always to its left.
    let anchor = [stop_r + 20.0, PIVOT_Y - 6.0];
    let start = [cx + 30.0, PIVOT_Y - 10.0];
    let span = (anchor[0] - start[0]).max(20.0);
    let lift = (0.12 * span).clamp(12.0, 45.0);
    let chain = Path::new().move_to(start).cubic_to(
        [start[0] + 0.3 * span, PIVOT_Y - 10.0 - lift],
        [anchor[0] - 0.3 * span, PIVOT_Y - 6.0 - lift],
        anchor,
    );
    s = s.stroke_path(&chain, 6.0, LineCap::Round, p.chain);

    // Cart plate and the pivot hub (faded while its position is unknown).
    let cart_c = if marks.homed { p.cart } else { p.cart.alpha(0.35) };
    s = s.fill(rect(cx - 70.0, PIVOT_Y - 10.0, 140.0, 42.0), cart_c).line(
        [cx - 70.0, PIVOT_Y - 10.0],
        [cx + 70.0, PIVOT_Y - 10.0],
        1.0,
        LineCap::Butt,
        p.plate_edge,
    );
    for bx in [-52.0, 52.0] {
        s = s.fill(circle(cx + bx, PIVOT_Y + 6.0, 6.0), p.hub);
    }

    // Ground-truth ghost (simulation only).
    if let Some(t) = truth {
        let gx = CX + t.state.x as f32 * M;
        let th = t.state.theta as f32;
        let tip = [gx + ROD * M * th.sin(), PIVOT_Y - ROD * M * th.cos()];
        s = s.line([gx, PIVOT_Y], tip, 4.0, LineCap::Round, p.ghost);
    }

    // The rod (8 mm steel, 425 mm) from the pivot.
    let th = theta as f32;
    let tip = [cx + ROD * M * th.sin(), PIVOT_Y - ROD * M * th.cos()];
    let rod_c = if marks.calibrated { p.rod } else { p.rod.alpha(0.35) };
    s = s.line([cx, PIVOT_Y], tip, 8.0, LineCap::Round, rod_c);
    s = s.fill(circle(cx, PIVOT_Y, 13.0), p.hub).fill(circle(cx, PIVOT_Y, 5.0), p.rod);
    if hand {
        s = s.fill(circle(tip[0], tip[1], 16.0), Color { r: 0.95, g: 0.75, b: 0.6, a: 0.85 });
    }

    // Motor force arrow under the cart.
    let f = (pwm as f32 / 1000.0) * 150.0;
    if f.abs() > 2.0 {
        let y = base_y + 66.0;
        let end = cx + f;
        let dir = f.signum();
        s = s
            .line([cx, y], [end, y], 4.0, LineCap::Round, p.force)
            .fill(vec![[end + dir * 12.0, y], [end - dir * 2.0, y - 8.0], [end - dir * 2.0, y + 8.0]], p.force);
    }
    s.view_box(SCENE_W, SCENE_H)
}

pub const PLOT_W: f32 = 600.0;
pub const PLOT_H: f32 = 100.0;

/// One trace over the history window, autoscaled unless `range` is given.
/// Returns the shape and the y range used.
pub fn plot(
    p: &Palette,
    st: &ClientState,
    window: f64,
    range: Option<(f64, f64)>,
    color: Color,
    val: impl Fn(&Telemetry) -> f64,
    reference: Option<f64>,
) -> (Shape, (f64, f64)) {
    let mut s = Shape::new();
    for i in 1..4 {
        let y = PLOT_H * i as f32 / 4.0;
        s = s.line([0.0, y], [PLOT_W, y], 1.0, LineCap::Butt, p.grid);
    }
    for i in 1..10 {
        let x = PLOT_W * i as f32 / 10.0;
        s = s.line([x, 0.0], [x, PLOT_H], 1.0, LineCap::Butt, p.grid);
    }
    let Some(last) = st.last.as_ref() else {
        return (s.view_box(PLOT_W, PLOT_H), range.unwrap_or((-1.0, 1.0)));
    };
    let t1 = last.t;
    let t0 = t1 - window;
    let pts: Vec<(f64, f64)> = st.history.iter().filter(|t| t.t >= t0).map(|t| (t.t, val(t))).collect();
    let (lo, hi) = range.map(|(lo, hi)| {
        if lo < 0.0 && hi < 0.0 {
            // (−min_half_span, −max_half_span): symmetric auto-zoom between the two.
            let m = pts.iter().map(|p| p.1.abs()).fold(0.0, f64::max) * 1.2;
            let half = m.clamp(-lo, -hi);
            (-half, half)
        } else {
            (lo, hi)
        }
    }).unwrap_or_else(|| {
        let lo = pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
        let hi = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
        if !lo.is_finite() {
            (-1.0, 1.0)
        } else {
            let pad = ((hi - lo) * 0.15).max(1e-3);
            (lo - pad, hi + pad)
        }
    });
    let map = |t: f64, v: f64| -> [f32; 2] {
        let x = ((t - t0) / window) as f32 * PLOT_W;
        let y = (1.0 - ((v - lo) / (hi - lo)) as f32) * PLOT_H;
        [x, y.clamp(-2.0, PLOT_H + 2.0)]
    };
    if lo < 0.0 && hi > 0.0 {
        let y = map(t0, 0.0)[1];
        s = s.line([0.0, y], [PLOT_W, y], 1.0, LineCap::Butt, p.ink.alpha(0.35));
    }
    if let Some(r) = reference {
        if r > lo && r < hi {
            let y = map(t0, r)[1];
            s = s.line([0.0, y], [PLOT_W, y], 1.0, LineCap::Butt, color.alpha(0.4));
        }
    }
    // Decimate to ~2 points per horizontal unit.
    let step = (pts.len() / 1200).max(1);
    let line: Vec<[f32; 2]> = pts.iter().step_by(step).map(|&(t, v)| map(t, v)).collect();
    if line.len() >= 2 {
        s = s.stroke(line, 1.6, color);
    }
    (s.view_box(PLOT_W, PLOT_H), (lo, hi))
}
