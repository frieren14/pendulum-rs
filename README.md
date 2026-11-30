# ACROME Linear Inverted Pendulum: controller, CLI, GUI and digital twin

Rust software for the [ACROME Linear Inverted Pendulum](https://acrome.net/product/linear-inverted-pendulum)
(belt-driven cart, 425 mm steel rod, ACROME controller board on a Raspberry Pi):

- **`pendulum-server`** runs on the Pi. It talks to the ACROME board over the Pi's UART at 250 Hz,
  swings the rod up with energy pumping, balances it with an LQR (with integral action), runs
  calibration/system identification, and serves live state, telemetry and commands over TCP.
- **`pendulum-cli`** is a terminal dashboard and command tool (also runs on the Pi itself).
- **`pendulum-gui`** is a desktop app ([Rune](https://github.com/anomalyco/rune)) with a labelled
  drawing of the rig, live plots and controls. It works in two modes:
  - **Raspberry Pi**: connect to the server and watch/control the real pendulum.
  - **Simulation**: runs the *same control engine* against a **digital twin**: an emulated ACROME
    board (byte-exact protocol, UART timing) plus a physics model calibrated against a real
    unit. Calibration, homing, swing-up and balance behave as on the hardware.

![The desktop app in Simulation mode: the rig drawing with the cart balancing the rod, live plots, LQR controls and the digital-twin panel](docs/screenshot.png)

*The GUI balancing the digital twin after calibration. The Calibration panel compares the identified model with the twin's hidden "true" values.*

> **⚠️ Untested on real hardware.** All of this has been developed and tested only against the
> digital twin. It has not yet run on a physical ACROME pendulum or a Raspberry Pi, and the deploy
> script has not been run against a real Pi. Some hardware details are inferred rather than
> documented (see [What we know about the hardware](#what-we-know-about-the-hardware-and-how-sure-we-are)).
> Treat the first hardware run as a test: follow `AGENTS.md` step by step, and keep the 12 V supply
> within reach.

> **Agents deploying this to real hardware: read [`AGENTS.md`](AGENTS.md) first.** It has the
> step-by-step procedure, the acceptance checks, and the list of things you must not change.

---

## Contents

1. [Quick start (simulation, no hardware)](#quick-start-simulation-no-hardware)
2. [Architecture](#architecture)
3. [What we know about the hardware (and how sure we are)](#what-we-know-about-the-hardware-and-how-sure-we-are)
4. [Deploying to the Raspberry Pi](#deploying-to-the-raspberry-pi)
5. [First run on the real pendulum](#first-run-on-the-real-pendulum)
6. [Operating it](#operating-it)
7. [Calibration and homing](#calibration-and-homing)
8. [Safety](#safety)
9. [Tuning](#tuning)
10. [The digital twin](#the-digital-twin)
11. [Troubleshooting](#troubleshooting)
12. [Development](#development)

---

## Quick start (simulation, no hardware)

Requirements: Rust 1.85+ (edition 2024). The GUI on Linux also needs the xkbcommon and Wayland
development packages (`dnf install libxkbcommon-devel wayland-devel` /
`apt install libxkbcommon-dev libwayland-dev`).

```sh
# Desktop app, starts in Simulation mode
cargo run --release -p pendulum-gui

# Terminal dashboard on an in-process simulation
cargo run --release -p pendulum-cli -- --sim

# A simulated server (same as the Pi, but with the twin) + the CLI against it
cargo run --release -p pendulum-server -- --twin --config /dev/null --calibration /tmp/twin-calibration.toml --bind 127.0.0.1:7878
cargo run --release -p pendulum-cli -- --host 127.0.0.1:7878 calibrate --wait
cargo run --release -p pendulum-cli -- --host 127.0.0.1:7878 swing-up
cargo run --release -p pendulum-cli -- --host 127.0.0.1:7878 watch
```

In the GUI's Simulation mode: press **Calibrate** (about 30 s; the cart drives to both ends), then
**Swing up & balance**. The right-hand column lets you change the twin's hidden physics, make a
**New unit** (randomised ±15 % like a different physical pendulum), tap the rod, or hold it upright
by hand (for **Catch**). The Calibration panel compares what the controller identified with the
twin's true values.

Headless snapshots (no display needed):
`target/debug/pendulum-gui --snap out.png --scene demo|swing|calibrated|light --settle`.

---

## Architecture

```
crates/
  pendulum-core    shared library (no OS-specific code)
    protocol.rs      ACROME board wire protocol (frames, CRC32/MPEG-2), tested against ACROME's vectors
    link.rs          ByteLink trait + Board driver (framing, resync, CRC, timeouts)
    clock.rs         real and virtual clocks
    model.rs         cart-pole plant model (defaults = measured values from a real unit)
    estimator.rs     sensor decoding + delay-compensating EKF and predictor
    lqr.rs           ZOH discretisation + discrete Riccati (LQR/LQI design)
    control.rs       energy swing-up, LQI balance, cart positioner, hanging-rod damping
    calibration.rs   calibration / system identification state machine and fits
    engine.rs        the real-time loop: exchange → estimate → supervise → command; safety
    net.rs           messages, fan-out hub, TCP server, Session (TCP or in-process)
    client.rs        client-side state shared by CLI and GUI
    config.rs        TOML config and persisted calibration
  pendulum-twin    digital twin: physics (10 kHz), sensors, emulated board, TwinLink
  pendulum-server  the Pi binary: serial port, TCP, signals, realtime priority
  pendulum-cli     terminal dashboard + one-shot commands + CSV recording
  pendulum-gui     Rune desktop app
deploy/
  deploy.sh                 build + install + start on the Pi
  pendulum.toml             default config installed to /etc/pendulum/pendulum.toml
  pendulum-server.service   systemd unit
```

The only difference between the real pendulum and the simulation is the `ByteLink`:
`SerialLink` (`/dev/serial0`) or `TwinLink` (the emulated board). Everything above it,
including framing, timing, estimation, calibration and control, is the same code.

### Control loop (250 Hz)

Each 4 ms tick does **one** command/reply exchange with the board (that is the only way the board
reports measurements): it sends the command computed in the previous tick and receives the sensor
sample. The rod-angle sensor lags about 20 ms, so the estimator runs an EKF at the time the angle
sample actually describes and then predicts forward through the commands already sent, to the
moment the next command takes effect.

Modes (supervisor state machine in `engine.rs`): `Disabled`, `Hold`, `Jog`, `Calibrating`,
`Homing`, `Moving`, `DampDown`, `SwingUp` (and internal `Recover`), `Catch`, `Balance`, `Fault`.

### Network protocol

Newline-delimited JSON over TCP port **7878**. Commands look like
`{"cmd":"swing_up"}`, `{"cmd":"jog","pwm":250,"duration":0.2}`; see `Command` in
`crates/pendulum-core/src/net.rs`. The server streams `hello`, `telemetry` (125 Hz by default),
`status`, `event` and `calibration` messages. **There is no authentication.** Anyone who can
reach the port can move the motor, so keep the Pi on a trusted network or set
`server.bind = "127.0.0.1:7878"` and use SSH port forwarding.

---

## What we know about the hardware (and how sure we are)

| Fact | Value | Source / confidence |
|---|---|---|
| Board link | Pi GPIO UART `/dev/serial0`, 115200 8N1 | ACROME `acrome` Python library default. **High** |
| Command frame | `55 BF cfg motor:i16le crc32` (cfg bit0 enable, bit1 reset encoder), 9 bytes | ACROME library + its unit-test byte vectors (reproduced in our tests). **High** |
| Reply frame | `55 BF position:u16le encoder:u16le crc32`, 10 bytes | same. **High** |
| CRC | CRC-32/MPEG-2, little-endian | same. **High** |
| Motor command | PWM duty −1000…1000 of the 12 V supply | ACROME library clamps to ±1000. **High** |
| `position` field = **rod angle**, 12-bit absolute, 4096 counts/rev | | Inferred: published hardware study quantises the angle at 12 bits; ACROME library naming. **Medium**: verify with the sensor check in AGENTS.md |
| `encoder` field = **cart** encoder, 16-bit wrapping, ≈8006 counts/m | | Published study: 5268 counts over 0.658 m. **Medium**: calibration measures it |
| Cart travel between end stops | ≈0.658 m (rail/workspace spec says 800 mm) | Published study. Calibration measures it |
| Physical parameters | cart 0.472 kg, rod 0.168 kg, COM 0.2125 m, 34 N·s/m viscous, 1.45/1.53 N Coulomb, 2.0 N stiction, 0.0392 N per PWM, 4.6 Hz actuator lag, ~20 ms angle delay, rod period 1.06 s | Hardware identification of a real ACROME unit (NUS sim-to-real project, 2026). Consistent with ACROME's 1000 mm/s max-speed spec. Our calibration re-identifies the control-relevant ones |
| Cart friction with the **driver on** | Coulomb 1.45/1.53 N, viscous 34 N·s/m; static 3.0 N | Published hardware fit (driver on). Their static fit hit its 2.0 N bound and a slow ramp broke away at 60–120 PWM (2.4–4.7 N), so we use 3.0 N |
| Cart friction with the **driver off / unpowered** | static 5.0 N, Coulomb 3.5 N, viscous 9.2 N·s/m | **Not measured.** Observed on the real unit: a swinging rod does not move the cart with the motor off (the cart must back-drive belt, gearbox and motor). A rod falling from upright pushes the cart sideways with at most ≈3.8 N, so stiction must exceed that |
| Board watchdog (motor off if the host stops talking) | **Unknown** | Not documented. **Assume there is none** (see Safety) |

---

## Deploying to the Raspberry Pi

Prerequisites on the Pi: Raspberry Pi OS (Bookworm or later, 64-bit recommended), SSH access with
a sudo-capable user, network reachable from your machine, the ACROME controller shield on the GPIO
header, and the pendulum's 12 V supply.

```sh
# First time: also enables the GPIO UART and removes the serial console (needs a reboot afterwards)
deploy/deploy.sh --setup-uart pi@raspberrypi.local
ssh pi@raspberrypi.local sudo reboot

# Later deploys (keeps /etc/pendulum/pendulum.toml and the calibration)
deploy/deploy.sh pi@raspberrypi.local
```

The script detects the Pi's architecture and picks a build method:

| method | needs on your machine | notes |
|---|---|---|
| `zig` | `rustup target add aarch64-unknown-linux-gnu`, `cargo install cargo-zigbuild`, `zig` | fastest |
| `cross` | `cargo install cross`, Docker or Podman | |
| `remote` (fallback) | nothing | copies the server/CLI sources to the Pi and builds there; offers to install Rust on the Pi; first build takes several minutes |

It installs `/opt/pendulum/pendulum-server`, `/opt/pendulum/pendulum-cli` (also linked to
`/usr/local/bin/pendulum-cli`), `/etc/pendulum/pendulum.toml` (only if absent; new defaults go to
`pendulum.toml.new`), and the systemd unit `pendulum-server.service`, running as system user
`pendulum` (group `dialout`, realtime capability). Calibration is stored in
`/var/lib/pendulum/calibration.toml`.

Useful commands on the Pi:

```sh
systemctl status pendulum-server
journalctl -u pendulum-server -f            # live log
sudo systemctl restart pendulum-server
pendulum-cli status
pendulum-cli watch                          # use `ssh -t` for the dashboard
deploy/deploy.sh --uninstall pi@raspberrypi.local   # from your machine
```

`--setup-uart` adds `enable_uart=1` and `dtoverlay=disable-bt` to `config.txt` (this puts the
stable PL011 UART on GPIO14/15 and turns Bluetooth off) and removes the serial console from
`cmdline.txt`. Backups are written as `*.pendulum.bak`.

---

## First run on the real pendulum

Follow [`AGENTS.md`](AGENTS.md) §4 exactly. In short:

1. Power and network checks, then `pendulum-cli status` should report the board firmware/hardware version.
2. **Sensor check by hand with the motor disabled**: turn the rod and watch `raw angle`; push the
   cart and watch `raw encoder`.
3. **Calibrate** with the rod hanging still and nothing near the rail. Check the report.
4. **Catch** test (lift the rod by hand) before the first **Swing up**.

---

## Operating it

| Action | GUI | CLI | What it does |
|---|---|---|---|
| Stop | **STOP** button, Space, Esc | `pendulum-cli stop`, Space/Esc in `watch` | Disables the motor driver. Always accepted |
| Calibrate | Setup → Calibrate | `calibrate --wait`, `k` | Full calibration + identification (≈30 s, moves the cart to both ends) |
| Home | Setup → Home | `home`, `h` | Finds the end stops and the centre. **Needed after every server restart or board power cycle** |
| Zero cart here | Setup → Zero cart here | `zero`, `z` | Declares the current position the centre (use only if homing is impossible) |
| Swing up & balance | Run → Swing up | `swing-up`, `s` | Energy pumping, then LQR catch; retries automatically if a catch fails |
| Catch | Run → Catch | `catch`, `c` | Motor off until you lift the rod near upright by hand, then balances |
| Damp & park | Run → Damp & park | `damp`, `d` | Calms the hanging rod and centres the cart |
| Hold | Run → Hold | `hold`, `o` | Driver on, zero PWM (cart is braked by back-EMF) |
| Jog | Manual → ◀ Jog ▶ | `jog -- -250 0.2`, ←/→ | Open-loop PWM pulse (max 600, max 2 s) |
| Push | Manual → ◀ Push ▶ | `push 500 0.1`, `p`/`P` | Disturbance on top of the balance controller |
| Cart set-point | Manual → slider | `ref 0.05`, `[`/`]` | Moves the balanced rod along the rail (±150 mm) |
| Record | | `record --out run.csv --secs 30` | Telemetry to CSV |
| Reset fault | Run → Reset fault | `reset`, `r` | Clears a fault (motor stays disabled) |

**Closing the GUI or CLI never changes what the pendulum is doing.** Use STOP first.

---

## Calibration and homing

The cart encoder is **relative**: after the server restarts, the software does not know where the
cart is. Every closed-loop mode is refused until the cart is homed (`Home` or `Calibrate`), and the
GUI fades the cart and shows a banner until then.

**Calibrate** (full, ≈30 s) does, in order:

1. **Settle**: motor off, waits (up to 90 s) for the rod to hang still and records the hanging
   angle reading. This defines the angle zero.
2. **Motor direction**: short +250 PWM pulse (then −250 if the cart cannot move, at the + end); positive x is defined as the direction positive PWM
   drives the cart.
3. **Range**: drives at PWM 300 into the − end stop and then the + end stop, detecting the stall.
   This gives the travel in counts, counts/m, and the centre.
4. **Centre**: moves to the middle.
5. **Starting force**: slow PWM ramp each way; a stiff cart gets stronger pulses in the next step.
6. **Cart identification**: ten PWM pulses with re-centring; fits actuator gain, lag, viscous and
   Coulomb friction. If the fit fails, calibration fails: the published numbers are never used instead.
7. **Rod excitation**: shakes the cart at the rod's resonance until the swing grows (this also gives
   the angle sensor's sign).
8. **Free swing**: holds the cart for 6 s and fits the rod's natural frequency and damping.

The result is applied immediately (the LQR is redesigned for the identified model) and saved to
`calibration.file`. It survives restarts, but **homing does not**: run **Home** after every
restart. Home only does steps 2 to 4.

A failed calibration leaves the old calibration in place and puts the engine into `Fault` with
the reason. Fix the cause and press Reset fault.

---

## Safety

**The software is not a safety system.** Keep the 12 V supply's switch or plug within reach every
time the motor can be enabled.

Built-in protections:

- The motor is enabled only in explicit modes; the server starts `Disabled`.
- STOP is accepted in every state, including Fault.
- Rail limits: closed-loop modes fault (motor off) if |x| > `rail.hard_limit_m` (0.30 m;
  end stops at ≈0.329 m). Swing-up keeps the cart within `rail.swing_limit_m` (0.20 m), and a
  catch that would run out of rail is abandoned (the cart re-centres and swing-up restarts).
- Jog is limited to 600 PWM and 2 s, and stops at the rail limit once homed.
- Link loss: after 25 missed replies (100 ms) the engine faults and disables the motor.
- On SIGTERM/SIGINT (including `systemctl stop`) the server sends motor-disable frames before
  exiting. If the control thread panics, the server reopens the port and sends disable frames.
- Implausible sensors (angle outside 12-bit range, wrong travel) stop calibration with a fault.

**Not covered**: if the Pi loses power, the kernel hangs, or the server is killed with SIGKILL
while the motor is enabled, the board may keep applying the last PWM (its watchdog behaviour is
unknown). The cart then runs into an end stop until the stall is noticed. This is why the 12 V
supply must be reachable.

During **Calibrate** and **Home** the cart deliberately drives into both end blocks at moderate
speed (PWM 300, about 0.3 m/s). Keep hands, cables and objects off the rail. During swing-up the rod
sweeps a 0.85 m circle around the pivot, below and above the rail, so keep that space clear.

---

## Tuning

All tunables are in `/etc/pendulum/pendulum.toml` (restart the service after editing). LQR
weights and swing-up gains can also be changed live (GUI LQR panel / `SetLqr`), but those live
changes are **not saved**. Copy good values into the config file.

| Setting | Default | Safe range | Effect |
|---|---|---|---|
| `lqr.q` = [x, θ, v, ω, F, ∫x] | [100, 300, 5, 2, 0, 200] | each ×0.3…×3 | larger x/∫x = stiffer centring (more cart motion); larger θ = tighter angle |
| `lqr.r` | 0.5 | 0.1…2 | smaller = more aggressive (noisier PWM) |
| `lqr.friction_comp` | 0.6 | 0…1 | Coulomb feed-forward fraction |
| `lqr.integral` | true | keep true | integral on cart position: cancels angle-sensor zero drift |
| `swingup.k_energy` | 60 | 30…100 | pumping strength |
| `swingup.a_max` | 12 | 8…14 m/s² | max cart acceleration while pumping |
| `swingup.k_x`, `k_v` | 12, 3 | ×0.5…×2 | cart centring during swing-up |
| `swingup.catch_angle`, `catch_rate` | 0.6 rad, 7 rad/s | 0.3…0.6, 4…8 | when to hand over to the LQR |
| `swingup.catch_cart_speed` | 0.4 m/s | 0.25…0.5 | only catch when the cart has room |
| `rail.swing_limit_m` | 0.20 | 0.15…0.22 | swing-up travel |
| `rail.hard_limit_m` | 0.30 | ≤ measured travel/2 − 0.025 | fault limit |
| `estimator.r_angle` | 0.0045 rad | 0.003…0.01 | trust in the angle sensor |
| `calibration.home_pwm` | 300 | 180…300 | end-stop seeking speed |
| `control.rate_hz` | 250 | 200…250 | loop rate (one board exchange per tick) |

Tuning workflow: try the change in the GUI's Simulation mode first, on several **New unit**s. Then
on the hardware, change one value at a time and compare `pendulum-cli record` runs (θ rms, PWM
std, cart std).

Typical balance on the twin: θ ≈ 1.0° rms, cart ±10 mm, catch 1.5 to 3 s after starting swing-up.
For comparison, the published hardware results are 0.98° (best) and 1.39° (ACROME's factory LQR).

---

## The digital twin

`pendulum-twin` models, at 10 kHz:

- the coupled cart–rod dynamics, the actuator's first-order lag and pure delay, and viscous,
  Coulomb and **stick-slip static** friction on the cart (different with the driver on or off);
  viscous and Coulomb friction at the pivot; end stops (stiff contact). With the driver off,
  the cart has higher friction (it must back-drive the gearbox), so a swinging rod leaves it in place;
- rod-angle sensor: 12-bit, ~20 ms delay, 4.2 mrad noise, slow zero drift (Ornstein–Uhlenbeck);
  cart encoder: quantised, 16-bit wrap, reset bit;
- drive vibration (fitted process noise on the rod, only while the driver is on);
- the board: byte-stream parser with header resync and CRC (bad frames get no reply), ping and
  board-info replies, enable/reset semantics, PWM clamp, 115200-baud byte timing plus firmware
  latency and host jitter, optional reply loss/corruption, optional watchdog, optional swapped
  reply fields;
- installation randomness for **New unit**: sensor zero, sensor signs, encoder power-up value,
  start position, and ±spread on physical parameters.

Defaults are the hardware-identified values cited in `crates/pendulum-core/src/model.rs`.
Where real hardware will still differ: belt elasticity and gearbox backlash are not modelled, and
the exact rod-angle sensor behaviour (potentiometer dead band, if any) is unknown.

Known weak spot: on some randomised twin units (weak actuator plus high friction), swing-up needs
several catch attempts. One of 40 test units took about 17 s and five attempts to hold the rod.
It never faults, but it is slow.

---

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| `opening /dev/serial0` fails | UART not enabled, or service user not in `dialout` | `deploy.sh --setup-uart` + reboot; `groups pendulum` |
| `board did not answer ping/info` and link timeouts | wrong port/baud, shield not seated, board unpowered, serial console still on the port | check `ls -l /dev/serial0` (should point to `ttyAMA0`), 12 V on, reseat shield |
| Fault: "rod-angle reading … outside the 12-bit sensor range" | reply fields swapped on this board revision | set `sensors.swap_fields = true`, restart, recalibrate |
| Calibration fault: "cart did not move" | motor not powered / driver fault / fields swapped | check 12 V; check `raw encoder` changes when pushing the cart by hand |
| Calibration fault: travel counts implausible | cart blocked before an end stop, wrong `rail.travel_m`, or swapped fields | clear the rail; measure the travel; set `rail.travel_m` |
| Calibration fault: "rod did not respond" / "frequency implausible" | angle sensor disconnected or rod loose | check `raw angle` while turning the rod by hand |
| Warning "angle-sign regression is weak" | rod barely moved during excitation | recalibrate; if it repeats, raise `calibration.excite_pwm` to 200 |
| Balances but the cart sits off-centre | angle zero drift | normal; the integral term corrects it within ~20 s; recalibrate if it is large |
| Balances but buzzes/oscillates | model mismatch or delay | recalibrate; then raise `lqr.r` (e.g. 1.0) |
| Swing-up never catches | weak actuator / high friction unit | raise `swingup.k_energy` (80); check calibration report |
| Frequent "catch failed, re-centring" | catching too late on a short rail | lower `swingup.catch_cart_speed` to 0.3 |
| `overruns` increasing in status | CPU contention, no realtime priority | check the log line "control thread: SCHED_FIFO"; stop other load on the Pi |

---

## Development

```sh
cargo test --release -p pendulum-core -p pendulum-twin -p pendulum-cli -p pendulum-gui
cargo run --release -p pendulum-twin --example trace -- 12 0      # headless swing-up trace (CSV)
cargo run --release -p pendulum-twin --example trace -- 12 17 0.15 # ... on randomised unit 17
```

The integration tests in `crates/pendulum-twin/tests/closed_loop.rs` run the real engine against
the twin on virtual time: calibration must recover the hidden parameters and signs, swing-up and
balance must work on randomised units and with a lossy link, integral action must centre the cart
under a 20 mrad sensor offset, and swapped reply fields must be detected.

The GUI depends on Rune pinned to a `dev` revision; the `[patch.crates-io]` block in the root
`Cargo.toml` must use the same revision (see Rune's README, "Depending on Rune"). The server and
CLI do not depend on Rune.
