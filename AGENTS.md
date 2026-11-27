# AGENTS.md: deploying and operating the pendulum on real hardware

You are deploying software that **moves a motor** on a physical machine near people. Follow these
steps in order. Do not skip checks. When a check fails, stop and follow the "if it fails" line, or
ask the human. Never guess.

Read `README.md` for background. This file is the procedure and the rules.

---

## 0. Rules (read these first)

### Always

- Before **any** command that can move the motor (Calibrate, Home, Swing up, Catch, Jog, Hold,
  Move, Damp, Push), **ask the human to confirm** that:
  1. nobody's hands, cables or objects are on or near the rail or in the rod's swing circle
     (0.85 m diameter around the pivot, above **and below** the rail);
  2. they can reach the 12 V power switch or plug right now.
- Run `pendulum-cli stop` the moment anything looks wrong (unexpected motion, noise, a fault you
  don't understand). Stopping is always safe.
- After every server restart or board power cycle, run **Home** before any closed-loop command.
- Report every warning and fault message to the human verbatim.
- Make one change at a time, and write down what you changed and why.

### Never

- **Never edit these files**:
  `crates/pendulum-core/src/protocol.rs`, `link.rs`, `engine.rs`, `estimator.rs`, `lqr.rs`,
  `control.rs`, `calibration.rs`, `model.rs`, and anything in `crates/pendulum-twin/`.
  These are tested together; a "small fix" there can make the cart run into the end stops. If you
  believe one of them is wrong, describe the problem to the human instead.
- Never raise `rail.hard_limit_m` above `measured travel / 2 − 0.025` (measured travel is in the
  calibration report; with the expected 0.658 m that is 0.30). Never raise `rail.swing_limit_m`
  above 0.22.
- Never raise `lqr.pwm_limit`, `swingup.pwm_limit` or `calibration.home_pwm` above their defaults.
- Never set `lqr.integral = false`.
- Never edit `/var/lib/pendulum/calibration.toml` by hand. Recalibrate instead.
- Never run Swing up on hardware before a calibration has **passed** the checks in step 6.
- Never kill the server with `kill -9`/SIGKILL while the motor might be enabled. Use
  `sudo systemctl stop pendulum-server`, which disables the motor first.
- Never expose port 7878 to the internet. There is no authentication.
- Never change the UART baud (`link.baud`) or `control.rate_hz` above 250.

### You may change (config only, `/etc/pendulum/pendulum.toml`, then restart the service)

| key | when | allowed values |
|---|---|---|
| `sensors.swap_fields` | step 5 or the "outside the 12-bit sensor range" fault says so | `true`/`false` |
| `sensors.angle_counts_per_rev` | step 5 upright check fails consistently | measured value (see step 5) |
| `rail.travel_m` | calibration says the travel is implausible **and** you measured the real end-stop-to-end-stop travel of the cart with a ruler | measured metres (expected ≈0.658) |
| `rail.hard_limit_m` | after calibration, if measured travel is smaller than 0.658 m | ≤ measured travel/2 − 0.025 |
| `server.bind` | to restrict network access | `"0.0.0.0:7878"` or `"127.0.0.1:7878"` |
| `calibration.excite_pwm` | "angle-sign regression is weak" twice in a row | 160 → 200 (max 220) |
| `lqr.r` | balancing buzzes / PWM very noisy | 0.5 → 1.0 → 2.0 |
| `swingup.k_energy` | swing-up never reaches the top after 20 s | 60 → 80 (max 100) |
| `swingup.catch_cart_speed` | frequent "catch failed" events | 0.4 → 0.3 |

Anything not in this table: ask the human.

---

## 1. Know the machine

```
 motor+encoder  end stop        cart + angle sensor (pivot)        end stop
     [M]=[|]=====|-----------------[ o ]-----------------|====[|]
                                     \   rod 425 mm (steel), swings a full circle
   belt drives the cart along two rails; cart travel ≈ 0.658 m (±0.329 m from centre)
 ACROME controller shield on the Pi GPIO header → /dev/serial0, 115200 baud. Supply: 12 V 2.5 A
```

- `x` = cart position in metres, 0 = centre, positive = the direction positive PWM moves the cart.
- `θ` = rod angle, 0 = upright, ±180° = hanging down.
- PWM ranges from −1000 to +1000 (fraction of 12 V × 1000).

---

## 2. Prepare the Pi (once)

1. Ask the human for: the Pi's hostname/IP, an SSH user with sudo, and confirmation that the ACROME
   shield is on the GPIO header and the pendulum's 12 V supply is connected (it may stay **off** for now).
2. Check SSH: `ssh USER@HOST uname -m`. Expected `aarch64` (or `armv7l`).
   *If it fails:* ask the human for the correct address/credentials.
3. From the repository root on the build machine:
   ```sh
   deploy/deploy.sh --setup-uart USER@HOST
   ssh USER@HOST sudo reboot
   ```
   The script prints which build method it used. On a machine without `cargo-zigbuild` or
   `cross`, it builds on the Pi (`remote`), which is slow the first time (5–15 min) and may ask to
   install Rust on the Pi. Answer `y`.
4. After the reboot, check:
   ```sh
   ssh USER@HOST 'ls -l /dev/serial0; systemctl is-active pendulum-server; journalctl -u pendulum-server -n 20 --no-pager -o cat'
   ```
   Expected: `/dev/serial0 -> ttyAMA0`, `active`, and a log line `serving on 0.0.0.0:7878 (serial /dev/serial0 @115200), 250 Hz`.
   Also look for `control thread: SCHED_FIFO 80` (if it says "no realtime scheduling", note it but continue).
   *If `serial0 -> ttyS0`:* the UART overlay was not applied. Re-run with `--setup-uart` and reboot.
   *If the service is not active:* show the human the journal output.

## 3. Talk to the board (motor stays disabled)

1. Ask the human to switch on the 12 V supply.
2. `ssh USER@HOST pendulum-cli status`
   Expected: `mode Disabled`, a `board firmware X hardware Y` line, `link ok N` increasing and
   `timeouts 0` (run it twice).
   *If `timeouts` grows and `ok` stays 0:* stop. Check the shield is seated, 12 V is on, and
   `/dev/serial0` points to `ttyAMA0`. Report to the human.

## 4. Watch live values

Use the dashboard: `ssh -t USER@HOST pendulum-cli watch` (quit with `q`; Space = STOP).
Or from the human's computer: `pendulum-cli --host HOST watch`, or the GUI → "Raspberry Pi" tab → `HOST:7878` → Connect.

## 5. Sensor check by hand (motor DISABLED; mode must say DISABLED)

This verifies the sensor mapping, which is inferred and not documented by ACROME. Do it carefully.

1. Ask the human to let the rod hang still. Note `raw angle` (call it H; any value 0–4095).
2. Ask the human to **slowly turn the rod by hand through one full turn**.
   Expected: `raw angle` changes smoothly and wraps once (passes 4095→0 or 0→4095), and
   `raw encoder` stays almost constant.
   *If `raw encoder` changes a lot instead and `raw angle` stays constant:* the fields are swapped.
   Set `sensors.swap_fields = true` in `/etc/pendulum/pendulum.toml`, run
   `sudo systemctl restart pendulum-server`, and repeat this step.
3. Ask the human to **hold the rod straight up**. `raw angle` should be about H ± 2048 (modulo 4096),
   within ±40 counts.
   *If it is consistently off by more:* the sensor is not 4096 counts per turn. Compute
   `angle_counts_per_rev = 2 × |upright − H|` (use the modulo distance), tell the human, and only
   set it if they agree.
4. Ask the human to **push the cart slowly by hand** from one end to the other.
   Expected: `raw encoder` changes by about 5000–5500 counts end to end (it may wrap past 65535↔0),
   and `raw angle` changes only because the rod swings.
   *If it changes by less than 3000:* report it. The travel or encoder resolution differs from expected.
5. Leave the rod hanging still and the cart near the middle.

## 6. Calibrate

1. Get the safety confirmation from §0. Tell the human: "The cart will drive into both end blocks
   at moderate speed, then shake the rod for about 30 seconds."
2. Run `ssh USER@HOST pendulum-cli calibrate --wait`
3. Acceptance checks on the printed report and events. **All** must pass:
   - The last event is `calibration complete` (not a fault).
   - `measured travel` is 0.60–0.70 m.
   - `cart: … N/PWM` is between 0.025 and 0.060, and `(R² …)` is **≥ 0.90**.
   - `rod: small-angle period` is between 1.00 and 1.12 s.
   - `angle sign` line says `(forced-response gain …)` with |gain| ≥ 0.5.
   - No `[Warn]` lines, or only "rod did not settle" (acceptable once).
   *If any check fails:* do not continue. Re-run once with the rod hanging still. If it fails
   again, send the full output to the human and stop.
4. The calibration is saved to `/var/lib/pendulum/calibration.toml` automatically.

## 7. Catch test (before the first swing-up)

1. Safety confirmation. Run `pendulum-cli catch`. The motor stays off until the rod is near upright.
2. Ask the human to lift the rod slowly to upright by hand **and let go when the cart starts to
   move** (mode becomes BALANCE).
3. Expected: the rod stays up; the cart moves a few centimetres and settles near the centre within
   about 20 s. Watch the `θ` plot: oscillations within ±3°.
   *If the cart runs toward an end, the rod falls immediately, or it buzzes loudly:* `pendulum-cli stop`,
   then report. Do not try swing-up.
4. Test a disturbance: `pendulum-cli push 300 0.1`. It should recover within 2 s.
5. `pendulum-cli stop`.

## 8. Swing-up

1. Safety confirmation (rod swing circle clear!). Rod hanging, cart homed.
2. `pendulum-cli swing-up`. Expected: the rod swings higher each time and is caught within about
   3 to 10 s (event `caught: balancing`). Events like `catch failed … re-centring` followed by a
   later catch are normal.
3. Watch it balance for 60 s. Then `pendulum-cli record --out /tmp/run.csv --secs 30` and report
   the θ rms (`theta` column, radians) to the human. Expected below 0.04 rad (2.3°).
4. To finish: `pendulum-cli stop` (the rod falls and swings freely; that is expected), then
   `pendulum-cli damp` to calm the rod and park the cart.
   *If swing-up does not catch within 30 s:* `stop`, report, see the tuning table in §0.
   *If a `FAULT: cart beyond hard limit` occurs:* report; do not change limits.

## 9. After a restart / power cycle

The calibration is kept, but the cart position is not. Every time:
`pendulum-cli status` → `pendulum-cli home` (safety confirmation first; the cart touches both end stops)
→ then Catch or Swing up.
If homing is impossible (something blocks an end), ask the human to place the cart at the centre
by hand with the motor disabled, then `pendulum-cli zero`.

## 10. Updating the software

```sh
deploy/deploy.sh USER@HOST          # keeps config + calibration; the old server disables the motor before stopping
```
Then repeat §3 and §9. If `/etc/pendulum/pendulum.toml.new` appears, tell the human; do not merge
it yourself unless asked.

## 11. Fault reference

| fault / message | meaning | what you do |
|---|---|---|
| `lost contact with the board` | 25 replies missed | check 12 V and cable; `reset`; if it repeats, stop and report |
| `cart beyond hard limit` | cart passed ±0.30 m in closed loop | `stop`, `reset`, `home`; report |
| `rod fell` (Catch/Balance) | rod passed 0.8 rad | `reset`; try again once; report if repeated |
| `rod-angle reading … outside the 12-bit sensor range` | fields swapped | §5 step 2 fix |
| `calibration failed: cart did not move` | motor not powered or driver problem | check 12 V; report |
| `calibration failed: end-to-end travel …` | blocked rail / wrong travel / swapped fields | clear rail; §5; report |
| `calibration failed: rod …` | angle sensor problem | §5; report |
| `refused: cart not homed` | position unknown | `home` |
| `refused: fault active` | a fault must be cleared | read the fault, then `reset` |

Clearing a fault (`pendulum-cli reset`) never moves the motor.

## 12. Developing or testing without hardware

Everything above can be rehearsed on the digital twin. The procedure and messages are identical:

```sh
cargo run --release -p pendulum-server -- --twin --config /dev/null --calibration /tmp/twin-calibration.toml --bind 127.0.0.1:7878
cargo run --release -p pendulum-cli -- --host 127.0.0.1:7878 calibrate --wait
cargo run --release -p pendulum-gui      # "Simulation" tab
cargo test --release -p pendulum-core -p pendulum-twin    # must pass before any deploy
```

Before deploying a modified build, `cargo test --release -p pendulum-core -p pendulum-twin` must pass.
