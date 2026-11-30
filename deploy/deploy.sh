#!/usr/bin/env bash
# Build pendulum-server for the Raspberry Pi, install it as a systemd service, start it.
#
#   deploy/deploy.sh pi@raspberrypi.local                 # build (auto method), install, start
#   deploy/deploy.sh --setup-uart pi@raspberrypi.local    # also enable the GPIO UART (needs a reboot)
#   deploy/deploy.sh --method remote pi@raspberrypi.local # build on the Pi itself
#   deploy/deploy.sh --new-config pi@raspberrypi.local    # also replace the Pi's config (old one kept as .bak)
#   deploy/deploy.sh --uninstall pi@raspberrypi.local
#
# Build methods (auto picks the first that works):
#   zig    cargo zigbuild (needs: rustup target add <target>, cargo install cargo-zigbuild, zig)
#   cross  cross build    (needs: cargo install cross, plus docker or podman)
#   remote copy the server sources to the Pi and build there (needs rustup on the Pi; the
#          script offers to install it). Only the core/twin/server crates are sent: the GUI's
#          dependencies never touch the Pi.
#
# Installs: /opt/pendulum/pendulum-server, /opt/pendulum/pendulum-cli (+ /usr/local/bin link), /etc/pendulum/pendulum.toml (kept if present),
# /etc/systemd/system/pendulum-server.service, system user "pendulum" (group dialout).
# Calibration is kept in /var/lib/pendulum/calibration.toml across deploys.
set -euo pipefail

METHOD=auto
SETUP_UART=0
UNINSTALL=0
NEW_CONFIG=0
START=1
HOST=""
ROOT="$(cd "$(dirname "$0")/.." && pwd)"

die() { echo "error: $*" >&2; exit 1; }
say() { printf '\033[1m==> %s\033[0m\n' "$*"; }

while [[ $# -gt 0 ]]; do
  case "$1" in
    -m|--method) METHOD="$2"; shift 2 ;;
    --setup-uart) SETUP_UART=1; shift ;;
    --uninstall) UNINSTALL=1; shift ;;
    --new-config) NEW_CONFIG=1; shift ;;
    --no-start) START=0; shift ;;
    -h|--help) sed -n '2,23p' "$0"; exit 0 ;;
    -*) die "unknown option $1" ;;
    *) HOST="$1"; shift ;;
  esac
done
[[ -n "$HOST" ]] || die "usage: $0 [--method zig|cross|remote] [--setup-uart] [--no-start] user@pi-host"

SSH=(ssh -o ConnectTimeout=10 "$HOST")
"${SSH[@]}" true || die "cannot ssh to $HOST"

if [[ $UNINSTALL == 1 ]]; then
  say "uninstalling from $HOST"
  "${SSH[@]}" 'sudo systemctl disable --now pendulum-server 2>/dev/null || true
    sudo rm -f /etc/systemd/system/pendulum-server.service /opt/pendulum/pendulum-server /opt/pendulum/pendulum-cli /usr/local/bin/pendulum-cli
    sudo systemctl daemon-reload
    echo "kept /etc/pendulum and /var/lib/pendulum (config + calibration)"'
  exit 0
fi

ARCH="$("${SSH[@]}" uname -m)"
case "$ARCH" in
  aarch64|arm64) TARGET=aarch64-unknown-linux-gnu ;;
  armv7l|armv6l) TARGET=armv7-unknown-linux-gnueabihf ;;
  x86_64) TARGET=x86_64-unknown-linux-gnu ;;
  *) die "unsupported architecture on $HOST: $ARCH" ;;
esac
say "target $HOST is $ARCH ($TARGET)"

have() { command -v "$1" >/dev/null 2>&1; }
can_zig() { have cargo-zigbuild && have zig && have rustup && rustup target list --installed 2>/dev/null | grep -qx "$TARGET"; }
can_cross() { have cross && { have docker || have podman; }; }

if [[ $METHOD == auto ]]; then
  if can_zig; then METHOD=zig; elif can_cross; then METHOD=cross; else METHOD=remote; fi
fi
say "build method: $METHOD"

# Build id shown by the server and the GUI (the Pi and containers have no git history).
BUILD_ID="$(git -C "$ROOT" rev-parse --short=7 HEAD 2>/dev/null || true)"
if [[ -n "$BUILD_ID" && -n "$(git -C "$ROOT" status --porcelain -- crates Cargo.toml Cargo.lock ':!crates/*/examples/*' ':!crates/*/tests/*' 2>/dev/null)" ]]; then
  BUILD_ID="$BUILD_ID-dirty"
fi
export PENDULUM_BUILD="$BUILD_ID" CROSS_BUILD_ENV_PASSTHROUGH=PENDULUM_BUILD
say "build ${BUILD_ID:-unknown}"

BIN=""
case "$METHOD" in
  zig)
    can_zig || die "zig method needs: rustup target add $TARGET; cargo install cargo-zigbuild; zig"
    (cd "$ROOT" && cargo zigbuild --release -p pendulum-server -p pendulum-cli --target "$TARGET")
    BIN="$ROOT/target/$TARGET/release/pendulum-server"
    ;;
  cross)
    can_cross || die "cross method needs: cargo install cross; docker or podman"
    if ! have docker && have podman; then export CROSS_CONTAINER_ENGINE=podman; fi
    (cd "$ROOT" && cross build --release -p pendulum-server -p pendulum-cli --target "$TARGET")
    BIN="$ROOT/target/$TARGET/release/pendulum-server"
    ;;
  remote)
    if ! "${SSH[@]}" 'test -x "$HOME/.cargo/bin/cargo" || command -v cargo >/dev/null'; then
      read -r -p "Rust is not installed on $HOST. Install it with rustup (minimal profile)? [y/N] " ans
      [[ "$ans" == [yY]* ]] || die "no Rust toolchain on the Pi; use --method zig or cross instead"
      "${SSH[@]}" 'curl --proto "=https" --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal'
    fi
    say "sending server sources"
    STAGE="$(mktemp -d)"
    trap 'rm -rf "$STAGE"' EXIT
    mkdir -p "$STAGE/crates"
    for c in pendulum-core pendulum-twin pendulum-server pendulum-cli; do
      cp -r "$ROOT/crates/$c" "$STAGE/crates/"
      rm -rf "$STAGE/crates/$c/target"
    done
    # A workspace with only the server's crates and no GUI patches.
    cat > "$STAGE/Cargo.toml" <<'TOML'
[workspace]
resolver = "2"
members = ["crates/pendulum-core", "crates/pendulum-twin", "crates/pendulum-server", "crates/pendulum-cli"]

[profile.release]
opt-level = 3
TOML
    [[ -f "$ROOT/Cargo.lock" ]] && cp "$ROOT/Cargo.lock" "$STAGE/"
    "${SSH[@]}" 'rm -rf ~/pendulum-build && mkdir -p ~/pendulum-build'
    tar -C "$STAGE" -czf - . | "${SSH[@]}" 'tar -C ~/pendulum-build -xzf -'
    say "building on $HOST (first build takes a few minutes on a Pi)"
    "${SSH[@]}" 'export PATH="$HOME/.cargo/bin:$PATH"; cd ~/pendulum-build && PENDULUM_BUILD='"$BUILD_ID"' cargo build --release -p pendulum-server -p pendulum-cli'
    BIN=""
    ;;
  *) die "unknown method $METHOD" ;;
esac

say "installing"
"${SSH[@]}" 'mkdir -p /tmp/pendulum-deploy'
scp -q "$ROOT/deploy/pendulum.toml" "$ROOT/deploy/pendulum-server.service" "$HOST:/tmp/pendulum-deploy/"
if [[ -n "$BIN" ]]; then
  [[ -x "$BIN" ]] || die "build output $BIN missing"
  scp -q "$BIN" "$(dirname "$BIN")/pendulum-cli" "$HOST:/tmp/pendulum-deploy/"
else
  "${SSH[@]}" 'cp ~/pendulum-build/target/release/pendulum-server ~/pendulum-build/target/release/pendulum-cli /tmp/pendulum-deploy/'
fi

"${SSH[@]}" 'set -e
  id pendulum >/dev/null 2>&1 || sudo useradd --system --no-create-home --shell /usr/sbin/nologin --groups dialout pendulum
  sudo usermod -aG dialout pendulum
  sudo mkdir -p /opt/pendulum /etc/pendulum
  # Stop first: the old server disables the motor on SIGTERM.
  sudo systemctl stop pendulum-server 2>/dev/null || true
  sudo install -m 0755 /tmp/pendulum-deploy/pendulum-server /opt/pendulum/pendulum-server
  sudo install -m 0755 /tmp/pendulum-deploy/pendulum-cli /opt/pendulum/pendulum-cli
  sudo ln -sf /opt/pendulum/pendulum-cli /usr/local/bin/pendulum-cli
  if [ -f /etc/pendulum/pendulum.toml ]; then
    echo "keeping existing /etc/pendulum/pendulum.toml (new defaults saved as pendulum.toml.new)"
    sudo install -m 0644 /tmp/pendulum-deploy/pendulum.toml /etc/pendulum/pendulum.toml.new
  else
    sudo install -m 0644 /tmp/pendulum-deploy/pendulum.toml /etc/pendulum/pendulum.toml
  fi
  sudo install -m 0644 /tmp/pendulum-deploy/pendulum-server.service /etc/systemd/system/pendulum-server.service
  sudo systemctl daemon-reload
  rm -rf /tmp/pendulum-deploy'

if [[ $NEW_CONFIG == 1 ]]; then
  say "replacing /etc/pendulum/pendulum.toml (old one kept as pendulum.toml.bak)"
  scp -q "$ROOT/deploy/pendulum.toml" "$HOST:/tmp/pendulum-new.toml"
  "${SSH[@]}" 'set -e
    sudo cp /etc/pendulum/pendulum.toml /etc/pendulum/pendulum.toml.bak
    sudo install -m 0644 /tmp/pendulum-new.toml /etc/pendulum/pendulum.toml
    rm -f /tmp/pendulum-new.toml'
fi

if [[ $SETUP_UART == 1 ]]; then
  say "configuring the GPIO UART (/dev/serial0) for the ACROME board"
  "${SSH[@]}" 'set -e
    CFG=/boot/firmware/config.txt; [ -f $CFG ] || CFG=/boot/config.txt
    CMD=/boot/firmware/cmdline.txt; [ -f $CMD ] || CMD=/boot/cmdline.txt
    changed=0
    sudo cp -n $CFG $CFG.pendulum.bak; sudo cp -n $CMD $CMD.pendulum.bak
    grep -q "^enable_uart=1" $CFG || { echo "enable_uart=1" | sudo tee -a $CFG >/dev/null; changed=1; }
    # Put the full PL011 UART on GPIO14/15 (the mini UART baud drifts with the core clock).
    grep -q "^dtoverlay=disable-bt" $CFG || { echo "dtoverlay=disable-bt" | sudo tee -a $CFG >/dev/null; changed=1; }
    if grep -q "console=serial0" $CMD; then sudo sed -i "s/console=serial0,[0-9]* //" $CMD; changed=1; fi
    sudo systemctl disable --now serial-getty@ttyAMA0.service serial-getty@serial0.service hciuart.service 2>/dev/null || true
    [ $changed = 1 ] && echo "UART configured; backups in *.pendulum.bak. REBOOT the Pi for it to take effect." || echo "UART already configured"'
fi

if [[ $START == 1 ]]; then
  say "starting pendulum-server"
  "${SSH[@]}" 'sudo systemctl enable --now pendulum-server && sudo systemctl restart pendulum-server'
  sleep 2
  if "${SSH[@]}" 'systemctl is-active --quiet pendulum-server'; then
    "${SSH[@]}" 'journalctl -u pendulum-server -n 12 --no-pager -o cat'
    PIHOST="${HOST#*@}"
    say "running. Connect with:  pendulum-cli --host $PIHOST   or the GUI (Raspberry Pi tab → $PIHOST:7878)"
  else
    "${SSH[@]}" 'journalctl -u pendulum-server -n 30 --no-pager -o cat' || true
    die "pendulum-server failed to start (see log above)"
  fi
fi
