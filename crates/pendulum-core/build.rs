//! Sets `PENDULUM_BUILD`: the git commit, "-dirty" if the sources differ from it.
//! deploy.sh passes it in the environment when the build has no git history (on the Pi).
use std::process::Command;

fn git(args: &[&str]) -> Option<String> {
    let o = Command::new("git").args(args).current_dir("../..").output().ok()?;
    o.status.success().then(|| String::from_utf8_lossy(&o.stdout).trim().to_string())
}

fn main() {
    println!("cargo:rerun-if-env-changed=PENDULUM_BUILD");
    for p in ["..", "../../Cargo.toml", "../../Cargo.lock", "../../.git/logs/HEAD"] {
        if std::path::Path::new(p).exists() {
            println!("cargo:rerun-if-changed={p}");
        }
    }
    let build = std::env::var("PENDULUM_BUILD").ok().filter(|s| !s.is_empty()).or_else(|| {
        let commit = git(&["rev-parse", "--short=7", "HEAD"])?;
        let dirty = git(&["status", "--porcelain", "--", "crates", "Cargo.toml", "Cargo.lock", ":!crates/*/examples/*", ":!crates/*/tests/*"])?;
        Some(if dirty.is_empty() { commit } else { format!("{commit}-dirty") })
    });
    println!("cargo:rustc-env=PENDULUM_BUILD={}", build.unwrap_or_else(|| "unknown".into()));
}
