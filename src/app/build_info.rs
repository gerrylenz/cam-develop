//! Compile-time build identity (set by `build.rs` / `scripts/build.sh`).

/// Name shown to the user. The Cargo package, the cache folder and
/// the environment variables still go by `cam-develop`.
pub const APP_NAME: &str = "CAMbene";

/// Major and minor version from `Cargo.toml`.
pub const VERSION_MAJOR: &str = env!("CARGO_PKG_VERSION_MAJOR");
pub const VERSION_MINOR: &str = env!("CARGO_PKG_VERSION_MINOR");

/// Monotonic build number. Bumped on every `scripts/build.sh` run.
pub const BUILD_NUMBER: &str = env!("CAM_BUILD_NUMBER");

/// Local build timestamp, e.g. `17.11.2026 09:25`.
pub const BUILD_TIME: &str = env!("CAM_BUILD_TIME");

/// Full git commit SHA at build time (`unknown` if unavailable).
pub const GIT_COMMIT: &str = env!("CAM_GIT_COMMIT");

/// `"true"` if the worktree had uncommitted/untracked changes at build time.
pub const GIT_DIRTY: &str = env!("CAM_GIT_DIRTY");

/// Shown version: major.minor from `Cargo.toml`, the build number as the
/// third part, e.g. `0.2.1162`.
pub fn version() -> String {
    format!("{VERSION_MAJOR}.{VERSION_MINOR}.{BUILD_NUMBER}")
}

/// About label, e.g. `#42 · 17.11.2026 09:25 · a19bc21 dirty`.
pub fn build_label() -> String {
    let short = if GIT_COMMIT.len() >= 7 {
        &GIT_COMMIT[..7]
    } else {
        GIT_COMMIT
    };
    let dirty = if GIT_DIRTY == "true" { " dirty" } else { "" };
    format!("#{BUILD_NUMBER} · {BUILD_TIME} · {short}{dirty}")
}
