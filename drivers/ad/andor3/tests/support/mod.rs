//! What the lib's tests and the simulator tests share.

use std::time::{Duration, Instant};

/// The first simulated camera, by serial: a real camera, when one is
/// attached, is device 0 and the simulators follow it (SDK manual 1.6.2).
pub const SIMCAM: &str = "SFT-1000";

pub fn wait_for(what: &str, done: impl FnMut() -> bool) {
    wait_within(what, Duration::from_secs(10), done);
}

pub fn wait_within(what: &str, limit: Duration, mut done: impl FnMut() -> bool) {
    let deadline = Instant::now() + limit;
    while !done() {
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(20));
    }
}

/// The SDK is process-global: cameras opened by tests that share a process
/// abort it, and a library start after another test's run lists the
/// simulators under new serial numbers. cargo nextest runs each test in a
/// process of its own; cargo test does not.
pub fn require() {
    assert_eq!(
        std::env::var("NEXTEST_EXECUTION_MODE").as_deref(),
        Ok("process-per-test"),
        "the Andor SDK tests need a process each: run them with `cargo nextest run`"
    );
}
