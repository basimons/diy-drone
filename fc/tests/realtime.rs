//! The fixed-step Ticker against the real clock. Margins are wide, as tests run without real-time priority.
#![cfg(target_os = "linux")]

use drone_fc::realtime::Ticker;
use std::thread::sleep;
use std::time::{Duration, Instant};

#[test]
fn each_step_wakes_one_period_later() {
    let mut ticker = Ticker::new(Duration::from_millis(2));
    let started = Instant::now();
    let tick = ticker.wait();
    assert!(started.elapsed() >= Duration::from_millis(2), "{:?}", started.elapsed());
    assert_eq!(tick.missed, 0);
    let started = Instant::now();
    ticker.wait();
    assert!(started.elapsed() >= Duration::from_millis(1), "{:?}", started.elapsed());
}

#[test]
fn a_stall_skips_the_missed_steps_instead_of_running_them_back_to_back() {
    let mut ticker = Ticker::new(Duration::from_millis(2));
    sleep(Duration::from_millis(11)); // past the steps due at 2, 4, 6, 8 and 10 ms
    let tick = ticker.wait();
    assert!((4..=7).contains(&tick.missed), "{tick:?}");
    let started = Instant::now();
    let next = ticker.wait();
    assert_eq!(next.missed, 0, "{next:?}");
    assert!(
        started.elapsed() >= Duration::from_micros(500),
        "ran at once: {:?}",
        started.elapsed()
    );
}

#[test]
fn late_is_measured_from_the_step_it_ran() {
    let mut ticker = Ticker::new(Duration::from_millis(2));
    sleep(Duration::from_millis(3)); // 1 ms past the step due at 2 ms
    let tick = ticker.wait();
    assert_eq!(tick.missed, 0, "{tick:?}");
    assert!(tick.late >= Duration::from_micros(900), "{tick:?}");
}
