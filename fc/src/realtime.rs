//! Running a loop on time on Linux: real-time priority on one core, no page faults, waking at fixed steps.

use std::io;
use std::time::Duration;

/// Pins this thread to `core`, gives it real-time `priority` (1–99, SCHED_FIFO: nothing below it runs on that core
/// while it wants to) and locks all memory (no page faults mid-loop). The last two need root. Stops at the first
/// step that fails; the error names it, and the steps before it stay applied.
pub fn make_this_thread_realtime(core: usize, priority: i32) -> io::Result<()> {
    debug_assert!((1..=99).contains(&priority), "SCHED_FIFO priorities are 1 to 99");
    let named = |step: &str| {
        let error = io::Error::last_os_error();
        return io::Error::new(error.kind(), format!("{step}: {error}"));
    };
    // SAFETY: plain system calls on this thread/process, with arguments built right here.
    unsafe {
        let mut cores: libc::cpu_set_t = core::mem::zeroed();
        libc::CPU_SET(core, &mut cores);
        if libc::sched_setaffinity(0, size_of::<libc::cpu_set_t>(), &cores) != 0 {
            return Err(named("pinning to a core"));
        }
        let param = libc::sched_param {
            sched_priority: priority,
        };
        if libc::sched_setscheduler(0, libc::SCHED_FIFO, &param) != 0 {
            return Err(named("real-time priority"));
        }
        if libc::mlockall(libc::MCL_CURRENT | libc::MCL_FUTURE) != 0 {
            return Err(named("locking memory"));
        }
    }
    return Ok(());
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tick {
    pub late: Duration, // after the step this one runs as
    pub missed: u32,    // steps skipped because the loop was too slow to run them on time
}

/// Wakes every `period`, counted from the start, so jitter doesn't shift later steps. After a stall it skips the
/// steps it missed instead of running them back to back.
pub struct Ticker {
    next_ns: i64, // on CLOCK_MONOTONIC
    period_ns: i64,
}

impl Ticker {
    pub fn new(period: Duration) -> Self {
        let period_ns = i64::try_from(period.as_nanos()).expect("period fits in i64 nanoseconds");
        debug_assert!(period_ns > 0);
        return Ticker {
            next_ns: now_ns(),
            period_ns,
        };
    }

    /// Sleeps until the next step, or returns at once when it is already due.
    pub fn wait(&mut self) -> Tick {
        self.next_ns += self.period_ns;
        let behind_ns = now_ns() - self.next_ns;
        let missed = if behind_ns > 0 { behind_ns / self.period_ns } else { 0 };
        self.next_ns += missed * self.period_ns;
        sleep_until(self.next_ns);
        let late_ns = now_ns() - self.next_ns;
        debug_assert!(late_ns >= 0, "woke {late_ns} ns early");
        return Tick {
            late: Duration::from_nanos(u64::try_from(late_ns).unwrap_or(0)),
            missed: u32::try_from(missed).unwrap_or(u32::MAX),
        };
    }
}

#[allow(clippy::useless_conversion, reason = "time_t and c_long are 32 bits on 32-bit Linux")]
fn sleep_until(ns: i64) {
    let until = libc::timespec {
        tv_sec: (ns / 1_000_000_000).try_into().expect("seconds fit in time_t"),
        tv_nsec: (ns % 1_000_000_000).try_into().expect("nanoseconds fit in c_long"),
    };
    loop {
        // SAFETY: `until` is a valid timespec; a null remainder is allowed with TIMER_ABSTIME.
        let result = unsafe {
            libc::clock_nanosleep(
                libc::CLOCK_MONOTONIC,
                libc::TIMER_ABSTIME,
                &until,
                core::ptr::null_mut(),
            )
        };
        if result != libc::EINTR {
            debug_assert_eq!(result, 0, "clock_nanosleep returns the error number");
            return;
        }
    }
}

#[allow(clippy::useless_conversion, reason = "time_t and c_long are 32 bits on 32-bit Linux")]
fn now_ns() -> i64 {
    let mut time = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    // SAFETY: `time` is a valid timespec to write into.
    let result = unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut time) };
    debug_assert_eq!(result, 0, "CLOCK_MONOTONIC always exists");
    return i64::from(time.tv_sec) * 1_000_000_000 + i64::from(time.tv_nsec);
}
