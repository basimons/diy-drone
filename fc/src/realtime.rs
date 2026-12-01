//! Running a loop on time on Linux: real-time priority on one core, no page faults, waking at fixed steps.

use std::io;
use std::time::Duration;

/// Locks all memory (no page faults mid-loop), pins this thread to `core` and gives it real-time `priority`
/// (1–99, SCHED_FIFO: nothing below it runs on that core while it wants to). Needs root.
pub fn make_this_thread_realtime(core: usize, priority: i32) -> io::Result<()> {
    debug_assert!((1..=99).contains(&priority), "SCHED_FIFO priorities are 1 to 99");
    // SAFETY: plain system calls on this process/thread, with arguments built right here.
    unsafe {
        if libc::mlockall(libc::MCL_CURRENT | libc::MCL_FUTURE) != 0 {
            return Err(io::Error::last_os_error());
        }
        let mut cores: libc::cpu_set_t = core::mem::zeroed();
        libc::CPU_SET(core, &mut cores);
        if libc::sched_setaffinity(0, size_of::<libc::cpu_set_t>(), &cores) != 0 {
            return Err(io::Error::last_os_error());
        }
        let param = libc::sched_param {
            sched_priority: priority,
        };
        if libc::sched_setscheduler(0, libc::SCHED_FIFO, &param) != 0 {
            return Err(io::Error::last_os_error());
        }
    }
    return Ok(());
}

/// Wakes every `period`, counted from the start, so a late step doesn't shift the ones after it.
pub struct Ticker {
    next: libc::timespec,
    period_ns: i64,
}

impl Ticker {
    pub fn new(period: Duration) -> Self {
        let period_ns = i64::try_from(period.as_nanos()).expect("period fits in i64 nanoseconds");
        debug_assert!(period_ns > 0);
        return Ticker { next: now(), period_ns };
    }

    /// Sleeps until the next step and returns how late it woke.
    pub fn wait(&mut self) -> Duration {
        let total = self.next.tv_nsec + self.period_ns;
        self.next.tv_sec += total / 1_000_000_000;
        self.next.tv_nsec = total % 1_000_000_000;
        // SAFETY: `self.next` is a valid timespec; a null remainder is allowed with TIMER_ABSTIME.
        unsafe {
            libc::clock_nanosleep(
                libc::CLOCK_MONOTONIC,
                libc::TIMER_ABSTIME,
                &self.next,
                core::ptr::null_mut(),
            );
        }
        let woke = now();
        let late_ns = (woke.tv_sec - self.next.tv_sec) * 1_000_000_000 + (woke.tv_nsec - self.next.tv_nsec);
        return Duration::from_nanos(u64::try_from(late_ns).unwrap_or(0));
    }
}

fn now() -> libc::timespec {
    let mut time = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    // SAFETY: `time` is a valid timespec to write into.
    unsafe {
        libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut time);
    }
    return time;
}
