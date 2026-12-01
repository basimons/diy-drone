//! Flight code for the drone. Drivers are written against `embedded-hal` traits, so they run on any board and can be
//! tested on the laptop with fake hardware.

pub mod imu;
#[cfg(target_os = "linux")]
pub mod realtime;
