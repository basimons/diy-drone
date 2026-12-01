//! Ground client.
//!
//!   drone-client devices                          serial ports and gamepads found
//!   drone-client send-test <port> [baud] [rate]   send test Sticks to the drone (default 9600 baud, 20 per second)

use anyhow::{Context, bail};
use drone_common::wire::message::{Message, Sticks};
use drone_common::wire::packet::MAX_PACKET_LEN;
use drone_common::wire::stream::{self, MAX_FRAME_LEN};
use std::io::Write;
use std::time::{Duration, Instant};

const USAGE: &str =
    "usage: drone-client devices | drone-client send-test <port> [baud, default 9600] [per second, default 20]";

fn main() -> anyhow::Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let number = |i: usize, default: u32, name: &str| {
        return args
            .get(i)
            .map_or(Ok(default), |s| return s.parse())
            .with_context(|| return format!("{name}: {USAGE}"));
    };
    return match args.first().map(String::as_str) {
        Some("devices") => devices(),
        Some("send-test") => {
            let port = args.get(1).context(USAGE)?;
            send_test(port, number(2, 9600, "baud")?, number(3, 20, "per second")?)
        }
        _ => bail!(USAGE),
    };
}

fn devices() -> anyhow::Result<()> {
    let ports = serialport::available_ports()?;
    println!("serial ports: {}", ports.len());
    for port in &ports {
        println!("  {} ({:?})", port.port_name, port.port_type);
    }
    match gilrs::Gilrs::new() {
        Ok(gilrs) => println!("gamepads: {}", gilrs.gamepads().count()),
        Err(error) => println!("gamepad support unavailable: {error}"),
    }
    return Ok(());
}

/// Sends Sticks with throttle counting up by one per message (Sequence counts along), so the drone can show that
/// data arrives, intact and in order. Nothing is read back: over the half-duplex wiring we would only see our echo.
fn send_test(port: &str, baud: u32, per_second: u32) -> anyhow::Result<()> {
    if per_second == 0 {
        bail!("per second must be at least 1");
    }
    let mut serial = serialport::new(port, baud)
        .timeout(Duration::from_secs(1))
        .open()
        .with_context(|| return format!("opening {port}"))?;
    let period = Duration::from_secs(1) / per_second;
    println!("sending test Sticks on {port} at {baud} baud, {per_second} per second; Ctrl+C stops");
    let started = Instant::now();
    let mut next = started;
    let mut bytes_sent = 0usize;
    let mut sequence: u16 = 0;
    for count in 1u64.. {
        let sticks = Sticks {
            throttle: sequence,
            roll: 0,
            pitch: 0,
            yaw: 0,
        };
        let mut packet = [0; MAX_PACKET_LEN];
        let mut frame = [0; MAX_FRAME_LEN];
        let frame = stream::encode(&Message::Sticks(sticks).encode(sequence, &mut packet), &mut frame);
        serial.write_all(frame).context("writing")?;
        bytes_sent += frame.len();
        sequence = sequence.wrapping_add(1);
        if count.is_multiple_of(u64::from(per_second)) {
            let seconds = started.elapsed().as_secs_f64();
            println!(
                "sent {count} messages, {:.0} bytes per second",
                bytes_sent as f64 / seconds
            );
        }
        // After a stall (laptop busy, write blocked) carry on from now: catching up would send a burst, and a full
        // ExpressLRS Airport buffer throws away all 64 bytes in it.
        next = (next + period).max(Instant::now());
        std::thread::sleep(next.saturating_duration_since(Instant::now()));
    }
    return Ok(());
}
