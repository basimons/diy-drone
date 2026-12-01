//! Bring-up milestone 3: print what arrives on the receiver's serial port, once a second: how many of our messages
//! came through intact, how many went missing (gaps in the Sequence numbers) or arrived damaged, and the last one.
//! Pair with `drone-client send-test` on the laptop.
//!
//!   ./link-listen [port, default /dev/ttyAMA0] [baud, default 9600]

use anyhow::Context;
use drone_common::wire::message::Message;
use drone_common::wire::stream::StreamDecoder;
use drone_link::ack::{AckTracker, Arrival};
use drone_link::time::SessionTime;
use std::io::{ErrorKind, Read};
use std::time::{Duration, Instant};

/// A forward jump this big is taken as the sender starting again, not as that many messages lost: 50 s at 20 per
/// second.
const RESTART_GAP: u16 = 1000;

#[derive(Clone, Copy, Default)]
struct Counts {
    bytes: u64,
    intact: u64,
    skipped: u64,          // gaps in the Sequence numbers
    late: u64,             // filled a gap after all
    restarts: u64,         // the sender started again from Sequence 0
    damaged_frames: u64,   // bad COBS, CRC, length: noise or dropped bytes on the line
    invalid_messages: u64, // intact packet, but not a message this build knows
}

impl Counts {
    fn lost(&self) -> u64 {
        return self.skipped.saturating_sub(self.late);
    }
}

fn main() -> anyhow::Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let port = args.first().map_or("/dev/ttyAMA0", String::as_str);
    let baud: u32 = args.get(1).map_or(Ok(9600), |s| return s.parse()).context("baud")?;
    let mut serial = serialport::new(port, baud)
        .timeout(Duration::from_millis(100))
        .open()
        .with_context(|| return format!("opening {port}"))?;
    println!("listening on {port} at {baud} baud; Ctrl+C stops");

    let started = Instant::now();
    let mut decoder = StreamDecoder::new();
    let mut arrivals = AckTracker::new();
    let mut total = Counts::default();
    let mut at_last_print = Counts::default();
    let mut last_message = None;
    let mut last_error = None;
    let mut next_print = started + Duration::from_secs(1);
    let mut first_frame = true; // starting mid-stream, the first frame is only the tail of one
    let mut buffer = [0u8; 256];
    loop {
        let read = match serial.read(&mut buffer) {
            Ok(n) => n,
            Err(error) if error.kind() == ErrorKind::TimedOut => 0,
            Err(error) => return Err(error).context("reading"),
        };
        total.bytes += read as u64;
        let mut chunk = &buffer[..read];
        while let Some(packet) = decoder.next_packet(&mut chunk) {
            let first = core::mem::take(&mut first_frame);
            let packet = match packet {
                Ok(packet) => packet,
                Err(_) if first => continue,
                Err(error) => {
                    total.damaged_frames += 1;
                    last_error = Some(error.to_string());
                    continue;
                }
            };
            let now = SessionTime(started.elapsed().as_micros() as u32); // wraps after 71 minutes, as it may
            // A serial line or radio keeps order and never delivers twice, so going back means a restarted sender.
            let restarted = match arrivals.on_receive(packet.sequence(), false, now) {
                Arrival::Newest { skipped } => {
                    let restarted = skipped >= RESTART_GAP;
                    if !restarted {
                        total.skipped += u64::from(skipped);
                    }
                    restarted
                }
                Arrival::Late => {
                    total.late += 1;
                    false
                }
                Arrival::Duplicate | Arrival::TooOld => true,
            };
            if restarted {
                total.restarts += 1;
                arrivals = AckTracker::new();
                arrivals.on_receive(packet.sequence(), false, now);
            }
            match Message::decode(&packet) {
                Ok(message) => {
                    total.intact += 1;
                    last_message = Some((packet.sequence(), message));
                }
                Err(error) => {
                    total.invalid_messages += 1;
                    last_error = Some(error.to_string());
                }
            }
        }

        if Instant::now() >= next_print {
            next_print += Duration::from_secs(1);
            print!(
                "{:>4} s | this second: {} intact, {} bytes | total: {} intact, {} lost, {} damaged",
                started.elapsed().as_secs(),
                total.intact - at_last_print.intact,
                total.bytes - at_last_print.bytes,
                total.intact,
                total.lost(),
                total.damaged_frames
            );
            if total.restarts > 0 || total.invalid_messages > 0 {
                print!(
                    ", {} sender restarts, {} unknown",
                    total.restarts, total.invalid_messages
                );
            }
            match &last_message {
                Some((sequence, message)) => print!(" | last: #{sequence} {message:?}"),
                None => print!(" | nothing received yet"),
            }
            if let Some(error) = last_error.take() {
                print!(" | last error: {error}");
            }
            println!();
            at_last_print = total;
        }
    }
}
