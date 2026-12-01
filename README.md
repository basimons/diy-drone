# DIY Pi Drone

A 5" quadcopter where a Raspberry Pi 5 runs hand-written flight code in Rust.
Hardware, wiring and goals are in [drone-design.md](drone-design.md). The client ↔ drone link protocol is in [protocol.md](protocol.md).

## Projects

| Folder | Crate | Runs on | What it does |
|--------|-------|---------|--------------|
| `common/` | `drone-common` | anywhere (no OS needed) | Shared domain types, our link protocol's messages and framing, and the CRSF byte protocol ([common/README.md](common/README.md)) |
| `link/` | `drone-link` | anywhere (no OS needed) | Link behaviour both sides need: acknowledging, resending, round-trip time, remembering handled IDs ([link/README.md](link/README.md)) |
| `client/` | `drone-client` | Windows, macOS, Linux | Reads the gamepad and sends our protocol's messages over USB serial to the ELRS transmitter module, which in Airport mode passes them to the drone unchanged |
| `fc/` | `drone-fc` | Linux (Raspberry Pi 5, or any board with SPI/I2C/GPIO) | Flight code: sensors, stabilization, motors, protections |

`client` and `fc` both depend on `common` and `link`, so the two sides of the link always agree on the format and the rules.

## Getting started

Install Rust with [rustup](https://rustup.rs), then from this folder:

```sh
cargo build                  # build everything
cargo test                   # run the tests
cargo run -p drone-client -- devices   # list serial ports and gamepads
cargo run -p drone-fc        # run the flight code (on the laptop it only prints some startup info)
scripts/check.sh             # formatting, lints and tests: the same checks CI runs
```

Once per clone, let git run `scripts/check.sh` before every commit:

```sh
git config core.hooksPath .githooks
```

Pull requests run the same checks on GitHub Actions (`.github/workflows/ci.yml`).

On Linux the client needs `libudev` (preinstalled on most desktops; `libudev-dev` / `systemd-devel` to build).

## Building for the Pi

The Pi 5 is 64-bit ARM, so build on the laptop for that target:

```sh
rustup target add aarch64-unknown-linux-gnu
cargo build -p drone-fc --release --target aarch64-unknown-linux-gnu
```

This needs an ARM linker (`gcc-aarch64-linux-gnu`). Without one, use Zig as the linker (no containers needed):

```sh
python3 -m pip install --user ziglang && cargo install cargo-zigbuild
cargo zigbuild -p drone-fc --release --target aarch64-unknown-linux-gnu
```

Or [`cross`](https://github.com/cross-rs/cross) (needs a working Docker/Podman) with the same arguments.
Then copy `target/aarch64-unknown-linux-gnu/release/drone-fc` to the Pi.

## Testing the link

Send test messages from the laptop and watch them arrive on the drone. `send-test` sends Sticks with the throttle
counting up; `link-listen` prints once a second how many arrived intact, how many went missing or arrived damaged, and
the last one.

```sh
cargo run -p drone-client -- send-test /dev/ttyACM0 9600 20    # laptop: port, baud, messages per second
./link-listen /dev/ttyAMA0 9600                                # Pi: build with --bin link-listen, copy over
```

Through the radios (ExpressLRS Airport), the laptop port is the transmitter's own USB port (`/dev/ttyACM0` on Linux;
see drone-design.md §5, milestone 3). Both sides need the same baud rate. Without any hardware, two linked virtual ports stand in for the cable:
`socat pty,raw,echo=0,link=/tmp/drone pty,raw,echo=0,link=/tmp/laptop`, then
`cargo run -p drone-fc --bin link-listen -- /tmp/drone` and `cargo run -p drone-client -- send-test /tmp/laptop`. Restart `socat` too
when restarting either program: the serial library opens a port exclusively, and on these virtual ports that lasts as
long as `socat` runs.

## Status

- [x] Workspace skeleton, hello world in all three projects
- [x] CRSF checksum (CRC-8/DVB-S2) with test
- [x] Our link protocol: messages, framing, checksums (`common`)
- [x] Delivery: acknowledging, resending, round-trip time (`link`)
- [x] Link test: `send-test` (client) and `link-listen` (FC) send and count our messages over a serial line
- [ ] Client: gamepad → Sticks → serial
- [ ] FC: read our protocol from the receiver UART (ELRS Airport mode) inside the flight code
- [ ] Later, as a fallback: CRSF RC channel frames, to fly with an ordinary ELRS handheld radio
- [x] FC: IMU over SPI (LSM6DSV driver; `imu-noise` reads it at 1 kHz on the Pi and prints noise and timing)
- [ ] FC: motor output, protections
