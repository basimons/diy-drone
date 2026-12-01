//! LSM6DSV driver against a fake chip: a register map behind the `SpiDevice` interface, behaving like the real one
//! where the driver depends on it (register numbers and values from ST's lsm6dsv_reg.h / lsm6dsv_reg.c).

use drone_fc::imu::{AccelRange, Axes, Config, Error, GyroRange, Lsm6dsv, OutputRate};
use embedded_hal::delay::DelayNs;
use embedded_hal::spi::{ErrorKind, ErrorType, Operation, SpiDevice};
use std::cell::{Cell, RefCell};
use std::rc::Rc;

const WHO_AM_I: usize = 0x0F;
const CTRL1: usize = 0x10;
const CTRL2: usize = 0x11;
const CTRL3: usize = 0x12;
const CTRL6: usize = 0x15;
const CTRL8: usize = 0x17;
const OUT_TEMP_L: usize = 0x20;
const SW_RESET: u8 = 0x01;
const IF_INC: u8 = 0x04;
const READ: u8 = 0x80;

/// What reached the chip, in order: register writes and waits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Step {
    Write(usize, u8),
    Wait(u64), // nanoseconds
}

type Log = Rc<RefCell<Vec<Step>>>;

struct FakeChip {
    registers: [u8; 0x80],
    transactions: Rc<Cell<usize>>, // shared, so a test can count while the driver holds the chip
    log: Log,
    reset_polls_left: usize, // CTRL3 reads that still show SW_RESET set after a reset
    reset_takes_polls: usize,
    ignores_writes_to: Option<usize>, // a register that won't take a value, like a bad data line
    fails: Rc<Cell<bool>>,            // shared, so a test can break the bus while the driver holds the chip
}

impl FakeChip {
    fn new() -> Self {
        let mut registers = [0; 0x80];
        registers[WHO_AM_I] = 0x70;
        registers[CTRL3] = 0x44; // BDU and IF_INC, the reset value
        return FakeChip {
            registers,
            transactions: Rc::default(),
            log: Log::default(),
            reset_polls_left: 0,
            reset_takes_polls: 2,
            ignores_writes_to: None,
            fails: Rc::default(),
        };
    }

    fn with_outputs(mut self, temperature: i16, gyro: [i16; 3], accel: [i16; 3]) -> Self {
        let words = [temperature, gyro[0], gyro[1], gyro[2], accel[0], accel[1], accel[2]];
        for (i, word) in words.iter().enumerate() {
            let [low, high] = word.to_le_bytes();
            self.registers[OUT_TEMP_L + 2 * i] = low;
            self.registers[OUT_TEMP_L + 2 * i + 1] = high;
        }
        return self;
    }

    fn write(&mut self, address: usize, value: u8) {
        self.log.borrow_mut().push(Step::Write(address, value));
        if self.ignores_writes_to == Some(address) {
            return;
        }
        if address == CTRL3 && value & SW_RESET != 0 {
            let outputs = self.registers[OUT_TEMP_L..OUT_TEMP_L + 14].to_vec();
            let fresh = FakeChip::new();
            self.registers = fresh.registers;
            self.registers[OUT_TEMP_L..OUT_TEMP_L + 14].copy_from_slice(&outputs);
            self.reset_polls_left = self.reset_takes_polls;
            return;
        }
        self.registers[address] = value;
        return;
    }

    fn read(&mut self, address: usize) -> u8 {
        if address == CTRL3 && self.reset_polls_left > 0 {
            self.reset_polls_left -= 1;
            return self.registers[CTRL3] | SW_RESET;
        }
        return self.registers[address];
    }
}

impl ErrorType for FakeChip {
    type Error = ErrorKind;
}

impl SpiDevice for FakeChip {
    fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), Self::Error> {
        if self.fails.get() {
            return Err(ErrorKind::Other);
        }
        self.transactions.set(self.transactions.get() + 1);
        let first_since_power_on = self.transactions.get() == 1;
        let mut address = None;
        let mut reading = false;
        for operation in operations.iter_mut() {
            match operation {
                Operation::Write(bytes) => {
                    for &byte in bytes.iter() {
                        match address {
                            None => {
                                reading = byte & READ != 0;
                                address = Some(usize::from(byte & !READ));
                            }
                            Some(at) => {
                                assert!(!reading, "wrote data after a read address");
                                self.write(at, byte);
                                address = Some(at + 1);
                            }
                        }
                    }
                }
                Operation::Read(buffer) => {
                    let mut at = address.expect("read before sending an address");
                    assert!(reading, "read after a write address");
                    for byte in buffer.iter_mut() {
                        // The real chip answers 0x00 to the first read after power-on.
                        *byte = if first_since_power_on { 0 } else { self.read(at) };
                        if self.registers[CTRL3] & IF_INC != 0 {
                            at += 1;
                        }
                    }
                    address = Some(at);
                }
                _ => panic!("the driver only needs Write and Read"),
            }
        }
        return Ok(());
    }
}

#[derive(Default)]
struct FakeDelay {
    waited_ns: u64,
    log: Log,
}

impl FakeDelay {
    fn logging_with(chip: &FakeChip) -> Self {
        return FakeDelay {
            waited_ns: 0,
            log: Rc::clone(&chip.log),
        };
    }
}

impl DelayNs for FakeDelay {
    fn delay_ns(&mut self, ns: u32) {
        self.waited_ns += u64::from(ns);
        self.log.borrow_mut().push(Step::Wait(u64::from(ns)));
        return;
    }
}

fn start(chip: &mut FakeChip, config: Config) -> Result<Lsm6dsv<&mut FakeChip>, Error<ErrorKind>> {
    return Lsm6dsv::new(chip, &mut FakeDelay::default(), config);
}

#[test]
fn starts_and_configures_the_chip() {
    let mut chip = FakeChip::new();
    let config = Config {
        rate: OutputRate::Hz1920,
        gyro_range: GyroRange::Dps2000,
        accel_range: AccelRange::G16,
    };
    start(&mut chip, config).expect("starts");
    assert_eq!(chip.registers[CTRL1], 0x0A, "accel 1920 Hz, high-performance mode");
    assert_eq!(chip.registers[CTRL2], 0x0A, "gyro 1920 Hz, high-performance mode");
    assert_eq!(
        chip.registers[CTRL3], 0x44,
        "BDU (no half-old values) and IF_INC (burst reads)"
    );
    assert_eq!(chip.registers[CTRL6], 0x04, "gyro ±2000 °/s");
    assert_eq!(chip.registers[CTRL8], 0x03, "accel ±16 g");
}

#[test]
fn stops_resets_sets_ranges_then_starts_measuring_then_settles() {
    let mut chip = FakeChip::new();
    chip.reset_takes_polls = 0;
    let log = Rc::clone(&chip.log);
    let mut delay = FakeDelay::logging_with(&chip);
    Lsm6dsv::new(&mut chip, &mut delay, Config::default()).expect("starts");
    let steps: Vec<Step> = log
        .borrow()
        .iter()
        .copied()
        .filter(|s| return *s != Step::Wait(1_000_000))
        .collect();
    assert_eq!(
        steps,
        [
            Step::Write(CTRL1, 0x00), // measuring off before the reset, as ST's driver does
            Step::Write(CTRL2, 0x00),
            Step::Write(CTRL3, SW_RESET),
            Step::Write(CTRL3, 0x44), // BDU (no half-old values) and IF_INC (burst reads)
            Step::Write(CTRL6, 0x04),
            Step::Write(CTRL8, 0x03),
            Step::Write(CTRL1, 0x0A), // rates last, so the first measurement already has the right ranges
            Step::Write(CTRL2, 0x0A),
            Step::Wait(100_000_000), // measured: the first 1-2 ms after switching on read up to 40 °/s lying still
        ]
    );
}

#[test]
fn every_rate_and_range_has_its_register_code() {
    let rates = [
        (OutputRate::Hz480, 0x08),
        (OutputRate::Hz960, 0x09),
        (OutputRate::Hz1920, 0x0A),
        (OutputRate::Hz3840, 0x0B),
        (OutputRate::Hz7680, 0x0C),
    ];
    let gyro_ranges = [
        (GyroRange::Dps125, 0x00),
        (GyroRange::Dps250, 0x01),
        (GyroRange::Dps500, 0x02),
        (GyroRange::Dps1000, 0x03),
        (GyroRange::Dps2000, 0x04),
        (GyroRange::Dps4000, 0x0C),
    ];
    let accel_ranges = [
        (AccelRange::G2, 0x00),
        (AccelRange::G4, 0x01),
        (AccelRange::G8, 0x02),
        (AccelRange::G16, 0x03),
    ];
    for (rate, code) in rates {
        let mut chip = FakeChip::new();
        start(
            &mut chip,
            Config {
                rate,
                ..Config::default()
            },
        )
        .expect("starts");
        assert_eq!((chip.registers[CTRL1], chip.registers[CTRL2]), (code, code), "{rate:?}");
    }
    for (gyro_range, code) in gyro_ranges {
        let mut chip = FakeChip::new();
        start(
            &mut chip,
            Config {
                gyro_range,
                ..Config::default()
            },
        )
        .expect("starts");
        assert_eq!(chip.registers[CTRL6], code, "{gyro_range:?}");
    }
    for (accel_range, code) in accel_ranges {
        let mut chip = FakeChip::new();
        start(
            &mut chip,
            Config {
                accel_range,
                ..Config::default()
            },
        )
        .expect("starts");
        assert_eq!(chip.registers[CTRL8], code, "{accel_range:?}");
    }
}

#[test]
fn default_config_suits_a_1_khz_flight_loop() {
    let config = Config::default();
    assert_eq!(
        config.rate,
        OutputRate::Hz1920,
        "faster than the loop, so every step gets a new sample"
    );
    assert_eq!(config.gyro_range, GyroRange::Dps2000, "fast flips stay in range");
    assert_eq!(
        config.accel_range,
        AccelRange::G16,
        "motor vibration and crashes stay in range"
    );
}

#[test]
fn another_chip_is_refused() {
    let mut chip = FakeChip::new();
    chip.registers[WHO_AM_I] = 0x6C; // an LSM6DSO
    assert!(matches!(
        start(&mut chip, Config::default()),
        Err(Error::WrongChip { who_am_i: 0x6C })
    ));
}

#[test]
fn waits_for_the_reset_to_finish() {
    let mut chip = FakeChip::new();
    chip.reset_takes_polls = 3;
    let mut delay = FakeDelay::default();
    Lsm6dsv::new(&mut chip, &mut delay, Config::default()).expect("starts");
    assert!(delay.waited_ns >= 3_000_000, "waited {} ns", delay.waited_ns);
}

#[test]
fn a_reset_that_never_finishes_is_an_error() {
    let mut chip = FakeChip::new();
    chip.reset_takes_polls = usize::MAX;
    assert!(matches!(start(&mut chip, Config::default()), Err(Error::ResetTimeout)));
}

#[test]
fn a_setting_the_chip_did_not_keep_is_an_error() {
    let mut chip = FakeChip::new();
    chip.ignores_writes_to = Some(CTRL6);
    let result = start(&mut chip, Config::default());
    assert!(
        matches!(
            result,
            Err(Error::SettingNotKept {
                register: 0x15,
                wrote: 0x04,
                read: 0x00
            })
        ),
        "{:?}",
        result.err()
    );
}

#[test]
fn spi_errors_are_passed_on() {
    let mut chip = FakeChip::new();
    chip.fails.set(true);
    assert!(matches!(
        start(&mut chip, Config::default()),
        Err(Error::Spi(ErrorKind::Other))
    ));
}

#[test]
fn errors_print_readably() {
    let cases: [(Error<ErrorKind>, &str); 4] = [
        (
            Error::WrongChip { who_am_i: 0x6C },
            "not an LSM6DSV: WHO_AM_I is 0x6C, expected 0x70",
        ),
        (Error::ResetTimeout, "the IMU did not finish its reset"),
        (
            Error::SettingNotKept {
                register: 0x15,
                wrote: 0x04,
                read: 0x00,
            },
            "the IMU did not keep a setting: wrote 0x04 to register 0x15, read back 0x00",
        ),
        (Error::Spi(ErrorKind::Other), "SPI error: Other"),
    ];
    for (error, text) in cases {
        assert_eq!(error.to_string(), text);
    }
}

#[test]
fn reads_gyro_accel_and_temperature_in_units() {
    let mut chip = FakeChip::new().with_outputs(256, [1000, -1000, 0], [0, 2049, -4098]);
    let config = Config {
        gyro_range: GyroRange::Dps2000,
        accel_range: AccelRange::G16,
        ..Config::default()
    };
    let mut imu = start(&mut chip, config).expect("starts");
    let sample = imu.read().expect("reads");
    assert_eq!(
        sample.gyro_dps,
        Axes {
            x: 70.0,
            y: -70.0,
            z: 0.0
        },
        "70 millidegrees per second per step"
    );
    assert_close(
        sample.accel_g,
        Axes {
            x: 0.0,
            y: 1.0,
            z: -2.0,
        },
    ); // 0.488 thousandths of a g per step
    assert_eq!(sample.temperature_c, 26.0, "25 °C at 0, 256 steps per °C");
}

#[test]
fn the_range_sets_the_size_of_a_step() {
    let gyro = [
        (GyroRange::Dps125, 4.375),
        (GyroRange::Dps250, 8.75),
        (GyroRange::Dps500, 17.5),
        (GyroRange::Dps1000, 35.0),
        (GyroRange::Dps2000, 70.0),
        (GyroRange::Dps4000, 140.0),
    ];
    let accel = [
        (AccelRange::G2, 0.061),
        (AccelRange::G4, 0.122),
        (AccelRange::G8, 0.244),
        (AccelRange::G16, 0.488),
    ];
    for (gyro_range, dps_per_1000) in gyro {
        let mut chip = FakeChip::new().with_outputs(0, [1000, 0, 0], [0, 0, 0]);
        let mut imu = start(
            &mut chip,
            Config {
                gyro_range,
                ..Config::default()
            },
        )
        .expect("starts");
        assert_eq!(imu.read().expect("reads").gyro_dps.x, dps_per_1000, "{gyro_range:?}");
    }
    for (accel_range, g_per_1000) in accel {
        let mut chip = FakeChip::new().with_outputs(0, [0, 0, 0], [1000, 0, 0]);
        let mut imu = start(
            &mut chip,
            Config {
                accel_range,
                ..Config::default()
            },
        )
        .expect("starts");
        let x = imu.read().expect("reads").accel_g.x;
        assert!((x - g_per_1000).abs() < 1e-6, "{accel_range:?}: {x}");
    }
}

#[test]
fn full_scale_reaches_the_range() {
    let mut chip = FakeChip::new().with_outputs(0, [i16::MAX, i16::MIN, 0], [0, 0, 0]);
    let mut imu = start(
        &mut chip,
        Config {
            gyro_range: GyroRange::Dps2000,
            ..Config::default()
        },
    )
    .expect("starts");
    let gyro = imu.read().expect("reads").gyro_dps;
    assert!(gyro.x > 2290.0 && gyro.y < -2290.0, "{gyro:?}"); // 32767 × 0.070, a bit beyond the nominal 2000
}

#[test]
fn spi_errors_while_reading_are_passed_on() {
    let mut chip = FakeChip::new();
    let fails = Rc::clone(&chip.fails);
    let mut imu = start(&mut chip, Config::default()).expect("starts");
    fails.set(true);
    assert!(matches!(imu.read(), Err(Error::Spi(ErrorKind::Other))));
}

#[test]
fn release_gives_the_spi_device_back() {
    let mut chip = FakeChip::new();
    let imu = start(&mut chip, Config::default()).expect("starts");
    let chip = imu.release();
    assert_eq!(chip.registers[CTRL1], 0x0A);
}

#[test]
fn reads_everything_in_one_transaction() {
    let mut chip = FakeChip::new();
    let transactions = Rc::clone(&chip.transactions);
    let mut imu = start(&mut chip, Config::default()).expect("starts");
    let before = transactions.get();
    imu.read().expect("reads");
    assert_eq!(transactions.get() - before, 1);
}

fn assert_close(actual: Axes, expected: Axes) {
    let close = |a: f32, b: f32| return (a - b).abs() < 0.001;
    assert!(
        close(actual.x, expected.x) && close(actual.y, expected.y) && close(actual.z, expected.z),
        "{actual:?} vs {expected:?}"
    );
    return;
}
