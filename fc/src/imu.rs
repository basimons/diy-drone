//! LSM6DSV IMU (inertial measurement unit: gyroscope + accelerometer) over SPI.
//!
//! Register numbers, codes and step sizes come from ST's driver (github.com/STMicroelectronics/lsm6dsv-pid,
//! lsm6dsv_reg.h and lsm6dsv_reg.c). SPI: mode 3, address byte with bit 7 set for a read.

use core::fmt;
use embedded_hal::delay::DelayNs;
use embedded_hal::spi::{Operation, SpiDevice};

const WHO_AM_I: u8 = 0x0F;
const CTRL1: u8 = 0x10; // accelerometer: mode [6:4], output rate [3:0]
const CTRL2: u8 = 0x11; // gyroscope: mode [6:4], output rate [3:0]
const CTRL3: u8 = 0x12;
const CTRL6: u8 = 0x15; // gyroscope range [3:0]
const CTRL8: u8 = 0x17; // accelerometer range [1:0]
const OUT_TEMP_L: u8 = 0x20; // then gyro X, Y, Z and accel X, Y, Z: 7 little-endian i16 words in a row

const LSM6DSV_ID: u8 = 0x70;
const READ: u8 = 0x80;
const CTRL3_SW_RESET: u8 = 0x01;
const CTRL3_IF_INC: u8 = 0x04; // the register address counts up during a burst read
const CTRL3_BDU: u8 = 0x40; // block data update: a value's two bytes always come from the same sample
const RESET_POLLS: u32 = 10; // ST's driver gives up after 4 ms; the datasheet reset time is far shorter
const RESET_POLL_NS: u32 = 1_000_000;
// Measured: the first 1-2 ms after switching on read up to 40 °/s lying still. 100 ms leaves a wide margin.
const SETTLE_NS: u32 = 100_000_000;

/// How often the chip measures, for both the gyroscope and the accelerometer. High-performance mode.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum OutputRate {
    Hz480 = 0x08,
    Hz960 = 0x09,
    #[default]
    Hz1920 = 0x0A,
    Hz3840 = 0x0B,
    Hz7680 = 0x0C,
}

/// Largest rotation speed the gyroscope can measure, in degrees per second either way.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum GyroRange {
    Dps125 = 0x00,
    Dps250 = 0x01,
    Dps500 = 0x02,
    Dps1000 = 0x03,
    #[default]
    Dps2000 = 0x04,
    Dps4000 = 0x0C,
}

impl GyroRange {
    fn millidegrees_per_step(self) -> f32 {
        return match self {
            GyroRange::Dps125 => 4.375,
            GyroRange::Dps250 => 8.75,
            GyroRange::Dps500 => 17.5,
            GyroRange::Dps1000 => 35.0,
            GyroRange::Dps2000 => 70.0,
            GyroRange::Dps4000 => 140.0,
        };
    }
}

/// Largest acceleration the accelerometer can measure, in g (9.81 m/s²) either way.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum AccelRange {
    G2 = 0x00,
    G4 = 0x01,
    G8 = 0x02,
    #[default]
    G16 = 0x03,
}

impl AccelRange {
    fn milli_g_per_step(self) -> f32 {
        return match self {
            AccelRange::G2 => 0.061,
            AccelRange::G4 => 0.122,
            AccelRange::G8 => 0.244,
            AccelRange::G16 => 0.488,
        };
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Config {
    pub rate: OutputRate,
    pub gyro_range: GyroRange,
    pub accel_range: AccelRange,
}

/// One value per axis, in the chip's own axes (printed on the module), not yet turned to the drone's.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Axes {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sample {
    pub gyro_dps: Axes, // rotation speed, degrees per second
    pub accel_g: Axes,  // acceleration in g; lying still, gravity shows as 1 g pointing up
    pub temperature_c: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error<E> {
    Spi(E),
    WrongChip { who_am_i: u8 },
    ResetTimeout,
    SettingNotKept { register: u8, wrote: u8, read: u8 }, // often a loose wire on the data lines
}

impl<E> From<E> for Error<E> {
    fn from(error: E) -> Self {
        return Error::Spi(error);
    }
}

impl<E: fmt::Debug> fmt::Display for Error<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        return match self {
            Error::Spi(error) => write!(f, "SPI error: {error:?}"),
            Error::WrongChip { who_am_i } => {
                write!(
                    f,
                    "not an LSM6DSV: WHO_AM_I is {who_am_i:#04X}, expected {LSM6DSV_ID:#04X}"
                )
            }
            Error::ResetTimeout => write!(f, "the IMU did not finish its reset"),
            Error::SettingNotKept { register, wrote, read } => write!(
                f,
                "the IMU did not keep a setting: wrote {wrote:#04X} to register {register:#04X}, read back {read:#04X}"
            ),
        };
    }
}

impl<E: fmt::Debug> std::error::Error for Error<E> {}

pub struct Lsm6dsv<S> {
    spi: S,
    config: Config,
}

impl<S: SpiDevice> Lsm6dsv<S> {
    /// Checks the chip, resets it, applies `config` and waits until the readings have settled. Every setting is
    /// read back, so a bad data line shows up here and not as wrong readings in flight.
    pub fn new(spi: S, delay: &mut impl DelayNs, config: Config) -> Result<Self, Error<S::Error>> {
        let mut imu = Lsm6dsv { spi, config };
        imu.read_register(WHO_AM_I)?; // the first read after power-on answers 0x00
        let who_am_i = imu.read_register(WHO_AM_I)?;
        if who_am_i != LSM6DSV_ID {
            return Err(Error::WrongChip { who_am_i });
        }
        imu.reset(delay)?;
        imu.set(CTRL3, CTRL3_BDU | CTRL3_IF_INC)?;
        imu.set(CTRL6, config.gyro_range as u8)?;
        imu.set(CTRL8, config.accel_range as u8)?;
        imu.set(CTRL1, config.rate as u8)?; // turning the rate on last starts measuring with the right ranges
        imu.set(CTRL2, config.rate as u8)?;
        delay.delay_ns(SETTLE_NS);
        return Ok(imu);
    }

    /// The newest measurement, in one SPI transaction.
    pub fn read(&mut self) -> Result<Sample, Error<S::Error>> {
        let mut bytes = [0u8; 14];
        self.spi
            .transaction(&mut [Operation::Write(&[OUT_TEMP_L | READ]), Operation::Read(&mut bytes)])?;
        let word = |i: usize| return f32::from(i16::from_le_bytes([bytes[2 * i], bytes[2 * i + 1]]));
        let gyro = |i: usize| return word(i) * self.config.gyro_range.millidegrees_per_step() / 1000.0;
        let accel = |i: usize| return word(i) * self.config.accel_range.milli_g_per_step() / 1000.0;
        return Ok(Sample {
            gyro_dps: Axes {
                x: gyro(1),
                y: gyro(2),
                z: gyro(3),
            },
            accel_g: Axes {
                x: accel(4),
                y: accel(5),
                z: accel(6),
            },
            temperature_c: word(0) / 256.0 + 25.0,
        });
    }

    /// Gives the SPI device back, e.g. to share the bus. The chip keeps measuring.
    pub fn release(self) -> S {
        return self.spi;
    }

    /// Back to power-on settings, whatever an earlier run left behind. Measuring off first, as ST's driver does.
    fn reset(&mut self, delay: &mut impl DelayNs) -> Result<(), Error<S::Error>> {
        self.write_register(CTRL1, 0)?;
        self.write_register(CTRL2, 0)?;
        self.write_register(CTRL3, CTRL3_SW_RESET)?;
        for _ in 0..RESET_POLLS {
            delay.delay_ns(RESET_POLL_NS);
            if self.read_register(CTRL3)? & CTRL3_SW_RESET == 0 {
                return Ok(());
            }
        }
        return Err(Error::ResetTimeout);
    }

    fn set(&mut self, register: u8, value: u8) -> Result<(), Error<S::Error>> {
        self.write_register(register, value)?;
        let read = self.read_register(register)?;
        if read != value {
            return Err(Error::SettingNotKept {
                register,
                wrote: value,
                read,
            });
        }
        return Ok(());
    }

    fn write_register(&mut self, register: u8, value: u8) -> Result<(), S::Error> {
        debug_assert!(register & READ == 0, "register numbers are 7 bits");
        return self.spi.write(&[register, value]);
    }

    fn read_register(&mut self, register: u8) -> Result<u8, S::Error> {
        debug_assert!(register & READ == 0, "register numbers are 7 bits");
        let mut value = [0u8];
        self.spi
            .transaction(&mut [Operation::Write(&[register | READ]), Operation::Read(&mut value)])?;
        return Ok(value[0]);
    }
}
