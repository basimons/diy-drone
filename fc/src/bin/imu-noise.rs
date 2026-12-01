//! Bring-up milestone 2: read the IMU at 1 kHz on the isolated core and print how noisy it is and how well the loop
//! kept time. Keep the drone still while it runs.
//!
//!   sudo ./imu-noise [seconds, default 10] [SPI clock in Hz, default 1000000]

#[cfg(target_os = "linux")]
fn main() -> anyhow::Result<()> {
    use anyhow::Context;
    use drone_fc::imu::{Config, Lsm6dsv};
    use drone_fc::realtime::{Ticker, make_this_thread_realtime};
    use linux_embedded_hal::spidev::{SpiModeFlags, SpidevOptions};
    use linux_embedded_hal::{Delay, SpidevDevice};
    use std::time::{Duration, Instant};

    const STEP: Duration = Duration::from_millis(1);
    const FLIGHT_CORE: usize = 3;
    const PRIORITY: i32 = 90;

    let args: Vec<String> = std::env::args().collect();
    let seconds: u32 = args.get(1).map_or(Ok(10), |s| return s.parse()).context("seconds")?;
    let spi_hz: u32 = args
        .get(2)
        .map_or(Ok(1_000_000), |s| return s.parse())
        .context("SPI clock")?;

    let mut spi = SpidevDevice::open("/dev/spidev0.0").context("opening /dev/spidev0.0 (SPI on?)")?;
    spi.configure(
        &SpidevOptions::new()
            .mode(SpiModeFlags::SPI_MODE_3)
            .max_speed_hz(spi_hz)
            .build(),
    )?;
    let config = Config::default();
    let mut imu = Lsm6dsv::new(spi, &mut Delay, config)?;
    println!("IMU ready: {config:?}, SPI {spi_hz} Hz");

    if let Err(error) = make_this_thread_realtime(FLIGHT_CORE, PRIORITY) {
        println!("WARNING: not fully real-time ({error}); run with sudo for true timing");
    }

    let steps = seconds.checked_mul(1000).context("too many seconds")?;
    let mut gyro = AxesStats::default();
    let mut accel = AxesStats::default();
    let mut accel_length = Stats::default();
    let mut temperature = Stats::default();
    let mut late = Stats::default();
    let mut read_time = Stats::default();
    let mut missed = 0u32;
    let mut repeats = 0u32; // all six values as the step before: the chip had no new sample yet
    let mut previous = None;
    let mut ticker = Ticker::new(STEP);
    for _ in 0..steps {
        let tick = ticker.wait();
        late.add(tick.late.as_secs_f64() * 1e6);
        missed = missed.saturating_add(tick.missed);
        let started = Instant::now();
        let sample = imu.read()?;
        read_time.add(started.elapsed().as_secs_f64() * 1e6);
        let a = sample.accel_g;
        gyro.add(sample.gyro_dps);
        accel.add(a);
        accel_length.add(f64::from((a.x * a.x + a.y * a.y + a.z * a.z).sqrt()));
        temperature.add(f64::from(sample.temperature_c));
        let values = (sample.gyro_dps, sample.accel_g);
        if previous == Some(values) {
            repeats += 1;
        }
        previous = Some(values);
    }

    println!("\n{steps} steps of 1 ms. Average ± spread (standard deviation); the spread is the noise.");
    for (name, unit, decimals, axes) in [("gyro", "°/s", 3, &gyro), ("accel", "g", 4, &accel)] {
        for (axis, stats) in [("x", &axes.x), ("y", &axes.y), ("z", &axes.z)] {
            let (mean, spread) = (stats.mean, stats.spread());
            let (min, min_step, max, max_step) = (stats.min, stats.min_step, stats.max, stats.max_step);
            println!(
                "  {name} {axis}: {mean:>9.decimals$} ± {spread:.decimals$} {unit}  \
                 (min {min:.decimals$} at step {min_step}, max {max:.decimals$} at step {max_step})"
            );
        }
    }
    println!(
        "  accel length: {:.4} ± {:.4} g (should be about 1.00 lying still)",
        accel_length.mean,
        accel_length.spread()
    );
    println!("  temperature: {:.1} °C", temperature.mean);
    println!("  repeated samples (no new measurement yet): {repeats} of {steps}");
    println!("Timing, in µs (microseconds):");
    println!(
        "  woke late:  average {:.1}, worst {:.1}; steps missed: {missed}",
        late.mean, late.max
    );
    println!(
        "  SPI read:   average {:.1}, worst {:.1}",
        read_time.mean, read_time.max
    );
    return Ok(());
}

#[cfg(not(target_os = "linux"))]
fn main() {
    println!("imu-noise needs Linux (it talks to /dev/spidev0.0)");
    return;
}

/// Running average and spread (Welford's method), so nothing is stored per step.
#[cfg(target_os = "linux")]
struct Stats {
    count: u32,
    mean: f64,
    sum_squares: f64,
    min: f64,
    max: f64,
    min_step: u32,
    max_step: u32,
}

#[cfg(target_os = "linux")]
impl Default for Stats {
    fn default() -> Self {
        return Stats {
            count: 0,
            mean: 0.0,
            sum_squares: 0.0,
            min: f64::INFINITY,
            max: f64::NEG_INFINITY,
            min_step: 0,
            max_step: 0,
        };
    }
}

#[cfg(target_os = "linux")]
impl Stats {
    fn add(&mut self, value: f64) {
        self.count += 1;
        let delta = value - self.mean;
        self.mean += delta / f64::from(self.count);
        self.sum_squares += delta * (value - self.mean);
        if value < self.min {
            (self.min, self.min_step) = (value, self.count);
        }
        if value > self.max {
            (self.max, self.max_step) = (value, self.count);
        }
        return;
    }

    fn spread(&self) -> f64 {
        return if self.count < 2 {
            0.0
        } else {
            (self.sum_squares / f64::from(self.count - 1)).sqrt()
        };
    }
}

#[cfg(target_os = "linux")]
#[derive(Default)]
struct AxesStats {
    x: Stats,
    y: Stats,
    z: Stats,
}

#[cfg(target_os = "linux")]
impl AxesStats {
    fn add(&mut self, axes: drone_fc::imu::Axes) {
        self.x.add(f64::from(axes.x));
        self.y.add(f64::from(axes.y));
        self.z.add(f64::from(axes.z));
        return;
    }
}
