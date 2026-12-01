#!/usr/bin/env python3
"""Solder check, run on the Pi: read each sensor's fixed ID register. A correct ID means power, ground and every
data line work. Copied to the Pi by scripts/pi-setup.sh; run with: ssh bram@drone python3 check-sensors.py"""
import os
import subprocess

import spidev

LSM6DSV_WHO_AM_I = 0x0F
LSM6DSV_ID = 0x70

I2C_BUS = 1
BAROMETER_IDS = {0x60: "BMP390", 0x50: "BMP388"}  # the "BMP390" module arrived with a BMP388 on it
I2C_CHIPS = {  # address: (name, ID register, {accepted ID: chip}, ID width in bytes)
    0x76: ("barometer (SDO low)", 0x00, BAROMETER_IDS, 1),
    0x77: ("barometer (SDO high)", 0x00, BAROMETER_IDS, 1),
    0x40: ("INA226 power monitor", 0xFE, {0x5449: "INA226"}, 2),  # manufacturer ID "TI"
}


def check_imu():
    spi = spidev.SpiDev()
    spi.open(0, 0)  # SPI0, CS0 = GPIO8 (pin 24)
    spi.mode = 3
    spi.max_speed_hz = 1_000_000
    spi.xfer2([LSM6DSV_WHO_AM_I | 0x80, 0x00])  # the first transfer after boot reads 0x00: discard it
    reply = [spi.xfer2([LSM6DSV_WHO_AM_I | 0x80, 0x00])[1] for _ in range(5)]  # 0x80 = read
    spi.close()
    verdict = "OK" if all(r == LSM6DSV_ID for r in reply) else "FAIL"
    print(f"IMU LSM6DSV over SPI: read {[hex(r) for r in reply]}, expected {hex(LSM6DSV_ID)} -> {verdict}")
    if reply == [0x00] * 5:
        print("  all 0x00: MISO (SDO) stuck low, no power, or CS not connected")
    elif reply == [0xFF] * 5:
        print("  all 0xFF: MISO (SDO) floating/not connected, or chip not powered")
    elif verdict == "FAIL":
        print("  varying/wrong values: bad joint on SCL (clock) or SDA (MOSI), or a bridge between pins")


def i2c_read(addr, reg, width):
    out = subprocess.run(
        ["/usr/sbin/i2cget", "-y", str(I2C_BUS), hex(addr), hex(reg), "w" if width == 2 else "b"],
        capture_output=True,
        text=True,
    )
    if out.returncode != 0:
        return None
    value = int(out.stdout.strip(), 16)
    return ((value & 0xFF) << 8) | (value >> 8) if width == 2 else value  # i2cget words are little-endian


def check_i2c():
    print(f"\nI2C bus {I2C_BUS} (SDA pin 3, SCL pin 5):")
    found = False
    for addr, (name, reg, accepted, width) in I2C_CHIPS.items():
        value = i2c_read(addr, reg, width)
        if value is None:
            continue
        found = True
        expected = " or ".join(hex(i) for i in accepted)
        verdict = f"OK ({accepted[value]})" if value in accepted else "FAIL (wrong ID)"
        print(f"  {hex(addr)} {name}: read {hex(value)}, expected {expected} -> {verdict}")
    if not found:
        print("  nothing answered (not connected yet, no power, or SDA/SCL joints)")
    print("\nFull bus scan:")
    os.system(f"/usr/sbin/i2cdetect -y {I2C_BUS}")


if __name__ == "__main__":
    check_imu()
    check_i2c()
