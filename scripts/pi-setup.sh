#!/usr/bin/env bash
# Set up a freshly imaged Raspberry Pi 5 (Raspberry Pi OS Lite 64-bit) as the drone computer, over SSH.
# Safe to run again: every step is skipped when already done.
#
#   scripts/pi-setup.sh [user@host] [--measure]
#
# Before the first run (see drone-design.md §4): SSH key login works (ssh-copy-id) and sudo needs no password.
# --measure: afterwards, run the 1 kHz timing test (cyclictest) on core 3 for 60 s with load on cores 0-2.
set -euo pipefail
cd "$(dirname "$0")/.."

target="bram@drone"
measure=false
for arg in "$@"; do
    case "$arg" in
        --measure) measure=true ;;
        *) target="$arg" ;;
    esac
done

remote() {
    ssh -o BatchMode=yes -o ConnectTimeout=10 "$target" "$@"
    return
}

wait_for_reboot() {
    echo "Rebooting, waiting for $target to come back..."
    sleep 20
    for _ in $(seq 1 40); do
        if remote true 2>/dev/null; then
            return 0
        fi
        sleep 5
    done
    echo "$target did not come back within ~4 minutes" >&2
    return 1
}

if ! remote 'sudo -n true' 2>/dev/null; then
    echo "Can't run sudo without a password on $target. Run once (asks your Pi password):" >&2
    echo "  ssh -t $target 'echo \"\$USER ALL=(ALL) NOPASSWD: ALL\" | sudo tee /etc/sudoers.d/010_\$USER-nopasswd && sudo chmod 440 /etc/sudoers.d/010_\$USER-nopasswd'" >&2
    exit 1
fi

scp -q scripts/pi/check-sensors.py "$target:check-sensors.py"

# Prints "reboot" when a change only takes effect after a restart.
needs_reboot=$(remote 'bash -s' <<'EOF'
set -euo pipefail
config=/boot/firmware/config.txt
cmdline=/boot/firmware/cmdline.txt
# Core 3 runs the flight loop. The ready-made RT kernel has no CONFIG_NO_HZ_FULL, so no nohz_full/rcu_nocbs here:
# isolcpus=nohz,... would make it ignore isolcpus completely.
isolation="isolcpus=domain,managed_irq,3 irqaffinity=0-2"
reboot=false

sudo -n DEBIAN_FRONTEND=noninteractive apt-get update -q >&2
sudo -n DEBIAN_FRONTEND=noninteractive apt-get full-upgrade -y -q >&2
# RT kernel, timing test (cyclictest) + load generator, sensor test tools.
sudo -n DEBIAN_FRONTEND=noninteractive apt-get install -y -q linux-image-rpi-v8-rt rt-tests stress-ng i2c-tools python3-spidev >&2

if ! grep -q '^kernel=kernel8_rt.img' "$config"; then
    sudo -n cp "$config" "$config.before-rt"
    printf '\n# PREEMPT_RT kernel for the flight loop; remove this line to go back to kernel_2712.img\nkernel=kernel8_rt.img\n' \
        | sudo -n tee -a "$config" >/dev/null
    reboot=true
fi

if ! grep -q 'isolcpus=' "$cmdline"; then
    sudo -n cp "$cmdline" "$cmdline.before-isol"
    sudo -n sed -i "1 s/\$/ $isolation/" "$cmdline"
    reboot=true
fi

if [ "$(sudo -n raspi-config nonint get_spi)" != 0 ]; then
    sudo -n raspi-config nonint do_spi 0 >&2
    reboot=true
fi
if [ "$(sudo -n raspi-config nonint get_i2c)" != 0 ]; then
    sudo -n raspi-config nonint do_i2c 0 >&2
    reboot=true
fi

if [ "$reboot" = true ] || ! uname -v | grep -q PREEMPT_RT; then
    echo reboot
fi
EOF
)

if [ "$needs_reboot" = reboot ]; then
    remote 'sudo -n systemctl reboot' || true
    wait_for_reboot
fi

echo "== Check =="
remote 'bash -s' <<'EOF'
set -uo pipefail
ok=true
check() {
    if [ "$2" = true ]; then echo "  OK   $1"; else echo "  FAIL $1"; ok=false; fi
    return 0
}
check "RT kernel running ($(uname -r))" "$(uname -v | grep -q PREEMPT_RT && echo true || echo false)"
check "core 3 isolated" "$([ "$(cat /sys/devices/system/cpu/isolated)" = 3 ] && echo true || echo false)"
check "SPI on (/dev/spidev0.0)" "$([ -e /dev/spidev0.0 ] && echo true || echo false)"
check "I2C on (/dev/i2c-1)" "$([ -e /dev/i2c-1 ] && echo true || echo false)"
[ "$ok" = true ]
EOF

if [ "$measure" = true ]; then
    echo "== Timing: 1 kHz on core 3, load on cores 0-2, 60 s (latency in microseconds) =="
    remote 'stress-ng --taskset 0-2 --cpu 3 --vm 2 --vm-bytes 256M --hdd 1 --timeout 70 >/dev/null 2>&1 &
            sleep 5; sudo -n cyclictest -m -a 3 -t 1 -p 90 -i 1000 -D 60 -q; wait'
fi
