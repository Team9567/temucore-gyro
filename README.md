# temucore-gyro

A USB gyro for the TemuCore (a Waveshare CM5-HMI-BOX-B standing in for a SystemCore, see
[temucore-setup](https://github.com/Team9567/temucore-setup)). The box has no IMU, so an Arduino Nano RP2040 Connect
does the job:

```
Nano RP2040 Connect ──USB serial──▶ temucore-gyro-bridge (systemd) ──NT4──▶ robot program
  LSM6DSOX at 416 Hz,                 decodes frames, keeps the               NetworkTablesGyro
  bias calibration, yaw integration   heading continuous, publishes           reads the yaw
```

## Contract with the robot code

The bridge publishes to the robot program's NetworkTables server on `localhost:5810`:

| Topic | Type | Meaning |
| --- | --- | --- |
| `/TemuCoreGyro/yawDegrees` | double | Yaw in degrees, counterclockwise-positive, unwrapped. 100 Hz. Only published once calibrated |
| `/TemuCoreGyro/rateDegreesPerSecond` | double | Bias-corrected yaw rate |
| `/TemuCoreGyro/calibrated` | boolean | Boot calibration has finished |
| `/TemuCoreGyro/firmwareVersion` | string | Firmware version reported by the board |
| `/TemuCoreGyro/sequenceGaps` | int | Samples lost between board and bridge |
| `/TemuCoreGyro/badFrames` | int | Frames dropped for bad CRC, framing or version |

`NetworkTablesGyro.java` raises an alert if `yawDegrees` doesn't update for 0.25 s and holds
the last heading. There is no reset: odometry only uses changes in yaw.

## Layout

| Path | What |
| --- | --- |
| `protocol/` | `no_std` wire protocol shared by both sides: postcard messages, CRC-16, COBS framing |
| `estimator/` | `no_std` bias calibration and yaw integration, used by the firmware and tested on the host |
| `firmware/` | embassy-rp firmware for the Nano. Its own workspace, built for `thumbv6m-none-eabi` |
| `bridge/` | tokio service for the TemuCore, built as a static `aarch64-unknown-linux-musl` binary |
| `deploy/` | udev rule, systemd unit, `install.sh` (runs on the TemuCore), `deploy.sh` (runs on your machine) |

## Install

This is [section 8 of the TemuCore setup guide](https://github.com/Team9567/temucore-setup/blob/main/docs/usb-gyro.md#8-usb-gyro-arduino-nano-rp2040-connect).

**Set up the TemuCore first.** Follow [temucore-setup](https://github.com/Team9567/temucore-setup#contents) through section 7, so the
box can run robot programs:

1. Flash the Limelight SystemCore image, edit the boot configuration and boot it
   ([sections 2–4](https://github.com/Team9567/temucore-setup/blob/main/docs/flashing.md)).
2. Run its `install.sh` on the box ([Quick install](https://github.com/Team9567/temucore-setup#quick-install)), which does the
   on-device configuration ([section 5](https://github.com/Team9567/temucore-setup/blob/main/docs/on-device-setup.md#5-on-device-configuration))
   and the wired network ([section 7.1](https://github.com/Team9567/temucore-setup/blob/main/docs/networking.md#71-wired-peripheral-network-on-eth0-verified)).
3. Check the box ([section 6](https://github.com/Team9567/temucore-setup/blob/main/docs/on-device-setup.md#6-verify)).

Then come back here. To get this repo:

```bash
git clone https://github.com/Team9567/temucore-gyro.git
```

You need Rust (`rustup`) with two extra targets, and `elf2uf2-rs`:

```bash
rustup target add thumbv6m-none-eabi aarch64-unknown-linux-musl
cargo install elf2uf2-rs
```

### 1. Flash the firmware to the Nano and plug it into the box

**UF2 (no extra hardware).** Double-tap the Nano's reset button, or hold BOOTSEL while plugging
it in. It mounts as a drive named `RPI-RP2`. Then:

```bash
cd firmware
cargo run --release        # builds, converts to UF2 and copies it to RPI-RP2
```

To do it by hand instead: `elf2uf2-rs target/thumbv6m-none-eabi/release/temucore-gyro-firmware gyro.uf2`
and copy `gyro.uf2` onto the `RPI-RP2` drive.

**Debug probe.** With an SWD probe on the Nano's SWD pads, switch the `runner` in
`firmware/.cargo/config.toml` to `probe-rs run --chip RP2040` and `cargo run --release`.

Then plug the Nano into a USB port on the TemuCore. Mount it flat with the components facing
up (see [Mounting](#mounting) for other orientations).

### 2. Install the udev rule and the bridge service

From this repo on your machine, with the TemuCore reachable as `robot.local`:

```bash
deploy/deploy.sh                       # or: deploy/deploy.sh systemcore@172.30.0.1
```

Use `systemcore@172.30.0.1` when you're on the box's own Wi-Fi access point
([section 7.2](https://github.com/Team9567/temucore-setup/blob/main/docs/networking.md#72-wi-fi-access-point-verified)) and `robot.local`
doesn't resolve, or resolves to the wired address `10.95.67.2`, which is only reachable over Ethernet.

This cross-compiles the bridge and copies it, `install.sh`, the udev rule and the service to
`/tmp/temucore-gyro` on the box, then runs `install.sh` there with `sudo`. The `sudo` password
is `systemcore`. `install.sh`:

1. runs `sudo mount -o remount,rw /`,
2. installs `/usr/local/bin/temucore-gyro-bridge`, `/etc/udev/rules.d/99-temucore-gyro.rules` and
   `/etc/systemd/system/temucore-gyro.service`,
3. reloads udev, so the gyro appears as `/dev/temucore-gyro`.

To do it by hand instead:

```bash
cargo build --release -p temucore-gyro-bridge --target aarch64-unknown-linux-musl
scp target/aarch64-unknown-linux-musl/release/temucore-gyro-bridge deploy/install.sh \
    deploy/99-temucore-gyro.rules deploy/temucore-gyro.service systemcore@robot.local:/tmp/
ssh -t systemcore@robot.local 'sudo /tmp/install.sh'
```

### 3. Start the service

`install.sh` already ran `sudo systemctl enable --now temucore-gyro.service`, so the bridge
starts now and on every boot. Check it:

```bash
systemctl status temucore-gyro
journalctl -u temucore-gyro -f
```

Expect `serial port open`, `gyro identified`, `connected to NetworkTables` (once the robot
program is running) and `gyro calibrated`.

### 4. Check the topics while you rotate the robot

Deploy 2027_tank with `Robot.Constants.kUseTemuCoreGyro = true`. In AdvantageScope or
OutlineViewer, watch `/TemuCoreGyro/yawDegrees` while you rotate the robot:
counterclockwise (seen from above) should increase it.

**Keep the robot still for the first 3 seconds after power-on.** The LED blinks while the
firmware calibrates and stays on when it's done. If the board moves, calibration starts over.

## Behaviour

- **Calibration.** At boot the firmware averages the gyro for 3 s at rest. It starts over if
  the rate's peak-to-peak spread goes over 1.5 °/s. Yaw isn't published until calibration has
  finished, so the robot shows its "not updating" alert for those first seconds.
- **Bias tracking.** After 2 s with the rate under 0.5 °/s, the bias estimate slowly follows the
  gyro (10 s time constant). This compensates for temperature drift.
- **No deadband.** Yaw is never clamped to a constant at rest. NetworkTables may drop a value
  equal to the previous one, and the robot code would read that as a stale gyro.
- **Unplug/replug.** The board is USB-powered, so a replug reboots and recalibrates it (about 3 s
  plus enumeration), and its yaw restarts at 0. The bridge notices the restart (the board's
  clock goes backwards) and anchors the new readings to the last published heading. The robot
  sees the heading hold during the outage and then continue, with no jump to 0. Rotation
  *during* the outage is lost.
- **Recalibrate on demand.** `sudo systemctl kill -s USR1 temucore-gyro` re-runs calibration.
  Keep the robot still for 3 s. Yaw keeps integrating with the old bias meanwhile.
- **Faults.** The bridge reconnects to the serial port (every 0.5 s at most) and to
  NetworkTables (every 2 s at most), forever. Bad frames are dropped and counted, never fatal.

### Mounting

Edit `MOUNT` in `firmware/src/main.rs` and reflash:

| Board orientation | `MOUNT` |
| --- | --- |
| Flat, components up | `Mount { axis: Axis::Z, inverted: false }` |
| Flat, components down | `Mount { axis: Axis::Z, inverted: true }` |
| On an edge | the LSM6DSOX axis pointing up (`X` or `Y`), `inverted` if it points down |

## Wire protocol

Each frame is `COBS(version ‖ postcard(message) ‖ CRC-16/IBM-3740 LE) ‖ 0x00`, protocol version 1.
See `protocol/src/lib.rs`.

- Board → host: `Sample { seq, t_us, yaw_deg, rate_dps, flags }` at 100 Hz, and
  `Hello { fw_version, mount }` when the host asks for it.
- Host → board: `GetVersion`, `Recalibrate`.

USB: CDC-ACM with product string `TemuCore Gyro`. The serial number is the flash chip's unique
ID. VID:PID is `1209:0001`, the pid.codes test ID for private use. The udev rule matches the
product string, not the IDs.

## Hardware notes

These were checked against the Arduino core's `variants/NANO_RP2040_CONNECT` and the ABX00053
datasheet:

- LSM6DSOX on I2C0: SDA is GPIO12, SCL is GPIO13, address 0x6A. INT1 is on GPIO24.
  The ATECC608A crypto chip shares the bus at its own address.
- The LED is `LED_BUILTIN` on GPIO6.
- The flash is an AT25SF128A-MHB-T (16 MB), hence embassy-rp's `boot2-at25sf128a`.

## Development

```bash
cargo test                                 # protocol, estimator and bridge, on the host
(cd firmware && cargo build --release)     # firmware
```

The bridge's end-to-end test (`bridge/tests/end_to_end.rs`) runs the whole bridge (`run`):
a pseudo-terminal plays the gyro and a fake NT4 server records what gets published.
It covers time sync, garbage on the line, sequence gaps, NT reconnects and a board restart.

To watch the gyro directly, without the bridge or NetworkTables (stop the service first on
a TemuCore, since only one program can hold the port):

```bash
cargo run -p temucore-gyro-bridge --example monitor -- /dev/ttyACM0 60     # 60 s
cargo run -p temucore-gyro-bridge --example monitor -- /dev/ttyACM0 10 --recalibrate
```

It prints the sample rate, gaps, flags (`C` calibrated, `S` stationary), yaw and rate twice a
second, and the drift per minute at the end.

### Bench checklist (on a TemuCore)

- [ ] Rotate the board 90°: yaw reads within ±2°.
- [ ] Leave it still after calibration: drift under 1°/min.
- [ ] Unplug and replug: data resumes and the robot alert clears. Expect about 3 s for
      calibration plus USB enumeration; see [Behaviour](#behaviour).
- [ ] End to end: 2027_tank with `kUseTemuCoreGyro = true`, heading in AdvantageScope while
      rotating the robot.
