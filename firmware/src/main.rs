//! TemuCore gyro firmware for the Arduino Nano RP2040 Connect.
//!
//! Reads the onboard LSM6DSOX gyro at 416 Hz on data-ready, calibrates its bias at boot,
//! integrates yaw, and streams [`protocol::Sample`]s at 100 Hz over USB CDC-ACM.
//!
//! Pins, from the Arduino core's `variants/NANO_RP2040_CONNECT` and the ABX00053 datasheet:
//! - LSM6DSOX on I2C0, SDA = GPIO12, SCL = GPIO13, address 0x6A (the ATECC608A shares the bus)
//! - LSM6DSOX INT1 = GPIO24
//! - LED_BUILTIN = GPIO6
//! - Flash: AT25SF128A, 16 MB, hence the `boot2-at25sf128a` feature
#![no_std]
#![no_main]

mod lsm6dsox;

use core::fmt::Write as _;

use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_rp::{
    bind_interrupts,
    flash::{Blocking, Flash},
    gpio::{Input, Level, Output, Pull},
    i2c::{self, I2c},
    peripherals::{I2C0, USB},
    usb::{self, Driver},
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, signal::Signal};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use embassy_usb::{
    UsbDevice,
    class::cdc_acm::{self, CdcAcmClass, Receiver, Sender},
    driver::EndpointError,
};
use estimator::{Config, Decimator, Estimator, yaw_rate_dps};
use panic_halt as _;
use protocol::{Axis, DeviceMessage, FrameDecoder, Hello, HostMessage, Mount, Sample};
use static_cell::StaticCell;

use crate::lsm6dsox::Lsm6dsox;

/// How the board is mounted on the robot. Flat, components up, is `Z` not inverted. If the
/// board is upside down, set `inverted`; if it's on its edge, pick the axis pointing up.
const MOUNT: Mount = Mount {
    axis: Axis::Z,
    inverted: false,
};

const FW_VERSION: &str = env!("CARGO_PKG_VERSION");

/// pid.codes test VID/PID, for private use. The udev rule matches the product string.
const USB_VID: u16 = 0x1209;
const USB_PID: u16 = 0x0001;
const USB_PRODUCT: &str = "TemuCore Gyro";

/// Samples sent per second.
const SAMPLE_PERIOD_US: u64 = 10_000;
/// Samples older than this when the host is ready for them are dropped instead of sent.
const MAX_SAMPLE_AGE_US: u64 = 50_000;
/// The gyro needs about 70 ms to settle after power-on (datasheet table 3, gyro turn-on time).
const GYRO_SETTLE: Duration = Duration::from_millis(100);
/// Re-initialise the sensor if data-ready doesn't come this soon (normal interval: 2.4 ms).
const DRDY_TIMEOUT: Duration = Duration::from_millis(50);

bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => usb::InterruptHandler<USB>;
    I2C0_IRQ => i2c::InterruptHandler<I2C0>;
});

/// IMU task → USB writer. When the host isn't reading, this fills up and new samples are
/// dropped, which the bridge sees as a sequence gap.
static SAMPLES: Channel<CriticalSectionRawMutex, Sample, 16> = Channel::new();
/// USB reader → USB writer: send a Hello.
static HELLO_REQUESTED: Signal<CriticalSectionRawMutex, ()> = Signal::new();
/// USB reader → IMU task: re-run bias calibration.
static RECALIBRATE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

type UsbDriver = Driver<'static, USB>;

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    // The flash unique ID becomes the USB serial number, so each board gets a stable
    // /dev/serial/by-id path.
    let serial: &'static str = {
        static SERIAL: StaticCell<heapless_hex::Hex> = StaticCell::new();
        let mut flash = Flash::<_, Blocking, { 16 * 1024 * 1024 }>::new_blocking(p.FLASH);
        let mut uid = [0u8; 8];
        let s = SERIAL.init(heapless_hex::Hex::new());
        if flash.blocking_unique_id(&mut uid).is_ok() {
            for b in uid {
                let _ = write!(s, "{b:02X}");
            }
        } else {
            let _ = s.write_str("UNKNOWN");
        }
        s.as_str()
    };

    let driver = Driver::new(p.USB, Irqs);
    let mut config = embassy_usb::Config::new(USB_VID, USB_PID);
    config.manufacturer = Some("Team 9567");
    config.product = Some(USB_PRODUCT);
    config.serial_number = Some(serial);
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static CDC_STATE: StaticCell<cdc_acm::State> = StaticCell::new();
    let mut builder = embassy_usb::Builder::new(
        driver,
        config,
        CONFIG_DESC.init([0; 256]),
        BOS_DESC.init([0; 256]),
        &mut [],
        CONTROL_BUF.init([0; 64]),
    );
    let class = CdcAcmClass::new(&mut builder, CDC_STATE.init(cdc_acm::State::new()), 64);
    let usb = builder.build();
    let (tx, rx) = class.split();

    let i2c = I2c::new_async(p.I2C0, p.PIN_13, p.PIN_12, Irqs, {
        let mut c = i2c::Config::default();
        c.frequency = 400_000;
        c
    });
    let int1 = Input::new(p.PIN_24, Pull::Down);
    let led = Output::new(p.PIN_6, Level::Low);

    spawner.spawn(usb_task(usb).unwrap());
    spawner.spawn(usb_writer(tx).unwrap());
    spawner.spawn(usb_reader(rx).unwrap());
    spawner.spawn(imu_task(Lsm6dsox::new(i2c), int1, led).unwrap());
}

#[embassy_executor::task]
async fn usb_task(mut usb: UsbDevice<'static, UsbDriver>) -> ! {
    usb.run().await
}

/// Reads the sensor, runs the estimator, drives the LED and queues 100 Hz samples.
#[embassy_executor::task]
async fn imu_task(mut imu: Lsm6dsox<'static, I2C0>, mut int1: Input<'static>, mut led: Output<'static>) -> ! {
    let mut est = Estimator::new(Config::DEFAULT);
    let mut decimator = Decimator::new(SAMPLE_PERIOD_US);
    let mut seq: u32 = 0;

    loop {
        // (Re)initialise. Blink fast until the sensor answers.
        while imu.init().await.is_err() {
            led.toggle();
            Timer::after_millis(50).await;
        }
        let settled = Instant::now() + GYRO_SETTLE;

        loop {
            if with_timeout(DRDY_TIMEOUT, int1.wait_for_high()).await.is_err() {
                break; // No data-ready: re-initialise.
            }
            let now = Instant::now();
            let Ok(raw) = imu.read_gyro().await else {
                break;
            };
            if now < settled {
                continue;
            }
            let t_us = now.as_micros();

            if RECALIBRATE.try_take().is_some() {
                est.recalibrate();
            }
            let out = est.update(t_us, yaw_rate_dps(raw, MOUNT));

            // Blink at 4 Hz while calibrating, then stay on.
            if est.calibrating() {
                led.set_level(Level::from((t_us / 125_000).is_multiple_of(2)));
            } else {
                led.set_high();
            }

            if decimator.due(t_us) {
                let sample = Sample {
                    seq,
                    t_us,
                    yaw_deg: out.yaw_deg,
                    rate_dps: out.rate_dps,
                    flags: out.flags,
                };
                seq = seq.wrapping_add(1);
                let _ = SAMPLES.try_send(sample);
            }
        }
    }
}

/// Sends queued samples, and a Hello when asked.
#[embassy_executor::task]
async fn usb_writer(mut tx: Sender<'static, UsbDriver>) -> ! {
    let mut buf = [0u8; protocol::MAX_ENCODED];
    loop {
        tx.wait_connection().await;
        loop {
            let n = match select(SAMPLES.receive(), HELLO_REQUESTED.wait()).await {
                Either::First(sample) => {
                    // Samples queued while nobody was reading are stale; skip them.
                    if Instant::now().as_micros().saturating_sub(sample.t_us) > MAX_SAMPLE_AGE_US {
                        continue;
                    }
                    protocol::encode(&DeviceMessage::Sample(sample), &mut buf)
                }
                Either::Second(()) => protocol::encode(
                    &DeviceMessage::Hello(Hello {
                        fw_version: FW_VERSION,
                        mount: MOUNT,
                    }),
                    &mut buf,
                ),
            };
            let Ok(n) = n else { continue };
            if write_frame(&mut tx, &buf[..n]).await.is_err() {
                break; // Disconnected: wait for the host again.
            }
        }
    }
}

async fn write_frame(tx: &mut Sender<'static, UsbDriver>, frame: &[u8]) -> Result<(), EndpointError> {
    let max = tx.max_packet_size() as usize;
    for chunk in frame.chunks(max) {
        tx.write_packet(chunk).await?;
    }
    // A packet of exactly max size doesn't end a transfer; follow it with a zero-length one
    // so the host hands the frame over now.
    if frame.len().is_multiple_of(max) {
        tx.write_packet(&[]).await?;
    }
    Ok(())
}

/// Decodes host commands.
#[embassy_executor::task]
async fn usb_reader(mut rx: Receiver<'static, UsbDriver>) -> ! {
    let mut decoder = FrameDecoder::<{ protocol::MAX_ENCODED }>::new();
    let mut buf = [0u8; 64];
    loop {
        rx.wait_connection().await;
        loop {
            let n = match rx.read_packet(&mut buf).await {
                Ok(n) => n,
                Err(_) => break,
            };
            for &b in &buf[..n] {
                if let Some(Ok(frame)) = decoder.push(b) {
                    match frame.decode::<HostMessage>() {
                        Ok(HostMessage::Recalibrate) => RECALIBRATE.signal(()),
                        Ok(HostMessage::GetVersion) => HELLO_REQUESTED.signal(()),
                        Err(_) => {}
                    }
                }
            }
        }
    }
}

/// A tiny fixed-capacity string for the USB serial number.
mod heapless_hex {
    pub struct Hex {
        buf: [u8; 16],
        len: usize,
    }

    impl Hex {
        pub const fn new() -> Self {
            Self { buf: [0; 16], len: 0 }
        }

        pub fn as_str(&self) -> &str {
            // Only ASCII is ever written.
            core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
        }
    }

    impl core::fmt::Write for Hex {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            let end = self.len + s.len();
            if end > self.buf.len() {
                return Err(core::fmt::Error);
            }
            self.buf[self.len..end].copy_from_slice(s.as_bytes());
            self.len = end;
            Ok(())
        }
    }
}
