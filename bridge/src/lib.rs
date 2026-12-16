//! Bridge between the TemuCore gyro (USB serial) and the robot program (NetworkTables 4).
//!
//! Two loops run forever and reconnect on their own: [`serial`] reads frames from the
//! device and updates a shared [`GyroState`]; [`nt4`] publishes every change to the robot
//! program's NetworkTables server.

use std::{path::PathBuf, sync::Arc, time::Duration};

use tokio::sync::{Notify, watch};

pub mod nt4;
pub mod serial;
mod tracker;

pub use tracker::Tracker;

/// Bridge settings. The defaults are what the systemd unit uses.
#[derive(Debug, Clone)]
pub struct Config {
    /// The device's serial port. The udev rule makes this symlink.
    pub device: PathBuf,
    /// NT4 WebSocket URL. The last path segment is the client name.
    pub nt_url: String,
    /// Longest wait between attempts to open the serial port. Kept short so that a replugged
    /// gyro is picked up quickly.
    pub serial_retry_max: Duration,
    /// Longest wait between attempts to connect to NetworkTables.
    pub nt_retry_max: Duration,
    /// Reopen the serial port if it's silent this long (the device sends at 100 Hz).
    pub serial_idle_timeout: Duration,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            device: PathBuf::from("/dev/temucore-gyro"),
            nt_url: "ws://127.0.0.1:5810/nt/temucore-gyro".into(),
            serial_retry_max: Duration::from_millis(500),
            nt_retry_max: Duration::from_secs(2),
            serial_idle_timeout: Duration::from_secs(1),
        }
    }
}

/// What the serial side knows, for the NetworkTables side to publish.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct GyroState {
    /// Yaw to publish, degrees, CCW-positive, continuous across device restarts. `None`
    /// until the device has calibrated.
    pub yaw_deg: Option<f64>,
    pub rate_dps: f64,
    pub calibrated: bool,
    pub fw_version: Option<String>,
    /// Samples lost between device and bridge (sequence number jumps).
    pub sequence_gaps: u64,
    /// Frames dropped for bad framing, CRC, version or contents.
    pub bad_frames: u64,
    /// Counts samples, so each one is a change even if its values repeat.
    pub samples: u64,
}

/// Runs the bridge until the process is stopped.
pub async fn run(config: Config) {
    let (state_tx, state_rx) = watch::channel(GyroState::default());
    let recalibrate = Arc::new(Notify::new());
    tokio::join!(
        serial::run(&config, state_tx, recalibrate.clone()),
        nt4::run(&config, state_rx),
        forward_sigusr1(recalibrate),
    );
}

/// SIGUSR1 asks the device to recalibrate: `systemctl kill -s USR1 temucore-gyro`.
async fn forward_sigusr1(recalibrate: Arc<Notify>) {
    use tokio::signal::unix::{SignalKind, signal};
    let Ok(mut usr1) = signal(SignalKind::user_defined1()) else {
        tracing::warn!("can't listen for SIGUSR1; recalibration requests are disabled");
        return;
    };
    while usr1.recv().await.is_some() {
        tracing::info!("SIGUSR1: asking the gyro to recalibrate; keep it still for 3 s");
        recalibrate.notify_one();
    }
}

/// Exponential backoff between reconnect attempts.
#[derive(Debug)]
pub(crate) struct Backoff {
    min: Duration,
    max: Duration,
    next: Duration,
    /// Consecutive failures, so only the first of a run is logged loudly.
    pub(crate) failures: u32,
}

impl Backoff {
    pub(crate) fn new(min: Duration, max: Duration) -> Self {
        Self {
            min,
            max: max.max(min),
            next: min,
            failures: 0,
        }
    }

    pub(crate) fn reset(&mut self) {
        self.next = self.min;
        self.failures = 0;
    }

    pub(crate) fn next_delay(&mut self) -> Duration {
        let d = self.next;
        self.next = (self.next * 2).min(self.max);
        self.failures = self.failures.saturating_add(1);
        d
    }
}
