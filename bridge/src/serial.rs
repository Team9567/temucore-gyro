//! The device side: open the port, decode frames, keep [`GyroState`] up to date.

use std::{sync::Arc, time::Duration};

use anyhow::{Context, bail};
use protocol::{DeviceMessage, FrameDecoder, FrameError, HostMessage, MAX_ENCODED};
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    sync::{Notify, watch},
    time::{MissedTickBehavior, interval, sleep, timeout},
};
use tokio_serial::{ClearBuffer, SerialPort, SerialPortBuilderExt, SerialStream};
use tracing::{debug, info, warn};

use crate::{Backoff, Config, GyroState, Tracker};

/// Opens the device and reads it, forever.
pub async fn run(config: &Config, state: watch::Sender<GyroState>, recalibrate: Arc<Notify>) {
    let mut backoff = Backoff::new(Duration::from_millis(100), config.serial_retry_max);
    let mut tracker = Tracker::default();
    loop {
        match open(config) {
            Ok(port) => {
                info!(device = %config.device.display(), "serial port open");
                backoff.reset();
                tracker.start_session();
                let err = session(config, port, &state, &mut tracker, &recalibrate).await;
                warn!("serial connection lost: {err:#}");
            }
            Err(e) if backoff.failures == 0 => {
                warn!(device = %config.device.display(), "can't open the gyro, will keep trying: {e:#}")
            }
            Err(e) => debug!("can't open the gyro: {e:#}"),
        }
        sleep(backoff.next_delay()).await;
    }
}

fn open(config: &Config) -> anyhow::Result<SerialStream> {
    // CDC-ACM ignores the baud rate; the port is put in raw mode.
    let path = config.device.to_str().context("device path isn't UTF-8")?;
    let port = tokio_serial::new(path, 115_200).open_native_async()?;
    // Linux keeps what the device sent since the port was last closed; it's stale.
    port.clear(ClearBuffer::Input)?;
    Ok(port)
}

/// Reads one connection until it fails. Returns why it ended.
async fn session(
    config: &Config,
    mut port: SerialStream,
    state: &watch::Sender<GyroState>,
    tracker: &mut Tracker,
    recalibrate: &Notify,
) -> anyhow::Error {
    let result: anyhow::Result<()> = async {
        let mut decoder = FrameDecoder::<MAX_ENCODED>::new();
        let mut buf = [0u8; 512];
        let mut have_hello = false;
        // The first frame of a session usually starts mid-frame; don't count it as bad.
        let mut first_frame = true;
        // Ask for the firmware version until it answers; it may not be listening yet.
        let mut hello_retry = interval(Duration::from_secs(1));
        hello_retry.set_missed_tick_behavior(MissedTickBehavior::Delay);

        loop {
            tokio::select! {
                read = timeout(config.serial_idle_timeout, port.read(&mut buf)) => {
                    let n = match read {
                        Err(_) => bail!("no data for {:?}", config.serial_idle_timeout),
                        Ok(Err(e)) => return Err(e).context("read failed"),
                        Ok(Ok(0)) => bail!("end of file"),
                        Ok(Ok(n)) => n,
                    };
                    for &b in &buf[..n] {
                        if let Some(frame) = decoder.push(b) {
                            if std::mem::take(&mut first_frame) && frame.is_err() {
                                continue;
                            }
                            handle_frame(frame, state, tracker, &mut have_hello);
                        }
                    }
                }
                _ = hello_retry.tick(), if !have_hello => {
                    send(&mut port, &HostMessage::GetVersion).await?;
                }
                () = recalibrate.notified() => {
                    send(&mut port, &HostMessage::Recalibrate).await?;
                }
            }
        }
    }
    .await;
    match result {
        Ok(()) => anyhow::anyhow!("session ended"),
        Err(e) => e,
    }
}

async fn send(port: &mut SerialStream, msg: &HostMessage) -> anyhow::Result<()> {
    let mut buf = [0u8; MAX_ENCODED];
    let n = protocol::encode(msg, &mut buf).map_err(|e| anyhow::anyhow!("encode: {e:?}"))?;
    port.write_all(&buf[..n]).await.context("write failed")
}

fn handle_frame(
    frame: Result<protocol::Frame<'_>, FrameError>,
    state: &watch::Sender<GyroState>,
    tracker: &mut Tracker,
    have_hello: &mut bool,
) {
    let msg = frame.and_then(|f| f.decode::<DeviceMessage>());
    match msg {
        Ok(DeviceMessage::Sample(s)) => {
            let gaps_before = tracker.gaps;
            let restarts_before = tracker.restarts;
            let yaw = tracker.on_sample(&s);
            if tracker.restarts != restarts_before {
                info!("gyro restarted; holding heading and continuing from it");
                *have_hello = false;
            }
            if tracker.gaps != gaps_before {
                debug!(lost = tracker.gaps - gaps_before, "sequence gap");
            }
            state.send_modify(|st| {
                if !st.calibrated && s.calibrated() {
                    info!("gyro calibrated");
                }
                st.yaw_deg = yaw.or(st.yaw_deg);
                st.rate_dps = f64::from(s.rate_dps);
                st.calibrated = s.calibrated();
                st.sequence_gaps = tracker.gaps;
                st.samples += 1;
            });
        }
        Ok(DeviceMessage::Hello(h)) => {
            *have_hello = true;
            info!(firmware = h.fw_version, mount = ?h.mount, "gyro identified");
            let version = h.fw_version.to_owned();
            state.send_if_modified(|st| {
                let changed = st.fw_version.as_deref() != Some(&version);
                st.fw_version = Some(version);
                changed
            });
        }
        Err(e) => {
            match e {
                FrameError::BadVersion(v) => warn!(
                    device = v,
                    bridge = protocol::PROTOCOL_VERSION,
                    "gyro speaks another protocol version; update the firmware or the bridge"
                ),
                e => debug!("dropped frame: {e:?}"),
            }
            state.send_modify(|st| st.bad_frames += 1);
        }
    }
}
