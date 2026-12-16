//! A minimal NetworkTables 4 publisher: just enough of the protocol to publish a few topics.
//!
//! Protocol reference: WPILib `ntcore/doc/networktables4.adoc`.
//! - WebSocket to `/nt/<client name>`, subprotocol `v4.1.networktables.first.wpi.edu`
//!   (or `networktables.first.wpi.edu` for 4.0).
//! - Text frames carry JSON arrays of control messages; we only send `publish`.
//! - Binary frames carry MessagePack `[id, timestamp_us, type, value]` arrays. Values a client
//!   publishes are stamped in the server's clock, so the client first syncs its clock: it
//!   sends `[-1, 0, int, local_time]` and the server answers `[-1, server_time, int, local_time]`.
//!
//! Everything the server sends besides time sync (announcements, properties) is ignored.

use std::{
    sync::OnceLock,
    time::{Duration, Instant},
};

use anyhow::{Context, bail};
use futures_util::{SinkExt, StreamExt};
use rmpv::Value;
use serde_json::json;
use tokio::{
    net::TcpStream,
    sync::watch,
    time::{MissedTickBehavior, interval_at, sleep},
};
use tokio_tungstenite::{
    MaybeTlsStream, WebSocketStream,
    tungstenite::{Message, client::IntoClientRequest, http::HeaderValue},
};
use tracing::{debug, info, warn};

use crate::{Backoff, Config, GyroState};

pub const SUBPROTOCOLS: &str = "v4.1.networktables.first.wpi.edu, networktables.first.wpi.edu";

pub const TOPIC_YAW: &str = "/TemuCoreGyro/yawDegrees";
pub const TOPIC_RATE: &str = "/TemuCoreGyro/rateDegreesPerSecond";
pub const TOPIC_CALIBRATED: &str = "/TemuCoreGyro/calibrated";
pub const TOPIC_FW_VERSION: &str = "/TemuCoreGyro/firmwareVersion";
pub const TOPIC_SEQUENCE_GAPS: &str = "/TemuCoreGyro/sequenceGaps";
pub const TOPIC_BAD_FRAMES: &str = "/TemuCoreGyro/badFrames";

/// NT4 data type ids for binary value messages.
mod type_id {
    pub const BOOLEAN: u8 = 0;
    pub const DOUBLE: u8 = 1;
    pub const INT: u8 = 2;
    pub const STRING: u8 = 4;
}

/// Our publisher ids, one per topic.
#[derive(Debug, Clone, Copy)]
#[repr(i64)]
enum Pub {
    Yaw = 1,
    Rate,
    Calibrated,
    FwVersion,
    SequenceGaps,
    BadFrames,
}

const TOPICS: [(Pub, &str, &str); 6] = [
    (Pub::Yaw, TOPIC_YAW, "double"),
    (Pub::Rate, TOPIC_RATE, "double"),
    (Pub::Calibrated, TOPIC_CALIBRATED, "boolean"),
    (Pub::FwVersion, TOPIC_FW_VERSION, "string"),
    (Pub::SequenceGaps, TOPIC_SEQUENCE_GAPS, "int"),
    (Pub::BadFrames, TOPIC_BAD_FRAMES, "int"),
];

/// How often to re-sync the clock. Also serves as a keepalive.
const TIME_SYNC_PERIOD: Duration = Duration::from_secs(2);
/// Reconnect if the server hasn't answered a time sync for this long.
const SERVER_SILENT_LIMIT: Duration = Duration::from_secs(7);

type Ws = WebSocketStream<MaybeTlsStream<TcpStream>>;

/// Connects and publishes, forever.
pub async fn run(config: &Config, mut state: watch::Receiver<GyroState>) {
    let mut backoff = Backoff::new(Duration::from_millis(100), config.nt_retry_max);
    loop {
        match connect(&config.nt_url).await {
            Ok(ws) => {
                info!(url = %config.nt_url, "connected to NetworkTables");
                backoff.reset();
                let err = session(ws, &mut state).await;
                warn!("NetworkTables connection lost: {err:#}");
            }
            Err(e) if backoff.failures == 0 => {
                warn!(url = %config.nt_url, "can't reach NetworkTables (is the robot program running?), will keep trying: {e}")
            }
            Err(e) => debug!("can't reach NetworkTables: {e}"),
        }
        sleep(backoff.next_delay()).await;
    }
}

async fn connect(url: &str) -> anyhow::Result<Ws> {
    let mut request = url.into_client_request()?;
    request
        .headers_mut()
        .insert("Sec-WebSocket-Protocol", HeaderValue::from_static(SUBPROTOCOLS));
    let (ws, _response) = tokio::time::timeout(Duration::from_secs(2), tokio_tungstenite::connect_async(request))
        .await
        .context("connect timed out")??;
    Ok(ws)
}

/// Microseconds on a local monotonic clock.
fn local_us() -> i64 {
    static EPOCH: OnceLock<Instant> = OnceLock::new();
    EPOCH.get_or_init(Instant::now).elapsed().as_micros() as i64
}

/// The last values sent on this connection, so unchanged ones aren't repeated.
#[derive(Debug, Default)]
struct Sent {
    samples: Option<u64>,
    calibrated: Option<bool>,
    fw_version: Option<String>,
    sequence_gaps: Option<u64>,
    bad_frames: Option<u64>,
}

async fn session(ws: Ws, state: &mut watch::Receiver<GyroState>) -> anyhow::Error {
    let result: anyhow::Result<()> = async {
        let (mut sink, mut stream) = ws.split();

        let publish: Vec<_> = TOPICS
            .iter()
            .map(|&(id, name, ty)| {
                json!({"method": "publish", "params": {"name": name, "pubuid": id as i64, "type": ty, "properties": {}}})
            })
            .collect();
        sink.send(Message::text(serde_json::Value::Array(publish).to_string())).await?;
        sink.send(Message::binary(time_sync_request())).await?;

        // Server time minus local time, once known.
        let mut offset_us: Option<i64> = None;
        let mut last_heard = Instant::now();
        let mut sent = Sent::default();
        let mut resync = interval_at(tokio::time::Instant::now() + TIME_SYNC_PERIOD, TIME_SYNC_PERIOD);
        resync.set_missed_tick_behavior(MissedTickBehavior::Delay);
        // Publish the current state as soon as the clock is synced.
        state.mark_changed();

        loop {
            tokio::select! {
                msg = stream.next() => {
                    match msg.context("server closed the connection")?? {
                        Message::Binary(data) => {
                            if let Some(offset) = parse_time_sync(&data) {
                                if offset_us.is_none() {
                                    debug!(offset, "clock synced");
                                }
                                offset_us = Some(offset);
                                last_heard = Instant::now();
                            }
                        }
                        // The pong is queued; flush so it goes out now.
                        Message::Ping(_) => sink.flush().await?,
                        Message::Close(frame) => bail!("server closed the connection: {frame:?}"),
                        _ => {}
                    }
                }
                changed = state.changed(), if offset_us.is_some() => {
                    changed.context("serial side stopped")?;
                    let st = state.borrow_and_update().clone();
                    let now = local_us() + offset_us.unwrap_or(0);
                    let frame = encode_changes(&st, &mut sent, now.max(1) as u64);
                    if !frame.is_empty() {
                        sink.send(Message::binary(frame)).await?;
                    }
                }
                _ = resync.tick() => {
                    if last_heard.elapsed() > SERVER_SILENT_LIMIT {
                        bail!("server stopped answering time sync");
                    }
                    sink.send(Message::binary(time_sync_request())).await?;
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

fn time_sync_request() -> Vec<u8> {
    let mut buf = Vec::with_capacity(16);
    write_header(&mut buf, -1, 0, type_id::INT);
    rmp::encode::write_sint(&mut buf, local_us()).expect("Vec write");
    buf
}

/// Finds a time sync reply among the binary messages and returns the server-minus-local
/// clock offset. Malformed input is ignored.
fn parse_time_sync(mut data: &[u8]) -> Option<i64> {
    let now = local_us();
    let mut result = None;
    while !data.is_empty() {
        let Ok(value) = rmpv::decode::read_value(&mut data) else {
            break;
        };
        let Value::Array(fields) = value else { continue };
        let [id, server_time, _ty, sent] = fields.as_slice() else {
            continue;
        };
        if id.as_i64() != Some(-1) {
            continue;
        }
        let (Some(server_time), Some(sent)) = (server_time.as_i64(), sent.as_i64()) else {
            continue;
        };
        let rtt = (now - sent).max(0);
        result = Some(server_time + rtt / 2 - now);
    }
    result
}

fn write_header(buf: &mut Vec<u8>, id: i64, timestamp: i64, ty: u8) {
    rmp::encode::write_array_len(buf, 4).expect("Vec write");
    rmp::encode::write_sint(buf, id).expect("Vec write");
    rmp::encode::write_sint(buf, timestamp).expect("Vec write");
    rmp::encode::write_uint(buf, u64::from(ty)).expect("Vec write");
}

/// Encodes every value in `st` that differs from what was last sent.
fn encode_changes(st: &GyroState, sent: &mut Sent, now_us: u64) -> Vec<u8> {
    let mut buf = Vec::with_capacity(64);
    let ts = now_us as i64;

    if sent.samples != Some(st.samples) {
        sent.samples = Some(st.samples);
        if let (true, Some(yaw)) = (st.calibrated, st.yaw_deg) {
            write_header(&mut buf, Pub::Yaw as i64, ts, type_id::DOUBLE);
            rmp::encode::write_f64(&mut buf, yaw).expect("Vec write");
            write_header(&mut buf, Pub::Rate as i64, ts, type_id::DOUBLE);
            rmp::encode::write_f64(&mut buf, st.rate_dps).expect("Vec write");
        }
    }
    if sent.calibrated != Some(st.calibrated) {
        sent.calibrated = Some(st.calibrated);
        write_header(&mut buf, Pub::Calibrated as i64, ts, type_id::BOOLEAN);
        rmp::encode::write_bool(&mut buf, st.calibrated).expect("Vec write");
    }
    if let Some(v) = &st.fw_version
        && sent.fw_version.as_ref() != Some(v)
    {
        sent.fw_version = Some(v.clone());
        write_header(&mut buf, Pub::FwVersion as i64, ts, type_id::STRING);
        rmp::encode::write_str(&mut buf, v).expect("Vec write");
    }
    if sent.sequence_gaps != Some(st.sequence_gaps) {
        sent.sequence_gaps = Some(st.sequence_gaps);
        write_header(&mut buf, Pub::SequenceGaps as i64, ts, type_id::INT);
        rmp::encode::write_sint(&mut buf, st.sequence_gaps as i64).expect("Vec write");
    }
    if sent.bad_frames != Some(st.bad_frames) {
        sent.bad_frames = Some(st.bad_frames);
        write_header(&mut buf, Pub::BadFrames as i64, ts, type_id::INT);
        rmp::encode::write_sint(&mut buf, st.bad_frames as i64).expect("Vec write");
    }
    buf
}

#[cfg(test)]
mod tests {
    use super::*;

    fn decode(mut data: &[u8]) -> Vec<Vec<Value>> {
        let mut out = Vec::new();
        while !data.is_empty() {
            match rmpv::decode::read_value(&mut data).unwrap() {
                Value::Array(a) => out.push(a),
                v => panic!("not an array: {v:?}"),
            }
        }
        out
    }

    #[test]
    fn only_changes_are_sent() {
        let mut sent = Sent::default();
        let mut st = GyroState {
            calibrated: true,
            yaw_deg: Some(12.5),
            rate_dps: 1.0,
            samples: 1,
            ..Default::default()
        };
        let first = decode(&encode_changes(&st, &mut sent, 1000));
        let ids: Vec<i64> = first.iter().map(|m| m[0].as_i64().unwrap()).collect();
        assert_eq!(ids, [1, 2, 3, 5, 6]); // no firmware version yet
        assert_eq!(first[0][1].as_i64(), Some(1000));
        assert_eq!(first[0][2].as_u64(), Some(u64::from(type_id::DOUBLE)));
        assert_eq!(first[0][3].as_f64(), Some(12.5));

        st.samples = 2;
        st.yaw_deg = Some(13.0);
        let second = decode(&encode_changes(&st, &mut sent, 2000));
        let ids: Vec<i64> = second.iter().map(|m| m[0].as_i64().unwrap()).collect();
        assert_eq!(ids, [1, 2]);
        assert!(encode_changes(&st, &mut sent, 3000).is_empty());
    }

    #[test]
    fn yaw_withheld_until_calibrated() {
        let mut sent = Sent::default();
        let st = GyroState {
            calibrated: false,
            yaw_deg: Some(0.0),
            samples: 1,
            ..Default::default()
        };
        let msgs = decode(&encode_changes(&st, &mut sent, 1));
        assert!(msgs.iter().all(|m| m[0].as_i64() != Some(Pub::Yaw as i64)));
        let cal = msgs
            .iter()
            .find(|m| m[0].as_i64() == Some(Pub::Calibrated as i64))
            .unwrap();
        assert_eq!(cal[3].as_bool(), Some(false));
    }

    #[test]
    fn time_sync_offset() {
        let now = local_us();
        let mut reply = Vec::new();
        write_header(&mut reply, -1, 5_000_000_000, type_id::INT);
        rmp::encode::write_sint(&mut reply, now).unwrap();
        let offset = parse_time_sync(&reply).unwrap();
        let expected = 5_000_000_000 - now;
        assert!((offset - expected).abs() < 10_000, "{offset} vs {expected}");
    }

    #[test]
    fn garbage_is_not_time_sync() {
        assert_eq!(parse_time_sync(&[]), None);
        assert_eq!(parse_time_sync(&[0xc1, 0xff, 0x00]), None);
        let mut other = Vec::new();
        write_header(&mut other, 7, 1, type_id::DOUBLE);
        rmp::encode::write_f64(&mut other, 1.0).unwrap();
        assert_eq!(parse_time_sync(&other), None);
    }
}
