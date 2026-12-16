//! Drives the whole bridge: a pseudo-terminal stands in for the gyro, and a fake NT4 server
//! records what gets published.

use std::{
    collections::HashMap,
    fs::File,
    io::{Read, Write},
    os::fd::OwnedFd,
    path::PathBuf,
    time::Duration,
};

use futures_util::{SinkExt, StreamExt};
use nix::{
    pty::openpty,
    sys::termios::{self, SetArg},
    unistd::ttyname,
};
use protocol::{Axis, DeviceMessage, FrameDecoder, Hello, HostMessage, MAX_ENCODED, Mount, Sample, flags};
use rmpv::Value;
use temucore_gyro_bridge::{Config, nt4};
use tokio::{net::TcpListener, sync::mpsc, time::timeout};
use tokio_tungstenite::tungstenite::{
    Message,
    handshake::server::{Request, Response},
    http::HeaderValue,
};

/// What the fake server saw.
#[derive(Debug, Clone, PartialEq)]
enum Seen {
    Connected(u32),
    Value(String, Value),
}

/// Accepts NT4 clients one at a time. Answers time sync and reports published values.
/// Drops a connection when told to via `kick`.
async fn fake_nt_server(
    listener: TcpListener,
    seen: mpsc::UnboundedSender<Seen>,
    mut kick: mpsc::UnboundedReceiver<()>,
) {
    let mut conn = 0;
    loop {
        let (tcp, _) = listener.accept().await.unwrap();
        let mut path = String::new();
        let ws = tokio_tungstenite::accept_hdr_async(tcp, |req: &Request, mut resp: Response| {
            path = req.uri().path().to_owned();
            let offered = req.headers().get("Sec-WebSocket-Protocol").unwrap().to_str().unwrap();
            assert!(offered.contains("v4.1.networktables.first.wpi.edu"), "{offered}");
            resp.headers_mut().insert(
                "Sec-WebSocket-Protocol",
                HeaderValue::from_static("v4.1.networktables.first.wpi.edu"),
            );
            Ok(resp)
        })
        .await
        .unwrap();
        assert!(path.starts_with("/nt/"), "{path}");
        conn += 1;
        seen.send(Seen::Connected(conn)).unwrap();

        let (mut tx, mut rx) = ws.split();
        let mut topics: HashMap<i64, String> = HashMap::new();
        loop {
            let msg = tokio::select! {
                m = rx.next() => m,
                _ = kick.recv() => break,
            };
            let Some(Ok(msg)) = msg else { break };
            match msg {
                Message::Text(t) => {
                    let msgs: serde_json::Value = serde_json::from_str(&t).unwrap();
                    for m in msgs.as_array().unwrap() {
                        assert_eq!(m["method"], "publish");
                        topics.insert(
                            m["params"]["pubuid"].as_i64().unwrap(),
                            m["params"]["name"].as_str().unwrap().into(),
                        );
                    }
                }
                Message::Binary(b) => {
                    let mut data = &b[..];
                    while !data.is_empty() {
                        let Value::Array(a) = rmpv::decode::read_value(&mut data).unwrap() else {
                            panic!()
                        };
                        let id = a[0].as_i64().unwrap();
                        if id == -1 {
                            let mut reply = Vec::new();
                            rmpv::encode::write_value(
                                &mut reply,
                                &Value::Array(vec![(-1).into(), 1_000_000_000i64.into(), 2.into(), a[3].clone()]),
                            )
                            .unwrap();
                            tx.send(Message::binary(reply)).await.unwrap();
                        } else {
                            assert!(
                                a[1].as_i64().unwrap() >= 1_000_000_000,
                                "timestamp in server time: {a:?}"
                            );
                            let name = topics.get(&id).expect("value for an unpublished id").clone();
                            seen.send(Seen::Value(name, a[3].clone())).unwrap();
                        }
                    }
                }
                _ => {}
            }
        }
    }
}

struct FakeGyro {
    master: File,
    /// Keeps the pty alive while the bridge reopens it.
    _slave: OwnedFd,
    path: PathBuf,
}

impl FakeGyro {
    fn new() -> Self {
        let pty = openpty(None, None).unwrap();
        let mut t = termios::tcgetattr(&pty.slave).unwrap();
        termios::cfmakeraw(&mut t);
        termios::tcsetattr(&pty.slave, SetArg::TCSANOW, &t).unwrap();
        let path = ttyname(&pty.slave).unwrap();
        Self {
            master: File::from(pty.master),
            _slave: pty.slave,
            path,
        }
    }

    fn send(&mut self, msg: &DeviceMessage) {
        let mut buf = [0u8; MAX_ENCODED];
        let n = protocol::encode(msg, &mut buf).unwrap();
        self.master.write_all(&buf[..n]).unwrap();
    }

    fn sample(&mut self, seq: u32, t_us: u64, yaw: f64, calibrated: bool) {
        let flags = if calibrated { flags::CALIBRATED } else { 0 };
        self.send(&DeviceMessage::Sample(Sample {
            seq,
            t_us,
            yaw_deg: yaw,
            rate_dps: 1.5,
            flags,
        }));
    }

    /// Reads host commands on a thread.
    fn commands(&self) -> mpsc::UnboundedReceiver<HostMessage> {
        let (tx, rx) = mpsc::unbounded_channel();
        let mut master = self.master.try_clone().unwrap();
        std::thread::spawn(move || {
            let mut dec = FrameDecoder::<MAX_ENCODED>::new();
            let mut buf = [0u8; 64];
            while let Ok(n) = master.read(&mut buf) {
                if n == 0 {
                    break;
                }
                for &b in &buf[..n] {
                    if let Some(Ok(f)) = dec.push(b) {
                        let _ = tx.send(f.decode::<HostMessage>().unwrap());
                    }
                }
            }
        });
        rx
    }
}

/// Waits for the next value on `topic`, skipping everything else.
async fn next_value(seen: &mut mpsc::UnboundedReceiver<Seen>, topic: &str) -> Value {
    timeout(Duration::from_secs(5), async {
        loop {
            if let Seen::Value(name, v) = seen.recv().await.unwrap()
                && name == topic
            {
                return v;
            }
        }
    })
    .await
    .unwrap_or_else(|_| panic!("no value for {topic}"))
}

async fn next_connection(seen: &mut mpsc::UnboundedReceiver<Seen>) -> u32 {
    timeout(Duration::from_secs(5), async {
        loop {
            if let Seen::Connected(n) = seen.recv().await.unwrap() {
                return n;
            }
        }
    })
    .await
    .expect("bridge didn't connect")
}

#[tokio::test(flavor = "multi_thread")]
async fn publishes_samples_and_survives_faults() {
    let _ = tracing_subscriber::fmt().with_test_writer().try_init();
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let (seen_tx, mut seen) = mpsc::unbounded_channel();
    let (kick_tx, kick_rx) = mpsc::unbounded_channel();
    tokio::spawn(fake_nt_server(listener, seen_tx, kick_rx));

    let mut gyro = FakeGyro::new();
    let mut commands = gyro.commands();

    let config = Config {
        device: gyro.path.clone(),
        nt_url: format!("ws://127.0.0.1:{port}/nt/temucore-gyro-test"),
        serial_idle_timeout: Duration::from_secs(5),
        ..Config::default()
    };
    let bridge = tokio::spawn(temucore_gyro_bridge::run(config));

    // The bridge asks for the firmware version as soon as it opens the port.
    let cmd = timeout(Duration::from_secs(5), commands.recv()).await.unwrap().unwrap();
    assert_eq!(cmd, HostMessage::GetVersion);
    assert_eq!(next_connection(&mut seen).await, 1);
    // Once its clock is synced, the bridge publishes the initial state.
    assert_eq!(
        next_value(&mut seen, nt4::TOPIC_CALIBRATED).await.as_bool(),
        Some(false)
    );

    gyro.send(&DeviceMessage::Hello(Hello {
        fw_version: "9.9.9-test",
        mount: Mount {
            axis: Axis::Z,
            inverted: false,
        },
    }));
    assert_eq!(
        next_value(&mut seen, nt4::TOPIC_FW_VERSION).await.as_str(),
        Some("9.9.9-test")
    );

    // Uncalibrated samples: yaw is withheld (the first yaw seen below is 10).
    gyro.sample(0, 10_000, 0.0, false);

    // Calibrated: every sample is published.
    gyro.sample(1, 2_990_000, 10.0, true);
    // Both go out in one frame, yaw first.
    assert_eq!(next_value(&mut seen, nt4::TOPIC_YAW).await.as_f64(), Some(10.0));
    assert_eq!(next_value(&mut seen, nt4::TOPIC_CALIBRATED).await.as_bool(), Some(true));
    for (i, yaw) in [20.0, 30.0].into_iter().enumerate() {
        gyro.sample(2 + i as u32, 3_010_000 + i as u64 * 10_000, yaw, true);
        assert_eq!(next_value(&mut seen, nt4::TOPIC_YAW).await.as_f64(), Some(yaw));
    }

    // Line noise and a corrupted frame are dropped and counted; the stream carries on.
    gyro.master
        .write_all(&[0x13, 0x37, 0xff, 0x00, 0x05, 0x01, 0x02, 0x00])
        .unwrap();
    gyro.sample(4, 3_040_000, 40.0, true);
    assert_eq!(next_value(&mut seen, nt4::TOPIC_YAW).await.as_f64(), Some(40.0));

    // Three samples lost between device and bridge.
    gyro.sample(8, 3_080_000, 80.0, true);
    assert_eq!(next_value(&mut seen, nt4::TOPIC_SEQUENCE_GAPS).await.as_i64(), Some(3));

    // NetworkTables drops us: the bridge reconnects, republishes and keeps streaming.
    kick_tx.send(()).unwrap();
    assert_eq!(next_connection(&mut seen).await, 2);
    // The current state is republished on the new connection.
    assert_eq!(next_value(&mut seen, nt4::TOPIC_YAW).await.as_f64(), Some(80.0));
    gyro.sample(9, 3_090_000, 90.0, true);
    assert_eq!(next_value(&mut seen, nt4::TOPIC_YAW).await.as_f64(), Some(90.0));

    // The gyro restarts (its clock goes backwards) and comes back at yaw 0 after calibrating.
    // The published heading carries on from 90° instead of jumping to 0.
    gyro.sample(0, 5_000, 0.0, false);
    gyro.sample(300, 3_005_000, 0.0, true);
    assert_eq!(next_value(&mut seen, nt4::TOPIC_YAW).await.as_f64(), Some(90.0));
    gyro.sample(301, 3_015_000, -15.0, true);
    assert_eq!(next_value(&mut seen, nt4::TOPIC_YAW).await.as_f64(), Some(75.0));

    bridge.abort();
}

#[tokio::test(flavor = "multi_thread")]
async fn waits_for_missing_device_and_server() {
    // Neither the device nor the server exists yet. The bridge must keep retrying, not exit.
    let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let port = listener.local_addr().unwrap().port();
    drop(listener);
    let config = Config {
        device: PathBuf::from("/nonexistent/temucore-gyro"),
        nt_url: format!("ws://127.0.0.1:{port}/nt/x"),
        ..Config::default()
    };
    let bridge = tokio::spawn(temucore_gyro_bridge::run(config));
    tokio::time::sleep(Duration::from_millis(1500)).await;
    assert!(!bridge.is_finished());

    // The server appears: the bridge connects within its 2 s backoff cap.
    let listener = TcpListener::bind(("127.0.0.1", port)).await.unwrap();
    let (seen_tx, mut seen) = mpsc::unbounded_channel();
    let (_kick_tx, kick_rx) = mpsc::unbounded_channel();
    tokio::spawn(fake_nt_server(listener, seen_tx, kick_rx));
    assert_eq!(next_connection(&mut seen).await, 1);
    bridge.abort();
}
