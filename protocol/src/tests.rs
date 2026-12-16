extern crate std;
use std::{string::String, vec, vec::Vec};

use proptest::prelude::*;

use super::*;

fn frame<T: Serialize>(msg: &T) -> Vec<u8> {
    let mut out = [0u8; MAX_ENCODED];
    let n = encode(msg, &mut out).unwrap();
    out[..n].to_vec()
}

/// Feeds `bytes` and returns every result, with good frames decoded as `DeviceMessage`s
/// that own their data.
fn decode_all(bytes: &[u8]) -> Vec<Result<Owned, FrameError>> {
    let mut dec = FrameDecoder::<MAX_ENCODED>::new();
    let mut out = Vec::new();
    for &b in bytes {
        if let Some(r) = dec.push(b) {
            out.push(r.and_then(|f| f.decode::<DeviceMessage>().map(Owned::from)));
        }
    }
    out
}

#[derive(Debug, Clone, PartialEq)]
enum Owned {
    Sample(Sample),
    Hello(String, Mount),
}

impl From<DeviceMessage<'_>> for Owned {
    fn from(m: DeviceMessage<'_>) -> Self {
        match m {
            DeviceMessage::Sample(s) => Owned::Sample(s),
            DeviceMessage::Hello(h) => Owned::Hello(h.fw_version.into(), h.mount),
        }
    }
}

fn sample() -> impl Strategy<Value = Sample> {
    (any::<u32>(), any::<u64>(), any::<f64>(), any::<f32>(), any::<u8>()).prop_map(
        |(seq, t_us, yaw_deg, rate_dps, flags)| Sample {
            seq,
            t_us,
            yaw_deg,
            rate_dps,
            flags,
        },
    )
}

fn mount() -> impl Strategy<Value = Mount> {
    (prop_oneof![Just(Axis::X), Just(Axis::Y), Just(Axis::Z)], any::<bool>())
        .prop_map(|(axis, inverted)| Mount { axis, inverted })
}

fn owned() -> impl Strategy<Value = Owned> {
    prop_oneof![
        4 => sample().prop_map(Owned::Sample),
        1 => ("\\PC{0,16}", mount()).prop_map(|(v, m)| Owned::Hello(v, m)),
    ]
}

fn frame_owned(m: &Owned) -> Vec<u8> {
    match m {
        Owned::Sample(s) => frame(&DeviceMessage::Sample(*s)),
        Owned::Hello(v, mount) => frame(&DeviceMessage::Hello(Hello {
            fw_version: v,
            mount: *mount,
        })),
    }
}

/// Bitwise equality, so NaN payloads round-trip too.
fn same(a: &Owned, b: &Owned) -> bool {
    match (a, b) {
        (Owned::Sample(x), Owned::Sample(y)) => {
            x.seq == y.seq
                && x.t_us == y.t_us
                && x.yaw_deg.to_bits() == y.yaw_deg.to_bits()
                && x.rate_dps.to_bits() == y.rate_dps.to_bits()
                && x.flags == y.flags
        }
        _ => a == b,
    }
}

proptest! {
    #[test]
    fn cobs_round_trip(data in proptest::collection::vec(any::<u8>(), 0..800)) {
        let mut enc = vec![0u8; cobs::max_encoded_len(data.len())];
        let n = cobs::encode(&data, &mut enc);
        prop_assert!(n <= enc.len());
        prop_assert!(!enc[..n].contains(&0));
        let mut buf = enc[..n].to_vec();
        let m = cobs::decode_in_place(&mut buf).unwrap();
        prop_assert_eq!(&buf[..m], &data[..]);
    }

    #[test]
    fn message_round_trip(msg in owned()) {
        let bytes = frame_owned(&msg);
        prop_assert!(bytes.len() <= MAX_ENCODED);
        prop_assert_eq!(bytes.iter().filter(|&&b| b == 0).count(), 1);
        prop_assert_eq!(*bytes.last().unwrap(), 0);
        let got = decode_all(&bytes);
        prop_assert_eq!(got.len(), 1);
        prop_assert!(same(got[0].as_ref().unwrap(), &msg));
    }

    #[test]
    fn host_message_round_trip(recal in any::<bool>()) {
        let msg = if recal { HostMessage::Recalibrate } else { HostMessage::GetVersion };
        let bytes = frame(&msg);
        let mut dec = FrameDecoder::<MAX_ENCODED>::new();
        let mut got = None;
        for &b in &bytes {
            if let Some(r) = dec.push(b) {
                got = Some(r.unwrap().decode::<HostMessage>().unwrap());
            }
        }
        prop_assert_eq!(got, Some(msg));
    }

    /// Joining mid-stream: whatever came before the first zero is dropped, and everything
    /// after it decodes.
    #[test]
    fn resyncs_after_leading_garbage(
        garbage in proptest::collection::vec(any::<u8>(), 0..300),
        msgs in proptest::collection::vec(owned(), 1..8),
    ) {
        let mut stream = garbage;
        stream.push(0);
        for m in &msgs {
            stream.extend(frame_owned(m));
        }
        let got = decode_all(&stream);
        let tail = &got[got.len() - msgs.len()..];
        for (g, m) in tail.iter().zip(&msgs) {
            prop_assert!(same(g.as_ref().unwrap(), m));
        }
    }

    /// One corrupted byte loses at most the frame it's in and, if it erased a delimiter, the
    /// frame after it. Nothing wrong is ever decoded, and later frames are unaffected.
    #[test]
    fn corruption_is_contained(
        msgs in proptest::collection::vec(owned(), 3..10),
        pick in any::<prop::sample::Index>(),
        xor in 1u8..,
    ) {
        let frames: Vec<Vec<u8>> = msgs.iter().map(frame_owned).collect();
        let mut stream: Vec<u8> = frames.concat();
        // Corrupt anything before the last two frames. Erasing the delimiter of the third
        // from last merges it with the second from last, so only the last must survive.
        let corruptible: usize = frames[..frames.len() - 2].iter().map(Vec::len).sum();
        stream[pick.index(corruptible)] ^= xor;

        let got = decode_all(&stream);
        let ok: Vec<&Owned> = got.iter().filter_map(|r| r.as_ref().ok()).collect();
        prop_assert!(ok.len() + 2 >= msgs.len());
        for g in &ok {
            prop_assert!(msgs.iter().any(|m| same(m, g)), "decoded a message that was never sent: {:?}", g);
        }
        prop_assert!(same(got.last().unwrap().as_ref().unwrap(), msgs.last().unwrap()));
    }
}

#[test]
fn overflow_then_recovers() {
    let msg = Owned::Sample(Sample {
        seq: 7,
        t_us: 1,
        yaw_deg: 90.0,
        rate_dps: 0.5,
        flags: flags::CALIBRATED,
    });
    let mut stream = vec![0x55; MAX_ENCODED * 3];
    stream.push(0);
    stream.extend(frame_owned(&msg));
    let got = decode_all(&stream);
    assert_eq!(got, vec![Err(FrameError::Overflow), Ok(msg)]);
}

#[test]
fn rejects_other_versions_and_bad_crc() {
    let mut out = [0u8; MAX_ENCODED];
    let n = encode(&HostMessage::GetVersion, &mut out).unwrap();
    let mut buf = out[..n - 1].to_vec();
    let m = cobs::decode_in_place(&mut buf).unwrap();
    let mut raw = buf[..m].to_vec();

    // Re-version and re-CRC: must be rejected on version.
    raw[0] = PROTOCOL_VERSION + 1;
    let body = raw.len() - 2;
    let crc = CRC.checksum(&raw[..body]).to_le_bytes();
    raw[body..].copy_from_slice(&crc);
    let mut enc = vec![0u8; cobs::max_encoded_len(raw.len())];
    let k = cobs::encode(&raw, &mut enc);
    assert_eq!(
        check_frame(&mut enc[..k]),
        Err(FrameError::BadVersion(PROTOCOL_VERSION + 1))
    );

    // Flip a payload bit without fixing the CRC.
    raw[0] = PROTOCOL_VERSION;
    raw[1] ^= 1;
    let k = cobs::encode(&raw, &mut enc);
    assert_eq!(check_frame(&mut enc[..k]), Err(FrameError::BadCrc));
}

#[test]
fn largest_hello_fits() {
    let v: String = "v".repeat(MAX_FW_VERSION_LEN);
    let msg = DeviceMessage::Hello(Hello {
        fw_version: &v,
        mount: Mount {
            axis: Axis::Z,
            inverted: false,
        },
    });
    let mut out = [0u8; MAX_ENCODED];
    assert!(encode(&msg, &mut out).is_ok());
}

#[test]
fn sample_is_compact() {
    // 100 Hz over USB full speed is trivial, but keep frames inside one 64-byte packet.
    let s = Sample {
        seq: u32::MAX,
        t_us: u64::MAX,
        yaw_deg: 1.0,
        rate_dps: 1.0,
        flags: 0xFF,
    };
    assert!(frame(&DeviceMessage::Sample(s)).len() <= 64);
}
