//! Wire protocol shared by the TemuCore gyro firmware and the bridge service.
//!
//! # Framing
//!
//! Each message is sent as one frame:
//!
//! ```text
//! COBS( version:u8 ‖ postcard(message) ‖ crc16:u16 little-endian ) ‖ 0x00
//! ```
//!
//! * `version` is [`PROTOCOL_VERSION`]. A receiver rejects frames from another version.
//! * `crc16` is CRC-16/IBM-3740 (a.k.a. CCITT-FALSE) over `version ‖ postcard(message)`.
//! * COBS removes every zero byte from the frame body, so `0x00` only ever marks the end
//!   of a frame. A receiver that joins mid-stream, or sees corrupted bytes, resynchronises
//!   at the next zero.
//!
//! The device sends [`DeviceMessage`]s; the host sends [`HostMessage`]s.
#![no_std]

use serde::{Deserialize, Serialize};

mod cobs;

/// Bumped on any incompatible change to the messages or framing.
pub const PROTOCOL_VERSION: u8 = 1;

/// Largest postcard payload either side will produce or accept.
pub const MAX_PAYLOAD: usize = 96;
/// Largest frame body before COBS: version + payload + CRC.
pub const MAX_RAW: usize = 1 + MAX_PAYLOAD + 2;
/// Largest encoded frame on the wire, including the trailing zero.
pub const MAX_ENCODED: usize = cobs::max_encoded_len(MAX_RAW) + 1;

/// Longest firmware version string carried in [`Hello`].
pub const MAX_FW_VERSION_LEN: usize = 48;

const CRC: crc::Crc<u16> = crc::Crc::<u16>::new(&crc::CRC_16_IBM_3740);

/// Bits of [`Sample::flags`].
pub mod flags {
    /// Boot bias calibration has finished; `yaw_deg` is meaningful.
    pub const CALIBRATED: u8 = 1 << 0;
    /// The sensor has been at rest long enough that the bias estimate is being refined.
    pub const STATIONARY: u8 = 1 << 1;
}

/// One integrated gyro reading, sent at 100 Hz.
#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq)]
pub struct Sample {
    /// Increments by one per sample; a jump means samples were lost.
    pub seq: u32,
    /// Device time of the newest IMU reading that went into this sample, in microseconds since boot.
    pub t_us: u64,
    /// Integrated yaw, degrees, counterclockwise-positive, unwrapped.
    pub yaw_deg: f64,
    /// Bias-corrected yaw rate, degrees per second, counterclockwise-positive.
    pub rate_dps: f32,
    /// See [`flags`].
    pub flags: u8,
}

impl Sample {
    pub fn calibrated(&self) -> bool {
        self.flags & flags::CALIBRATED != 0
    }
}

/// Which sensor axis is the robot's yaw axis.
#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq, Eq)]
pub enum Axis {
    X,
    Y,
    Z,
}

/// How the board is mounted: the sensor axis that points up, and whether it points down instead.
#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mount {
    pub axis: Axis,
    /// `true` if the board is mounted upside-down relative to `axis`, which flips the sign.
    pub inverted: bool,
}

/// Device identification, sent in reply to [`HostMessage::GetVersion`].
#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq, Eq)]
pub struct Hello<'a> {
    pub fw_version: &'a str,
    pub mount: Mount,
}

/// Device → host.
#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq)]
pub enum DeviceMessage<'a> {
    Sample(Sample),
    #[serde(borrow)]
    Hello(Hello<'a>),
}

/// Host → device.
#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq, Eq)]
pub enum HostMessage {
    /// Re-run bias calibration. Yaw is kept; the board must be at rest.
    Recalibrate,
    /// Ask the device to send a [`Hello`].
    GetVersion,
}

/// Why encoding failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EncodeError {
    /// The message serialises to more than [`MAX_PAYLOAD`] bytes.
    PayloadTooLarge,
    /// The output buffer is shorter than the encoded frame.
    BufferTooSmall,
}

/// Why an incoming frame was dropped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameError {
    /// More than the decoder's capacity arrived without a delimiter.
    Overflow,
    /// The bytes are not valid COBS.
    Cobs,
    /// Too short to hold version, payload and CRC.
    TooShort,
    /// The CRC doesn't match.
    BadCrc,
    /// Sent by a different protocol version.
    BadVersion(u8),
    /// The CRC matched but the payload isn't a valid message.
    Decode,
}

/// Encodes `msg` as a complete frame, including the trailing zero, into `out`.
/// Returns the number of bytes written.
pub fn encode<T: Serialize>(msg: &T, out: &mut [u8]) -> Result<usize, EncodeError> {
    let mut raw = [0u8; MAX_RAW];
    raw[0] = PROTOCOL_VERSION;
    let payload_len = postcard::to_slice(msg, &mut raw[1..1 + MAX_PAYLOAD])
        .map_err(|_| EncodeError::PayloadTooLarge)?
        .len();
    let body = 1 + payload_len;
    let crc = CRC.checksum(&raw[..body]);
    raw[body..body + 2].copy_from_slice(&crc.to_le_bytes());
    let raw = &raw[..body + 2];

    if out.len() < cobs::max_encoded_len(raw.len()) + 1 {
        return Err(EncodeError::BufferTooSmall);
    }
    let n = cobs::encode(raw, out);
    out[n] = 0;
    Ok(n + 1)
}

/// A frame whose CRC and version have been checked.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame<'a> {
    payload: &'a [u8],
}

impl<'a> Frame<'a> {
    /// The postcard payload.
    pub fn payload(&self) -> &'a [u8] {
        self.payload
    }

    /// Deserialises the payload. Trailing bytes are an error.
    pub fn decode<T: Deserialize<'a>>(&self) -> Result<T, FrameError> {
        match postcard::take_from_bytes(self.payload) {
            Ok((msg, [])) => Ok(msg),
            _ => Err(FrameError::Decode),
        }
    }
}

/// Splits a byte stream into frames. `N` is the largest encoded frame accepted, without
/// the delimiter; [`MAX_ENCODED`] is enough for every message this crate defines.
pub struct FrameDecoder<const N: usize = MAX_ENCODED> {
    buf: [u8; N],
    len: usize,
    overflowed: bool,
}

impl<const N: usize> Default for FrameDecoder<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> FrameDecoder<N> {
    pub const fn new() -> Self {
        Self {
            buf: [0; N],
            len: 0,
            overflowed: false,
        }
    }

    /// Feeds one byte. Returns `Some` when `byte` ends a frame: `Ok` for a valid frame, or
    /// the reason it was dropped. Empty frames (repeated zeros) are skipped silently.
    pub fn push(&mut self, byte: u8) -> Option<Result<Frame<'_>, FrameError>> {
        if byte != 0 {
            if self.len < N {
                self.buf[self.len] = byte;
                self.len += 1;
            } else {
                self.overflowed = true;
            }
            return None;
        }

        let len = core::mem::take(&mut self.len);
        if core::mem::take(&mut self.overflowed) {
            return Some(Err(FrameError::Overflow));
        }
        if len == 0 {
            return None;
        }
        Some(check_frame(&mut self.buf[..len]))
    }
}

/// COBS-decodes `encoded` (without its delimiter) in place and checks CRC and version.
fn check_frame(encoded: &mut [u8]) -> Result<Frame<'_>, FrameError> {
    let n = cobs::decode_in_place(encoded).ok_or(FrameError::Cobs)?;
    let raw = &encoded[..n];
    if raw.len() < 1 + 1 + 2 {
        return Err(FrameError::TooShort);
    }
    let (body, crc) = raw.split_at(raw.len() - 2);
    if CRC.checksum(body).to_le_bytes() != crc {
        return Err(FrameError::BadCrc);
    }
    if body[0] != PROTOCOL_VERSION {
        return Err(FrameError::BadVersion(body[0]));
    }
    Ok(Frame { payload: &body[1..] })
}

#[cfg(test)]
mod tests;
