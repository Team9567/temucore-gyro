//! Bench tool: reads the gyro straight from its serial port and prints what it sends.
//!
//! cargo run -p temucore-gyro-bridge --example monitor -- [DEVICE] [SECONDS] [--recalibrate]
//!
//! Prints one line every half second: sample rate, sequence gaps, bad frames, flags, yaw and
//! rate. At the end it prints the yaw drift per minute over the time spent calibrated.

use std::time::{Duration, Instant};

use protocol::{DeviceMessage, FrameDecoder, HostMessage, MAX_ENCODED, flags};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio_serial::{ClearBuffer, SerialPort, SerialPortBuilderExt};

#[tokio::main(flavor = "current_thread")]
async fn main() -> anyhow::Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let recalibrate = args.iter().any(|a| a == "--recalibrate");
    let mut pos = args.iter().filter(|a| !a.starts_with("--"));
    let device = pos.next().cloned().unwrap_or_else(|| "/dev/temucore-gyro".into());
    let secs: f64 = pos.next().map(|s| s.parse()).transpose()?.unwrap_or(10.0);

    let mut port = tokio_serial::new(&device, 115_200).open_native_async()?;
    port.clear(ClearBuffer::Input)?;
    let send = |msg: HostMessage| {
        let mut buf = [0u8; MAX_ENCODED];
        let n = protocol::encode(&msg, &mut buf).unwrap();
        buf[..n].to_vec()
    };
    port.write_all(&send(HostMessage::GetVersion)).await?;
    if recalibrate {
        port.write_all(&send(HostMessage::Recalibrate)).await?;
        println!("asked for recalibration; keep the board still");
    }

    let mut dec = FrameDecoder::<MAX_ENCODED>::new();
    let mut buf = [0u8; 512];
    let mut first_frame = true;
    let start = Instant::now();
    let mut next_print = start;
    let (mut count, mut window_count, mut gaps, mut bad) = (0u64, 0u64, 0u64, 0u64);
    let mut last_seq: Option<u32> = None;
    let mut last = None;
    // (device time, yaw) at the first calibrated sample.
    let mut cal_start: Option<(u64, f64)> = None;

    while start.elapsed() < Duration::from_secs_f64(secs) {
        let n = tokio::time::timeout(Duration::from_secs(1), port.read(&mut buf)).await??;
        if n == 0 {
            anyhow::bail!("end of file");
        }
        for &b in &buf[..n] {
            let Some(frame) = dec.push(b) else { continue };
            if std::mem::take(&mut first_frame) && frame.is_err() {
                continue; // joined mid-frame
            }
            match frame.and_then(|f| f.decode::<DeviceMessage>()) {
                Ok(DeviceMessage::Hello(h)) => println!("hello: firmware {} mount {:?}", h.fw_version, h.mount),
                Ok(DeviceMessage::Sample(s)) => {
                    // The first samples of a session may have waited in the device's USB
                    // endpoint since the port was last closed: not link loss.
                    if let (Some(prev), true) = (last_seq, count >= 5) {
                        gaps += u64::from(s.seq.wrapping_sub(prev.wrapping_add(1)));
                    }
                    last_seq = Some(s.seq);
                    count += 1;
                    window_count += 1;
                    if s.calibrated() && cal_start.is_none() && count > 5 {
                        cal_start = Some((s.t_us, s.yaw_deg));
                        println!("calibrated after {:.2} s of monitoring", start.elapsed().as_secs_f64());
                    }
                    last = Some(s);
                }
                Err(e) => {
                    bad += 1;
                    println!("bad frame: {e:?}");
                }
            }
        }
        if Instant::now() >= next_print {
            if let Some(s) = last {
                let f = |bit, c| if s.flags & bit != 0 { c } else { '-' };
                println!(
                    "{:6.2}s  {:5.1} Hz  seq {:7}  gaps {gaps}  bad {bad}  [{}{}]  yaw {:9.3}°  rate {:8.3}°/s",
                    start.elapsed().as_secs_f64(),
                    window_count as f64 / 0.5,
                    s.seq,
                    f(flags::CALIBRATED, 'C'),
                    f(flags::STATIONARY, 'S'),
                    s.yaw_deg,
                    s.rate_dps,
                );
            }
            window_count = 0;
            next_print += Duration::from_millis(500);
        }
    }

    println!(
        "\n{count} samples in {:.1} s ({:.1} Hz), {gaps} gaps, {bad} bad frames",
        start.elapsed().as_secs_f64(),
        count as f64 / start.elapsed().as_secs_f64()
    );
    if let (Some((t0, y0)), Some(s)) = (cal_start, last) {
        let mins = (s.t_us - t0) as f64 / 60e6;
        if mins > 0.0 {
            println!(
                "calibrated for {:.2} min, yaw moved {:.3}° ({:.3}°/min)",
                mins,
                s.yaw_deg - y0,
                (s.yaw_deg - y0) / mins
            );
        }
    }
    Ok(())
}
