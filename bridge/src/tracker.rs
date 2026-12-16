use protocol::Sample;

/// Turns the device's samples into the yaw the robot sees, across reconnects and restarts.
///
/// The gyro is powered over USB, so unplugging it restarts it, and it comes back with yaw 0.
/// A jump from the last heading to 0 would look like a real turn to odometry. Instead, when
/// the device has restarted, the first new reading is anchored to the last published yaw:
/// the heading holds through the outage (as the robot code does while the topic is stale)
/// and changes continue from there.
///
/// A reconnect without a restart (the port was reopened but the device kept running) keeps
/// the existing offset, so rotation during the gap is not lost.
#[derive(Debug, Default)]
pub struct Tracker {
    offset: f64,
    last_published: Option<f64>,
    /// `(seq, t_us)` of the previous sample from this device boot.
    last: Option<(u32, u64)>,
    /// Samples left before gaps count. A new session starts with one or two samples the
    /// device queued (in its USB endpoint) while nobody was reading; the jump from those to
    /// live data isn't loss on the link.
    settling: u8,
    anchor_pending: bool,
    pub gaps: u64,
    pub restarts: u64,
}

impl Tracker {
    /// Samples at the start of a session that are exempt from gap counting.
    const SETTLE_SAMPLES: u8 = 5;

    /// The serial port was (re)opened: don't count samples missed while it was closed as gaps.
    pub fn start_session(&mut self) {
        self.settling = Self::SETTLE_SAMPLES;
    }

    /// Feeds one sample. Returns the yaw to publish, or `None` while uncalibrated.
    pub fn on_sample(&mut self, s: &Sample) -> Option<f64> {
        if let Some((seq, t_us)) = self.last {
            if s.t_us < t_us {
                // The device's clock went backwards: it rebooted.
                self.anchor_pending = true;
                self.restarts += 1;
            } else if self.settling == 0 {
                let expected = seq.wrapping_add(1);
                self.gaps += u64::from(s.seq.wrapping_sub(expected));
            }
        }
        self.settling = self.settling.saturating_sub(1);
        self.last = Some((s.seq, s.t_us));

        if !s.calibrated() || !s.yaw_deg.is_finite() {
            return None;
        }
        if std::mem::take(&mut self.anchor_pending)
            && let Some(prev) = self.last_published
        {
            self.offset = prev - s.yaw_deg;
        }
        let yaw = s.yaw_deg + self.offset;
        self.last_published = Some(yaw);
        Some(yaw)
    }
}

#[cfg(test)]
mod tests {
    use protocol::flags::CALIBRATED;

    use super::*;

    fn s(seq: u32, t_us: u64, yaw: f64) -> Sample {
        Sample {
            seq,
            t_us,
            yaw_deg: yaw,
            rate_dps: 0.0,
            flags: CALIBRATED,
        }
    }

    #[test]
    fn stale_samples_at_session_start_are_not_gaps() {
        let mut t = Tracker::default();
        t.start_session();
        t.on_sample(&s(100, 1_000_000, 0.0)); // queued in the device's endpoint
        t.on_sample(&s(300, 3_000_000, 0.0)); // live
        t.on_sample(&s(301, 3_010_000, 0.0));
        assert_eq!(t.gaps, 0);
    }

    #[test]
    fn passes_through_and_counts_gaps() {
        let mut t = Tracker::default();
        assert_eq!(t.on_sample(&s(0, 100, 1.0)), Some(1.0));
        assert_eq!(t.on_sample(&s(1, 200, 2.0)), Some(2.0));
        assert_eq!(t.on_sample(&s(5, 600, 3.0)), Some(3.0));
        assert_eq!(t.gaps, 3);
    }

    #[test]
    fn seq_wraps_without_a_gap() {
        let mut t = Tracker::default();
        t.on_sample(&s(u32::MAX, 100, 0.0));
        t.on_sample(&s(0, 200, 0.0));
        assert_eq!(t.gaps, 0);
    }

    #[test]
    fn device_restart_keeps_heading_continuous() {
        let mut t = Tracker::default();
        t.start_session();
        t.on_sample(&s(500, 5_000_000, 137.0));
        // Unplugged and replugged: the device reboots, calibrates (uncalibrated samples)
        // and restarts from yaw 0.
        t.start_session();
        assert_eq!(
            t.on_sample(&Sample {
                flags: 0,
                ..s(0, 10_000, 0.0)
            }),
            None
        );
        assert_eq!(t.on_sample(&s(300, 3_100_000, 0.0)), Some(137.0));
        assert_eq!(t.on_sample(&s(301, 3_110_000, 10.0)), Some(147.0));
        assert_eq!(t.restarts, 1);
        assert_eq!(t.gaps, 0, "the start of a session is exempt");
        for seq in 302..305 {
            t.on_sample(&s(seq, 3_110_000 + u64::from(seq - 301) * 10_000, 10.0));
        }
        t.on_sample(&s(310, 3_200_000, 10.0));
        assert_eq!(t.gaps, 5, "gaps once settled still count");
    }

    #[test]
    fn reopen_without_restart_keeps_device_yaw() {
        let mut t = Tracker::default();
        t.start_session();
        t.on_sample(&s(10, 1_000_000, 50.0));
        // Port reopened; the device kept running and turned 20° meanwhile.
        t.start_session();
        assert_eq!(t.on_sample(&s(90, 1_800_000, 70.0)), Some(70.0));
        assert_eq!(t.gaps, 0, "samples missed while closed are not link gaps");
    }

    #[test]
    fn two_restarts_accumulate() {
        let mut t = Tracker::default();
        t.on_sample(&s(0, 1_000, 30.0));
        t.on_sample(&s(0, 500, 5.0)); // restart
        assert_eq!(t.on_sample(&s(1, 600, 15.0)), Some(40.0));
        t.on_sample(&s(0, 100, -2.0)); // restart again
        assert_eq!(t.on_sample(&s(1, 200, 0.0)), Some(42.0));
    }
}
