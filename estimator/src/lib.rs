//! Turns raw gyro rates into yaw: boot bias calibration, integration and slow bias tracking.
//!
//! Everything here is plain arithmetic over `(timestamp, rate)` pairs, so the firmware's
//! behaviour can be tested on the host. The firmware only reads the sensor and calls
//! [`Estimator::update`].
#![no_std]

use protocol::{Axis, Mount, flags};

/// LSM6DSOX sensitivity at ±1000 dps full scale: 35 mdps per LSB (datasheet table 2).
pub const DPS_PER_LSB_1000: f32 = 0.035;

/// Converts raw `[x, y, z]` gyro readings to the robot's yaw rate in degrees per second,
/// counterclockwise-positive when viewed from above.
///
/// The LSM6DSOX axes are right-handed, so with the board flat and its components facing up,
/// a counterclockwise turn is a positive Z rate.
pub fn yaw_rate_dps(raw: [i16; 3], mount: Mount) -> f32 {
    let v = match mount.axis {
        Axis::X => raw[0],
        Axis::Y => raw[1],
        Axis::Z => raw[2],
    } as f32
        * DPS_PER_LSB_1000;
    if mount.inverted { -v } else { v }
}

/// Tuning. [`Config::DEFAULT`] suits an LSM6DSOX at 416 Hz, ±1000 dps.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Config {
    /// How long the board must stay at rest to finish calibration.
    pub calibration_s: f64,
    /// Calibration restarts if the rate's peak-to-peak spread exceeds this.
    pub calibration_max_spread_dps: f32,
    /// A corrected rate below this counts as "not rotating".
    pub still_threshold_dps: f32,
    /// How long the rate must stay below `still_threshold_dps` before the bias is refined.
    pub still_time_s: f64,
    /// Time constant of the bias refinement while stationary. Longer is steadier but slower
    /// to follow temperature drift.
    pub bias_time_constant_s: f64,
    /// Gaps between readings longer than this are clamped, so one bad timestamp can't add a
    /// large jump to yaw.
    pub max_dt_s: f64,
}

impl Config {
    pub const DEFAULT: Config = Config {
        calibration_s: 3.0,
        calibration_max_spread_dps: 1.5,
        still_threshold_dps: 0.5,
        still_time_s: 2.0,
        bias_time_constant_s: 10.0,
        max_dt_s: 0.05,
    };
}

impl Default for Config {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// What [`Estimator::update`] reports after each reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Output {
    /// Integrated yaw, degrees, counterclockwise-positive, unwrapped. Zero until the first
    /// calibration finishes.
    pub yaw_deg: f64,
    /// Bias-corrected rate, degrees per second. Zero until the first calibration finishes.
    pub rate_dps: f32,
    /// [`protocol::flags`] bits: `CALIBRATED` and `STATIONARY`.
    pub flags: u8,
}

#[derive(Debug, Clone, Copy)]
struct Calibration {
    sum: f64,
    count: u32,
    min: f32,
    max: f32,
    started_us: Option<u64>,
}

impl Calibration {
    const fn new() -> Self {
        Self {
            sum: 0.0,
            count: 0,
            min: f32::INFINITY,
            max: f32::NEG_INFINITY,
            started_us: None,
        }
    }
}

/// Bias calibration plus yaw integration. Feed it every gyro reading in time order.
#[derive(Debug, Clone)]
pub struct Estimator {
    cfg: Config,
    /// `Some` while calibrating.
    calibration: Option<Calibration>,
    /// `None` until the first calibration finishes.
    bias_dps: Option<f64>,
    yaw_deg: f64,
    /// The previous reading: time and corrected rate, for trapezoidal integration.
    last: Option<(u64, f64)>,
    still_since_us: Option<u64>,
    stationary: bool,
}

impl Estimator {
    pub const fn new(cfg: Config) -> Self {
        Self {
            cfg,
            calibration: Some(Calibration::new()),
            bias_dps: None,
            yaw_deg: 0.0,
            last: None,
            still_since_us: None,
            stationary: false,
        }
    }

    /// Whether the first calibration has finished.
    pub fn calibrated(&self) -> bool {
        self.bias_dps.is_some()
    }

    /// Whether a calibration (first or repeated) is running.
    pub fn calibrating(&self) -> bool {
        self.calibration.is_some()
    }

    pub fn bias_dps(&self) -> Option<f64> {
        self.bias_dps
    }

    /// Starts a new calibration. Yaw is kept, and keeps integrating with the old bias until
    /// the new one is ready.
    pub fn recalibrate(&mut self) {
        self.calibration = Some(Calibration::new());
    }

    /// Feeds one reading: `t_us` is a monotonic timestamp in microseconds, `rate_dps` the
    /// uncorrected yaw rate from [`yaw_rate_dps`].
    pub fn update(&mut self, t_us: u64, rate_dps: f32) -> Output {
        if !rate_dps.is_finite() {
            // Not a reading. Report the current state and keep the previous one for the
            // next trapezoid.
            return self.output(self.last.map_or(0.0, |(_, r)| r), self.current_flags());
        }
        if let Some(cal) = &mut self.calibration {
            let started = *cal.started_us.get_or_insert(t_us);
            cal.sum += rate_dps as f64;
            cal.count += 1;
            cal.min = cal.min.min(rate_dps);
            cal.max = cal.max.max(rate_dps);
            if cal.max - cal.min > self.cfg.calibration_max_spread_dps {
                // Moved: start over from this reading.
                *cal = Calibration::new();
                cal.started_us = Some(t_us);
                cal.sum = rate_dps as f64;
                cal.count = 1;
                cal.min = rate_dps;
                cal.max = rate_dps;
            } else if us_to_s(t_us.saturating_sub(started)) >= self.cfg.calibration_s {
                let bias = cal.sum / cal.count as f64;
                self.calibration = None;
                self.bias_dps = Some(bias);
                // Rates before this point used the old bias (or none); restart the
                // trapezoid and the stillness timer from here.
                self.last = None;
                self.still_since_us = Some(t_us);
            }
        }

        let Some(bias) = self.bias_dps else {
            return self.output(0.0, 0);
        };

        let rate = rate_dps as f64 - bias;
        let mut dt = 0.0;
        if let Some((last_t, last_rate)) = self.last {
            dt = us_to_s(t_us.saturating_sub(last_t)).min(self.cfg.max_dt_s);
            self.yaw_deg += 0.5 * (rate + last_rate) * dt;
        }
        self.last = Some((t_us, rate));

        let mut flags = flags::CALIBRATED;
        if rate.abs() < self.cfg.still_threshold_dps as f64 {
            let since = *self.still_since_us.get_or_insert(t_us);
            if us_to_s(t_us.saturating_sub(since)) >= self.cfg.still_time_s {
                flags |= flags::STATIONARY;
                if self.calibration.is_none() {
                    let alpha = (dt / self.cfg.bias_time_constant_s).min(1.0);
                    self.bias_dps = Some(bias + alpha * rate);
                }
            }
        } else {
            self.still_since_us = None;
        }

        self.stationary = flags & flags::STATIONARY != 0;
        self.output(rate, flags)
    }

    fn current_flags(&self) -> u8 {
        let mut f = 0;
        if self.calibrated() {
            f |= flags::CALIBRATED;
        }
        if self.stationary {
            f |= flags::STATIONARY;
        }
        f
    }

    fn output(&self, rate: f64, flags: u8) -> Output {
        Output {
            yaw_deg: self.yaw_deg,
            rate_dps: rate as f32,
            flags,
        }
    }
}

fn us_to_s(us: u64) -> f64 {
    us as f64 * 1e-6
}

/// Picks out every `period_us`-th microsecond: says when a reading should also be sent.
/// It keeps the long-run average rate exact even when readings don't land on the period.
#[derive(Debug, Clone)]
pub struct Decimator {
    period_us: u64,
    next_us: Option<u64>,
}

impl Decimator {
    pub const fn new(period_us: u64) -> Self {
        Self {
            period_us,
            next_us: None,
        }
    }

    /// Returns whether the reading at `t_us` is due to be sent.
    pub fn due(&mut self, t_us: u64) -> bool {
        let next = *self.next_us.get_or_insert(t_us);
        if t_us < next {
            return false;
        }
        let mut n = next + self.period_us;
        if n <= t_us {
            // Fell behind by more than a period: skip ahead instead of bursting.
            n = t_us + self.period_us;
        }
        self.next_us = Some(n);
        true
    }
}

#[cfg(test)]
mod tests;
