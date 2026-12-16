use super::*;

const ODR_US: u64 = 2404; // 416 Hz

/// Deterministic noise in roughly ±amp, mean zero.
struct Noise(u64);
impl Noise {
    fn next(&mut self, amp: f32) -> f32 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let u = (self.0 >> 40) as f32 / (1u64 << 24) as f32; // [0, 1)
        (u * 2.0 - 1.0) * amp
    }
}

struct Sim {
    est: Estimator,
    t_us: u64,
    noise: Noise,
    last: Output,
}

impl Sim {
    fn new() -> Self {
        Self {
            est: Estimator::new(Config::DEFAULT),
            t_us: 1_000_000,
            noise: Noise(42),
            last: Output {
                yaw_deg: 0.0,
                rate_dps: 0.0,
                flags: 0,
            },
        }
    }

    /// Runs for `secs` with the sensor reporting `true_rate + bias + noise`.
    fn run(&mut self, secs: f64, true_rate: f32, bias: f32, noise: f32) -> &Output {
        let end = self.t_us + (secs * 1e6) as u64;
        while self.t_us < end {
            self.t_us += ODR_US;
            let r = true_rate + bias + self.noise.next(noise);
            self.last = self.est.update(self.t_us, r);
        }
        &self.last
    }
}

#[test]
fn calibrates_after_three_seconds_at_rest() {
    let mut sim = Sim::new();
    sim.run(2.9, 0.0, 0.7, 0.1);
    assert!(!sim.est.calibrated());
    assert_eq!(sim.last.flags & flags::CALIBRATED, 0);
    assert_eq!(sim.last.yaw_deg, 0.0);
    sim.run(0.2, 0.0, 0.7, 0.1);
    assert!(sim.est.calibrated());
    assert!(sim.last.flags & flags::CALIBRATED != 0);
    assert!(
        (sim.est.bias_dps().unwrap() - 0.7).abs() < 0.01,
        "{:?}",
        sim.est.bias_dps()
    );
}

#[test]
fn motion_restarts_calibration() {
    let mut sim = Sim::new();
    sim.run(2.0, 0.0, 0.7, 0.1);
    sim.run(0.1, 30.0, 0.7, 0.1); // bumped
    sim.run(2.5, 0.0, 0.7, 0.1);
    assert!(!sim.est.calibrated(), "calibration must restart after the bump");
    sim.run(0.6, 0.0, 0.7, 0.1);
    assert!(sim.est.calibrated());
    assert!((sim.est.bias_dps().unwrap() - 0.7).abs() < 0.01);
}

#[test]
fn ninety_degree_turn() {
    let mut sim = Sim::new();
    sim.run(3.1, 0.0, -1.2, 0.1);
    let start = sim.last.yaw_deg;
    sim.run(2.0, 45.0, -1.2, 0.1);
    let turned = sim.last.yaw_deg - start;
    assert!((turned - 90.0).abs() < 0.2, "turned {turned}");
    assert!((sim.last.rate_dps - 45.0).abs() < 0.2);
    // Clockwise back again: unwrapped, so it returns to the start rather than wrapping.
    sim.run(4.0, -45.0, -1.2, 0.1);
    assert!(
        (sim.last.yaw_deg - start + 90.0).abs() < 0.4,
        "{}",
        sim.last.yaw_deg - start
    );
}

#[test]
fn many_turns_stay_unwrapped() {
    let mut sim = Sim::new();
    sim.run(3.1, 0.0, 0.0, 0.0);
    sim.run(10.0, 360.0, 0.0, 0.0);
    assert!((sim.last.yaw_deg - 3600.0).abs() < 1.0, "{}", sim.last.yaw_deg);
}

#[test]
fn stationary_drift_is_small() {
    let mut sim = Sim::new();
    sim.run(3.1, 0.0, 0.7, 0.2);
    let start = sim.last.yaw_deg;
    sim.run(60.0, 0.0, 0.7, 0.2);
    let drift = (sim.last.yaw_deg - start).abs();
    assert!(drift < 0.2, "drifted {drift}° in a minute");
    assert!(sim.last.flags & flags::STATIONARY != 0);
}

#[test]
fn tracks_slow_bias_change_while_stationary() {
    let mut sim = Sim::new();
    sim.run(3.1, 0.0, 0.7, 0.1);
    // Temperature shifts the bias by 0.2 dps. Without tracking that's 12°/min.
    sim.run(30.0, 0.0, 0.9, 0.1);
    let before = sim.last.yaw_deg;
    sim.run(60.0, 0.0, 0.9, 0.1);
    let drift = (sim.last.yaw_deg - before).abs();
    assert!(
        (sim.est.bias_dps().unwrap() - 0.9).abs() < 0.02,
        "{:?}",
        sim.est.bias_dps()
    );
    assert!(drift < 0.3, "drifted {drift}° in the minute after settling");
}

#[test]
fn does_not_learn_bias_while_turning() {
    let mut sim = Sim::new();
    sim.run(3.1, 0.0, 0.7, 0.1);
    sim.run(30.0, 20.0, 0.7, 0.1);
    assert!((sim.est.bias_dps().unwrap() - 0.7).abs() < 0.01);
}

#[test]
fn stationary_needs_two_seconds() {
    let mut sim = Sim::new();
    sim.run(3.1, 0.0, 0.0, 0.1);
    sim.run(1.0, 10.0, 0.0, 0.1);
    sim.run(1.5, 0.0, 0.0, 0.1);
    assert_eq!(sim.last.flags & flags::STATIONARY, 0);
    sim.run(0.6, 0.0, 0.0, 0.1);
    assert!(sim.last.flags & flags::STATIONARY != 0);
}

#[test]
fn recalibrate_keeps_yaw_and_keeps_integrating() {
    let mut sim = Sim::new();
    sim.run(3.1, 0.0, 0.5, 0.1);
    sim.run(1.0, 90.0, 0.5, 0.1);
    let yaw = sim.last.yaw_deg;
    sim.est.recalibrate();
    assert!(sim.est.calibrating());
    sim.run(1.0, 0.0, 0.8, 0.1);
    assert!(sim.est.calibrated(), "still reports calibrated with the old bias");
    assert!((sim.last.yaw_deg - yaw).abs() < 0.5);
    sim.run(2.5, 0.0, 0.8, 0.1);
    assert!(!sim.est.calibrating());
    assert!((sim.est.bias_dps().unwrap() - 0.8).abs() < 0.01);
}

#[test]
fn consecutive_yaw_values_differ_at_rest() {
    // The robot reads with readQueueValues(), and NetworkTables may drop a value equal to
    // the last one. Yaw must therefore not be deadbanded to a constant at rest.
    let mut sim = Sim::new();
    sim.run(3.1, 0.0, 0.3, 0.1);
    sim.run(5.0, 0.0, 0.3, 0.1);
    let mut prev = sim.last.yaw_deg;
    let mut repeats = 0;
    for _ in 0..1000 {
        sim.run(0.0024, 0.0, 0.3, 0.1);
        repeats += (sim.last.yaw_deg == prev) as u32;
        prev = sim.last.yaw_deg;
    }
    assert!(repeats < 5, "{repeats} repeated values");
}

#[test]
fn irregular_timestamps_integrate_correctly() {
    let mut est = Estimator::new(Config::DEFAULT);
    let mut t = 0u64;
    let mut noise = Noise(7);
    while !est.calibrated() {
        t += ODR_US;
        est.update(t, 0.0);
    }
    let start = est.update(t, 0.0).yaw_deg;
    let end = t + 4_000_000;
    let mut out = None;
    while t < end {
        // 1.5–3.5 ms between readings.
        t += (2500.0 + noise.next(1000.0)) as u64;
        out = Some(est.update(t, 22.5));
    }
    let turned = out.unwrap().yaw_deg - start;
    assert!((turned - 90.0).abs() < 0.1, "turned {turned}");
}

#[test]
fn clamps_huge_gaps() {
    let mut est = Estimator::new(Config::DEFAULT);
    let mut t = 0;
    while !est.calibrated() {
        t += ODR_US;
        est.update(t, 0.0);
    }
    est.update(t, 100.0);
    let y = est.update(t + 10_000_000, 100.0).yaw_deg;
    assert!(y < 100.0 * Config::DEFAULT.max_dt_s + 1.0, "{y}");
}

#[test]
fn nan_reading_neither_calibrates_nor_corrupts_yaw() {
    let mut sim = Sim::new();
    sim.est.update(1, f32::NAN);
    sim.run(3.1, 0.0, 0.0, 0.1);
    assert!(sim.est.calibrated());
    assert!(sim.est.bias_dps().unwrap().is_finite());
    sim.est.update(sim.t_us + ODR_US, f32::NAN);
    sim.t_us += ODR_US;
    sim.run(0.1, 0.0, 0.0, 0.1);
    assert!(sim.last.yaw_deg.is_finite());
}

#[test]
fn mount_axis_and_sign() {
    let raw = [100, -200, 300];
    let z = Mount {
        axis: Axis::Z,
        inverted: false,
    };
    assert_eq!(yaw_rate_dps(raw, z), 300.0 * DPS_PER_LSB_1000);
    assert_eq!(
        yaw_rate_dps(raw, Mount { inverted: true, ..z }),
        -300.0 * DPS_PER_LSB_1000
    );
    assert_eq!(
        yaw_rate_dps(
            raw,
            Mount {
                axis: Axis::Y,
                inverted: false
            }
        ),
        -200.0 * DPS_PER_LSB_1000
    );
    assert_eq!(
        yaw_rate_dps(
            raw,
            Mount {
                axis: Axis::X,
                inverted: false
            }
        ),
        100.0 * DPS_PER_LSB_1000
    );
    // Full scale is ±1000 dps.
    assert!((yaw_rate_dps([0, 0, i16::MAX], z) - 1146.88).abs() < 0.1);
}

#[test]
fn decimator_holds_100_hz_from_416_hz() {
    let mut d = Decimator::new(10_000);
    let mut t = 0;
    let mut sent = 0;
    for _ in 0..4160 {
        t += ODR_US;
        sent += d.due(t) as u32;
    }
    // 10 s of readings.
    assert!((999..=1001).contains(&sent), "{sent}");
}

#[test]
fn decimator_skips_ahead_after_a_stall() {
    let mut d = Decimator::new(10_000);
    assert!(d.due(0));
    assert!(d.due(1_000_000));
    assert!(!d.due(1_002_000));
    assert!(d.due(1_010_000));
}
