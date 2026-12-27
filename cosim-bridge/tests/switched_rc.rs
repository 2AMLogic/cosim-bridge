//! One capacitor driven through a resistance by an ideal switched voltage
//! source, checked against closed forms. The fixtures live in `common/`,
//! which also hands their drive histories to the black-box `ngspice`
//! comparison in `ngspice.rs`.

mod common;

use common::{Fixture, HALF_LIFE_FS, RELAXATION_EDGE_FS, SAR_INPUT_V};

fn assert_samples(actual: &[(u64, f64)], expected: &[(u64, f64)]) {
    assert_eq!(
        actual.len(),
        expected.len(),
        "committed samples: {actual:?}"
    );
    for (&(tick, voltage), &(expected_tick, expected_voltage)) in actual.iter().zip(expected) {
        // All times, including zero, must agree exactly on the 1 fs grid.
        assert_eq!(tick, expected_tick);
        // At zero allow 0.1 microvolt (a 1 V slew over 10 ns moves this far in 1 fs).
        let tolerance = if expected_voltage == 0.0 {
            1e-7
        } else {
            1e-6 * expected_voltage.abs()
        };
        assert!(
            (voltage - expected_voltage).abs() <= tolerance,
            "at {tick} fs: measured {voltage} V, expected {expected_voltage} ± {tolerance} V"
        );
    }
}

#[test]
fn pwm_filter_peaks_and_troughs() {
    let half = HALF_LIFE_FS;
    let run = Fixture::pwm().run(0);
    let digital = &run.controller;
    let analog = &run.plant;

    // Each high and low phase lasts one half-life. The trough after n periods
    // is the geometric sum (1 - 4^-n)/3. Each peak is halfway to the high rail.
    let mut samples = vec![];
    let mut drives = vec![];
    for n in 0..=4 {
        let tick = 2 * n as u64 * half;
        let trough = (1.0 - 4_f64.powi(-n)) / 3.0;
        samples.push((tick, trough));
        drives.push((tick, 1));
        if n < 4 {
            samples.push((tick + half, (1.0 + trough) / 2.0));
            drives.push((tick + half, 0));
        }
    }
    assert_eq!(analog.drives, drives);
    assert_eq!(digital.inputs, [(0, false)]);
    assert_samples(&analog.samples, &samples);
}

#[test]
fn relaxation_feedback_settles_on_the_shared_clock_and_crossing_tick() {
    // From 1/4 to 3/4 V (or back), the ideal half period is RC ln(3), and the
    // fixture's plant takes 10_000_000.25 fs for it, so that even
    // rounding-to-nearest would be too early for its clock.
    let edge = RELAXATION_EDGE_FS;
    let run = Fixture::relaxation().run(0);
    let digital = &run.controller;
    let analog = &run.plant;
    let stop = 4 * edge + 5_000_000;

    // Overshoot by <1 fs delays the next trip by at most 1/3 fs (the
    // outgoing slope is three times the incoming slope at either threshold).
    // Thus each subsequent half period also rounds up to exactly 'edge'.
    let mut inputs = vec![(0, false)];
    let mut drives = vec![(0, 1)];
    let mut samples = vec![(0, 0.25)];
    for n in 1..=4 {
        let high = n % 2 == 1;
        inputs.push((n * edge, high));
        drives.push((n * edge, u8::from(!high)));
        samples.push((n * edge, if high { 0.75 } else { 0.25 }));
    }
    // Halfway up the last charge the remaining headroom is 3/4 / sqrt(3).
    samples.push((stop, 1.0 - 0.75 / 3_f64.sqrt()));
    assert_eq!(digital.clocks, [edge]);
    assert_eq!(digital.inputs, inputs);
    assert_eq!(analog.drives, drives);
    assert_samples(&analog.samples, &samples);
}

#[test]
fn sar_trials_follow_the_filtered_dac_comparator() {
    let input_v = SAR_INPUT_V;
    let period = 4 * HALF_LIFE_FS;
    let run = Fixture::sar().run(0);
    let digital = &run.controller;
    let analog = &run.plant;

    // For 10.5 V the trials are 8, 12, 10, 11 and the final code is 10.
    // Superpose one-clock rectangular pulses. Each leaves 15/16 of its
    // amplitude at its end and decays by 1/16 per clock thereafter.
    let codes = [8, 12, 10, 11, 10];
    let at_clock = |k: usize| -> f64 {
        codes[..k]
            .iter()
            .rev()
            .enumerate()
            .map(|(age, &code)| f64::from(code) * (15.0 / 16.0) * 16_f64.powi(-(age as i32)))
            .sum()
    };
    assert_eq!(digital.clocks, [period, 2 * period, 3 * period, 4 * period]);
    let expected_drives: Vec<_> = codes
        .iter()
        .enumerate()
        .map(|(k, &code)| (k as u64 * period, code))
        .collect();
    assert_eq!(analog.drives, expected_drives);
    assert_eq!(digital.code, 10);
    let mut samples = vec![(0, 0.0), (period, at_clock(1))];
    let mut inputs = vec![(0, false)];
    for (k, code) in codes.into_iter().enumerate().skip(1) {
        let source = f64::from(code);
        let start = period * k as u64;
        let half_lives = ((at_clock(k) - source) / (input_v - source)).log2();
        let crossing = start + (HALF_LIFE_FS as f64 * half_lives).ceil() as u64;
        assert!(start < crossing && crossing < start + period);
        inputs.push((crossing, source > input_v));
        samples.push((crossing, input_v));
        samples.push((start + period, at_clock(k + 1)));
    }
    assert_eq!(digital.inputs, inputs);
    assert_samples(&analog.samples, &samples);
}
