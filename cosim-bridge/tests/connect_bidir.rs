//! Bidirectional connect modules on a synthetic shared electrical node.
//!
//! The node is a capacitor to the low rail with an optional pull-up resistor
//! and a peripheral Thevenin source. Over one step with every source held
//! constant it is an RC circuit with an exact closed-form solution, and that
//! solution provides the resolved voltage each sample consumes. Drive intents
//! are scripted and never derived from the observed logic.

use cosim_bridge::connect::bidir::{Bidir, Mode};
use cosim_bridge::connect::e2l::{self, Sample, Threshold};
use cosim_bridge::connect::l2e::{self, Stamp, XPolicy};
use cosim_bridge::connect::Logic;

const PS: u64 = 1_000;
const NS: u64 = 1_000 * PS;
const FS: f64 = 1.0e-15;

const DT: u64 = 10 * PS;
const T_GLITCH: u64 = 30 * PS;
const V_SS: f64 = 0.0;
const V_DD: f64 = 3.0;
const V_IL: f64 = 0.75;
const V_IH: f64 = 2.25;
const R_DRIVE: f64 = 100.0;
const R_OFF: f64 = 1.0e9;
const R_PULL: f64 = 1.0e3;
const C_LOAD: f64 = 100.0e-15;
const C_NODE: f64 = 100.0e-15;

fn driver(x_policy: XPolicy, t_rise: u64, t_fall: u64) -> l2e::Parameters {
    l2e::Parameters {
        levels: l2e::Levels::Volts,
        v_low: V_SS,
        v_high: V_DD,
        r_out_low: R_DRIVE,
        r_out_high: R_DRIVE,
        r_off: R_OFF,
        c_load: C_LOAD,
        t_rise,
        t_fall,
        x_policy,
    }
}

fn receiver(t_glitch: u64, t_x_grace: Option<u64>) -> e2l::Parameters {
    e2l::Parameters {
        v_il: Threshold::SupplyRelative(0.25),
        v_ih: Threshold::SupplyRelative(0.75),
        t_glitch,
        t_x_grace,
        delay: 0,
    }
}

fn open_drain(x_policy: XPolicy) -> Bidir {
    Bidir::new(
        Mode::OpenDrain,
        driver(x_policy, 0, 0),
        receiver(T_GLITCH, None),
    )
    .unwrap()
}

fn tri_state(t_rise: u64, t_fall: u64, t_x_grace: Option<u64>) -> Bidir {
    Bidir::new(
        Mode::TriState,
        driver(XPolicy::HoldPrevious, t_rise, t_fall),
        receiver(T_GLITCH, t_x_grace),
    )
    .unwrap()
}

#[derive(Clone, Copy, Debug)]
struct Node {
    v: f64,
    g_pull: f64,
    g_periph: f64,
    v_periph: f64,
}

impl Node {
    fn floating() -> Self {
        Self {
            v: V_SS,
            g_pull: 0.0,
            g_periph: 0.0,
            v_periph: V_SS,
        }
    }

    fn pulled_up(v: f64) -> Self {
        Self {
            v,
            g_pull: R_PULL.recip(),
            g_periph: 0.0,
            v_periph: V_SS,
        }
    }

    fn peripheral(&mut self, level: Logic, resistance: f64) {
        self.g_periph = resistance.recip();
        self.v_periph = match level {
            Logic::One => V_DD,
            _ => V_SS,
        };
    }

    fn released(&mut self) {
        self.g_periph = 0.0;
    }

    fn conductance(&self, stamp: &Stamp) -> f64 {
        stamp.conductance + self.g_pull + self.g_periph
    }

    fn resting(&self, stamp: &Stamp) -> f64 {
        (stamp.conductance * stamp.voltage + self.g_pull * V_DD + self.g_periph * self.v_periph)
            / self.conductance(stamp)
    }

    fn tau(&self, stamp: &Stamp) -> f64 {
        (stamp.c_load + C_NODE) / self.conductance(stamp)
    }

    fn settle(&mut self, stamp: &Stamp) {
        let rest = self.resting(stamp);
        self.v = rest + (self.v - rest) * (-(DT as f64 * FS) / self.tau(stamp)).exp();
    }

    fn steps_to(&self, stamp: &Stamp, target: f64) -> u64 {
        let rest = self.resting(stamp);
        let t = -self.tau(stamp) * ((rest - target) / (rest - self.v)).ln();
        let steps = t / (DT as f64 * FS);
        assert!(
            steps.fract() > 0.01 && steps.fract() < 0.99,
            "a crossing at {steps} steps sits on a step boundary"
        );
        steps.ceil() as u64
    }
}

#[derive(Debug)]
struct Harness {
    node: Node,
    pin: Bidir,
    now: u64,
    breakpoints: Vec<u64>,
    events: Vec<(u64, Logic)>,
}

impl Harness {
    fn new(node: Node, pin: Bidir) -> Self {
        let mut harness = Self {
            node,
            pin,
            now: 0,
            breakpoints: Vec::new(),
            events: Vec::new(),
        };
        harness.observe();
        harness
    }

    fn observe(&mut self) {
        let sample = Sample {
            v_in: self.node.v,
            v_dd: V_DD,
            v_ss: V_SS,
        };
        self.pin
            .sample(self.now, sample, |at, level| self.events.push((at, level)))
            .unwrap();
    }

    fn step(&mut self) {
        let stamp = self.stamp();
        self.node.settle(&stamp);
        self.now += DT;
        self.observe();
    }

    fn run(&mut self, until: u64) {
        while self.now < until {
            self.step();
        }
        assert_eq!(self.now, until);
    }

    fn drive(&mut self, intent: Logic) {
        self.pin
            .drive(self.now, intent, |at| self.breakpoints.push(at))
            .unwrap();
    }

    fn stamp(&self) -> Stamp {
        self.pin.stamp_at(self.now).unwrap()
    }

    fn levels(&self) -> (Logic, Logic) {
        (self.pin.intent(), self.pin.output())
    }
}

#[test]
fn open_drain_low_release_peripheral_low_and_idle_resolve_through_the_pull_up() {
    let mut h = Harness::new(Node::pulled_up(V_SS), open_drain(XPolicy::HoldPrevious));
    assert_eq!(h.levels(), (Logic::Z, Logic::X));

    h.drive(Logic::Zero);
    let low = h.stamp();
    h.run(NS);
    assert_eq!(h.levels(), (Logic::Zero, Logic::Zero));
    assert!((h.node.v - V_DD * R_DRIVE / (R_DRIVE + R_PULL)).abs() < 1e-6);

    h.drive(Logic::One);
    let released = h.now;
    let off = h.stamp();
    assert_ne!(off, low);
    assert_eq!(h.levels(), (Logic::One, Logic::Zero));
    let rise = h.node.steps_to(&off, V_IH);
    h.run(released + 4 * NS);
    assert_eq!(h.levels(), (Logic::One, Logic::One));
    assert!((h.node.v - V_DD * R_OFF / (R_OFF + R_PULL)).abs() < 1e-6);

    h.node.peripheral(Logic::Zero, R_DRIVE);
    let pulled = h.now;
    let fall = h.node.steps_to(&off, V_IL);
    h.run(pulled + NS);
    assert_eq!(h.levels(), (Logic::One, Logic::Zero));
    assert!((h.node.v - V_DD * R_DRIVE / (R_DRIVE + R_PULL)).abs() < 1e-6);

    h.node.released();
    let idle = h.now;
    let rise_again = h.node.steps_to(&off, V_IH);
    h.run(idle + 4 * NS);
    assert_eq!(h.levels(), (Logic::One, Logic::One));
    assert!((h.node.v - V_DD * R_OFF / (R_OFF + R_PULL)).abs() < 1e-6);

    assert_eq!(h.breakpoints, [0, released]);
    assert_eq!(
        h.events,
        [
            (T_GLITCH, Logic::Zero),
            (released + rise * DT + T_GLITCH, Logic::One),
            (pulled + fall * DT + T_GLITCH, Logic::Zero),
            (idle + rise_again * DT + T_GLITCH, Logic::One),
        ]
    );
}

#[test]
fn tri_state_sampling_its_own_drive_emits_one_event_per_edge_and_none_under_contention() {
    let mut h = Harness::new(Node::floating(), tri_state(0, 0, None));

    h.drive(Logic::One);
    h.run(NS);
    h.drive(Logic::Zero);
    h.run(2 * NS);
    assert_eq!(h.levels(), (Logic::Zero, Logic::Zero));

    h.drive(Logic::One);
    h.node.peripheral(Logic::One, R_DRIVE);
    h.run(3 * NS);
    h.drive(Logic::Zero);
    h.node.peripheral(Logic::Zero, R_DRIVE);
    h.run(4 * NS);
    assert_eq!(h.levels(), (Logic::Zero, Logic::Zero));

    h.drive(Logic::One);
    h.run(5 * NS);
    assert!((h.node.v - V_DD / 2.0).abs() < 1e-6);
    assert_eq!(h.levels(), (Logic::One, Logic::Zero));
    h.node.peripheral(Logic::One, R_DRIVE);
    h.run(6 * NS);
    assert_eq!(h.levels(), (Logic::One, Logic::One));
    h.node.peripheral(Logic::Zero, R_DRIVE);
    h.run(7 * NS);
    assert!((h.node.v - V_DD / 2.0).abs() < 1e-6);
    assert_eq!(h.levels(), (Logic::One, Logic::One));
    h.drive(Logic::Zero);
    h.run(8 * NS);
    assert_eq!(h.levels(), (Logic::Zero, Logic::Zero));

    assert_eq!(
        h.events,
        [
            (60 * PS, Logic::One),
            (1_060 * PS, Logic::Zero),
            (2_050 * PS, Logic::One),
            (3_050 * PS, Logic::Zero),
            (5_040 * PS, Logic::One),
            (7_040 * PS, Logic::Zero),
        ]
    );
}

#[test]
fn an_opposing_peripheral_sets_the_observed_logic_and_leaves_the_intent_standing() {
    let mut h = Harness::new(Node::floating(), tri_state(0, 0, None));
    h.drive(Logic::One);
    h.run(NS);
    assert_eq!(h.levels(), (Logic::One, Logic::One));

    h.node.peripheral(Logic::Zero, 25.0);
    let contested = h.now;
    h.run(contested + NS);
    assert!((h.node.v - V_DD * 25.0 / (R_DRIVE + 25.0)).abs() < 1e-6);
    assert_eq!(h.levels(), (Logic::One, Logic::Zero));

    h.node.released();
    let freed = h.now;
    h.run(freed + NS);
    assert!((h.node.v - V_DD).abs() < 1e-6);
    assert_eq!(h.levels(), (Logic::One, Logic::One));

    assert_eq!(
        h.events,
        [
            (60 * PS, Logic::One),
            (contested + 50 * PS, Logic::Zero),
            (freed + 60 * PS, Logic::One),
        ]
    );
}

fn contention_script(pin: Bidir) -> Vec<(u64, Logic)> {
    let mut h = Harness::new(Node::floating(), pin);
    h.drive(Logic::One);
    h.node.peripheral(Logic::Zero, R_DRIVE);
    h.run(NS);
    h.node.peripheral(Logic::One, R_DRIVE);
    h.run(2 * NS);
    h.node.peripheral(Logic::Zero, R_DRIVE);
    h.run(3 * NS);
    h.drive(Logic::Zero);
    h.run(4 * NS);
    h.node.peripheral(Logic::One, R_DRIVE);
    h.run(5 * NS);
    h.drive(Logic::One);
    h.run(6 * NS);
    assert_eq!(h.pin.intent(), Logic::One);
    h.events
}

#[test]
fn contention_inside_the_band_retains_the_level_or_becomes_x_after_the_grace_window() {
    assert_eq!(
        contention_script(tri_state(0, 0, None)),
        [
            (1_040 * PS, Logic::One),
            (3_040 * PS, Logic::Zero),
            (5_040 * PS, Logic::One),
        ]
    );
    assert_eq!(
        contention_script(tri_state(0, 0, Some(300 * PS))),
        [
            (1_040 * PS, Logic::One),
            (2_310 * PS, Logic::X),
            (3_040 * PS, Logic::Zero),
            (4_310 * PS, Logic::X),
            (5_040 * PS, Logic::One),
        ]
    );
}

#[test]
fn short_peripheral_pulls_are_filtered_and_sustained_ones_propagate_at_their_deadline() {
    let mut h = Harness::new(Node::pulled_up(V_DD), open_drain(XPolicy::HoldPrevious));
    h.run(NS);
    assert_eq!(h.levels(), (Logic::Z, Logic::One));

    h.node.peripheral(Logic::Zero, R_DRIVE);
    h.run(NS + 40 * PS);
    h.node.released();
    h.run(2 * NS);
    assert_eq!(h.events, [(T_GLITCH, Logic::One)]);

    h.node.peripheral(Logic::Zero, R_DRIVE);
    h.run(2 * NS + 50 * PS);
    h.node.released();
    h.run(3 * NS);
    assert_eq!(h.levels(), (Logic::Z, Logic::One));
    assert_eq!(
        h.events,
        [
            (T_GLITCH, Logic::One),
            (2 * NS + 70 * PS, Logic::Zero),
            (2 * NS + 330 * PS, Logic::One),
        ]
    );
}

#[test]
fn ramps_forward_l2e_breakpoints_and_the_observed_edge_waits_for_the_node() {
    let mut h = Harness::new(Node::floating(), tri_state(200 * PS, 200 * PS, None));
    h.drive(Logic::One);
    assert_eq!(h.breakpoints, [0, 200 * PS]);
    h.run(100 * PS);
    h.drive(Logic::Zero);
    h.run(NS);
    assert_eq!(h.events, [(T_GLITCH, Logic::Zero)]);
    assert_eq!(h.levels(), (Logic::Zero, Logic::Zero));

    h.drive(Logic::One);
    h.run(2 * NS);
    h.drive(Logic::Zero);
    h.run(3 * NS);
    assert_eq!(
        h.breakpoints,
        [
            0,
            200 * PS,
            100 * PS,
            300 * PS,
            NS,
            NS + 200 * PS,
            2 * NS,
            2 * NS + 200 * PS,
        ]
    );
    assert_eq!(h.levels(), (Logic::Zero, Logic::Zero));
    let [initial, rise, fall] = h.events[..] else {
        panic!("expected three events, got {:?}", h.events);
    };
    assert_eq!(initial, (T_GLITCH, Logic::Zero));
    assert_eq!(rise, (rise.0, Logic::One));
    assert_eq!(fall, (fall.0, Logic::Zero));
    assert!(
        rise.0 - T_GLITCH > NS + 150 * PS && rise.0 - T_GLITCH < NS + 200 * PS,
        "rising crossing at {}",
        rise.0
    );
    assert!(
        fall.0 - T_GLITCH > 2 * NS + 150 * PS && fall.0 - T_GLITCH < 2 * NS + 200 * PS,
        "falling crossing at {}",
        fall.0
    );
}

#[test]
fn reapplying_the_intent_every_step_never_redrives_the_observed_logic() {
    let mut h = Harness::new(Node::pulled_up(V_DD), open_drain(XPolicy::HoldPrevious));
    let mut intent = Logic::Z;
    for step in 0..600 {
        if step == 100 {
            intent = Logic::Zero;
        }
        if step == 400 {
            intent = Logic::Z;
        }
        h.drive(intent);
        h.step();
    }
    assert_eq!(h.breakpoints, [100 * DT, 400 * DT]);
    assert_eq!(h.levels(), (Logic::Z, Logic::One));
    assert_eq!(
        h.events,
        [
            (T_GLITCH, Logic::One),
            (107 * DT, Logic::Zero),
            (429 * DT, Logic::One),
        ]
    );
}
