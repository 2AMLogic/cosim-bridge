//! Binding a validated manifest to its connect modules: the working boundary
//! between a digital engine and an analog engine. All times are integer
//! femtoseconds.
//!
//! [`Boundary::bind`] takes an accepted [`Manifest`] and the two things a
//! document cannot know: the digital ports the design exposes, each with its
//! direction and width, and the analog nodes the plant solves. It builds one
//! [`L2eDriver`], [`E2lReceiver`] or [`Bidir`] for every bound bit, from the
//! binding's profile, and checks every binding against the two lists. The
//! problems come back together as the manifest's [`Report`], sorted,
//! deduplicated and capped like a parse report, each under a stable [`Code`].
//!
//! # Order of the two vectors
//!
//! The boundary exchanges two vectors with the engines, as the
//! [`Coordinator`](crate::scheduler::Coordinator) defines them: the outputs
//! the digital side drives and the inputs the analog side drives. Both follow
//! the document. A binding's bits come in the order of its analog nodes,
//! which is the order of its slice's first index to its last, so
//! `bits = "7:0"` puts bit 7 first and `bits = "0:7"` puts bit 0 first. The
//! output vector holds the `l2e` and `bidir` bindings in document order and
//! the input vector the `e2l` and `bidir` ones; a `bidir` bit is in both.
//! [`Boundary::outputs`] and [`Boundary::inputs`] give the port, the bit, the
//! node and the trace name of every index, and
//! [`Boundary::power_on_inputs`] the power-on value of every input.
//!
//! # What a binding may claim
//!
//! - An `l2e` binding claims an [`Output`](PortDirection::Output) port, an
//!   `e2l` binding an [`Input`](PortDirection::Input) port and a `bidir`
//!   binding an [`Inout`](PortDirection::Inout) port.
//! - Every index of `bits` is below the port's width. A binding without `bits`
//!   names the only bit of a one-bit port; on a wider port it names none, so
//!   it is [`Code::BitsRequired`].
//! - Every analog node and reference node is one the caller listed.
//! - Every digital bit is claimed by one binding. Two receivers on one input
//!   bit would disagree, and one output bit has one pin, so a second claim is
//!   [`Code::DuplicateBit`] either way.
//! - Every port the design reads is claimed by some binding. One that is not
//!   is shown as x for the whole run, so it is [`Code::UnboundInput`]. An
//!   output port may be bound in part.
//!
//! # Names
//!
//! The trace recorder takes one signal per index of the two vectors, named
//! from the binding: `port` for a binding without `bits`, `port[i]` for bit
//! `i` of a slice. A `bidir` binding is in both vectors, so its output, the
//! drive intent, is `label.drv` and its input, the logic observed on the
//! node, `label.obs`. Every name must be nonempty printable ASCII without
//! spaces, as the recorder requires, and no two may agree; a port the
//! manifest allows, such as `dut pad`, is [`Code::UnrecordableName`] rather
//! than a panic when recording starts.
//!
//! # Differences
//!
//! The input of an `e2l` binding with a reference node watches the voltage of
//! its node less that of its reference, both taken from the node vector of the
//! same sample. [`Signal::reference`] names the reference, so an engine knows
//! which difference to locate a crossing of.
//!
//! # Supplies
//!
//! A sample carries the rails of its binding's domain. [`Boundary::sample`]
//! takes one [`Supply`] per domain of the manifest, in its order, so a
//! supply-relative threshold follows the rails the plant solved, never the
//! domain's nominal voltage.
//!
//! A driver whose profile gives `v_low` and `v_high` as
//! [`Levels::SupplyFraction`] takes its source voltage from the rails too.
//! Its stamps exist only on rails, so a boundary that holds one
//! ([`Boundary::needs_rails`]) is driven with
//! [`Boundary::initialize_drivers`] and [`Boundary::drive_outputs`], and
//! read with [`Boundary::stamps_at_rails`] or [`Boundary::stamps_on_rails`];
//! the calls that return stamps without rails report
//! [`l2e::Error::RailsRequired`] and change nothing.
//!
//! # Errors
//!
//! The operations return the first error of a vector in vector order. Every
//! bit is still applied: a driver or receiver that rejects its value keeps
//! what it held, as the connect modules promise, and the others take theirs.
//! An error therefore leaves a boundary whose rejected bits hold their
//! earlier targets, not one that ignored the vector. [`Error::Width`] is
//! found before anything is applied and changes nothing.

use crate::connect::bidir::{self, Bidir};
use crate::connect::e2l::{self, resolve_thresholds, E2lReceiver, Sample, Threshold};
use crate::connect::l2e::{self, L2eDriver, Levels, Stamp};
use crate::connect::Logic;
use crate::manifest::{
    Binding, BitSlice, Code, Diagnostic, Direction, Limits, Manifest, Profile, Report,
};
use crate::trace::check_name;
use std::collections::btree_map::Entry;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

/// A digital port of the design, as the digital engine exposes it on the
/// boundary. Give [`Boundary::bind`] one for every port a binding may name.
#[derive(Clone, Debug, PartialEq, Eq, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Port {
    /// The name bindings refer to, in the engine's hierarchical-name syntax.
    pub name: String,
    /// Which way the design uses the port.
    pub direction: PortDirection,
    /// The number of bits the port holds, at least one.
    pub width: u32,
}

/// Which way the design uses a digital port, and so which bindings may
/// claim it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PortDirection {
    /// The design reads the port and never drives it: an `e2l` binding
    /// claims it.
    Input,
    /// The design drives the port and never reads it: an `l2e` binding
    /// claims it.
    Output,
    /// The design reads and drives the port: a `bidir` binding claims it.
    Inout,
}

impl PortDirection {
    /// The direction of the bindings that may claim a port of this kind.
    fn claimed_by(self) -> Direction {
        match self {
            Self::Input => Direction::E2l,
            Self::Output => Direction::L2e,
            Self::Inout => Direction::Bidir,
        }
    }
}

impl fmt::Display for PortDirection {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Input => "input",
            Self::Output => "output",
            Self::Inout => "inout",
        })
    }
}

/// The supply rails of one domain at a tick, in volts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Supply {
    /// The high rail, finite and above `v_ss`.
    pub v_dd: f64,
    /// The low rail, finite.
    pub v_ss: f64,
}

/// One index of the output vector or of the input vector. The boundary
/// routes the index by it, so a run samples and stamps by what
/// [`Boundary::outputs`] and [`Boundary::inputs`] give.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Signal {
    /// The digital port the index carries a bit of.
    pub port: String,
    /// The index of that bit in the port; `None` for a binding without
    /// `bits`, which names the port's only bit.
    pub bit: Option<u32>,
    /// The analog node the bit attaches to, as an index into the node list
    /// given to [`Boundary::bind`].
    pub node: usize,
    /// The node the input's voltage is taken against, as an index into the
    /// same list; `None` when it watches `node` alone, and for every output.
    pub reference: Option<usize>,
    /// The supply domain of the binding, as an index into the manifest's
    /// supply domains.
    pub supply_domain: usize,
    /// The name the trace recorder gives the bit.
    pub name: String,
}

/// The thresholds of one input, resolved against a supply, in volts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Thresholds {
    /// The low threshold. The input is low at or below it.
    pub v_il: f64,
    /// The high threshold, equal to `v_il` for a comparator.
    pub v_ih: f64,
}

impl Thresholds {
    /// Whether the two thresholds are one.
    pub fn is_comparator(&self) -> bool {
        self.v_il == self.v_ih
    }

    /// The level of an input exactly at `v_ih`: with a band the high region
    /// owns it and it is One, while a comparator gives equality to the low
    /// side and it is Zero, so an upward crossing has happened only where the
    /// watched voltage is strictly above the threshold. An input exactly at
    /// `v_il` is Zero either way.
    pub fn at_v_ih(&self) -> Logic {
        if self.is_comparator() {
            Logic::Zero
        } else {
            Logic::One
        }
    }
}

/// The state of one input of the input vector, as an engine that locates a
/// crossing of that input between two solution points reads it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Input {
    /// The logic the input's receiver holds now.
    pub level: Logic,
    /// The tick at which the receiver's timer changes the level without a
    /// sample, or `None` when only a sample can change it.
    pub next_wakeup_fs: Option<u64>,
    /// The grace window of the receiver: an input that stays inside the band
    /// this long makes the level `x`. `None` when the receiver never shows `x`.
    pub t_x_grace_fs: Option<u64>,
}

/// The drivers' stamps at one tick, by analog node. A node with several
/// drivers, such as a bus two open-drain pins share, keeps one stamp per
/// driver, in output-vector order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Stamps {
    nodes: Vec<Vec<Stamp>>,
}

impl Stamps {
    /// The stamps on the node at index `node` of the list given to
    /// [`Boundary::bind`], in output-vector order: empty for a node no
    /// driver attaches to.
    pub fn on(&self, node: usize) -> &[Stamp] {
        self.nodes.get(node).map_or(&[], Vec::as_slice)
    }

    /// Every node that carries a stamp: its index and its stamps, in node
    /// order.
    pub fn iter(&self) -> impl Iterator<Item = (usize, &[Stamp])> + '_ {
        self.nodes
            .iter()
            .enumerate()
            .filter(|(_, stamps)| !stamps.is_empty())
            .map(|(node, stamps)| (node, stamps.as_slice()))
    }
}

/// What [`Boundary::apply_outputs`] did at one tick.
#[derive(Clone, Debug, PartialEq)]
pub struct Driven {
    /// The drivers' stamps at the tick, by node. A ramp changes them until
    /// it completes; [`Boundary::stamps_at`] gives the ones at a later tick.
    pub stamps: Stamps,
    /// The ticks the drivers asked the analog solution to place a time point
    /// at, sorted: each transition's own tick and the completion of its
    /// ramp. An engine that cannot take breakpoints there reports the first
    /// one through
    /// [`next_wakeup_fs`](crate::scheduler::AnalogEngine::next_wakeup_fs).
    pub breakpoints: Vec<u64>,
}

/// Time, width and connect-module errors of the boundary's operations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A driver rejected a parameter, time or input.
    Driver(l2e::Error),
    /// A receiver rejected a parameter, time or sample.
    Receiver(e2l::Error),
    /// A vector did not have the width the boundary expects for `what`.
    Width {
        /// The vector concerned.
        what: &'static str,
        /// The number of elements the boundary expects.
        expected: usize,
        /// The number of elements supplied.
        found: usize,
    },
    /// There is no input at that index of the input vector.
    UnknownInput(usize),
}

impl From<bidir::Error> for Error {
    fn from(error: bidir::Error) -> Self {
        match error {
            bidir::Error::Driver(error) => Self::Driver(error),
            bidir::Error::Receiver(error) => Self::Receiver(error),
        }
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Driver(error) => write!(f, "boundary driver: {error}"),
            Self::Receiver(error) => write!(f, "boundary receiver: {error}"),
            Self::Width {
                what,
                expected,
                found,
            } => write!(f, "{what} has {found} elements, expected {expected}"),
            Self::UnknownInput(input) => write!(f, "the boundary holds no input {input}"),
        }
    }
}

impl std::error::Error for Error {}

/// The bound boundary: one connect module per bound bit, and the two vectors
/// the engines exchange.
///
/// Create it with [`Self::bind`]. An analog engine wraps it: it turns the
/// stamps of [`Self::apply_outputs`] and [`Self::stamps_at`] into its
/// solution, gives the solved node voltages back to [`Self::sample`], and
/// shows [`Self::levels`] as its comparator levels and
/// [`Self::next_wakeup_fs`] as its wakeup. One that solves its nodes apart
/// reads the stamps of a single node with [`Self::stamps_on`], and one that
/// locates the crossings of its comparators reads [`Self::thresholds`] and
/// [`Self::input`] for each.
#[derive(Debug)]
pub struct Boundary {
    modules: Vec<Module>,
    /// For each output-vector index: the module that drives it, in the
    /// order of [`Self::outputs`], whose entry gives its node.
    output_modules: Vec<usize>,
    /// For each input-vector index: the module that receives it, in the
    /// order of [`Self::inputs`], whose entry gives its node, reference and
    /// domain. A `bidir` bit is in both vectors and names the same module
    /// from each.
    input_modules: Vec<usize>,
    /// `(v_il, v_ih)` of each input, as its profile gives them.
    thresholds: Vec<(Threshold, Threshold)>,
    /// The grace window of each input, as its profile gives it.
    grace: Vec<Option<u64>>,
    /// The declared power-on value of each input.
    power_on: Vec<Logic>,
    /// For each output-vector index: its [`Signal`], as [`Self::outputs`]
    /// gives it.
    output_signals: Vec<Signal>,
    /// For each input-vector index: its [`Signal`], as [`Self::inputs`] gives
    /// it.
    input_signals: Vec<Signal>,
    node_count: usize,
    domain_count: usize,
}

#[derive(Debug)]
enum Module {
    L2e(L2eDriver),
    E2l(E2lReceiver),
    Bidir(Bidir),
}

/// `path.key`, as a diagnostic path spells a field.
fn field(path: &str, key: &str) -> String {
    format!("{path}.{key}")
}

/// The name a binding's bit takes before its vector suffix: `port` for a
/// binding without `bits`, `port[i]` for bit `i`.
fn label(port: &str, bit: Option<u32>) -> String {
    bit.map_or(port.to_owned(), |bit| format!("{port}[{bit}]"))
}

/// The bits a slice names, from its first index to its last.
fn bit_indices(slice: BitSlice) -> impl Iterator<Item = u32> {
    let first = i64::from(slice.msb);
    let step = if slice.msb >= slice.lsb { -1 } else { 1 };
    (0..slice.width()).map(move |k| (first + step * k as i64) as u32)
}

/// The module a profile describes. A profile a parse accepted always
/// constructs; the error is for a [`Manifest`] built by hand.
fn construct(profile: &Profile) -> Result<Module, String> {
    match profile {
        Profile::L2e(profile) => L2eDriver::new(profile.parameters())
            .map(Module::L2e)
            .map_err(|error| error.to_string()),
        Profile::E2l(profile) => E2lReceiver::new(profile.parameters())
            .map(Module::E2l)
            .map_err(|error| error.to_string()),
        Profile::Bidir(profile) => Bidir::new(
            profile.mode,
            profile.driver.parameters(),
            profile.receiver.parameters(),
        )
        .map(Module::Bidir)
        .map_err(|error| error.to_string()),
    }
}

/// The thresholds and the grace window a receiver profile describes, `None`
/// for a driver.
fn receiver(profile: &Profile) -> Option<((Threshold, Threshold), Option<u64>)> {
    match profile {
        Profile::L2e(_) => None,
        Profile::E2l(profile) => Some(((profile.v_il, profile.v_ih), profile.t_x_grace_fs)),
        Profile::Bidir(profile) => Some((
            (profile.receiver.v_il, profile.receiver.v_ih),
            profile.receiver.t_x_grace_fs,
        )),
    }
}

impl Boundary {
    /// Bind `manifest`, which a parse accepted, to the connect modules its
    /// bindings name.
    ///
    /// `ports` are the digital ports the design exposes and `nodes` the
    /// analog nodes the plant solves, in the order the engine indexes them;
    /// a [`Signal`] names both by their index in these lists. Every binding
    /// is checked against the two lists, and the problems come back together
    /// in one [`Report`] when there are any.
    pub fn bind(
        manifest: &Manifest,
        ports: &[Port],
        nodes: &[impl AsRef<str>],
        limits: Limits,
    ) -> Result<Self, Report> {
        let mut boundary = Self {
            modules: Vec::new(),
            output_modules: Vec::new(),
            input_modules: Vec::new(),
            thresholds: Vec::new(),
            grace: Vec::new(),
            power_on: Vec::new(),
            output_signals: Vec::new(),
            input_signals: Vec::new(),
            node_count: nodes.len(),
            domain_count: manifest.supply_domains.len(),
        };
        let mut binder = Binder::new(ports, nodes);
        for (index, binding) in manifest.bindings.iter().enumerate() {
            binder.place(index, binding, manifest, &mut boundary);
        }
        binder.unbound_inputs();
        let report = Report::from_diagnostics(binder.diags, limits);
        if report.total > 0 {
            return Err(report);
        }
        Ok(boundary)
    }

    /// The digital output vector's table: one entry per index, in vector
    /// order.
    pub fn outputs(&self) -> &[Signal] {
        &self.output_signals
    }

    /// The digital input vector's table: one entry per index, in vector
    /// order.
    pub fn inputs(&self) -> &[Signal] {
        &self.input_signals
    }

    /// The declared power-on value of each index of the input vector, `x`
    /// where the binding declares none, as
    /// [`Coordinator::with_power_on`](crate::scheduler::Coordinator::with_power_on)
    /// takes them.
    pub fn power_on_inputs(&self) -> &[Logic] {
        &self.power_on
    }

    /// The trace names of the output bits, in vector order, as
    /// [`RecordingDigital::new`](crate::trace::RecordingDigital::new)
    /// takes them.
    pub fn output_names(&self) -> Vec<&str> {
        self.output_signals
            .iter()
            .map(|signal| signal.name.as_str())
            .collect()
    }

    /// The trace names of the input bits, in vector order, as
    /// [`RecordingDigital::new`](crate::trace::RecordingDigital::new)
    /// takes them.
    pub fn input_names(&self) -> Vec<&str> {
        self.input_signals
            .iter()
            .map(|signal| signal.name.as_str())
            .collect()
    }

    /// Take `outputs` as every driver's stamp from tick zero, for a run that
    /// starts from its initial state, as [`L2eDriver::initialize`] and
    /// [`Bidir::initialize_driver`] apply it: a static stamp that holds at
    /// every tick, without a ramp or a breakpoint. The engine solves its
    /// operating point on the stamps returned and gives the solved point to
    /// [`Self::initialize_inputs`].
    pub fn initialize_outputs(&mut self, outputs: &[Logic]) -> Result<Stamps, Error> {
        self.check_width(outputs.len())?;
        self.check_fixed()?;
        self.initialize_drivers(outputs)?;
        self.stamps(0)
    }

    /// Whether some driver's levels are fractions of its supply.
    pub fn needs_rails(&self) -> bool {
        self.output_modules
            .iter()
            .any(|&module| self.driver(module).levels() == Levels::SupplyFraction)
    }

    /// [`Self::initialize_outputs`] without the stamps, which a
    /// supply-relative driver only has once the rails are solved.
    pub fn initialize_drivers(&mut self, outputs: &[Logic]) -> Result<(), Error> {
        self.check_width(outputs.len())?;
        let mut first = None;
        for (&module, &logic) in self.output_modules.iter().zip(outputs) {
            let taken = match &mut self.modules[module] {
                Module::L2e(driver) => driver.initialize(logic).map_err(Error::Driver),
                Module::Bidir(pin) => pin.initialize_driver(logic).map_err(Error::from),
                Module::E2l(_) => unreachable!("an output is never a receiver"),
            };
            if let Err(error) = taken {
                first.get_or_insert(error);
            }
        }
        first.map_or(Ok(()), Err)
    }

    /// Apply `outputs` at `at_fs`, the tick the digital side has just
    /// settled, starting the driven transitions there exactly as
    /// [`L2eDriver::drive`] and [`Bidir::drive`] do, and return the stamps
    /// at `at_fs` with the breakpoints the transitions asked for.
    pub fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> Result<Driven, Error> {
        self.check_width(outputs.len())?;
        self.check_fixed()?;
        let breakpoints = self.drive_outputs(at_fs, outputs)?;
        Ok(Driven {
            stamps: self.stamps(at_fs)?,
            breakpoints,
        })
    }

    /// [`Self::apply_outputs`] without the stamps, which a supply-relative
    /// driver only has on the rails of an instant: the sorted breakpoints.
    pub fn drive_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> Result<Vec<u64>, Error> {
        self.check_width(outputs.len())?;
        let mut breakpoints = BTreeSet::new();
        let mut first = None;
        for (&module, &logic) in self.output_modules.iter().zip(outputs) {
            let mut request = |tick_fs| {
                breakpoints.insert(tick_fs);
            };
            let driven = match &mut self.modules[module] {
                Module::L2e(driver) => driver
                    .drive(at_fs, logic, &mut request)
                    .map_err(Error::Driver),
                Module::Bidir(pin) => pin.drive(at_fs, logic, &mut request).map_err(Error::from),
                Module::E2l(_) => unreachable!("an output is never a receiver"),
            };
            if let Err(error) = driven {
                first.get_or_insert(error);
            }
        }
        if let Some(error) = first {
            return Err(error);
        }
        Ok(breakpoints.into_iter().collect())
    }

    /// The stamps the drivers hold at `at_fs`, a tick at or after the last
    /// one anything was applied at. A ramp in progress gives the stamp of
    /// that instant, so an engine places time points of its own between the
    /// breakpoints and reads the stamps at each.
    pub fn stamps_at(&self, at_fs: u64) -> Result<Stamps, Error> {
        self.check_fixed()?;
        self.stamps(at_fs)
    }

    /// [`Self::stamps_at`] on the rails at `at_fs`, one [`Supply`] per domain
    /// of the manifest, in its order: each supply-relative driver takes its
    /// voltage from its own domain's, as [`L2eDriver::stamp_on`] does.
    /// Unusable rails of such a driver are [`l2e::Error::InvalidRails`].
    pub fn stamps_at_rails(&self, at_fs: u64, supplies: &[Supply]) -> Result<Stamps, Error> {
        self.check_supplies(supplies)?;
        let mut nodes = vec![Vec::new(); self.node_count];
        for (&module, signal) in self.output_modules.iter().zip(&self.output_signals) {
            let supply = supplies[signal.supply_domain];
            nodes[signal.node].push(self.stamp_on(module, at_fs, supply)?);
        }
        Ok(Stamps { nodes })
    }

    /// [`Self::stamps_on`] on the rails at `at_fs`, as
    /// [`Self::stamps_at_rails`] takes them.
    pub fn stamps_on_rails(
        &self,
        node: usize,
        at_fs: u64,
        supplies: &[Supply],
        mut each: impl FnMut(Stamp),
    ) -> Result<(), Error> {
        self.check_supplies(supplies)?;
        for (&module, signal) in self.output_modules.iter().zip(&self.output_signals) {
            if signal.node == node {
                each(self.stamp_on(module, at_fs, supplies[signal.supply_domain])?);
            }
        }
        Ok(())
    }

    /// The stamps at `at_fs` with each voltage in the unit of its driver's
    /// levels, for an engine that resolves the rails in its own solution.
    pub(crate) fn level_stamps(&self, at_fs: u64) -> Result<Stamps, Error> {
        let mut nodes = vec![Vec::new(); self.node_count];
        for (&module, signal) in self.output_modules.iter().zip(&self.output_signals) {
            let stamp = self.driver(module).level_stamp_at(at_fs);
            nodes[signal.node].push(stamp.map_err(Error::Driver)?);
        }
        Ok(Stamps { nodes })
    }

    /// The target and end tick of an output driver's ramp, for an engine
    /// that generates the ramp itself.
    pub(crate) fn ramp(&self, output: usize) -> Result<(Stamp, u64), Error> {
        match self
            .output_modules
            .get(output)
            .map(|&module| &self.modules[module])
        {
            Some(Module::L2e(driver)) => Ok(driver.ramp()),
            Some(Module::Bidir(pin)) => Ok(pin.ramp()),
            _ => Err(Error::Width {
                what: "outputs",
                expected: self.output_modules.len(),
                found: output,
            }),
        }
    }

    /// The stamps the drivers on `node` hold at `at_fs`, in the order
    /// [`Stamps::on`] lists them, each given to `each` as it is computed. An
    /// engine that asks for one node at a time, such as one that integrates
    /// its nodes apart, reads this in place of [`Self::stamps_at`], which
    /// collects the stamps of every node.
    pub fn stamps_on(
        &self,
        node: usize,
        at_fs: u64,
        mut each: impl FnMut(Stamp),
    ) -> Result<(), Error> {
        self.check_fixed()?;
        for (&module, signal) in self.output_modules.iter().zip(&self.output_signals) {
            if signal.node == node {
                each(self.stamp_of(module, at_fs)?);
            }
        }
        Ok(())
    }

    /// Take the solved point at tick zero as every receiver's operating
    /// point, as [`E2lReceiver::initialize`] and
    /// [`Bidir::initialize_receiver`] apply it, and return the input vector:
    /// the regions at that point, whatever the glitch filters are.
    ///
    /// `nodes` holds one voltage per node of the list given to
    /// [`Self::bind`] and `supplies` one entry per supply domain of the
    /// manifest, in its order.
    pub fn initialize_inputs(
        &mut self,
        nodes: &[f64],
        supplies: &[Supply],
    ) -> Result<Vec<Logic>, Error> {
        let samples = self.samples(nodes, supplies)?;
        let mut first = None;
        for (&module, &sample) in self.input_modules.iter().zip(&samples) {
            let taken = match &mut self.modules[module] {
                Module::E2l(receiver) => receiver.initialize(sample).map_err(Error::Receiver),
                Module::Bidir(pin) => pin.initialize_receiver(sample).map_err(Error::from),
                Module::L2e(_) => unreachable!("an input is never a driver"),
            };
            if let Err(error) = taken {
                first.get_or_insert(error);
            }
        }
        match first {
            Some(error) => Err(error),
            None => Ok(self.levels()),
        }
    }

    /// Sample every receiver at `at_fs` from `nodes` and `supplies`, as
    /// [`E2lReceiver::sample`] and [`Bidir::sample`] take a sample, and
    /// return the input vector. Each sample carries the rails of its
    /// binding's domain, so a supply-relative threshold resolves against the
    /// supply the plant solved. A timer due at or before `at_fs` fires
    /// before the sample takes effect unless the sample ends its condition.
    pub fn sample(
        &mut self,
        at_fs: u64,
        nodes: &[f64],
        supplies: &[Supply],
    ) -> Result<Vec<Logic>, Error> {
        let samples = self.samples(nodes, supplies)?;
        let mut first = None;
        for (&module, &sample) in self.input_modules.iter().zip(&samples) {
            let taken = match &mut self.modules[module] {
                Module::E2l(receiver) => receiver
                    .sample(at_fs, sample, |_, _| {})
                    .map_err(Error::Receiver),
                Module::Bidir(pin) => pin.sample(at_fs, sample, |_, _| {}).map_err(Error::from),
                Module::L2e(_) => unreachable!("an input is never a driver"),
            };
            if let Err(error) = taken {
                first.get_or_insert(error);
            }
        }
        match first {
            Some(error) => Err(error),
            None => Ok(self.levels()),
        }
    }

    /// Sample the receiver of input `input` alone, at `at_fs` with `v_in`,
    /// and return the level it holds. For an engine that locates each
    /// receiver's regions itself, where two receivers on one node can be
    /// sampled with different voltages.
    pub(crate) fn sample_input(
        &mut self,
        input: usize,
        at_fs: u64,
        v_in: f64,
        supply: Supply,
    ) -> Result<Logic, Error> {
        let Some(&module) = self.input_modules.get(input) else {
            return Err(Error::UnknownInput(input));
        };
        let sample = Sample {
            v_in,
            v_dd: supply.v_dd,
            v_ss: supply.v_ss,
        };
        match &mut self.modules[module] {
            Module::E2l(receiver) => {
                receiver
                    .sample(at_fs, sample, |_, _| {})
                    .map_err(Error::Receiver)?;
                Ok(receiver.output())
            }
            Module::Bidir(pin) => {
                pin.sample(at_fs, sample, |_, _| {})?;
                Ok(pin.output())
            }
            Module::L2e(_) => unreachable!("an input is never a driver"),
        }
    }

    /// Run every receiver to `at_fs` without a sample, so each timer that
    /// expires by then changes its level there, as [`E2lReceiver::advance_to`]
    /// and [`Bidir::advance_to`] do.
    pub fn advance_to(&mut self, at_fs: u64) -> Result<(), Error> {
        let mut first = None;
        for &module in &self.input_modules {
            let advanced = match &mut self.modules[module] {
                Module::E2l(receiver) => receiver
                    .advance_to(at_fs, |_, _| {})
                    .map_err(Error::Receiver),
                Module::Bidir(pin) => pin.advance_to(at_fs, |_, _| {}).map_err(Error::from),
                Module::L2e(_) => unreachable!("an input is never a driver"),
            };
            if let Err(error) = advanced {
                first.get_or_insert(error);
            }
        }
        match first {
            Some(error) => Err(error),
            None => Ok(()),
        }
    }

    /// The input vector: the logic each receiver holds now.
    pub fn levels(&self) -> Vec<Logic> {
        self.input_modules
            .iter()
            .map(|&module| match &self.modules[module] {
                Module::E2l(receiver) => receiver.output(),
                Module::Bidir(pin) => pin.output(),
                Module::L2e(_) => unreachable!("an input is never a driver"),
            })
            .collect()
    }

    /// The earliest tick at which a receiver's timer changes a level, or
    /// `None` when none is armed.
    pub fn next_wakeup_fs(&self) -> Option<u64> {
        self.input_modules
            .iter()
            .filter_map(|&module| match &self.modules[module] {
                Module::E2l(receiver) => receiver.next_wakeup_fs(),
                Module::Bidir(pin) => pin.next_wakeup_fs(),
                Module::L2e(_) => unreachable!("an input is never a driver"),
            })
            .min()
    }

    /// The state of input `input` of the input vector: the level it holds,
    /// the tick its receiver's timer alone changes it at, and the grace
    /// window after which a dwell inside the band makes it `x`. An engine
    /// that watches one comparator at a time, to locate its crossings, reads
    /// this in place of [`Self::levels`] and [`Self::next_wakeup_fs`], which
    /// give the whole vector.
    pub fn input(&self, input: usize) -> Result<Input, Error> {
        let Some(&module) = self.input_modules.get(input) else {
            return Err(Error::UnknownInput(input));
        };
        let (level, next_wakeup_fs) = match &self.modules[module] {
            Module::E2l(receiver) => (receiver.output(), receiver.next_wakeup_fs()),
            Module::Bidir(pin) => (pin.output(), pin.next_wakeup_fs()),
            Module::L2e(_) => unreachable!("an input is never a driver"),
        };
        Ok(Input {
            level,
            next_wakeup_fs,
            t_x_grace_fs: self.grace[input],
        })
    }

    /// The thresholds of input `input` resolved against `supply`, as its
    /// receiver resolves them on a sample: what an engine needs to locate a
    /// crossing between two solution points, with the side that owns equality.
    pub fn thresholds(&self, input: usize, supply: Supply) -> Result<Thresholds, Error> {
        let Some(&(v_il, v_ih)) = self.thresholds.get(input) else {
            return Err(Error::UnknownInput(input));
        };
        resolve_thresholds(v_il, v_ih, supply.v_dd, supply.v_ss)
            .map(|(v_il, v_ih)| Thresholds { v_il, v_ih })
            .map_err(Error::Receiver)
    }

    fn check_width(&self, found: usize) -> Result<(), Error> {
        let expected = self.output_modules.len();
        if found != expected {
            return Err(Error::Width {
                what: "outputs",
                expected,
                found,
            });
        }
        Ok(())
    }

    /// Refuse, before anything is applied, a call that returns stamps
    /// without rails on a boundary whose drivers need them.
    fn check_fixed(&self) -> Result<(), Error> {
        match self.needs_rails() {
            true => Err(Error::Driver(l2e::Error::RailsRequired)),
            false => Ok(()),
        }
    }

    fn check_supplies(&self, supplies: &[Supply]) -> Result<(), Error> {
        if supplies.len() != self.domain_count {
            return Err(Error::Width {
                what: "supplies",
                expected: self.domain_count,
                found: supplies.len(),
            });
        }
        Ok(())
    }

    /// The output stage of `modules[module]`.
    fn driver(&self, module: usize) -> &L2eDriver {
        match &self.modules[module] {
            Module::L2e(driver) => driver,
            Module::Bidir(pin) => pin.driver(),
            Module::E2l(_) => unreachable!("an output is never a receiver"),
        }
    }

    fn stamp_on(&self, module: usize, at_fs: u64, supply: Supply) -> Result<Stamp, Error> {
        self.driver(module)
            .stamp_on(at_fs, supply.v_dd, supply.v_ss)
            .map_err(Error::Driver)
    }

    /// The sample of every input from the node voltages and the supplies.
    fn samples(&self, nodes: &[f64], supplies: &[Supply]) -> Result<Vec<Sample>, Error> {
        for (what, expected, found) in [
            ("node voltages", self.node_count, nodes.len()),
            ("supplies", self.domain_count, supplies.len()),
        ] {
            if found != expected {
                return Err(Error::Width {
                    what,
                    expected,
                    found,
                });
            }
        }
        Ok(self
            .input_signals
            .iter()
            .map(|signal| Sample {
                v_in: nodes[signal.node]
                    - signal.reference.map_or(0.0, |reference| nodes[reference]),
                v_dd: supplies[signal.supply_domain].v_dd,
                v_ss: supplies[signal.supply_domain].v_ss,
            })
            .collect())
    }

    fn stamps(&self, at_fs: u64) -> Result<Stamps, Error> {
        let mut nodes = vec![Vec::new(); self.node_count];
        for (&module, signal) in self.output_modules.iter().zip(&self.output_signals) {
            nodes[signal.node].push(self.stamp_of(module, at_fs)?);
        }
        Ok(Stamps { nodes })
    }

    /// The stamp of the driver in `modules[module]` at `at_fs`.
    fn stamp_of(&self, module: usize, at_fs: u64) -> Result<Stamp, Error> {
        match &self.modules[module] {
            Module::L2e(driver) => driver.stamp_at(at_fs).map_err(Error::Driver),
            Module::Bidir(pin) => pin.stamp_at(at_fs).map_err(Error::from),
            Module::E2l(_) => unreachable!("an output is never a receiver"),
        }
    }
}

/// Places the bindings of a manifest while collecting what is wrong with
/// them against the ports and nodes of a run.
struct Binder<'a> {
    /// The digital ports the design exposes, in the order the engine
    /// indexes them.
    ports: &'a [Port],
    /// Each port by name, at its first declaration.
    port_indices: BTreeMap<&'a str, usize>,
    /// Each node by name, at its first declaration.
    nodes: BTreeMap<&'a str, usize>,
    /// Each claimed digital bit, by port index and bit, and the binding that
    /// claimed it.
    claims: BTreeMap<(usize, u32), usize>,
    claimed_ports: BTreeSet<usize>,
    /// Each trace name so far and the binding that took it.
    names: BTreeMap<String, usize>,
    diags: Vec<Diagnostic>,
}

impl<'a> Binder<'a> {
    fn new(ports: &'a [Port], nodes: &'a [impl AsRef<str>]) -> Self {
        let mut binder = Self {
            ports,
            port_indices: BTreeMap::new(),
            nodes: BTreeMap::new(),
            claims: BTreeMap::new(),
            claimed_ports: BTreeSet::new(),
            names: BTreeMap::new(),
            diags: Vec::new(),
        };
        for (index, port) in ports.iter().enumerate() {
            let path = format!("ports[{index}]");
            if port.name.is_empty() {
                binder.push(
                    Code::InvalidValue,
                    &field(&path, "name"),
                    "a port name must not be empty",
                );
                continue;
            }
            if port.width == 0 {
                binder.push(
                    Code::InvalidValue,
                    &field(&path, "width"),
                    "a port holds at least one bit",
                );
            }
            match binder.port_indices.entry(port.name.as_str()) {
                Entry::Vacant(entry) => {
                    entry.insert(index);
                }
                Entry::Occupied(_) => binder.push(
                    Code::DuplicateName,
                    &field(&path, "name"),
                    format!("digital port `{}` is listed more than once", port.name),
                ),
            }
        }
        for (index, node) in nodes.iter().enumerate() {
            binder.nodes.entry(node.as_ref()).or_insert(index);
        }
        binder
    }

    fn push(&mut self, code: Code, path: &str, message: impl Into<String>) {
        self.diags.push(Diagnostic {
            code,
            path: path.to_string(),
            message: message.into(),
        });
    }

    /// Check one binding and, when nothing is wrong with it, build its
    /// modules. Every rule runs on the fields it needs, whatever is wrong
    /// with the others, so one pass reports all of a binding's problems.
    fn place(
        &mut self,
        index: usize,
        binding: &Binding,
        manifest: &Manifest,
        boundary: &mut Boundary,
    ) {
        let path = format!("bindings[{index}]");
        let port = match self.port_indices.get(binding.digital_port.as_str()) {
            Some(&port) => Some(port),
            None => {
                self.push(
                    Code::UnknownPort,
                    &field(&path, "digital_port"),
                    format!("no digital port is named `{}`", binding.digital_port),
                );
                None
            }
        };
        let direction_ok = port.is_some_and(|port| {
            let direction = self.ports[port].direction;
            let needed = direction.claimed_by();
            if binding.direction == needed {
                return true;
            }
            self.push(
                Code::PortDirection,
                &field(&path, "direction"),
                format!(
                    "digital port `{}` is {}, which `{}` bindings claim, but this binding is `{}`",
                    binding.digital_port, direction, needed, binding.direction
                ),
            );
            false
        });
        let bits = port.map(|port| self.bits(&path, binding, port));
        let nodes = self.nodes_of(&path, binding);
        let references = self.references_of(&path, binding);
        let domain = manifest
            .supply_domains
            .iter()
            .position(|domain| domain.name == binding.supply_domain);
        if domain.is_none() {
            self.push(
                Code::UnknownSupplyDomain,
                &field(&path, "supply_domain"),
                format!("no supply domain is named `{}`", binding.supply_domain),
            );
        }
        let (
            Some(port),
            Some(Some(bits)),
            Some(nodes),
            Some(references),
            Some(domain),
            Some(profile),
        ) = (
            port,
            bits,
            nodes,
            references,
            domain,
            self.profile(&path, binding, manifest),
        )
        else {
            return;
        };
        if nodes.len() != bits.len() {
            self.push(
                Code::WidthMismatch,
                &field(&path, "analog_nodes"),
                format!(
                    "a binding binds {} bits to {} analog nodes",
                    bits.len(),
                    nodes.len()
                ),
            );
            return;
        }
        if !direction_ok || !self.claim(index, &path, binding, port, &bits) {
            return;
        }
        let receiver = receiver(profile);
        for ((bit, node), reference) in bits.into_iter().zip(nodes).zip(references) {
            let label = label(&binding.digital_port, bit);
            let (output, input) = match binding.direction {
                Direction::L2e => (Some(label), None),
                Direction::E2l => (None, Some(label)),
                Direction::Bidir => (Some(format!("{label}.drv")), Some(format!("{label}.obs"))),
            };
            let Some(module) = self.construct(&path, profile, &mut boundary.modules) else {
                return;
            };
            let Some((output, input)) = self.names(index, &path, output, input) else {
                continue;
            };
            if let Some(name) = output {
                boundary.output_modules.push(module);
                boundary.output_signals.push(Signal {
                    port: binding.digital_port.clone(),
                    bit,
                    node,
                    reference: None,
                    supply_domain: domain,
                    name,
                });
            }
            if let (Some(name), Some((thresholds, grace))) = (input, receiver) {
                boundary.input_modules.push(module);
                boundary.input_signals.push(Signal {
                    port: binding.digital_port.clone(),
                    bit,
                    node,
                    reference,
                    supply_domain: domain,
                    name,
                });
                boundary.thresholds.push(thresholds);
                boundary.grace.push(grace);
                boundary.power_on.push(binding.power_on);
            }
        }
    }

    /// The profile of the binding, when it is declared and of the binding's
    /// own kind.
    fn profile<'m>(
        &mut self,
        path: &str,
        binding: &Binding,
        manifest: &'m Manifest,
    ) -> Option<&'m Profile> {
        let profile = manifest.profiles.get(&binding.profile);
        let kind = profile.map(Profile::direction);
        let (Some(profile), Some(kind)) = (profile, kind) else {
            self.push(
                Code::UnknownProfile,
                &field(path, "profile"),
                format!("no profile is named `{}`", binding.profile),
            );
            return None;
        };
        if kind != binding.direction {
            self.push(
                Code::InvalidValue,
                &field(path, "direction"),
                format!(
                    "direction `{}` needs an `{}` profile, but `{}` is `{kind}`",
                    binding.direction, binding.direction, binding.profile
                ),
            );
            return None;
        }
        Some(profile)
    }

    /// The bit of the port each node of the binding is bound to, `None` for
    /// a binding without `bits`.
    fn bits(&mut self, path: &str, binding: &Binding, port: usize) -> Option<Vec<Option<u32>>> {
        let width = u64::from(self.ports[port].width);
        let Some(slice) = binding.bits else {
            if width > 1 {
                self.push(
                    Code::BitsRequired,
                    &field(path, "bits"),
                    format!(
                        "a binding without `bits` names the only bit of a one-bit port, but `{}` holds {width} bits; name the bit or the slice, such as `bits = \"{}:0\"`",
                        binding.digital_port,
                        width - 1
                    ),
                );
                return None;
            }
            return Some(vec![None]);
        };
        let indices: Vec<u32> = bit_indices(slice).collect();
        if let Some(beyond) = indices.iter().copied().find(|bit| u64::from(*bit) >= width) {
            self.push(
                Code::BitOutOfRange,
                &field(path, "bits"),
                format!(
                    "bit-slice `{}:{}` names bit {beyond} of `{}`, which holds only {width} bit{}",
                    slice.msb,
                    slice.lsb,
                    binding.digital_port,
                    if width == 1 { "" } else { "s" }
                ),
            );
            return None;
        }
        Some(indices.into_iter().map(Some).collect())
    }

    /// The node each bit of the binding is bound to, in slice order.
    fn nodes_of(&mut self, path: &str, binding: &Binding) -> Option<Vec<usize>> {
        let listed = binding.analog_nodes.len() > 1;
        let mut nodes = Vec::with_capacity(binding.analog_nodes.len());
        let mut ok = true;
        for (k, node) in binding.analog_nodes.iter().enumerate() {
            let node_path = if listed {
                format!("{path}.analog_nodes[{k}]")
            } else {
                field(path, "analog_node")
            };
            match self.nodes.get(node.as_str()) {
                Some(&node) => nodes.push(node),
                None => {
                    self.push(
                        Code::UnknownNode,
                        &node_path,
                        format!("no analog node is named `{node}`"),
                    );
                    ok = false;
                }
            }
        }
        ok.then_some(nodes)
    }

    /// The reference of each node of the binding, `None` throughout when it
    /// names none. A parsed manifest holds the rules checked here; one built
    /// by hand may not.
    fn references_of(&mut self, path: &str, binding: &Binding) -> Option<Vec<Option<usize>>> {
        let names = &binding.reference_nodes;
        if names.is_empty() {
            return Some(vec![None; binding.analog_nodes.len()]);
        }
        let names_path = field(path, "reference_nodes");
        if binding.direction != Direction::E2l {
            self.push(
                Code::InvalidValue,
                &names_path,
                "only an `e2l` binding takes a reference node",
            );
            return None;
        }
        if names.len() != binding.analog_nodes.len() {
            self.push(
                Code::WidthMismatch,
                &names_path,
                format!(
                    "{} reference nodes are named for {} analog nodes",
                    names.len(),
                    binding.analog_nodes.len()
                ),
            );
            return None;
        }
        let mut references = Vec::with_capacity(names.len());
        let mut ok = true;
        for (k, (name, node)) in names.iter().zip(&binding.analog_nodes).enumerate() {
            let name_path = format!("{names_path}[{k}]");
            match self.nodes.get(name.as_str()) {
                _ if name == node => {
                    self.push(
                        Code::InvalidValue,
                        &name_path,
                        "a reference node must differ from the node it is the reference of",
                    );
                    ok = false;
                }
                Some(&reference) => references.push(Some(reference)),
                None => {
                    self.push(
                        Code::UnknownNode,
                        &name_path,
                        format!("no analog node is named `{name}`"),
                    );
                    ok = false;
                }
            }
        }
        ok.then_some(references)
    }

    /// Claim every bit of the binding, or report the first one an earlier
    /// binding claimed and claim none.
    fn claim(
        &mut self,
        index: usize,
        path: &str,
        binding: &Binding,
        port: usize,
        bits: &[Option<u32>],
    ) -> bool {
        let first = bits
            .iter()
            .map(|bit| (port, bit.unwrap_or(0)))
            .find_map(|key| self.claims.get(&key).map(|&earlier| (key, earlier)));
        let Some(((_, bit), earlier)) = first else {
            self.claims
                .extend(bits.iter().map(|bit| ((port, bit.unwrap_or(0)), index)));
            self.claimed_ports.insert(port);
            return true;
        };
        self.push(
            Code::DuplicateBit,
            &field(path, "digital_port"),
            format!(
                "digital bit `{}` is claimed by `bindings[{earlier}]` and again by `bindings[{index}]`",
                label(&binding.digital_port, binding.bits.map(|_| bit))
            ),
        );
        false
    }

    /// The module of the binding's profile, or report why it does not
    /// construct.
    fn construct(
        &mut self,
        path: &str,
        profile: &Profile,
        modules: &mut Vec<Module>,
    ) -> Option<usize> {
        match construct(profile) {
            Ok(module) => {
                modules.push(module);
                Some(modules.len() - 1)
            }
            Err(error) => {
                self.push(
                    Code::InvalidParameter,
                    &field(path, "profile"),
                    format!("rejected by the connect-module constructor: {error}"),
                );
                None
            }
        }
    }

    /// The trace names of one bit, when the recorder can take them and
    /// nothing earlier holds them.
    fn names(
        &mut self,
        index: usize,
        path: &str,
        output: Option<String>,
        input: Option<String>,
    ) -> Option<(Option<String>, Option<String>)> {
        let mut ok = true;
        for name in [&output, &input].into_iter().flatten() {
            if check_name(name).is_err() {
                self.push(
                    Code::UnrecordableName,
                    &field(path, "digital_port"),
                    format!(
                        "`{name}` is not a name the trace can record: a name is nonempty printable ASCII without spaces"
                    ),
                );
                ok = false;
            } else if let Some(&earlier) = self.names.get(name) {
                self.push(
                    Code::UnrecordableName,
                    &field(path, "digital_port"),
                    format!("`{name}` is already the trace name of a bit of `bindings[{earlier}]`"),
                );
                ok = false;
            }
        }
        if !ok {
            return None;
        }
        for name in [&output, &input].into_iter().flatten() {
            self.names.insert(name.clone(), index);
        }
        Some((output, input))
    }

    /// Report every port the design reads that no binding claims.
    fn unbound_inputs(&mut self) {
        for (index, port) in self.ports.iter().enumerate() {
            if self.port_indices.get(port.name.as_str()) != Some(&index) {
                continue;
            }
            if !matches!(port.direction, PortDirection::Input | PortDirection::Inout)
                || self.claimed_ports.contains(&index)
            {
                continue;
            }
            self.push(
                Code::UnboundInput,
                &format!("ports[{index}]"),
                format!(
                    "no binding claims digital port `{}`, which the design reads, so it is shown x for the whole run",
                    port.name
                ),
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn slice(msb: u32, lsb: u32) -> BitSlice {
        BitSlice { msb, lsb }
    }

    #[test]
    fn a_slice_walks_from_its_first_index_to_its_last() {
        assert_eq!(
            bit_indices(slice(7, 0)).collect::<Vec<_>>(),
            [7, 6, 5, 4, 3, 2, 1, 0]
        );
        assert_eq!(
            bit_indices(slice(0, 7)).collect::<Vec<_>>(),
            [0, 1, 2, 3, 4, 5, 6, 7]
        );
        assert_eq!(bit_indices(slice(3, 3)).collect::<Vec<_>>(), [3]);
        assert_eq!(bit_indices(slice(1, 0)).collect::<Vec<_>>(), [1, 0]);
    }

    #[test]
    fn a_label_names_the_port_or_its_bit() {
        assert_eq!(label("dut.x", None), "dut.x");
        assert_eq!(label("dut.x", Some(3)), "dut.x[3]");
    }
}
