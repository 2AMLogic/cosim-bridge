//! Electrical/logic boundary models.

pub mod bidir;
pub mod e2l;
pub mod l2e;

/// The four digital values shared by connect modules.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Logic {
    /// Logic low.
    Zero,
    /// Logic high.
    One,
    /// Unknown logic level.
    X,
    /// High impedance.
    Z,
}
