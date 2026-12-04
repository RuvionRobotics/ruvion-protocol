//! The Ruvion robot host protocol: what a host (AI policy, tool, gamepad)
//! and a robot say to each other over UDP, and the rules both sides keep.
//!
//! - [`wire`]: the datagrams, byte-exact, hand-parsed (fuzz-safe) and encoded.
//! - [`session`]: the robot's session state machine (IDLE / OPERATING /
//!   CALIBRATING, doorway, watchdog, fault latch) as pure tick-fed logic.
//! - [`service`]: the drive-service desk (zero / calibrate one drive at a time).
//! - [`config`]: the sticky session config and its validation.
//! - [`client`]: the host-side mirror (events, tokens, command stream).
//! - [`host`] (`std`): a blocking UDP client built on [`client`].
//!
//! Everything but [`host`] is `no_std`, allocation-free and host-tested, so a
//! robot firmware uses the same code a host does. The byte layouts and the
//! rules are written down in `docs/protocol.md`; the tests are its executable
//! form.
//!
//! # Versions
//!
//! The protocol is `MAJOR.MINOR` ([`PROTOCOL_MAJOR`], [`PROTOCOL_MINOR`]):
//!
//! - **MAJOR** is the version byte in every datagram's header. It changes when
//!   an existing message changes (layout, length, meaning); a receiver drops
//!   every datagram of another major.
//! - **MINOR** counts additions that break nobody: new message types, new
//!   values, new capability bits. A receiver drops what it does not know, so
//!   an older peer answers an unknown request with silence, never with a
//!   wrong answer. Existing messages are never lengthened.
//!
//! A robot reports its `MAJOR.MINOR` and what it implements ([`wire::CAP_*`
//! bits](wire::CAP_DRIVE_SERVICE)) in INFO, so a host asks once and knows.
//! This crate's own version follows the protocol: `1.0.x` implements 1.0, the
//! patch number is for fixes that change nothing on the wire.

#![cfg_attr(not(feature = "std"), no_std)]

pub mod client;
pub mod config;
pub mod firmware;
#[cfg(feature = "std")]
pub mod host;
pub mod service;
pub mod session;
pub mod timing;
pub mod wire;

pub use client::{CalibFail, ClientCore, Event, Reject};
pub use config::SessionConfig;
#[cfg(feature = "std")]
pub use host::{
    prefer_periodic_thread, prefer_punctual_thread, HostError, Robot, RobotState, StreamConfig, PERIODIC_COMPUTATION,
    PERIODIC_CONSTRAINT, RT_PRIORITY,
};
pub use firmware::{FirmwareReceiver, ImageStore};
pub use service::ServiceDesk;
pub use session::{Action, Mode, Session, SessionParams, TickStatus};

/// The protocol's major version — the header byte of every datagram.
pub const PROTOCOL_MAJOR: u8 = wire::VERSION;
/// The protocol's minor version — what a robot reports in INFO. 1 added the
/// firmware update (FIRMWARE_WRITE, FIRMWARE_APPLY → FIRMWARE_ACK).
pub const PROTOCOL_MINOR: u8 = 1;

/// Which arm. On the wire: 0 = left, 1 = right (also the bit order of
/// INFO's `connected` / `calib_present`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Arm {
    Left,
    Right,
}

impl Arm {
    pub const fn index(self) -> u8 {
        match self {
            Self::Left => 0,
            Self::Right => 1,
        }
    }

    pub const fn from_index(i: u8) -> Option<Self> {
        match i {
            0 => Some(Self::Left),
            1 => Some(Self::Right),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests;
