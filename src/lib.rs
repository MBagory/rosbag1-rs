//! Reads ROS 1 bags and decodes ROS 1 messages from their definitions, read at runtime.
//!
//! - [`MessageDefinition::parse`] reads a full message definition: the
//!   `message_definition` of a bag connection, or an MCAP `ros1msg` schema.
//! - [`from_slice`] deserializes a payload into any serde type, and [`decode`] into a
//!   [`Value`].
//! - [`bag::Reader`] reads a bag's connections and messages in file order, without its
//!   index: bags never closed and cut bags read up to their last whole record.
//!
//! Bags are format 2.0, with chunks uncompressed, bz2 or lz4. No input panics: payloads
//! and records are checked against their lengths before anything is allocated.

pub mod bag;
mod de;
mod error;
mod msg;
mod value;

pub use de::{Deserializer, from_slice};
pub use error::{Error, Result};
pub use msg::{
    Array, Constant, Field, FieldType, MessageDefinition, MessageId, MessageSpec, Primitive,
};
pub use value::{Duration, Time, Value, decode, decode_prefix};

/// The README's examples, run as doctests.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct ReadmeDoctests;
