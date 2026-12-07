use std::fmt;

/// The errors of this crate.
#[derive(Debug)]
#[non_exhaustive]
pub enum Error {
    /// Reading the bag failed.
    Io(std::io::Error),
    /// The file does not start with `#ROSBAG V2.0`.
    NotABag,
    /// A bag format other than 2.0 (`1.2` for bags written before ROS C Turtle).
    UnsupportedVersion(String),
    /// The file ends inside a record, or before the index its header points to: the
    /// recording was cut or the recorder stopped. Every record before `offset` was read.
    Truncated {
        /// Where the cut record starts.
        offset: u64,
    },
    /// A record of the bag cannot be read.
    Corrupt {
        /// Where the record starts.
        offset: u64,
        /// What is wrong.
        message: String,
    },
    /// A message definition cannot be parsed.
    Definition {
        /// The message type whose definition failed.
        type_name: String,
        /// What is wrong.
        message: String,
    },
    /// A payload does not match its definition.
    Decode {
        /// Where in the payload decoding failed.
        offset: usize,
        /// What is wrong.
        message: String,
    },
    /// A payload holds bytes after the last field of its definition.
    TrailingBytes {
        /// How many bytes are left.
        count: usize,
    },
    /// A serde visitor rejected a value.
    Custom(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "{e}"),
            Self::NotABag => f.write_str("not a ROS bag (no `#ROSBAG V2.0` line)"),
            Self::UnsupportedVersion(v) => write!(f, "bag format {v} is not supported (only 2.0)"),
            Self::Truncated { offset } => write!(f, "the bag is cut at byte {offset}"),
            Self::Corrupt { offset, message } => write!(f, "record at byte {offset}: {message}"),
            Self::Definition { type_name, message } => {
                write!(f, "definition of {type_name}: {message}")
            }
            Self::Decode { offset, message } => write!(f, "payload byte {offset}: {message}"),
            Self::TrailingBytes { count } => {
                write!(f, "{count} bytes left after the last field")
            }
            Self::Custom(message) => f.write_str(message),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) => Some(e),
            _ => None,
        }
    }
}

impl From<std::io::Error> for Error {
    fn from(e: std::io::Error) -> Self {
        Self::Io(e)
    }
}

impl serde::de::Error for Error {
    fn custom<T: fmt::Display>(msg: T) -> Self {
        Self::Custom(msg.to_string())
    }
}

/// The result type of this crate.
pub type Result<T, E = Error> = std::result::Result<T, E>;
