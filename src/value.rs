//! A decoded message as a tree of values.

use serde::ser::{SerializeMap, Serializer};
use serde::{Deserialize, Serialize};

use crate::de::{Cursor, MAX_DEPTH};
use crate::msg::{FieldType, MessageDefinition, MessageId, Primitive};
use crate::{Error, Result};

/// A `time`: seconds and nanoseconds since the Unix epoch (or since boot, in simulation).
#[derive(
    Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize,
)]
pub struct Time {
    /// Seconds.
    pub secs: u32,
    /// Nanoseconds.
    pub nsecs: u32,
}

impl Time {
    /// The time in nanoseconds.
    #[must_use]
    pub fn nanos(self) -> u64 {
        u64::from(self.secs) * 1_000_000_000 + u64::from(self.nsecs)
    }
}

/// A `duration`: seconds and nanoseconds, each signed.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Duration {
    /// Seconds.
    pub secs: i32,
    /// Nanoseconds.
    pub nsecs: i32,
}

impl Duration {
    /// The duration in nanoseconds.
    #[must_use]
    pub fn nanos(self) -> i64 {
        i64::from(self.secs) * 1_000_000_000 + i64::from(self.nsecs)
    }
}

/// A decoded value. `byte` decodes as [`I8`](Self::I8) and `char` as [`U8`](Self::U8),
/// as ROS 1 defines them.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum Value {
    /// `bool`.
    Bool(bool),
    /// `int8`, `byte`.
    I8(i8),
    /// `uint8`, `char`.
    U8(u8),
    /// `int16`.
    I16(i16),
    /// `uint16`.
    U16(u16),
    /// `int32`.
    I32(i32),
    /// `uint32`.
    U32(u32),
    /// `int64`.
    I64(i64),
    /// `uint64`.
    U64(u64),
    /// `float32`.
    F32(f32),
    /// `float64`.
    F64(f64),
    /// `string`; bytes that are not UTF-8 are replaced by U+FFFD.
    String(String),
    /// `time`.
    Time(Time),
    /// `duration`.
    Duration(Duration),
    /// `uint8[]`, `char[]` and their fixed-size forms.
    Bytes(Vec<u8>),
    /// Any other array.
    Array(Vec<Value>),
    /// A message: its fields in wire order.
    Message(Vec<(String, Value)>),
}

impl Value {
    /// The field `name` of a message.
    #[must_use]
    pub fn get(&self, name: &str) -> Option<&Value> {
        match self {
            Self::Message(fields) => fields.iter().find(|(n, _)| n == name).map(|(_, v)| v),
            _ => None,
        }
    }
}

/// Serializes as the [`Deserializer`](crate::Deserializer) presents values: messages,
/// `time` and `duration` as maps, bytes as a sequence of numbers.
impl Serialize for Value {
    fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        match self {
            Self::Bool(v) => s.serialize_bool(*v),
            Self::I8(v) => s.serialize_i8(*v),
            Self::U8(v) => s.serialize_u8(*v),
            Self::I16(v) => s.serialize_i16(*v),
            Self::U16(v) => s.serialize_u16(*v),
            Self::I32(v) => s.serialize_i32(*v),
            Self::U32(v) => s.serialize_u32(*v),
            Self::I64(v) => s.serialize_i64(*v),
            Self::U64(v) => s.serialize_u64(*v),
            Self::F32(v) => s.serialize_f32(*v),
            Self::F64(v) => s.serialize_f64(*v),
            Self::String(v) => s.serialize_str(v),
            Self::Time(v) => v.serialize(s),
            Self::Duration(v) => v.serialize(s),
            Self::Bytes(v) => s.collect_seq(v),
            Self::Array(v) => s.collect_seq(v),
            Self::Message(fields) => {
                let mut map = s.serialize_map(Some(fields.len()))?;
                for (name, value) in fields {
                    map.serialize_entry(name, value)?;
                }
                map.end()
            }
        }
    }
}

/// Decodes a payload of `def`'s root type, which must be read to its end.
///
/// ```
/// let def = rosbag1::MessageDefinition::parse("std_msgs/String", "string data\n")?;
/// let value = rosbag1::decode(&def, b"\x02\0\0\0hi")?;
/// assert_eq!(value.get("data"), Some(&rosbag1::Value::String("hi".into())));
/// # Ok::<(), rosbag1::Error>(())
/// ```
///
/// # Errors
///
/// [`Error::Decode`] when the payload is shorter than the definition needs,
/// [`Error::TrailingBytes`] when bytes are left.
pub fn decode(def: &MessageDefinition, payload: &[u8]) -> Result<Value> {
    let (value, used) = decode_prefix(def, payload)?;
    match payload.len() - used {
        0 => Ok(value),
        count => Err(Error::TrailingBytes { count }),
    }
}

/// Decodes the start of a payload, and returns how many bytes it took.
///
/// # Errors
///
/// [`Error::Decode`] when the payload is shorter than the definition needs.
pub fn decode_prefix(def: &MessageDefinition, payload: &[u8]) -> Result<(Value, usize)> {
    let mut c = Cursor::new(payload);
    let value = message(def, def.root_id(), &mut c, 0)?;
    Ok((value, c.position()))
}

fn message(
    def: &MessageDefinition,
    id: MessageId,
    c: &mut Cursor<'_>,
    depth: usize,
) -> Result<Value> {
    if depth >= MAX_DEPTH {
        return Err(c.error(format!("messages nested deeper than {MAX_DEPTH}")));
    }
    let spec = def.get(id);
    let mut fields = Vec::with_capacity(spec.fields.len());
    for f in &spec.fields {
        let v = match f.array {
            None => one(def, f.ty, c, depth)?,
            Some(array) => {
                let n = c.count(def, f.ty, array)?;
                match f.ty {
                    FieldType::Primitive(p) if p.is_byte() => Value::Bytes(c.take(n)?.to_vec()),
                    ty => Value::Array(
                        (0..n)
                            .map(|_| one(def, ty, c, depth))
                            .collect::<Result<_>>()?,
                    ),
                }
            }
        };
        fields.push((f.name.clone(), v));
    }
    Ok(Value::Message(fields))
}

fn one(def: &MessageDefinition, ty: FieldType, c: &mut Cursor<'_>, depth: usize) -> Result<Value> {
    let p = match ty {
        FieldType::Message(id) => return message(def, id, c, depth + 1),
        FieldType::Primitive(p) => p,
    };
    Ok(match p {
        Primitive::Bool => Value::Bool(c.u8()? != 0),
        Primitive::Int8 | Primitive::Byte => Value::I8(i8::from_le_bytes(c.array()?)),
        Primitive::UInt8 | Primitive::Char => Value::U8(c.u8()?),
        Primitive::Int16 => Value::I16(i16::from_le_bytes(c.array()?)),
        Primitive::UInt16 => Value::U16(c.u16()?),
        Primitive::Int32 => Value::I32(i32::from_le_bytes(c.array()?)),
        Primitive::UInt32 => Value::U32(c.u32()?),
        Primitive::Int64 => Value::I64(i64::from_le_bytes(c.array()?)),
        Primitive::UInt64 => Value::U64(c.u64()?),
        Primitive::Float32 => Value::F32(f32::from_le_bytes(c.array()?)),
        Primitive::Float64 => Value::F64(f64::from_le_bytes(c.array()?)),
        Primitive::String => Value::String(String::from_utf8_lossy(c.bytes()?).into_owned()),
        Primitive::Time => Value::Time(Time {
            secs: c.u32()?,
            nsecs: c.u32()?,
        }),
        Primitive::Duration => Value::Duration(Duration {
            secs: i32::from_le_bytes(c.array()?),
            nsecs: i32::from_le_bytes(c.array()?),
        }),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn def(text: &str) -> MessageDefinition {
        MessageDefinition::parse("t/T", text).unwrap()
    }

    #[test]
    fn short_payloads_and_huge_counts_fail_without_allocating() {
        let d = def("float64[] v\n");
        assert!(matches!(
            decode(&d, &[0xff, 0xff, 0xff, 0xff]),
            Err(Error::Decode { offset: 4, .. })
        ));
        assert!(matches!(decode(&d, &[1, 0, 0]), Err(Error::Decode { .. })));
        assert!(matches!(
            decode(&d, &[0, 0, 0, 0, 9]),
            Err(Error::TrailingBytes { count: 1 })
        ));
        assert_eq!(decode_prefix(&d, &[0, 0, 0, 0, 9]).unwrap().1, 4);
        let s = def("string s\n");
        assert!(decode(&s, &[0xff, 0xff, 0xff, 0x7f, b'a']).is_err());
    }

    #[test]
    fn empty_elements_and_recursion_are_bounded() {
        let text = "Empty[] e\n================================================================================\nMSG: t/Empty\n";
        let d = def(text);
        assert_eq!(
            decode(&d, &[3, 0, 0, 0])
                .unwrap()
                .get("e")
                .map(|v| matches!(v, Value::Array(a) if a.len() == 3)),
            Some(true)
        );
        assert!(decode(&d, &[0xff, 0xff, 0xff, 0xff]).is_err());
        // A node with one child, nested deeper than MAX_DEPTH.
        let d = def("T[] children\n");
        let payload: Vec<u8> = std::iter::repeat_n([1, 0, 0, 0], 200).flatten().collect();
        assert!(decode(&d, &payload).is_err());
        assert!(crate::from_slice::<serde::de::IgnoredAny>(&d, &payload).is_err());
    }

    #[test]
    fn time_duration_and_bytes() {
        let d = def("time t\nduration d\nuint8[2] q\nchar[] c\nbyte b\n");
        let p = [
            1,
            0,
            0,
            0,
            2,
            0,
            0,
            0,
            0xff,
            0xff,
            0xff,
            0xff,
            0,
            0xca,
            0x9a,
            0x3b - 1,
            9,
            8,
            1,
            0,
            0,
            0,
            7,
            0x80,
        ];
        let v = decode(&d, &p).unwrap();
        assert_eq!(v.get("t"), Some(&Value::Time(Time { secs: 1, nsecs: 2 })));
        assert_eq!(
            v.get("d")
                .map(|d| matches!(d, Value::Duration(d) if d.secs == -1)),
            Some(true)
        );
        assert_eq!(v.get("q"), Some(&Value::Bytes(vec![9, 8])));
        assert_eq!(v.get("c"), Some(&Value::Bytes(vec![7])));
        assert_eq!(v.get("b"), Some(&Value::I8(-128)));
    }
}
