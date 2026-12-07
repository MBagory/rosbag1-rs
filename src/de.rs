//! Decoding ROS 1 payloads with serde, following a [`MessageDefinition`].

use serde::de::value::{I32Deserializer, StrDeserializer, U32Deserializer};
use serde::de::{self, DeserializeSeed, IntoDeserializer, MapAccess, SeqAccess, Visitor};

use crate::msg::{Array, FieldType, MessageDefinition, MessageId, Primitive};
use crate::{Error, Result};

/// Deepest nesting of messages decoded, against recursive definitions; it fits the 2 MB
/// stack of a thread in a debug build, and ROS messages nest far less.
pub(crate) const MAX_DEPTH: usize = 32;
/// Most elements of an array whose elements take no bytes (`std_msgs/Empty[]`).
pub(crate) const MAX_EMPTY_ELEMENTS: usize = 65_536;

/// Reads a payload, every read checked against the bytes left.
#[derive(Debug)]
pub(crate) struct Cursor<'de> {
    data: &'de [u8],
    pos: usize,
}

impl<'de> Cursor<'de> {
    pub(crate) fn new(data: &'de [u8]) -> Self {
        Self { data, pos: 0 }
    }

    pub(crate) fn position(&self) -> usize {
        self.pos
    }

    pub(crate) fn remaining(&self) -> usize {
        self.data.len() - self.pos
    }

    pub(crate) fn error(&self, message: impl Into<String>) -> Error {
        Error::Decode {
            offset: self.pos,
            message: message.into(),
        }
    }

    pub(crate) fn take(&mut self, n: usize) -> Result<&'de [u8]> {
        if n > self.remaining() {
            return Err(self.error(format!("needs {n} bytes, {} left", self.remaining())));
        }
        let s = &self.data[self.pos..self.pos + n];
        self.pos += n;
        Ok(s)
    }

    pub(crate) fn array<const N: usize>(&mut self) -> Result<[u8; N]> {
        let mut a = [0; N];
        a.copy_from_slice(self.take(N)?);
        Ok(a)
    }

    pub(crate) fn u8(&mut self) -> Result<u8> {
        Ok(self.take(1)?[0])
    }
    pub(crate) fn u16(&mut self) -> Result<u16> {
        Ok(u16::from_le_bytes(self.array()?))
    }
    pub(crate) fn u32(&mut self) -> Result<u32> {
        Ok(u32::from_le_bytes(self.array()?))
    }
    pub(crate) fn u64(&mut self) -> Result<u64> {
        Ok(u64::from_le_bytes(self.array()?))
    }

    /// A `string`: a `uint32` length, then its bytes.
    pub(crate) fn bytes(&mut self) -> Result<&'de [u8]> {
        let n = self.u32()? as usize;
        self.take(n)
    }

    /// The element count of an array, checked against the bytes left.
    pub(crate) fn count(
        &mut self,
        def: &MessageDefinition,
        ty: FieldType,
        array: Array,
    ) -> Result<usize> {
        let n = match array {
            Array::Fixed(n) => n,
            Array::Variable => self.u32()? as usize,
        };
        let size = def.min_size_of(ty);
        if size == 0 && n > MAX_EMPTY_ELEMENTS {
            return Err(self.error(format!("{n} empty elements (at most {MAX_EMPTY_ELEMENTS})")));
        }
        if n.saturating_mul(size) > self.remaining() {
            return Err(self.error(format!(
                "{n} elements of at least {size} bytes, {} bytes left",
                self.remaining()
            )));
        }
        Ok(n)
    }
}

/// Deserializes a payload with serde, following a definition.
///
/// It describes itself: messages are maps from field names to values, `time` and
/// `duration` are maps of `secs` and `nsecs`, arrays are sequences, and `uint8[]` and
/// `char[]` are sequences of `u8`, or bytes when the visitor asks for bytes
/// (`deserialize_bytes`, as `serde_bytes` does). A `string` is a `str` when it is UTF-8,
/// bytes otherwise.
#[derive(Debug)]
pub struct Deserializer<'a, 'de> {
    def: &'a MessageDefinition,
    cursor: Cursor<'de>,
}

impl<'a, 'de> Deserializer<'a, 'de> {
    /// A deserializer of one payload of `def`'s root type.
    #[must_use]
    pub fn new(def: &'a MessageDefinition, payload: &'de [u8]) -> Self {
        Self {
            def,
            cursor: Cursor::new(payload),
        }
    }

    /// The bytes read so far.
    #[must_use]
    pub fn position(&self) -> usize {
        self.cursor.position()
    }

    /// Checks that the whole payload was read.
    ///
    /// # Errors
    ///
    /// [`Error::TrailingBytes`] when bytes are left.
    pub fn end(&self) -> Result<()> {
        match self.cursor.remaining() {
            0 => Ok(()),
            count => Err(Error::TrailingBytes { count }),
        }
    }

    fn node(&mut self, node: Node, depth: usize) -> NodeDe<'_, 'a, 'de> {
        NodeDe {
            de: self,
            node,
            depth,
        }
    }
}

/// Deserializes a payload of `def`'s root type, which must be read to its end.
///
/// ```
/// #[derive(serde::Deserialize)]
/// struct Text { data: String }
///
/// let def = rosbag1::MessageDefinition::parse("std_msgs/String", "string data\n")?;
/// let text: Text = rosbag1::from_slice(&def, b"\x02\0\0\0hi")?;
/// assert_eq!(text.data, "hi");
/// # Ok::<(), rosbag1::Error>(())
/// ```
///
/// # Errors
///
/// [`Error::Decode`] when the payload is shorter than the definition needs,
/// [`Error::TrailingBytes`] when bytes are left, [`Error::Custom`] when `T` rejects a value.
pub fn from_slice<'de, T: de::Deserialize<'de>>(
    def: &MessageDefinition,
    payload: &'de [u8],
) -> Result<T> {
    let mut de = Deserializer::new(def, payload);
    let value = T::deserialize(&mut de)?;
    de.end()?;
    Ok(value)
}

/// What a [`NodeDe`] deserializes.
#[derive(Clone, Copy)]
enum Node {
    Message(MessageId),
    Value(FieldType),
    Array(FieldType, Array),
}

impl Node {
    fn of(ty: FieldType, array: Option<Array>) -> Self {
        match (ty, array) {
            (ty, Some(a)) => Self::Array(ty, a),
            (FieldType::Message(id), None) => Self::Message(id),
            (ty, None) => Self::Value(ty),
        }
    }
}

struct NodeDe<'s, 'a, 'de> {
    de: &'s mut Deserializer<'a, 'de>,
    node: Node,
    depth: usize,
}

impl<'de> de::Deserializer<'de> for &mut Deserializer<'_, 'de> {
    type Error = Error;

    fn deserialize_any<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        let root = self.def.root_id();
        self.node(Node::Message(root), 0).deserialize_any(visitor)
    }

    fn deserialize_option<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        visitor.visit_some(self)
    }

    serde::forward_to_deserialize_any! {
        bool i8 i16 i32 i64 i128 u8 u16 u32 u64 u128 f32 f64 char str string bytes byte_buf
        unit unit_struct newtype_struct seq tuple tuple_struct map struct enum identifier
        ignored_any
    }
}

impl<'de> de::Deserializer<'de> for NodeDe<'_, '_, 'de> {
    type Error = Error;

    fn deserialize_any<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        let c = &mut self.de.cursor;
        match self.node {
            Node::Message(id) => {
                if self.depth >= MAX_DEPTH {
                    return Err(c.error(format!("messages nested deeper than {MAX_DEPTH}")));
                }
                let mut access = Fields {
                    de: self.de,
                    id,
                    next: 0,
                    depth: self.depth + 1,
                };
                let value = visitor.visit_map(&mut access)?;
                // Fields the visitor did not ask for are read all the same.
                while access
                    .next_key_seed(std::marker::PhantomData::<de::IgnoredAny>)?
                    .is_some()
                {
                    access.next_value::<de::IgnoredAny>()?;
                }
                Ok(value)
            }
            Node::Value(FieldType::Message(id)) => self
                .de
                .node(Node::Message(id), self.depth)
                .deserialize_any(visitor),
            Node::Value(FieldType::Primitive(p)) => match p {
                Primitive::Bool => visitor.visit_bool(c.u8()? != 0),
                Primitive::Int8 | Primitive::Byte => {
                    visitor.visit_i8(i8::from_le_bytes(c.array()?))
                }
                Primitive::UInt8 | Primitive::Char => visitor.visit_u8(c.u8()?),
                Primitive::Int16 => visitor.visit_i16(i16::from_le_bytes(c.array()?)),
                Primitive::UInt16 => visitor.visit_u16(c.u16()?),
                Primitive::Int32 => visitor.visit_i32(i32::from_le_bytes(c.array()?)),
                Primitive::UInt32 => visitor.visit_u32(c.u32()?),
                Primitive::Int64 => visitor.visit_i64(i64::from_le_bytes(c.array()?)),
                Primitive::UInt64 => visitor.visit_u64(c.u64()?),
                Primitive::Float32 => visitor.visit_f32(f32::from_le_bytes(c.array()?)),
                Primitive::Float64 => visitor.visit_f64(f64::from_le_bytes(c.array()?)),
                Primitive::String => {
                    let b = c.bytes()?;
                    match std::str::from_utf8(b) {
                        Ok(s) => visitor.visit_borrowed_str(s),
                        Err(_) => visitor.visit_borrowed_bytes(b),
                    }
                }
                Primitive::Time => {
                    let (secs, nsecs) = (c.u32()?, c.u32()?);
                    visitor.visit_map(Pair::new(
                        U32Deserializer::new(secs),
                        U32Deserializer::new(nsecs),
                    ))
                }
                Primitive::Duration => {
                    let (secs, nsecs) = (
                        i32::from_le_bytes(c.array()?),
                        i32::from_le_bytes(c.array()?),
                    );
                    visitor.visit_map(Pair::new(
                        I32Deserializer::new(secs),
                        I32Deserializer::new(nsecs),
                    ))
                }
            },
            Node::Array(ty, array) => {
                let left = c.count(self.de.def, ty, array)?;
                let mut access = Elements {
                    de: self.de,
                    ty,
                    left,
                    depth: self.depth,
                };
                let value = visitor.visit_seq(&mut access)?;
                while access.next_element::<de::IgnoredAny>()?.is_some() {}
                Ok(value)
            }
        }
    }

    fn deserialize_bytes<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        match self.node {
            Node::Array(FieldType::Primitive(p), array) if p.is_byte() => {
                let c = &mut self.de.cursor;
                let n = c.count(self.de.def, FieldType::Primitive(p), array)?;
                visitor.visit_borrowed_bytes(c.take(n)?)
            }
            _ => self.deserialize_any(visitor),
        }
    }

    fn deserialize_byte_buf<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        self.deserialize_bytes(visitor)
    }

    fn deserialize_option<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        visitor.visit_some(self)
    }

    serde::forward_to_deserialize_any! {
        bool i8 i16 i32 i64 i128 u8 u16 u32 u64 u128 f32 f64 char str string
        unit unit_struct newtype_struct seq tuple tuple_struct map struct enum identifier
        ignored_any
    }
}

/// The fields of a message, as a map.
struct Fields<'s, 'a, 'de> {
    de: &'s mut Deserializer<'a, 'de>,
    id: MessageId,
    next: usize,
    depth: usize,
}

impl<'de> MapAccess<'de> for Fields<'_, '_, 'de> {
    type Error = Error;

    fn next_key_seed<K: DeserializeSeed<'de>>(&mut self, seed: K) -> Result<Option<K::Value>> {
        let def = self.de.def;
        let Some(field) = def.get(self.id).fields.get(self.next) else {
            return Ok(None);
        };
        seed.deserialize(StrDeserializer::<Error>::new(&field.name))
            .map(Some)
    }

    fn next_value_seed<V: DeserializeSeed<'de>>(&mut self, seed: V) -> Result<V::Value> {
        let def = self.de.def;
        let field = &def.get(self.id).fields[self.next];
        self.next += 1;
        seed.deserialize(self.de.node(Node::of(field.ty, field.array), self.depth))
    }

    fn size_hint(&self) -> Option<usize> {
        Some(self.de.def.get(self.id).fields.len() - self.next)
    }
}

/// The elements of an array, as a sequence.
struct Elements<'s, 'a, 'de> {
    de: &'s mut Deserializer<'a, 'de>,
    ty: FieldType,
    left: usize,
    depth: usize,
}

impl<'de> SeqAccess<'de> for Elements<'_, '_, 'de> {
    type Error = Error;

    fn next_element_seed<T: DeserializeSeed<'de>>(&mut self, seed: T) -> Result<Option<T::Value>> {
        if self.left == 0 {
            return Ok(None);
        }
        self.left -= 1;
        seed.deserialize(self.de.node(Node::Value(self.ty), self.depth))
            .map(Some)
    }

    fn size_hint(&self) -> Option<usize> {
        Some(self.left)
    }
}

/// `time` and `duration`: `secs` and `nsecs`.
struct Pair<D> {
    values: [Option<D>; 2],
    next: usize,
}

impl<D> Pair<D> {
    fn new(secs: D, nsecs: D) -> Self {
        Self {
            values: [Some(secs), Some(nsecs)],
            next: 0,
        }
    }
}

impl<'de, D: de::Deserializer<'de, Error = Error>> MapAccess<'de> for Pair<D> {
    type Error = Error;

    fn next_key_seed<K: DeserializeSeed<'de>>(&mut self, seed: K) -> Result<Option<K::Value>> {
        let Some(key) = ["secs", "nsecs"].get(self.next) else {
            return Ok(None);
        };
        seed.deserialize(key.into_deserializer()).map(Some)
    }

    fn next_value_seed<V: DeserializeSeed<'de>>(&mut self, seed: V) -> Result<V::Value> {
        let value = self.values[self.next]
            .take()
            .ok_or_else(|| <Error as de::Error>::custom("value read twice"))?;
        self.next += 1;
        seed.deserialize(value)
    }
}
