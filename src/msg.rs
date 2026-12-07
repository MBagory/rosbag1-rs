//! ROS 1 message definitions: the `message_definition` of a bag connection, or an MCAP
//! `ros1msg` schema.

use std::collections::HashMap;

use crate::{Error, Result};

/// A builtin type of the ROS 1 message format.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Primitive {
    /// `bool`, one byte.
    Bool,
    /// `int8`.
    Int8,
    /// `uint8`.
    UInt8,
    /// `int16`.
    Int16,
    /// `uint16`.
    UInt16,
    /// `int32`.
    Int32,
    /// `uint32`.
    UInt32,
    /// `int64`.
    Int64,
    /// `uint64`.
    UInt64,
    /// `float32`.
    Float32,
    /// `float64`.
    Float64,
    /// `string`: a `uint32` length and its bytes.
    String,
    /// `time`: `uint32` seconds and nanoseconds.
    Time,
    /// `duration`: `int32` seconds and nanoseconds.
    Duration,
    /// `byte`: an `int8`, under its deprecated name.
    Byte,
    /// `char`: a `uint8`, under its deprecated name.
    Char,
}

impl Primitive {
    /// Parses a builtin type name.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Self> {
        Some(match name {
            "bool" => Self::Bool,
            "int8" => Self::Int8,
            "uint8" => Self::UInt8,
            "int16" => Self::Int16,
            "uint16" => Self::UInt16,
            "int32" => Self::Int32,
            "uint32" => Self::UInt32,
            "int64" => Self::Int64,
            "uint64" => Self::UInt64,
            "float32" => Self::Float32,
            "float64" => Self::Float64,
            "string" => Self::String,
            "time" => Self::Time,
            "duration" => Self::Duration,
            "byte" => Self::Byte,
            "char" => Self::Char,
            _ => return None,
        })
    }

    /// Its size on the wire: the fixed size, or the length prefix of a `string`.
    #[must_use]
    pub fn size(self) -> usize {
        match self {
            Self::Bool | Self::Int8 | Self::UInt8 | Self::Byte | Self::Char => 1,
            Self::Int16 | Self::UInt16 => 2,
            Self::Int32 | Self::UInt32 | Self::Float32 | Self::String => 4,
            Self::Int64 | Self::UInt64 | Self::Float64 | Self::Time | Self::Duration => 8,
        }
    }

    /// Whether an array of this type is a byte array (`uint8[]` and `char[]`).
    #[must_use]
    pub fn is_byte(self) -> bool {
        matches!(self, Self::UInt8 | Self::Char)
    }
}

/// The index of a message type in a [`MessageDefinition`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MessageId(pub(crate) usize);

/// The type of a field, or of the elements of an array field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FieldType {
    /// A builtin type.
    Primitive(Primitive),
    /// A message type of the same definition.
    Message(MessageId),
}

/// The length of an array field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Array {
    /// `T[]`: a `uint32` count, then the elements.
    Variable,
    /// `T[N]`: exactly `N` elements, no count.
    Fixed(usize),
}

/// A field of a message type.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Field {
    /// Its name.
    pub name: String,
    /// Its type, or the type of its elements.
    pub ty: FieldType,
    /// `Some` for an array.
    pub array: Option<Array>,
}

/// A constant of a message type: in the definition only, never on the wire.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Constant {
    /// Its type.
    pub ty: Primitive,
    /// Its name.
    pub name: String,
    /// Its value as written. A `string` constant's value is the rest of the line, `#` included.
    pub value: String,
}

/// A message type of a definition.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct MessageSpec {
    /// Its full name, `package/Type`.
    pub name: String,
    /// Its fields, in wire order.
    pub fields: Vec<Field>,
    /// Its constants.
    pub constants: Vec<Constant>,
}

/// A message type with every type it uses, parsed from its full definition.
///
/// ```
/// let text = "Header header\nfloat64 x\n\
///     ================================================================================\n\
///     MSG: std_msgs/Header\nuint32 seq\ntime stamp\nstring frame_id\n";
/// let def = rosbag1::MessageDefinition::parse("demo/Reading", text)?;
/// assert_eq!(def.root().fields.len(), 2);
/// # Ok::<(), rosbag1::Error>(())
/// ```
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MessageDefinition {
    /// The root type first, then the types it uses.
    messages: Vec<MessageSpec>,
    /// The fewest bytes each type takes on the wire.
    min_sizes: Vec<usize>,
}

/// A field or constant line, before its type is resolved.
enum Line {
    Field { ty: String, name: String },
    Constant(Constant),
}

impl MessageDefinition {
    /// Parses the full definition of `type_name`: its own fields, then a `MSG: package/Type`
    /// section per type it uses, each after a line of `=`.
    ///
    /// # Errors
    ///
    /// [`Error::Definition`] for a line that is neither a field nor a constant, or a type
    /// the definition uses but does not define.
    pub fn parse(type_name: &str, text: &str) -> Result<Self> {
        let err = |message: String| Error::Definition {
            type_name: type_name.to_string(),
            message,
        };
        // Sections: (name, lines), the root first.
        let mut sections: Vec<(String, Vec<&str>)> = vec![(type_name.to_string(), Vec::new())];
        let mut expect_name = false;
        for line in text.lines() {
            let trimmed = line.trim();
            if trimmed.len() >= 3 && trimmed.bytes().all(|b| b == b'=') {
                expect_name = true;
            } else if expect_name {
                if trimmed.is_empty() {
                    continue;
                }
                let name = trimmed.strip_prefix("MSG:").ok_or_else(|| {
                    err(format!(
                        "expected `MSG: <type>` after `===`, got `{trimmed}`"
                    ))
                })?;
                sections.push((name.trim().to_string(), Vec::new()));
                expect_name = false;
            } else if let Some(section) = sections.last_mut() {
                section.1.push(line);
            }
        }
        // The first section of a name wins.
        let mut by_name: HashMap<&str, usize> = HashMap::new();
        for (i, (name, _)) in sections.iter().enumerate() {
            by_name.entry(name.as_str()).or_insert(i);
        }

        // Parse the sections the root reaches, in order of discovery.
        let mut ids: HashMap<usize, usize> = HashMap::from([(0, 0)]);
        let mut order = vec![0];
        let mut messages = Vec::new();
        let mut next = 0;
        while next < order.len() {
            let (name, lines) = &sections[order[next]];
            let package = name.split_once('/').map_or("", |(p, _)| p);
            let mut spec = MessageSpec {
                name: name.clone(),
                fields: Vec::new(),
                constants: Vec::new(),
            };
            for line in lines {
                match parse_line(line).map_err(|m| err(format!("{name}: {m}")))? {
                    None => {}
                    Some(Line::Constant(c)) => spec.constants.push(c),
                    Some(Line::Field { ty, name: field }) => {
                        let (base, array) =
                            split_array(&ty).map_err(|m| err(format!("{name}: {m}")))?;
                        let ty = if let Some(p) = Primitive::from_name(base) {
                            FieldType::Primitive(p)
                        } else {
                            let full = resolve(base, &ty, package);
                            let &section = by_name.get(full.as_str()).ok_or_else(|| {
                                err(format!(
                                    "no definition for {full} (field `{field}` of {name})"
                                ))
                            })?;
                            let id = *ids.entry(section).or_insert_with(|| {
                                order.push(section);
                                order.len() - 1
                            });
                            FieldType::Message(MessageId(id))
                        };
                        spec.fields.push(Field {
                            name: field,
                            ty,
                            array,
                        });
                    }
                }
            }
            messages.push(spec);
            next += 1;
        }
        let mut def = Self {
            min_sizes: vec![0; messages.len()],
            messages,
        };
        def.min_sizes = (0..def.messages.len())
            .map(|i| def.min_size(MessageId(i), &mut vec![false; def.messages.len()]))
            .collect();
        Ok(def)
    }

    /// The type the definition is for.
    #[must_use]
    pub fn root(&self) -> &MessageSpec {
        &self.messages[0]
    }

    /// The id of [`root`](Self::root).
    #[must_use]
    pub fn root_id(&self) -> MessageId {
        MessageId(0)
    }

    /// A message type of this definition.
    #[must_use]
    pub fn get(&self, id: MessageId) -> &MessageSpec {
        &self.messages[id.0]
    }

    /// Every message type of this definition, the root first.
    #[must_use]
    pub fn messages(&self) -> &[MessageSpec] {
        &self.messages
    }

    /// The fewest bytes a value of `ty` takes on the wire.
    pub(crate) fn min_size_of(&self, ty: FieldType) -> usize {
        match ty {
            FieldType::Primitive(p) => p.size(),
            FieldType::Message(id) => self.min_sizes[id.0],
        }
    }

    fn min_size(&self, id: MessageId, visiting: &mut Vec<bool>) -> usize {
        if visiting[id.0] {
            return 0;
        }
        visiting[id.0] = true;
        let mut total = 0usize;
        for f in &self.messages[id.0].fields {
            let one = match f.ty {
                FieldType::Primitive(p) => p.size(),
                FieldType::Message(m) => self.min_size(m, visiting),
            };
            total = total.saturating_add(match f.array {
                None => one,
                Some(Array::Variable) => 4,
                Some(Array::Fixed(n)) => one.saturating_mul(n),
            });
        }
        visiting[id.0] = false;
        total
    }
}

/// A field or constant, or `None` for a blank or comment line.
fn parse_line(line: &str) -> Result<Option<Line>, String> {
    let clean = line.split('#').next().unwrap_or("").trim();
    if clean.is_empty() {
        return Ok(None);
    }
    let (ty, rest) = clean
        .split_once(char::is_whitespace)
        .ok_or_else(|| format!("`{clean}` has no field name"))?;
    if clean.contains('=') {
        let prim = Primitive::from_name(ty).ok_or_else(|| format!("constant of type {ty}"))?;
        // A string constant's value is the rest of the original line, `#` included.
        let (name, value) = if prim == Primitive::String {
            let after_type = line.trim_start()[ty.len()..].trim_start();
            after_type.split_once('=').unwrap_or((after_type, ""))
        } else {
            rest.split_once('=').unwrap_or((rest, ""))
        };
        return Ok(Some(Line::Constant(Constant {
            ty: prim,
            name: name.trim().to_string(),
            value: value.trim().to_string(),
        })));
    }
    let name = rest.trim();
    if name.split_whitespace().count() != 1 {
        return Err(format!("`{clean}` is not `<type> <name>`"));
    }
    Ok(Some(Line::Field {
        ty: ty.to_string(),
        name: name.to_string(),
    }))
}

/// `T[]`, `T[N]` or `T` → the base type and the array length.
fn split_array(ty: &str) -> Result<(&str, Option<Array>), String> {
    let Some((base, rest)) = ty.split_once('[') else {
        return Ok((ty, None));
    };
    let len = rest
        .strip_suffix(']')
        .ok_or_else(|| format!("bad array type {ty}"))?;
    if len.is_empty() {
        return Ok((base, Some(Array::Variable)));
    }
    let n = len
        .parse()
        .map_err(|_| format!("bad array length in {ty}"))?;
    Ok((base, Some(Array::Fixed(n))))
}

/// The full name of a message type, as ROS 1 resolves it: `Header` is `std_msgs/Header`,
/// and a type without a package is in the package of the message that uses it.
fn resolve(base: &str, written: &str, package: &str) -> String {
    if written == "Header" {
        "std_msgs/Header".to_string()
    } else if base.contains('/') || package.is_empty() {
        base.to_string()
    } else {
        format!("{package}/{base}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SEP: &str =
        "================================================================================";

    #[test]
    fn fields_constants_and_dependencies() {
        let text = format!(
            "Header header # the header\nint8 NEG=-3\nstring TEXT=a # not a comment = still\n\
             Inner[2] pair\nInner[] many\nuint8[] blob\nstd_msgs/Empty nothing\n\n\
             {SEP}\nMSG: std_msgs/Header\nuint32 seq\ntime stamp\nstring frame_id\n\
             {SEP}\nMSG: pkg/Inner\nfloat64 x\n{SEP}\nMSG: std_msgs/Empty\n"
        );
        let def = MessageDefinition::parse("pkg/Outer", &text).unwrap();
        let root = def.root();
        assert_eq!(root.name, "pkg/Outer");
        assert_eq!(
            root.constants,
            [
                Constant {
                    ty: Primitive::Int8,
                    name: "NEG".into(),
                    value: "-3".into()
                },
                Constant {
                    ty: Primitive::String,
                    name: "TEXT".into(),
                    value: "a # not a comment = still".into()
                },
            ]
        );
        let names: Vec<_> = root.fields.iter().map(|f| f.name.as_str()).collect();
        assert_eq!(names, ["header", "pair", "many", "blob", "nothing"]);
        let FieldType::Message(header) = root.fields[0].ty else {
            panic!()
        };
        assert_eq!(def.get(header).name, "std_msgs/Header");
        assert_eq!(root.fields[1].array, Some(Array::Fixed(2)));
        assert_eq!(root.fields[2].array, Some(Array::Variable));
        let FieldType::Message(empty) = root.fields[4].ty else {
            panic!()
        };
        assert!(def.get(empty).fields.is_empty());
        // header 4 + 8 + 4, pair 2 × 8, many 4, blob 4, nothing 0.
        assert_eq!(
            def.min_size_of(FieldType::Message(def.root_id())),
            16 + 16 + 4 + 4
        );
    }

    #[test]
    fn missing_and_bad_definitions() {
        let e = MessageDefinition::parse("a/B", "Other x\n").unwrap_err();
        assert!(e.to_string().contains("no definition for a/Other"), "{e}");
        assert!(MessageDefinition::parse("a/B", "float64\n").is_err());
        assert!(MessageDefinition::parse("a/B", "float64[x] v\n").is_err());
        assert!(MessageDefinition::parse("a/B", "float64 a b\n").is_err());
        assert!(MessageDefinition::parse("a/B", &format!("{SEP}\nnot a header\n")).is_err());
    }

    #[test]
    fn recursive_types_parse() {
        let text = format!("Node[] children\n{SEP}\nMSG: t/Node\nNode[] children\n");
        let def = MessageDefinition::parse("t/Node", &text).unwrap();
        // The root and its own section are one type.
        assert_eq!(def.messages().len(), 1);
    }
}
