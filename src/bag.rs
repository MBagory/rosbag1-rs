//! Reading ROS 1 bags (format 2.0) in file order, without their index.

use std::collections::HashMap;
use std::fs::File;
use std::io::{BufReader, Read};
use std::path::Path;

use crate::value::Time;
use crate::{Error, Result};

const MAGIC: &[u8] = b"#ROSBAG V";
const OP_MESSAGE: u8 = 0x02;
const OP_HEADER: u8 = 0x03;
const OP_CHUNK: u8 = 0x05;
const OP_CONNECTION: u8 = 0x07;
/// Most bytes reserved ahead for a decompressed chunk; it grows past this if it must.
const MAX_RESERVE: usize = 64 << 20;

/// The bag header record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct BagHeader {
    /// Where the index starts; 0 when the bag was never closed (a `.bag.active` file).
    pub index_pos: u64,
    /// Connections in the index.
    pub conn_count: u32,
    /// Chunks in the index.
    pub chunk_count: u32,
}

/// A connection: a topic with its message type, as one publisher recorded it.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Connection {
    /// Its id in the bag, which messages refer to.
    pub id: u32,
    /// The topic.
    pub topic: String,
    /// The message type, `package/Type`.
    pub type_name: String,
    /// The MD5 sum of the message type.
    pub md5sum: String,
    /// The full message definition, for [`MessageDefinition::parse`](crate::MessageDefinition::parse).
    pub definition: String,
    /// The node that published the topic, when recorded.
    pub callerid: Option<String>,
    /// Whether the topic was latched.
    pub latching: bool,
}

/// How a chunk is compressed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Compression {
    /// Not compressed.
    None,
    /// bzip2.
    Bz2,
    /// LZ4 frames.
    Lz4,
}

/// A message: its connection, receive time and serialized payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Message<'a> {
    /// The id of its [`Connection`].
    pub conn: u32,
    /// When the recorder received it.
    pub time: Time,
    /// The payload, for [`decode`](crate::decode) or [`from_slice`](crate::from_slice).
    pub data: &'a [u8],
}

/// What [`Reader::next_event`] reads.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Event<'a> {
    /// A connection seen for the first time; it comes before its messages.
    Connection(&'a Connection),
    /// The start of a chunk.
    Chunk(Compression),
    /// A message.
    Message(Message<'a>),
}

/// Reads a bag's records in file order, without its index, so that bags never closed
/// (`index_pos` 0, `.bag.active`) and cut bags read up to their last whole record.
///
/// ```no_run
/// let mut bag = rosbag1::bag::Reader::open("run.bag")?;
/// let mut defs = std::collections::HashMap::new();
/// while let Some(event) = bag.next_event()? {
///     match event {
///         rosbag1::bag::Event::Connection(c) => {
///             defs.insert(c.id, rosbag1::MessageDefinition::parse(&c.type_name, &c.definition)?);
///         }
///         rosbag1::bag::Event::Message(m) => {
///             let value = rosbag1::decode(&defs[&m.conn], m.data)?;
///             println!("{} {value:?}", m.time.nanos());
///         }
///         _ => {}
///     }
/// }
/// # Ok::<(), rosbag1::Error>(())
/// ```
#[derive(Debug)]
pub struct Reader<R> {
    r: R,
    /// The file offset of the next byte of `r`.
    pos: u64,
    header: BagHeader,
    connections: Vec<Connection>,
    by_id: HashMap<u32, usize>,
    /// The records of the current chunk, and where the next one starts.
    chunk: Vec<u8>,
    chunk_pos: usize,
    chunk_offset: u64,
    /// The last record read outside a chunk.
    record: Vec<u8>,
    done: bool,
}

impl Reader<BufReader<File>> {
    /// Opens a bag file.
    ///
    /// # Errors
    ///
    /// See [`Reader::new`].
    pub fn open(path: impl AsRef<Path>) -> Result<Self> {
        Self::new(BufReader::new(File::open(path)?))
    }
}

/// A record: its header fields and its data.
struct Record<'a> {
    fields: Fields<'a>,
    data: &'a [u8],
}

impl<'a> Record<'a> {
    fn field(&self, name: &str) -> Option<&'a [u8]> {
        self.fields
            .iter()
            .find(|(n, _)| *n == name.as_bytes())
            .map(|(_, v)| *v)
    }

    fn op(&self) -> Option<u8> {
        self.field("op").and_then(|v| v.first().copied())
    }

    fn u32(&self, name: &str) -> Result<u32, String> {
        self.field(name)
            .and_then(|v| v.try_into().ok())
            .map(u32::from_le_bytes)
            .ok_or_else(|| format!("no 4-byte `{name}` field"))
    }

    fn u64(&self, name: &str) -> Result<u64, String> {
        self.field(name)
            .and_then(|v| v.try_into().ok())
            .map(u64::from_le_bytes)
            .ok_or_else(|| format!("no 8-byte `{name}` field"))
    }
}

/// Splits `name=value` fields, each with a `u32` length.
/// Header fields: name, value.
type Fields<'a> = Vec<(&'a [u8], &'a [u8])>;

fn fields(mut b: &[u8]) -> Result<Fields<'_>, String> {
    let mut out = Vec::new();
    while !b.is_empty() {
        let (len, rest) = split_len(b).ok_or("field cut")?;
        let field = rest.get(..len).ok_or("field longer than its header")?;
        let eq = field
            .iter()
            .position(|&c| c == b'=')
            .ok_or("field without `=`")?;
        out.push((&field[..eq], &field[eq + 1..]));
        b = &rest[len..];
    }
    Ok(out)
}

fn split_len(b: &[u8]) -> Option<(usize, &[u8])> {
    let (len, rest) = b.split_first_chunk::<4>()?;
    Some((u32::from_le_bytes(*len) as usize, rest))
}

/// A whole record at the start of `b`, and its length.
fn record(b: &[u8]) -> Result<(Record<'_>, usize), String> {
    let (hlen, rest) = split_len(b).ok_or("record cut")?;
    let header = rest.get(..hlen).ok_or("record header cut")?;
    let (dlen, rest) = split_len(&rest[hlen..]).ok_or("record cut")?;
    let data = rest.get(..dlen).ok_or("record data cut")?;
    Ok((
        Record {
            fields: fields(header)?,
            data,
        },
        8 + hlen + dlen,
    ))
}

fn string(v: Option<&[u8]>) -> String {
    String::from_utf8_lossy(v.unwrap_or_default()).into_owned()
}

impl<R: Read> Reader<R> {
    /// Reads the format line and the bag header.
    ///
    /// # Errors
    ///
    /// [`Error::NotABag`], [`Error::UnsupportedVersion`], [`Error::Truncated`] or
    /// [`Error::Corrupt`] for a bag header that cannot be read, [`Error::Io`].
    pub fn new(mut r: R) -> Result<Self> {
        // `#ROSBAG V2.0\n`: 13 bytes, as for every version so far.
        let mut line = [0u8; 13];
        if let Err(e) = r.read_exact(&mut line) {
            return Err(match e.kind() {
                std::io::ErrorKind::UnexpectedEof => Error::NotABag,
                _ => e.into(),
            });
        }
        let version = line
            .strip_prefix(MAGIC)
            .and_then(|v| v.strip_suffix(b"\n"))
            .ok_or(Error::NotABag)?;
        if version != b"2.0" {
            return Err(Error::UnsupportedVersion(
                String::from_utf8_lossy(version).into_owned(),
            ));
        }
        let mut reader = Self {
            r,
            pos: line.len() as u64,
            header: BagHeader {
                index_pos: 0,
                conn_count: 0,
                chunk_count: 0,
            },
            connections: Vec::new(),
            by_id: HashMap::new(),
            chunk: Vec::new(),
            chunk_pos: 0,
            chunk_offset: 0,
            record: Vec::new(),
            done: false,
        };
        let offset = reader.pos;
        if !reader.read_record()? {
            return Err(Error::Truncated { offset });
        }
        let (rec, _) =
            record(&reader.record).map_err(|message| Error::Corrupt { offset, message })?;
        let corrupt = |message: String| Error::Corrupt { offset, message };
        if rec.op() != Some(OP_HEADER) {
            return Err(corrupt("the first record is not the bag header".into()));
        }
        reader.header = BagHeader {
            index_pos: rec.u64("index_pos").map_err(corrupt)?,
            conn_count: rec.u32("conn_count").map_err(corrupt)?,
            chunk_count: rec.u32("chunk_count").map_err(corrupt)?,
        };
        Ok(reader)
    }

    /// The bag header.
    #[must_use]
    pub fn header(&self) -> &BagHeader {
        &self.header
    }

    /// A connection read so far.
    #[must_use]
    pub fn connection(&self, id: u32) -> Option<&Connection> {
        self.by_id.get(&id).map(|&i| &self.connections[i])
    }

    /// The connections read so far.
    #[must_use]
    pub fn connections(&self) -> &[Connection] {
        &self.connections
    }

    /// Reads one whole record into `self.record`: `false` at the end of the file.
    fn read_record(&mut self) -> Result<bool> {
        self.record.clear();
        let offset = self.pos;
        let cut = Error::Truncated { offset };
        for _ in 0..2 {
            let start = self.record.len();
            let n = (&mut self.r).take(4).read_to_end(&mut self.record)?;
            if n == 0 && start == 0 {
                return Ok(false);
            }
            if n < 4 {
                return Err(cut);
            }
            let len = u32::from_le_bytes([
                self.record[start],
                self.record[start + 1],
                self.record[start + 2],
                self.record[start + 3],
            ]);
            // `take` reads what the file holds: a corrupt length does not allocate 4 GB.
            let got = (&mut self.r)
                .take(u64::from(len))
                .read_to_end(&mut self.record)?;
            if got < len as usize {
                return Err(cut);
            }
        }
        self.pos += self.record.len() as u64;
        Ok(true)
    }

    /// Reads the next event; `None` at the end of the bag.
    ///
    /// # Errors
    ///
    /// [`Error::Truncated`] when the file ends inside a record or before the index, after
    /// which the reader returns `None`; [`Error::Corrupt`] for a record that cannot be read;
    /// [`Error::Io`].
    pub fn next_event(&mut self) -> Result<Option<Event<'_>>> {
        loop {
            if self.done {
                return Ok(None);
            }
            let result = self.step();
            match result {
                Ok(Some(step)) => return Ok(Some(self.event(step))),
                Ok(None) => {}
                Err(e) => {
                    self.done = true;
                    return Err(e);
                }
            }
        }
    }

    /// Reads one record; `Some` when it makes an event.
    fn step(&mut self) -> Result<Option<Step>> {
        if self.chunk_pos < self.chunk.len() {
            let offset = self.chunk_offset;
            let (rec, len) = record(&self.chunk[self.chunk_pos..]).map_err(|m| Error::Corrupt {
                offset,
                message: format!("in chunk: {m}"),
            })?;
            let step = Self::inside(
                &rec,
                self.chunk_pos + len,
                &mut self.connections,
                &mut self.by_id,
            )
            .map_err(|m| Error::Corrupt {
                offset,
                message: format!("in chunk: {m}"),
            })?;
            self.chunk_pos += len;
            return Ok(step.map(Step::in_chunk));
        }
        let offset = self.pos;
        if !self.read_record()? {
            self.done = true;
            return if offset < self.header.index_pos {
                Err(Error::Truncated { offset })
            } else {
                Ok(None)
            };
        }
        let corrupt = |message: String| Error::Corrupt { offset, message };
        let (rec, _) = record(&self.record).map_err(corrupt)?;
        if rec.op() != Some(OP_CHUNK) {
            return Self::inside(&rec, 0, &mut self.connections, &mut self.by_id).map_err(corrupt);
        }
        let compression = match rec.field("compression") {
            Some(b"none") => Compression::None,
            Some(b"bz2") => Compression::Bz2,
            Some(b"lz4") => Compression::Lz4,
            other => return Err(corrupt(format!("chunk compression `{}`", string(other)))),
        };
        let size = rec.u32("size").map_err(corrupt)? as usize;
        // A chunk the recorder never finished has no data: for an uncompressed one, its
        // records follow at the top level; a compressed one cannot be read.
        if rec.data.is_empty() && compression != Compression::None {
            return Err(Error::Truncated { offset });
        }
        let mut chunk = std::mem::take(&mut self.chunk);
        chunk.clear();
        chunk.reserve(size.min(MAX_RESERVE));
        let decompressed = match compression {
            Compression::None => {
                chunk.extend_from_slice(rec.data);
                Ok(())
            }
            Compression::Bz2 => bzip2::read::BzDecoder::new(rec.data)
                .read_to_end(&mut chunk)
                .map(drop),
            Compression::Lz4 => lz4_flex::frame::FrameDecoder::new(rec.data)
                .read_to_end(&mut chunk)
                .map(drop),
        };
        if let Err(e) = decompressed {
            return Err(corrupt(format!("chunk does not decompress: {e}")));
        }
        if chunk.len() != size {
            return Err(corrupt(format!(
                "chunk holds {} bytes, its header says {size}",
                chunk.len()
            )));
        }
        self.chunk = chunk;
        self.chunk_pos = 0;
        self.chunk_offset = offset;
        Ok(Some(Step::Chunk(compression)))
    }

    /// A message or connection record; other records (index, chunk info) make no event.
    fn inside(
        rec: &Record<'_>,
        end: usize,
        connections: &mut Vec<Connection>,
        by_id: &mut HashMap<u32, usize>,
    ) -> Result<Option<Step>, String> {
        match rec.op() {
            Some(OP_MESSAGE) => {
                let time = rec.u64("time")?;
                Ok(Some(Step::Message {
                    conn: rec.u32("conn")?,
                    time: Time {
                        secs: time as u32,
                        nsecs: (time >> 32) as u32,
                    },
                    // The data ends the record.
                    data_end: end,
                    data_len: rec.data.len(),
                    in_chunk: false,
                }))
            }
            Some(OP_CONNECTION) => {
                let id = rec.u32("conn")?;
                if by_id.contains_key(&id) {
                    return Ok(None);
                }
                let h = Record {
                    fields: fields(rec.data)?,
                    data: &[],
                };
                let topic = h.field("topic").or(rec.field("topic"));
                connections.push(Connection {
                    id,
                    topic: string(topic),
                    type_name: string(h.field("type")),
                    md5sum: string(h.field("md5sum")),
                    definition: string(h.field("message_definition")),
                    callerid: h.field("callerid").map(|v| string(Some(v))),
                    latching: h.field("latching") == Some(b"1"),
                });
                by_id.insert(id, connections.len() - 1);
                Ok(Some(Step::Connection(connections.len() - 1)))
            }
            _ => Ok(None),
        }
    }

    fn event(&self, step: Step) -> Event<'_> {
        match step {
            Step::Connection(i) => Event::Connection(&self.connections[i]),
            Step::Chunk(c) => Event::Chunk(c),
            Step::Message {
                conn,
                time,
                data_end,
                data_len,
                in_chunk,
            } => {
                let data = if in_chunk {
                    &self.chunk[data_end - data_len..data_end]
                } else {
                    &self.record[self.record.len() - data_len..]
                };
                Event::Message(Message { conn, time, data })
            }
        }
    }
}

/// An event, before it borrows the reader.
#[derive(Clone, Copy)]
enum Step {
    Connection(usize),
    Chunk(Compression),
    Message {
        conn: u32,
        time: Time,
        data_end: usize,
        data_len: usize,
        in_chunk: bool,
    },
}

impl Step {
    fn in_chunk(self) -> Self {
        match self {
            Self::Message {
                conn,
                time,
                data_end,
                data_len,
                ..
            } => Self::Message {
                conn,
                time,
                data_end,
                data_len,
                in_chunk: true,
            },
            other => other,
        }
    }
}
