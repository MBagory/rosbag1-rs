# rosbag1-rs

[![CI](https://github.com/MBagory/rosbag1-rs/actions/workflows/ci.yml/badge.svg)](https://github.com/MBagory/rosbag1-rs/actions/workflows/ci.yml)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)
[![OpenSSF Scorecard](https://api.scorecard.dev/projects/github.com/MBagory/rosbag1-rs/badge)](https://scorecard.dev/viewer/?uri=github.com/MBagory/rosbag1-rs)
[![MSRV](https://img.shields.io/badge/rust-1.85%2B-orange.svg)](Cargo.toml)

Reads ROS 1 bags and decodes ROS 1 messages in Rust, from the message definitions the bag carries, with serde.

- **Messages:** any ROS 1 message type, read from its definition at runtime: the `message_definition` of a bag connection, or an MCAP `ros1msg` schema. No generated code and no ROS installation.
- **serde:** decode into your own structs, `serde_json::Value`, or any serde type; or into this crate's `Value` tree.
- **Bags:** format 2.0, chunks uncompressed, bz2 or lz4, read in file order without the index. Bags never closed (`.bag.active`, a recorder that crashed) and cut bags read up to their last whole record.
- **Untrusted input:** no `unsafe`, no C, and no input panics. Lengths are checked against the bytes present before anything is allocated, and nesting is bounded.

## Usage

```toml
[dependencies]
rosbag1 = { git = "https://github.com/MBagory/rosbag1-rs" }
```

Read a bag and decode its messages:

```rust,no_run
use std::collections::HashMap;
use rosbag1::bag::{Event, Reader};

let mut bag = Reader::open("run.bag")?;
let mut defs = HashMap::new();
while let Some(event) = bag.next_event()? {
    match event {
        Event::Connection(c) => {
            defs.insert(c.id, rosbag1::MessageDefinition::parse(&c.type_name, &c.definition)?);
        }
        Event::Message(m) => {
            let value = rosbag1::decode(&defs[&m.conn], m.data)?;
            println!("{} {:?}", m.time.nanos(), value.get("header"));
        }
        _ => {}
    }
}
# Ok::<(), rosbag1::Error>(())
```

Deserialize into a struct that names only the fields it needs:

```rust
#[derive(serde::Deserialize)]
struct Header {
    seq: u32,
    stamp: rosbag1::Time,
    frame_id: String,
}

let def = rosbag1::MessageDefinition::parse("std_msgs/Header", "uint32 seq\ntime stamp\nstring frame_id\n")?;
let payload = [7, 0, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0, 3, 0, 0, 0, b'm', b'a', b'p'];
let header: Header = rosbag1::from_slice(&def, &payload)?;
assert_eq!((header.seq, header.stamp.secs, header.frame_id.as_str()), (7, 1, "map"));
# Ok::<(), rosbag1::Error>(())
```

## How values map

| ROS 1 | `Value` | serde |
| --- | --- | --- |
| `bool`, `int8`…`uint64`, `float32`, `float64` | `Bool`, `I8`…`U64`, `F32`, `F64` | the same Rust types |
| `byte`, `char` | `I8`, `U8` | `i8`, `u8` |
| `string` | `String` | `str` (bytes when not UTF-8) |
| `time`, `duration` | `Time`, `Duration` | a map of `secs` and `nsecs` |
| `uint8[]`, `char[]` (and `[N]`) | `Bytes` | a sequence of `u8`, or bytes for `deserialize_bytes` |
| other arrays | `Array` | a sequence |
| a message | `Message` (fields in order) | a map of field names |

## Errors

`Reader::next_event` returns `Error::Truncated` when the file ends inside a record, or before the index its header points to, after reading every record before the cut. `decode` and `from_slice` return `Error::TrailingBytes` when a payload holds more than its definition.

## Accuracy

`tests/data/` holds bags written by ROS Noetic (`scripts/generate.sh`), with the values ROS's own deserializer reads from them:

- every builtin type, array kind and extreme value, and 10 common message types (Imu, JointState, TFMessage, DiagnosticArray, NavSatFix, Marker, Log, Image, String, Empty), uncompressed, bz2 and lz4;
- a recording by `rosbag record` (lz4, 16 KB chunks) and one by a recorder killed while recording;
- an empty bag.

Every message matches exactly. Tests also read these bags cut every 37 bytes, and about 10,000 copies with a corrupted byte, and CI fuzzes the bag reader and the decoder.

## License

[Apache License 2.0](LICENSE). Contributions are accepted under the same license (section 5 of the license).
