//! Bags written by ROS Noetic (`scripts/generate.sh`), read back and compared with the values
//! ROS's own deserializer gave, plus hand-built edge cases.

use std::collections::HashMap;
use std::path::Path;

use rosbag1::bag::{Event, Reader};
use rosbag1::{Error, MessageDefinition, Time, Value};
use serde::Deserialize;
use serde_json::{Value as Json, json};

/// What a bag holds, read with this crate.
#[derive(Debug, Default)]
struct Read {
    /// As the generator writes them: topic, type, callerid, latching, time, value.
    rows: Vec<Json>,
    /// How reading ended: `None` at the end of the bag.
    end: Option<Error>,
}

/// A value as the generator writes it: times and durations in nanoseconds, bytes as numbers.
fn to_json(v: &Value) -> Json {
    match v {
        Value::Bool(b) => json!(b),
        Value::I8(n) => json!(n),
        Value::U8(n) => json!(n),
        Value::I16(n) => json!(n),
        Value::U16(n) => json!(n),
        Value::I32(n) => json!(n),
        Value::U32(n) => json!(n),
        Value::I64(n) => json!(n),
        Value::U64(n) => json!(n),
        Value::F32(n) => json!(f64::from(*n)),
        Value::F64(n) => json!(n),
        Value::String(s) => json!(s),
        Value::Time(t) => json!(t.nanos()),
        Value::Duration(d) => json!(d.nanos()),
        Value::Bytes(b) => json!(b),
        Value::Array(a) => Json::Array(a.iter().map(to_json).collect()),
        Value::Message(fields) => Json::Object(
            fields
                .iter()
                .map(|(k, v)| (k.clone(), to_json(v)))
                .collect(),
        ),
        other => panic!("unexpected value {other:?}"),
    }
}

fn read(bytes: &[u8]) -> Read {
    let mut out = Read::default();
    let mut bag = match Reader::new(bytes) {
        Ok(bag) => bag,
        Err(e) => {
            out.end = Some(e);
            return out;
        }
    };
    // Per connection: its definition, and the row fields it gives.
    let mut conns: HashMap<u32, (MessageDefinition, Json)> = HashMap::new();
    loop {
        let event = match bag.next_event() {
            Ok(Some(e)) => e,
            Ok(None) => break,
            Err(e) => {
                out.end = Some(e);
                break;
            }
        };
        match event {
            Event::Connection(c) => {
                let def =
                    MessageDefinition::parse(&c.type_name, &c.definition).expect("definition");
                let row = json!({"topic": c.topic, "type": c.type_name, "callerid": c.callerid, "latching": c.latching});
                conns.insert(c.id, (def, row));
            }
            Event::Message(m) => {
                let (def, row) = &conns[&m.conn];
                let value = rosbag1::decode(def, m.data).expect("decode");
                // The serde path sees the same values.
                let via_serde: Json = rosbag1::from_slice(def, m.data).expect("serde");
                assert_eq!(via_serde, serde_json::to_value(&value).expect("json"));
                let mut row = row.clone();
                row["time_ns"] = json!(m.time.nanos());
                row["value"] = to_json(&value);
                out.rows.push(row);
            }
            _ => {}
        }
    }
    out
}

fn data(name: &str) -> Vec<u8> {
    std::fs::read(
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("tests/data")
            .join(name),
    )
    .expect(name)
}

fn expected(name: &str) -> Vec<Json> {
    serde_json::from_slice(&data(name)).expect(name)
}

#[test]
fn every_message_matches_ros() {
    for (bag, json) in [
        ("types.bag", "types.expected.json"),
        ("types-bz2.bag", "types.expected.json"),
        ("types-lz4.bag", "types.expected.json"),
        ("recorded.bag", "recorded.expected.json"),
    ] {
        let read = read(&data(bag));
        assert!(read.end.is_none(), "{bag}: {:?}", read.end);
        assert_eq!(read.rows, expected(json), "{bag}");
    }
}

#[test]
fn a_killed_recorder_leaves_a_readable_bag() {
    let read = read(&data("crashed.bag.active"));
    assert_eq!(read.rows, expected("crashed.expected.json"));
    assert!(
        matches!(read.end, None | Some(Error::Truncated { .. })),
        "{:?}",
        read.end
    );
    let bytes = data("crashed.bag.active");
    let bag = Reader::new(&bytes[..]).expect("header");
    assert_eq!(bag.header().index_pos, 0);
}

#[test]
fn an_empty_bag_has_no_events() {
    let bytes = data("empty.bag");
    let mut bag = Reader::new(&bytes[..]).expect("header");
    assert!(bag.next_event().expect("read").is_none());
}

#[test]
fn messages_deserialize_into_structs() {
    #[derive(Deserialize)]
    struct Header {
        seq: u32,
        stamp: Time,
        frame_id: String,
    }
    #[derive(Deserialize)]
    struct Vector3 {
        z: f64,
    }
    // A subset of sensor_msgs/Imu: the fields left out are read all the same.
    #[derive(Deserialize)]
    struct Imu {
        header: Header,
        linear_acceleration: Vector3,
        orientation_covariance: [f64; 9],
    }
    let bytes = data("types.bag");
    let mut bag = Reader::new(&bytes[..]).expect("header");
    let mut def = None;
    while let Some(event) = bag.next_event().expect("read") {
        match event {
            Event::Connection(c) if c.topic == "/imu" => {
                def = Some(
                    MessageDefinition::parse(&c.type_name, &c.definition).expect("definition"),
                );
            }
            Event::Message(m) if def.is_some() => {
                let imu: Imu =
                    rosbag1::from_slice(def.as_ref().expect("def"), m.data).expect("imu");
                assert_eq!(
                    (imu.header.seq, imu.header.frame_id.as_str()),
                    (7, "imu_link")
                );
                assert_eq!(
                    imu.header.stamp,
                    Time {
                        secs: 1_700_000_000,
                        nsecs: 123_456_789
                    }
                );
                assert!((imu.linear_acceleration.z - 9.806_65).abs() < f64::EPSILON);
                assert!((imu.orientation_covariance[8] - 0.08).abs() < 1e-12);
                return;
            }
            _ => {}
        }
    }
    panic!("no /imu message");
}

#[test]
fn a_cut_bag_reads_up_to_the_cut() {
    for name in ["types.bag", "types-lz4.bag", "recorded.bag"] {
        let bytes = data(name);
        let full = read(&bytes).rows;
        for len in (0..bytes.len()).step_by(37) {
            let cut = read(&bytes[..len]);
            assert!(full.starts_with(&cut.rows), "{name} cut at {len}");
            match cut.end {
                Some(Error::Truncated { .. } | Error::NotABag) => {}
                // Cut inside the index, at a record boundary: every message was read.
                None if cut.rows == full => {}
                other => panic!("{name} cut at {len}: {other:?}"),
            }
        }
    }
}

#[test]
fn corrupt_bytes_never_panic() {
    for name in ["types.bag", "types-bz2.bag", "types-lz4.bag"] {
        let bytes = data(name);
        for i in (0..bytes.len()).step_by(13) {
            let mut b = bytes.clone();
            b[i] ^= 0xa5;
            let Ok(mut bag) = Reader::new(&b[..]) else {
                continue;
            };
            let mut defs = HashMap::new();
            while let Ok(Some(event)) = bag.next_event() {
                match event {
                    Event::Connection(c) => {
                        if let Ok(d) = MessageDefinition::parse(&c.type_name, &c.definition) {
                            defs.insert(c.id, d);
                        }
                    }
                    Event::Message(m) => {
                        if let Some(d) = defs.get(&m.conn) {
                            let _ = rosbag1::decode(d, m.data);
                            let _ = rosbag1::from_slice::<serde::de::IgnoredAny>(d, m.data);
                        }
                    }
                    _ => {}
                }
            }
        }
    }
}

/// A record: header fields, then data.
fn record(fields: &[(&str, &[u8])], data: &[u8]) -> Vec<u8> {
    let mut header = Vec::new();
    for (name, value) in fields {
        header.extend_from_slice(&((name.len() + 1 + value.len()) as u32).to_le_bytes());
        header.extend_from_slice(name.as_bytes());
        header.push(b'=');
        header.extend_from_slice(value);
    }
    let mut r = (header.len() as u32).to_le_bytes().to_vec();
    r.extend_from_slice(&header);
    r.extend_from_slice(&(data.len() as u32).to_le_bytes());
    r.extend_from_slice(data);
    r
}

fn bag_header(index_pos: u64) -> Vec<u8> {
    let mut b = b"#ROSBAG V2.0\n".to_vec();
    b.extend(record(
        &[
            ("op", &[3]),
            ("index_pos", &index_pos.to_le_bytes()),
            ("conn_count", &[0; 4]),
            ("chunk_count", &[0; 4]),
        ],
        &[],
    ));
    b
}

fn connection(id: u32, topic: &str, type_name: &str, definition: &str) -> Vec<u8> {
    let fields = record(
        &[
            ("topic", topic.as_bytes()),
            ("type", type_name.as_bytes()),
            ("md5sum", b"*"),
            ("message_definition", definition.as_bytes()),
        ],
        &[],
    );
    // The connection header is the data of the record: drop the empty header and data lengths.
    let data = &fields[4..fields.len() - 4];
    record(
        &[
            ("op", &[7]),
            ("conn", &id.to_le_bytes()),
            ("topic", topic.as_bytes()),
        ],
        data,
    )
}

fn message(conn: u32, secs: u32, payload: &[u8]) -> Vec<u8> {
    let time = u64::from(secs).to_le_bytes();
    record(
        &[("op", &[2]), ("conn", &conn.to_le_bytes()), ("time", &time)],
        payload,
    )
}

#[test]
fn two_types_on_one_topic_stay_apart() {
    let mut chunk = connection(0, "/mixed", "std_msgs/String", "string data\n");
    chunk.extend(connection(1, "/mixed", "std_msgs/UInt32", "uint32 data\n"));
    chunk.extend(message(0, 1, b"\x02\0\0\0hi"));
    chunk.extend(message(1, 2, &7u32.to_le_bytes()));
    let mut bag = bag_header(0);
    bag.extend(record(
        &[
            ("op", &[5]),
            ("compression", b"none"),
            ("size", &(chunk.len() as u32).to_le_bytes()),
        ],
        &chunk,
    ));
    let read = read(&bag);
    assert!(read.end.is_none(), "{:?}", read.end);
    let values: Vec<_> = read
        .rows
        .iter()
        .map(|r| (r["type"].clone(), r["value"]["data"].clone()))
        .collect();
    assert_eq!(
        values,
        [
            (json!("std_msgs/String"), json!("hi")),
            (json!("std_msgs/UInt32"), json!(7))
        ]
    );
}

#[test]
fn bad_files_are_reported() {
    assert!(
        matches!(Reader::new(&b"#ROSBAG V1.2\n"[..]), Err(Error::UnsupportedVersion(v)) if v == "1.2")
    );
    assert!(matches!(
        Reader::new(&b"\x89HDF\r\n"[..]),
        Err(Error::NotABag)
    ));
    let mut bag = bag_header(0);
    bag.extend(record(
        &[("op", &[5]), ("compression", b"zstd"), ("size", &[0; 4])],
        b"x",
    ));
    let mut r = Reader::new(&bag[..]).expect("header");
    assert!(matches!(r.next_event(), Err(Error::Corrupt { .. })));
    assert!(r.next_event().expect("done").is_none());
    // The index is past the end: the bag was cut.
    let r = read(&bag_header(10_000));
    assert!(
        matches!(r.end, Some(Error::Truncated { .. })),
        "{:?}",
        r.end
    );
}
