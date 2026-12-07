//! Any bytes, read as a bag, with every message decoded by its connection's definition.
#![no_main]

use std::collections::HashMap;

use libfuzzer_sys::fuzz_target;
use rosbag1::bag::{Event, Reader};

fuzz_target!(|data: &[u8]| {
    let Ok(mut bag) = Reader::new(data) else { return };
    let mut defs = HashMap::new();
    while let Ok(Some(event)) = bag.next_event() {
        match event {
            Event::Connection(c) => {
                if let Ok(d) = rosbag1::MessageDefinition::parse(&c.type_name, &c.definition) {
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
});
