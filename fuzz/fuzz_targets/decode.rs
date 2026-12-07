//! A definition (the text up to the first NUL byte) and a payload (the rest).
#![no_main]

use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    let Some(nul) = data.iter().position(|&b| b == 0) else { return };
    let Ok(text) = std::str::from_utf8(&data[..nul]) else { return };
    let Ok(def) = rosbag1::MessageDefinition::parse("fuzz/Message", text) else { return };
    let payload = &data[nul + 1..];
    let _ = rosbag1::decode(&def, payload);
    let _ = rosbag1::from_slice::<serde::de::IgnoredAny>(&def, payload);
});
