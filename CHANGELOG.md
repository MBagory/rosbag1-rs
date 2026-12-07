# Changelog

All notable changes to this project are documented in this file.
The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [0.1.0] - 2026-12-08

### Added

- `MessageDefinition::parse`: ROS 1 message definitions, with their `MSG:` sections, constants and fixed and variable arrays.
- `from_slice` and `Deserializer`: payloads into any serde type; `decode` and `decode_prefix`: payloads into a `Value`.
- `bag::Reader`: bags 2.0 in file order, chunks uncompressed, bz2 or lz4, including bags never closed and cut bags.
- Test bags written by ROS Noetic, with the values ROS reads from them; fuzz targets.
- The Apache-2.0 license, contribution rules, CI.

[Unreleased]: https://github.com/MBagory/rosbag1-rs/compare/v0.1.0...HEAD
[0.1.0]: https://github.com/MBagory/rosbag1-rs/releases/tag/v0.1.0
