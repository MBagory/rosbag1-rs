# Contributing to rosbag1-rs

Thank you for your interest! Be kind: see the [Code of Conduct](CODE_OF_CONDUCT.md). For anything bigger than a small fix, open an issue first.

## Development

```sh
cargo fmt --all
cargo clippy --all-targets -- -D warnings
cargo test
cargo doc --no-deps
cargo deny check
```

- No `unsafe` code (forbidden by the crate's lints), no `unwrap`, `todo!` or `dbg!` outside tests; clippy's pedantic lints stay clean.
- No input panics: every length read from a bag or a payload is checked against the bytes present before it is used.
- Every public item is documented, with an example when it helps; examples are doctests.
- No dependency without a reason in the pull request, only permissively licensed ones (`deny.toml`), and no C.
- The minimum supported Rust version is 1.85 (`rust-version` in `Cargo.toml`, `clippy.toml`); raising it is a minor version bump, noted in `CHANGELOG.md`.

## Test bags

`tests/data/` is written by ROS Noetic, never by hand: `scripts/generate.sh` runs `scripts/generate.py` in the `ros:noetic-ros-base` Docker image. It writes each bag with ROS's own `rosbag` (Python writer and C++ recorder), and each `*.expected.json` with ROS's own deserializer. The recorded bags differ at every run: commit them together with their expected values.

A case that ROS's tools cannot write (two message types on one topic, a bad record) is a hand-built bag in `tests/bags.rs`.

## Fuzzing

```sh
cargo +nightly fuzz run bag      # any bytes as a bag
cargo +nightly fuzz run decode   # a definition, a NUL byte, then a payload
```

A crash found by the fuzzer becomes a test.

## Pull requests

- One change per pull request, with its tests.
- Update `CHANGELOG.md` (Unreleased).
- Contributions are licensed under the [Apache License 2.0](LICENSE), as its section 5 states.

## Continuous integration

- `CI` runs on every push to `main`, every pull request, and weekly: fmt, clippy, tests, docs and `cargo package` on Linux, macOS and Windows; tests on the minimum Rust version; spell check; link check; `cargo deny`; and [zizmor](https://docs.zizmor.sh) on the workflows.
- `Fuzz` runs each fuzz target for 2 minutes on every pull request and 30 minutes weekly.
- Workflows follow these rules, checked by zizmor: actions pinned to a full commit SHA (with the version in a comment; Dependabot updates both), no token permissions by default and the fewest per job, `persist-credentials: false` on every checkout, a timeout on every job.
- `Scorecard` runs the [OpenSSF Scorecard](https://scorecard.dev) on `main` and weekly.

## Releases

1. Move the `Unreleased` entries of `CHANGELOG.md` under `## [X.Y.Z] - YYYY-MM-DD`, add its link at the bottom, and set `version` in `Cargo.toml` (and `version`, `date-released` in `CITATION.cff`).
2. Commit on `main`, wait for CI, then push the tag: `git tag -s vX.Y.Z -m vX.Y.Z && git push origin vX.Y.Z`.
3. The `Release` workflow checks that the tag matches `Cargo.toml` and the changelog, runs the tests and `cargo package`, and creates the GitHub release with that changelog section as notes.
4. **crates.io:** publish the first version by hand (`cargo publish`), then set up [trusted publishing](https://crates.io/docs/trusted-publishing) for this repository and workflow (`release.yml`, environment `crates-io`) and set the repository variable `PUBLISH_CRATES_IO` to `true`: later releases are published by the workflow, with no stored token.
