This is kll-core 0.1.8 from crates.io. The firmware uses it through a workspace
patch until an updated crate is published.

The cached layer lookup uses a match with a guard and keeps the original
Rust 2021 edition. That replaces the unstable let chain, which current Rust
supports only in edition 2024. Cache hits and full searches retain the same
conditions.

Trigger and result guides store native enum bytes after a one-byte length.
Decode entries with unaligned reads instead of constructing aligned enum
slices from those byte offsets. The existing layout test checks the decoded
trigger and result sequences.
