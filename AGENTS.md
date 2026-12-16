# Repository guidance

This crate ports the legacy AprilTags C++ detector's Tag36h11 path to Rust. Use
[the detector notes](docs/DETECTOR.md) to locate the relevant pipeline stage and
understand its ordering and floating-point constraints.

- Keep the library free of runtime dependencies. Image loading and dataset tools
  belong in tests, examples, or downstream projects.
- Target Rust `rust-version = "1.100.1"` and `edition = "2024"`. ARM64 NEON
  paths are gated strictly with `#[cfg(all(target_arch = "aarch64", target_feature = "neon"))]`
  without adding Cargo features.
- Preserve the packed grayscale API (`detect_on_gray`), the checked strided API
  (`detect(GrayImageView)`), and the structured `TagDetection` / `PixelPoint`
  layout. Reuse a detector across frames to exercise its persistent scratch
  storage.
- Treat changes to traversal order, accumulation precision, and fused
  multiply-add operations as potential detection changes. For compatibility work,
  compare against the legacy C++ path on the same inputs and report which output
  fields were checked.
- Run `cargo test` after detector changes. The integration tests require the
  Git LFS fixtures under `tests/test-images/`. `Cargo.toml` sets
  `[profile.dev.package.image] opt-level = 3` only to speed up local debug PNG
  decoding during tests; it has no effect on downstream release builds.
- Use `examples/bench_accuracy.rs` for bit-exact regression and timing checks:
  - Record a baseline:
    `cargo run --release --locked --example bench_accuracy -- --dump-baseline /tmp/baseline.txt`
  - Compare against a baseline and require bit-exact output:
    `cargo run --release --locked --example bench_accuracy -- --compare-baseline /tmp/baseline.txt --assert-bit-exact`

Keep upstream attribution in [NOTICE.md](docs/NOTICE.md) and record public API
or behavior changes in [CHANGELOG.md](docs/CHANGELOG.md).
