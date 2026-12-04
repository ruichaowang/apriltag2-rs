# Repository guidance

This crate ports the legacy AprilTags C++ detector's Tag36h11 path to Rust. Use
[the detector notes](docs/DETECTOR.md) to locate the relevant pipeline stage and
understand its ordering and floating-point constraints.

- Keep the library free of runtime dependencies. Image loading and dataset tools
  belong in tests, examples, or downstream projects.
- Preserve the packed grayscale API, the checked strided API, and the
  `TagDetection` tuple layout. Reuse a detector across frames to exercise its
  persistent scratch storage.
- Treat changes to traversal order, accumulation precision, and fused
  multiply-add operations as potential detection changes. For compatibility work,
  compare against the legacy C++ path on the same inputs and report which output
  fields were checked.
- Run `cargo test` after detector changes. The integration tests require the
  Git LFS fixtures under `tests/test-images/`.

Keep upstream attribution in [NOTICE.md](docs/NOTICE.md) and record public API
or behavior changes in [CHANGELOG.md](docs/CHANGELOG.md).
