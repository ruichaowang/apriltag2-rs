# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- Standalone, non-published C++ parity harness under `tools/cpp-parity/` (excluded from the root workspace and `cargo publish`, zero OpenCV dependency) that builds an external legacy Kaess AprilTags C++ checkout (`APRILTAG_CPP_REF_DIR` / `--cpp-ref-dir`) in a temporary target directory and runs full-field black-box checks (IDs, all 4 corners, cyclic corner-order shifts, center, Hamming distance, perimeter, and output order), Stage 0→9 white-box differential probing (`--stages`), and a 24-case synthetic boundary suite (`synthetic`).
- Opt-in `parity-probe` Cargo feature (`default = []`) exposing `#[doc(hidden)]` Stage 0→9 probe capture for `tools/cpp-parity` without affecting default builds, public API, or ARM64 NEON paths.
- Unit tests locking negative/non-finite `Gridder::add` rejection, `mod2pi_fast`/`Edge::edge_cost` bit-exact equivalence, `CompactEdge` packing/migration, and the `width > 4096` wide-edge fallback path.

### Changed
- Optimize Step 4/5 union-find memory layout and cache locality in pure Safe Rust: assign monotonic compact active-pixel IDs (`0..n_active`) via a 2-row rolling buffer, split union-find into hot 8-byte `UfNode` and cold 16-byte `RangeStats` AoS arrays, pack neighbor edges into 4-byte `CompactEdge(u32)` with seamless 8-byte fallback when `width > 4096` or a source active ID exceeds `1,048,575` (`n_active > 1,048,576`), avoid `mod2pi` divisions in the `[-2π, 2π]` fast path and `Edge::edge_cost` angle folding (retaining `theta_err / MAX_EDGE_COST` quantization) plus Step 5 integer division via incremental row tracking, and shrink cluster slot storage to active-pixel cardinality; verified bit-exact (`0` diff) against the 594-case `bench_accuracy` baseline.

### Fixed
- Reject negative and non-finite coordinates in `Gridder::add` before casting to `usize`, preventing saturation into cell `(0, 0)` and matching legacy C++ `Gridder::add`.
- Match legacy C++ `GrayModel::interpolate` double-precision associativity (`v[2] * x as f64 * y as f64` instead of computing `x * y` in `f32` first).
- Verified 100.0000% bit-exact parity (`594/594` cases, `1177/1177` detections, `0.0 px` max corner/center/perimeter error) against the pre-change `0.2.0-rc.3` `bench_accuracy` baseline.

## [0.2.0-rc.3]

### Added
- Opt-in candidate-level bilinear re-read: `AprilTag2Detector::with_reread_near_miss(true)` / `set_reread_near_miss(true)` (default `false` keeps the existing detection path bit-exact). The primary decode still uses the 12-bit lookup index; only when it misses is the dictionary minimum Hamming distance scanned, and candidates at distance `2..=4` are re-sampled with bilinear interpolation on the same quad grid and accepted only with Hamming distance `<= 1`; accepted detections share the existing corner ordering and step-9 deduplication. `last_reread_stats()` returns `RereadStats` with triggered/recovered counts.
- `tag36h11_code(tag_id)` returns the Tag36h11 36-bit code for verification and rendering tools.

### Changed
- Add sparse union-find reset using the previous frame's active pixel list and collect clusters from that list directly.
- Replace the `Gridder` cell vectors with a flat intrusive chained index and dirty-cell reset, preserving per-cell LIFO traversal order.
- Stream the 3-tap Gaussian filter through a 3-row ring buffer and add a bit-exact ARM64 NEON vertical kernel.
- Add a shared `LazyLock` 12-bit pigeonhole CSR lookup index (`TagLookup12`) over the 587 Tag36h11 codes for O(1) candidate retrieval with exact popcount validation; the linear NEON/scalar decoders remain as fallback.

## [0.2.0-rc.2]

### Changed
- Align public API with the structured `TagDetection` and `PixelPoint` types (`tag_id`, `corners`, `center`, `hamming: u8`, `perimeter_px`, `PixelPoint::to_tuple` / `From<(f32, f32)>`).
- Disable runtime `APTAGS_LOG` / `APTAGS_TIMING` environment-variable logging in the detector core.
- Guard `detect_on_gray` against invalid dimensions, size overflow, and short buffers so reused scratch buffers (`fim_orig`) are never partially overwritten or polluted.
- Eliminate per-frame full-frame zeroing of `fim_theta` and restrict `fim_mag` zeroing to the 1px outer border (full zeroing only for `< 3px` dimensions), checking neighbor `mag >= MIN_MAG` before reading `theta` in `calc_edges`.
- Add `UnionFindSimple::connect_roots` for `merge_edges` to reuse already-resolved representatives without changing tie-break merge direction.
- Skip the 36 interior grid cells during Step 8 white/black border model sampling while preserving border traversal and floating-point accumulation order.
- Enforce `unwrap_used = "deny"` and `expect_used = "deny"` via `[lints.clippy]` in `Cargo.toml`.

## [0.2.0-rc.1]

- Upgrade crate to `edition = "2024"` and declare `rust-version = "1.100.1"`; add `[profile.dev.package.image] opt-level = 3` for faster local debug test decoding.
- Add checked detection of row-padded grayscale buffers with `detect(GrayImageView)`.
- Speed up edge grouping, gradient evaluation, cluster fitting preparation and decoding.
- Apply bit-exact P0 structural optimizations: eliminate full-frame `fim_seg` copy before Gaussian filtering, const-ify the 3-tap `segSigma=0.8` Gaussian kernel, skip redundant per-frame zeroing of `tmin`/`tmax`/`mmin`/`mmax`, compact `UnionFindSimple`/`Edge`/`Clusters` indices to `u32`, and fast-skip isolated background pixels during cluster collection.
- Add bit-exact Safe ARM64 NEON implementations (`#[cfg(all(target_arch = "aarch64", target_feature = "neon"))]`, zero new features or runtime dependencies) for 3-tap horizontal Gaussian filtering, gradient magnitude/thresholding, and Tag36h11 Hamming decoding (with unique-match early exit).
- Add `examples/bench_accuracy.rs` for bit-exact accuracy and performance regression benchmarking against saved baselines.

## [0.1.0] - 2026-05-07

### Added
- Pure Rust AprilTag2 detector (Tag36h11 family, 587 tags)
- Complete detection pipeline: grayscale normalization, Gaussian smoothing, gradient computation, Union-Find edge clustering, line segment fitting, Gridder spatial indexing, quad search, adaptive bit decoding, overlap deduplication
- Integration tests with 589 real reference images from AprilRobotics/apriltag-imgs
- `AprilTag2Detector::new()` and `detect_on_gray()` public API
