# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

- Upgrade crate to `edition = "2024"` and declare `rust-version = "1.100.1"`; add `[profile.dev.package.image] opt-level = 3` for faster local debug test decoding.
- Add checked detection of row-padded grayscale buffers with `detect(GrayImageView)`.
- Speed up edge grouping, gradient evaluation, cluster fitting preparation and decoding while retaining the existing tuple output of `detect_on_gray`.
- Apply bit-exact P0 structural optimizations: eliminate full-frame `fim_seg` copy before Gaussian filtering, const-ify the 3-tap `segSigma=0.8` Gaussian kernel, skip redundant per-frame zeroing of `tmin`/`tmax`/`mmin`/`mmax`, compact `UnionFindSimple`/`Edge`/`Clusters` indices to `u32`, and fast-skip isolated background pixels during cluster collection.
- Add bit-exact Safe ARM64 NEON implementations (`#[cfg(all(target_arch = "aarch64", target_feature = "neon"))]`, zero new features or runtime dependencies) for 3-tap horizontal Gaussian filtering, gradient magnitude/thresholding, and Tag36h11 Hamming decoding (with unique-match early exit).
- Add `examples/bench_accuracy.rs` for bit-exact accuracy and performance regression benchmarking against saved baselines.

## [0.1.0] - 2026-05-07

### Added
- Pure Rust AprilTag2 detector (Tag36h11 family, 587 tags)
- Complete detection pipeline: grayscale normalization, Gaussian smoothing, gradient computation, Union-Find edge clustering, line segment fitting, Gridder spatial indexing, quad search, adaptive bit decoding, overlap deduplication
- Integration tests with 589 real reference images from AprilRobotics/apriltag-imgs
- `AprilTag2Detector::new()` and `detect_on_gray()` public API
