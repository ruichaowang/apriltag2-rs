# `cpp-parity` — Legacy AprilTags C++ vs `apriltag2-rs` Differential Harness

Standalone, non-published parity tool for comparing `apriltag2-rs` against the
legacy Michael Kaess (MIT CSAIL) AprilTags C++ implementation
(`https://people.csail.mit.edu/kaess/apriltags/`, `LGPL-2.1`).

This crate is excluded from the root Cargo workspace and from `cargo publish`
(`Cargo.toml` `[workspace] exclude` and `[package] exclude`) so the main
`apriltag2-rs` crate remains pure Rust with zero runtime dependencies and no
C/C++ build requirement.

## What It Checks

1. **Black-box detection parity**:
   - `tag_id` multiset and order (both returned order and pre-sort discovery order)
   - 4 corner coordinates (exact index match and cyclic rotation shift detection)
   - `center`, `hamming`, and `perimeter_px`
2. **Stage 0→9 white-box differential probing (`--stages`)**:
   - Stage 0: normalized grayscale input `fim_orig`
   - Stage 1: 3×3 Gaussian-filtered image `fim_seg` (exact bit diffs + max abs error)
   - Stage 2: active gradient pixels (`mag >= 0.004`), `mag`, and `theta`
   - Stage 3/4: edge buckets, edge hash, active union-find clusters
   - Stage 5: fitted line segments (`x0, y0, x1, y1, theta, length`)
   - Stage 6: `Gridder` parent-child links
   - Stage 7: candidate quads (`points[4]`, `perimeter`)
   - Stage 8: pre-decode 36-bit `tag_code` candidates & accepted detections
   - Stage 9: post-deduplication output (pre-sort and sorted by `tag_id`)
   - Reports the **first diverging stage** per image.
3. **Synthetic boundary suite (`synthetic`)**:
   - Small image dimensions (`2×2`, `2×16`, `16×2`, `3×3`)
   - Non-zero row stride (packed vs padded)
   - Top/left border-clipped tags (exercises `(int)(p + 0.5)` vs `round()`)
   - Rotated/scaled tags (including 45° corner-order boundary)
   - Low-contrast threshold neighborhoods and overlapping multi-tag cases

## How the C++ Reference Is Built (No OpenCV Required)

The harness never modifies the external C++ reference directory. On startup it
copies the core `.cpp`/`.h` files into a temporary build directory under
`target/`, applies minimal non-algorithmic preprocessing:

- strips `#include <opencv...>` and isolates OpenCV-only `TagDetection` methods
  (`getRelativeTransform` / `draw`, unused by `extractTags`)
- disables `#define STABLE_H` so `Homography33` uses its pure header-only Eigen
  `JacobiSVD` path
- replaces `const cv::Mat&` input with a stride-aware `GrayImage { data, width, height, stride }`
- suppresses debug `printf` statements if present in local forks
- writes a build `manifest.json` recording compiler version, flags, and file hashes

Requirements: a C++17 compiler (`c++` / `clang++` / `g++`) and header-only
Eigen (either bundled under `<cpp-ref-dir>/eigen` or on the system include path).

## Usage

Point `APRILTAG_CPP_REF_DIR` (or `--cpp-ref-dir`) at a local checkout of the
legacy Kaess AprilTags C++ source tree:

```bash
# Compare a single image or directory (black-box + Stage 0→9 white-box)
APRILTAG_CPP_REF_DIR=/path/to/apriltags-cpp \
  cargo +1.100.1 run --release --manifest-path tools/cpp-parity/Cargo.toml -- \
  compare --input tests/test-images --fp-contract on --opt O2 --stages

# Compare with strict IEEE-754 non-contracted C++ FP semantics
APRILTAG_CPP_REF_DIR=/path/to/apriltags-cpp \
  cargo +1.100.1 run --release --manifest-path tools/cpp-parity/Cargo.toml -- \
  compare --input tests/test-images --fp-contract off --opt O2 --stages

# Run the built-in synthetic boundary suite
APRILTAG_CPP_REF_DIR=/path/to/apriltags-cpp \
  cargo +1.100.1 run --release --manifest-path tools/cpp-parity/Cargo.toml -- \
  synthetic --fp-contract on --opt O2 --stages
```

## Verified Findings

- **Stage 0→2 exactness on uniform borders**: On uniform-background synthetic
  cases (including rotated and multi-scale tags), `fim_orig`, `fim_seg`, and
  active `mag`/`theta` match with `0` bit differences.
- **Legacy C++ `Gaussian.cpp` border offset bug**: On images with non-uniform
  borders (including `10x10` raw tag images and full-resolution camera frames),
  Stage 1 immediately isolates the upstream C++ check `(aoff + i) >= (alen + j)`
  (missing `+ aoff`), which skips horizontal smoothing on the left 2 columns
  and right 1 column for all rows `y >= 1`.
- **FP contraction sensitivity**: Running with `--fp-contract on` vs
  `--fp-contract off` quantifies how FMA contraction affects Stage 4/5
  thresholds and corner coordinates; `--fp-contract on` aligns closely with the
  Rust implementation.
- **24-case synthetic boundary suite (`--fp-contract on --opt O2 --stages`)**:
  Reproduces small-dimension Gaussian borders (`2x2`, `2x16`, `16x2`),
  border-clipped Step 8 rounding (`(int)(p + 0.5)` vs `round()`), non-zero
  stride invariance, output ordering differences, and first-diverging-stage
  attribution across Stages 1/4/5/6.

## Licensing & Attribution

The legacy AprilTags C++ library is distributed under **GNU LGPL-2.1**
(`https://people.csail.mit.edu/kaess/apriltags/`). No upstream C++ source code
is vendored in this repository; users supply their own checkout via
`APRILTAG_CPP_REF_DIR` / `--cpp-ref-dir`.
