# Detector internals

The detector in [src/lib.rs](../src/lib.rs) supports the 587 codes in the
Tag36h11 family. Its reference is the legacy AprilTags C++
`TagDetector::extractTags(gray)` path.

## From grayscale pixels to tag IDs

1. Normalize grayscale bytes and smooth the image with a separable Gaussian filter.
2. Compute gradient magnitudes and directions, then cluster neighboring edge
   pixels with union-find.
3. Fit weighted line segments to the clusters. Use the spatial grid to find
   neighboring segments and search for closed loops of four edges.
4. Sample the original grayscale image using bilinear interpolation of the
   candidate corners. Fit local black and white intensity models to threshold
   the sampled bits, then compare the code and its rotations against Tag36h11.
   For accepted codes, solve the homography to orient the reported corners.
5. Resolve overlapping detections and return results sorted by tag ID.

The port mirrors selected C++ numeric details, including where operations use
single-precision products, wider accumulators, and fused multiply-add.
Component order can also affect candidate processing and overlap resolution.
Changes to these details should be checked against the legacy implementation
using the same input frames.

## What the performance changes save

| Stage | Previous implementation | Current implementation |
| --- | --- | --- |
| Gradient direction | Evaluated `atan2` for every interior pixel. | Computes magnitude as before and evaluates `atan2` only when the pixel reaches the edge threshold. Flat and weak-gradient regions skip the angle calculation. |
| Edge ordering | Collected edges in one vector and stably sorted the whole vector by cost before union-find. | Uses a 2-row rolling buffer to assign compact active-pixel IDs (`0..n_active`), splits union-find state into hot 8-byte `UfNode` (`parent`, `size`) and cold 16-byte `RangeStats` (`tmin`, `tmax`, `mmin`, `mmax`), packs edges into 4-byte `CompactEdge(u32)` (`(aid_a << 12) | delta`, falling back seamlessly to 8-byte `Edge` when `width > 4096` or a source active ID exceeds `1,048,575`, i.e., `n_active > 1,048,576`), and avoids `mod2pi` division in the `[-2π, 2π]` fast path and `edge_cost` angle folding while retaining the quantization division `theta_err / MAX_EDGE_COST` for exact `f32` bit parity. Edges are appended directly into 101 integer-cost buckets and merged from low to high cost in pixel scan order. |
| Cluster collection | Looked up a `BTreeMap` entry for each retained pixel and grew a separate point vector per cluster. | Indexes reusable cluster slots by compact active-pixel ID (`O(n_clusters)` reset) and reserves ranges in a contiguous point buffer using incremental row tracking instead of per-pixel integer division. Only cluster ranges are sorted by original pixel root before fitting, and each cluster keeps its original pixel order. |
| Tag decoding | Rotated the observed bit pattern inside the loop over all 587 reference codes. | Computes the three rotated forms once per candidate, then queries a shared `LazyLock` 12-bit pigeonhole CSR index (`TagLookup12`) over the 587 reference codes. The index buckets codes by their low 12 bits and middle 12 bits, validates bucket hits with an exact popcount check, and preserves the lowest-Hamming/id/rotation order. The linear NEON/scalar decoders remain as fallback when the lookup index is not built. |
| Corner orientation | Solved a 9×9 Jacobi eigenproblem when creating each candidate quad. | Accumulates the corner correspondences when creating the quad and solves the eigenproblem only after the candidate passes decoding. Sampling uses bilinear corner interpolation and does not need the solve. |

The savings depend on the frame. Gradient work depends on how many pixels reach
the edge threshold, and deferred homography work depends on how many candidate
quads fail decoding. These are reductions in operations and allocations derived
from the implementation. The repository's regression tests do not measure a
before-and-after latency or throughput gain.

## Optional candidate re-read

The default detector path keeps nearest-pixel sampling in step 4 and decodes
through the 12-bit lookup index. Setting
`AprilTag2Detector::with_reread_near_miss(true)` (default `false`) enables a
second-pass decode for quads that fail the primary decode and whose code lies at
dictionary Hamming distance `2..=4`. The primary decode still uses the 12-bit
lookup index; only when it misses is the minimum Hamming distance scanned over
the dictionary. A matching candidate has its border gray models and 36 data bits
re-sampled at the same grid coordinates with bilinear interpolation of the
original grayscale image, then is accepted only at Hamming distance `<= 1`
through the same lookup decoder. Accepted detections reuse the same homography
corner ordering and overlap resolution, and `last_reread_stats()` reports the
number of triggered candidates and recovered detections. With the flag disabled
the detection path and output are unchanged.

## Camera frame handling

`GrayImageView` borrows the camera buffer and reads the visible bytes of each
row directly into the detector's floating-point image. This avoids an
intermediate packed grayscale copy for padded frames. Reuse one detector
instance across frames to retain scratch capacity for images, edges, clusters,
and candidate geometry.

## Regression coverage

The integration suite checks IDs for all 587 Tag36h11 reference images, exercises
a tag mosaic, and checks that a blank image produces zero detections. The
stride test compares the full detection tuples for packed input and two padded
layouts, and checks invalid dimensions, stride, and buffer length. This suite
covers the Rust detector on its fixtures. Cross-implementation parity and
throughput measurements require their own input sets and measurements.

## Cross-implementation parity against legacy C++

To audit differences against the legacy Michael Kaess AprilTags C++ reference
without adding C/C++ or OpenCV dependencies to the published crate, use the
standalone `tools/cpp-parity/` harness (`APRILTAG_CPP_REF_DIR=/path/to/apriltags-cpp`)
with the non-default `parity-probe` feature. Stage 0→9 differential runs
against legacy C++ established the following verified findings:

1. **Stage 1 border bug in legacy C++ `Gaussian.cpp`**: On rows `y >= 1`, the
   legacy C++ horizontal border check `(aoff + i) >= (alen + j)` omits `aoff`,
   leaving the left 2 columns and right 1 column unsmoothed. On uniform-border
   synthetic frames, Rust and C++ match with `0` bit differences through
   Stages 0, 1, and 2 (`fim_orig`, `fim_seg`, active `mag`/`theta`). On
   non-uniform borders and `10x10` reference tags, Rust applies mathematically
   correct 3-tap border clamping while legacy C++ corrupts those border columns.
2. **FP contraction (`-ffp-contract`)**: Compiling the C++ reference with
   `-ffp-contract=on` closely matches the Rust line-fitting and gradient
   rounding (hundreds of exact bit-level detection matches and sub-0.01 px
   center agreement on full-resolution camera frames), whereas
   `-ffp-contract=off` introduces ULP divergences that propagate across Stage 4–5
   thresholds.
3. **Documented behavioral differences retained by default**: Rust rejects
   negative border-clipped sample coordinates under `round() as i32` (C++
   truncates `(int)(p + 0.5)` toward zero), breaks on the first overlapping
   same-ID conflict in Step 9, sorts returned detections stably by `tag_id`,
   returns `0.0` instead of `NaN` on an empty `GrayModel`, and supports row
   strides via `GrayImageView`. Both `Gridder::add` negative-coordinate
   rejection and `GrayModel::interpolate` double-precision associativity are
   aligned with C++ with `0` diff across all `594` `bench_accuracy` cases.
