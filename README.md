# apriltag2-rs

A pure Rust port of the legacy AprilTags C++ detector for **Tag36h11**. It accepts
8-bit grayscale pixels and returns tag IDs, four image-space corners, centers,
Hamming distances, and observed perimeters. The library has zero runtime
dependencies.

The compatibility target is the legacy C++ `TagDetector::extractTags(gray)`
path. The Rust port follows its edge-to-quad pipeline and preserves selected
floating-point operations and traversal order that can affect detection results.

## Detection optimizations

- Skip gradient angle calculation for weak pixels and bucket edges by integer
  cost to avoid sorting the full edge list.
- Gather cluster points in a reusable contiguous buffer, preserving the order
  used for line fitting.
- Compute tag rotations once per candidate and defer the homography solve until
  a candidate passes decoding.
- Read camera frames with row padding directly and reuse scratch buffers across
  frames.

See [detector internals](docs/DETECTOR.md#what-the-performance-changes-save) for
the before-and-after paths, tradeoffs, and regression coverage.

## Optional candidate re-read

`AprilTag2Detector::new()` keeps the default decoding path. Call
`with_reread_near_miss(true)` (or `set_reread_near_miss(true)`) to opt into a
candidate-level re-read: when the primary nearest-pixel decode fails and the
candidate code is at Hamming distance `2..=4` from the dictionary, the same
candidate grid is re-sampled with bilinear interpolation and accepted only at
Hamming distance `<= 1`. The primary decode still uses the 12-bit lookup index;
the near-miss distance scan runs only after a primary miss. Accepted detections
then follow the same corner ordering and overlap deduplication;
`last_reread_stats()` returns the number of triggered candidates and recovered
detections. With the flag disabled the detection output is unchanged.

## Detect tags

Use `detect` for grayscale frames with an explicit stride in bytes. Pass
`stride = width` for a tightly packed input. The slice must contain at least
`stride * height` bytes.

```rust
use apriltag2_rs::{AprilTag2Detector, DetectionError, GrayImageView};

fn print_tags(
    detector: &mut AprilTag2Detector,
    pixels: &[u8],
    width: usize,
    height: usize,
    stride: usize,
) -> Result<(), DetectionError> {
    let frame = GrayImageView { pixels, width, height, stride };
    for tag in detector.detect(frame)? {
        println!(
            "id={}, center=({}, {}), corners={:?}, hamming={}, perimeter={}",
            tag.tag_id, tag.center.x, tag.center.y, tag.corners, tag.hamming, tag.perimeter_px
        );
    }
    Ok(())
}
```

Create an `AprilTag2Detector::new()` once and pass it each frame. Existing callers
with packed input can use `detect_on_gray(&pixels, width, height)`.

## Run tests

The integration fixtures use the [AprilRobotics tag images](https://github.com/AprilRobotics/apriltag-imgs)
and are stored with Git LFS.

```sh
git lfs pull
cargo test
```

## Project documents

- [Detector internals](docs/DETECTOR.md)
- [Changelog](docs/CHANGELOG.md)
- [C++ parity harness](tools/cpp-parity/README.md)
- [Upstream provenance](docs/NOTICE.md)
- [LGPL-2.1-only license](LICENSE)
