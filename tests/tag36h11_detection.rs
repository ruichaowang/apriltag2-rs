// Integration tests for Tag36h11 detection using real test images from
// https://github.com/AprilRobotics/apriltag-imgs
#![allow(clippy::expect_used)]

use apriltag2_rs::{AprilTag2Detector, GrayImageView};
use std::path::PathBuf;

/// Convert an image to row-major grayscale buffer.
fn to_gray(path: &std::path::Path) -> (Vec<u8>, u32, u32) {
    let img = image::open(path).expect("failed to open image");
    let gray = img.to_luma8();
    let (w, h) = gray.dimensions();
    (gray.to_vec(), w, h)
}

/// Embed a tag pattern onto a white canvas with padding, so the black border
/// forms detectable edges. Returns a grayscale buffer at `canvas_size`.
fn embed_tag_on_white(
    tag_gray: &[u8],
    tag_w: u32,
    tag_h: u32,
    canvas_size: u32,
) -> (Vec<u8>, usize, usize) {
    // Scale tag to fit within canvas with at least 1 cell of white padding on each side.
    // The tag's outer 1px should be black (border), and we add white padding around it.
    // We just center the tag on a white canvas.
    let mut out = vec![255u8; (canvas_size as usize) * (canvas_size as usize)];

    let tag_s = tag_w.max(tag_h) as f32;
    let scale = (canvas_size as f32 * 0.8) / tag_s; // leave ~10% padding each side
    let scale = scale.max(1.0);

    let scaled_w = (tag_w as f32 * scale) as usize;
    let scaled_h = (tag_h as f32 * scale) as usize;
    let ox = (canvas_size as usize - scaled_w) / 2;
    let oy = (canvas_size as usize - scaled_h) / 2;

    for y in 0..scaled_h {
        for x in 0..scaled_w {
            let sx = ((x as f32 / scale) as u32).min(tag_w - 1) as usize;
            let sy = ((y as f32 / scale) as u32).min(tag_h - 1) as usize;
            out[(oy + y) * canvas_size as usize + (ox + x)] = tag_gray[sy * tag_w as usize + sx];
        }
    }

    (out, canvas_size as usize, canvas_size as usize)
}

/// Nearest-neighbor upscale by integer factor (used for upscaling the mosaic).
fn upscale_gray(data: &[u8], src_w: u32, src_h: u32, factor: u32) -> Vec<u8> {
    let dst_w = (src_w as usize) * factor as usize;
    let dst_h = (src_h as usize) * factor as usize;
    let mut out = vec![0u8; dst_w * dst_h];
    for y in 0..dst_h {
        for x in 0..dst_w {
            let sx = (x as u32 / factor) as usize;
            let sy = (y as u32 / factor) as usize;
            out[y * dst_w + x] = data[sy * src_w as usize + sx];
        }
    }
    out
}

/// Extract expected tag ID from filename: tag36_11_00042.png → 42
fn tag_id_from_filename(name: &str) -> Option<u32> {
    let stem = name.strip_suffix(".png")?;
    stem.strip_prefix("tag36_11_").and_then(|n| n.parse().ok())
}

fn test_images_dir() -> PathBuf {
    let mut p = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    p.push("tests/test-images");
    p
}

#[test]
fn detect_all_tag36h11_individual_tags() {
    let dir = test_images_dir();
    let mut total = 0usize;
    let mut failed: Vec<(String, String)> = Vec::new();
    let mut detector = AprilTag2Detector::new();

    for entry in std::fs::read_dir(&dir).expect("cannot read test-images dir") {
        let entry = entry.expect("bad dir entry");
        let path = entry.path();
        let name = entry.file_name().to_string_lossy().to_string();
        let Some(expected_id) = tag_id_from_filename(&name) else {
            continue; // skip non-tag files (mosaic.png, alltags.ps, etc.)
        };

        let (gray_data, w, h) = to_gray(&path);

        // Embed the small tag on a white canvas at a realistic size.
        let canvas = 300; // px
        let (scaled, sw, sh) = embed_tag_on_white(&gray_data, w, h, canvas);

        let detections = detector.detect_on_gray(&scaled, sw, sh);

        let found = detections.iter().any(|d| d.tag_id == expected_id as i32);
        if !found {
            let det_ids: Vec<i32> = detections.iter().map(|d| d.tag_id).collect();
            failed.push((name, format!("expected {expected_id}, got {det_ids:?}")));
        }
        total += 1;
    }

    assert!(
        failed.is_empty(),
        "\nTag36h11 detection failures ({}/{})\n{}",
        failed.len(),
        total,
        failed
            .iter()
            .map(|(n, m)| format!("  {n}: {m}"))
            .collect::<Vec<_>>()
            .join("\n")
    );
}

#[test]
fn detect_mosaic_all_tags() {
    // mosaic.png contains multiple tag patterns tiled at 10x10 resolution.
    // At native resolution the tags are too small for reliable detection,
    // so we upscale the whole mosaic and check for at least some detections.
    let mut path = test_images_dir();
    path.push("mosaic.png");
    if !path.exists() {
        return;
    }

    let (gray_data, w, h) = to_gray(&path);
    // Upscale mosaic 5x so tag bit cells are resolvable
    let scale: u32 = 5;
    let scaled = upscale_gray(&gray_data, w, h, scale);
    let sw = (w * scale) as usize;
    let sh = (h * scale) as usize;

    let mut detector = AprilTag2Detector::new();
    let detections = detector.detect_on_gray(&scaled, sw, sh);

    // Mosaic should contain multiple tags; verify we detect at least some.
    assert!(
        !detections.is_empty(),
        "Expected at least one tag in upscaled mosaic.png, got zero detections"
    );

    // All detected IDs should be within valid Tag36h11 range (0..587).
    for d in &detections {
        assert!(
            (0..587).contains(&(d.tag_id as usize)),
            "Detected ID {} outside valid Tag36h11 range",
            d.tag_id
        );
    }
}

#[test]
fn detect_empty_image_returns_nothing() {
    let gray = vec![128u8; 100 * 100];
    let mut detector = AprilTag2Detector::new();
    let detections = detector.detect_on_gray(&gray, 100, 100);
    assert!(
        detections.is_empty(),
        "Empty image should produce no detections, got {detections:?}"
    );
}

#[test]
fn gray_image_view_respects_row_stride() {
    use apriltag2_rs::{DetectionError, GrayImageView};

    let (tag, tw, th) = to_gray(&test_images_dir().join("tag36_11_00042.png"));
    let mut detector = AprilTag2Detector::new();

    for canvas in [151u32, 153, 155] {
        let (pixels, width, height) = embed_tag_on_white(&tag, tw, th, canvas);
        let packed = GrayImageView {
            pixels: &pixels,
            width,
            height,
            stride: width,
        };
        let expected = detector.detect(packed.clone()).expect("valid packed input");
        assert!(expected.iter().any(|tag| tag.tag_id == 42));
        assert_eq!(expected, detector.detect_on_gray(&pixels, width, height));

        for padding in [16, 64] {
            let stride = width + padding;
            let mut padded: Vec<u8> = (0..stride * height).map(|i| (i % 251) as u8).collect();
            for (src, dst) in pixels
                .chunks_exact(width)
                .zip(padded.chunks_exact_mut(stride))
            {
                dst[..width].copy_from_slice(src);
            }
            let view = GrayImageView {
                pixels: &padded,
                stride,
                ..packed
            };
            assert_eq!(detector.detect(view.clone()), Ok(expected.clone()));
            let short = GrayImageView {
                pixels: &padded[..padded.len() - 1],
                ..view
            };
            assert_eq!(detector.detect(short), Err(DetectionError::BufferTooSmall));
        }
        assert_eq!(
            detector.detect(GrayImageView {
                stride: usize::MAX,
                ..packed
            }),
            Err(DetectionError::BufferTooSmall)
        );
        assert_eq!(
            detector.detect(GrayImageView {
                stride: width - 1,
                ..packed
            }),
            Err(DetectionError::BufferTooSmall)
        );
        assert_eq!(
            detector.detect(GrayImageView {
                height: 0,
                ..packed
            }),
            Err(DetectionError::InvalidDimensions)
        );
    }
}

fn assert_detections_bit_exact(a: &[apriltag2_rs::TagDetection], b: &[apriltag2_rs::TagDetection]) {
    assert_eq!(a.len(), b.len(), "detection count mismatch");
    for (da, db) in a.iter().zip(b.iter()) {
        assert_eq!(da.tag_id, db.tag_id);
        assert_eq!(da.hamming, db.hamming);
        assert_eq!(da.perimeter_px.to_bits(), db.perimeter_px.to_bits());
        assert_eq!(da.center.x.to_bits(), db.center.x.to_bits());
        assert_eq!(da.center.y.to_bits(), db.center.y.to_bits());
        for i in 0..4 {
            assert_eq!(da.corners[i].x.to_bits(), db.corners[i].x.to_bits());
            assert_eq!(da.corners[i].y.to_bits(), db.corners[i].y.to_bits());
        }
    }
}

#[test]
fn detect_on_gray_short_buffer_guard_and_reuse_bit_exact() {
    let (tag, tw, th) = to_gray(&test_images_dir().join("tag36_11_00042.png"));
    let (textured, width, height) = embed_tag_on_white(&tag, tw, th, 300);

    // Cold-start ground truth on the high-texture tag image.
    let cold_expected = AprilTag2Detector::new().detect_on_gray(&textured, width, height);
    assert!(
        cold_expected.iter().any(|d| d.tag_id == 42),
        "cold detector must detect tag 42"
    );

    let mut detector = AprilTag2Detector::new();

    // 1. High-texture image populates scratch buffers.
    let first = detector.detect_on_gray(&textured, width, height);
    assert_detections_bit_exact(&first, &cold_expected);

    // 2. Short buffers must return empty without polluting reused scratch.
    assert!(
        detector
            .detect_on_gray(&textured[..width * height - 1], width, height)
            .is_empty(),
        "short by 1 byte must return empty"
    );
    assert!(
        detector
            .detect_on_gray(&textured[..width * (height - 1)], width, height)
            .is_empty(),
        "missing last row must return empty"
    );
    assert!(
        detector.detect_on_gray(&[], width, height).is_empty(),
        "empty slice must return empty"
    );
    assert!(
        detector.detect_on_gray(&textured, 0, height).is_empty(),
        "zero width must return empty"
    );
    assert!(
        detector.detect_on_gray(&textured, width, 0).is_empty(),
        "zero height must return empty"
    );
    assert!(
        detector.detect_on_gray(&textured, usize::MAX, 2).is_empty(),
        "overflowing dimensions must return empty"
    );

    // 3. All-black image must return empty (no residual pixels from prior high-texture frame).
    let black = vec![0u8; width * height];
    assert!(
        detector.detect_on_gray(&black, width, height).is_empty(),
        "all-black image must return empty"
    );

    // 4. Original image again must be 100% bit-exact vs cold start.
    let again = detector.detect_on_gray(&textured, width, height);
    assert_detections_bit_exact(&again, &cold_expected);
}

#[test]
fn reuse_detector_across_tiny_varying_dimensions_and_stride() {
    use apriltag2_rs::GrayImageView;

    let dir = test_images_dir();
    let (tag42, tw, th) = to_gray(&dir.join("tag36_11_00042.png"));
    let (img300, w300, h300) = embed_tag_on_white(&tag42, tw, th, 300);
    let (img151, w151, h151) = embed_tag_on_white(&tag42, tw, th, 151);

    let cold300 = AprilTag2Detector::new().detect_on_gray(&img300, w300, h300);
    let cold151 = AprilTag2Detector::new().detect_on_gray(&img151, w151, h151);
    assert!(cold300.iter().any(|d| d.tag_id == 42));
    assert!(cold151.iter().any(|d| d.tag_id == 42));

    let mut detector = AprilTag2Detector::new();

    // Large frame -> tiny `< 3px` frames -> smaller odd frame -> padded stride -> back to large.
    assert_detections_bit_exact(&detector.detect_on_gray(&img300, w300, h300), &cold300);
    for (tw_s, th_s) in [
        (1usize, 1usize),
        (2, 2),
        (1, 17),
        (17, 1),
        (2, 9),
        (9, 2),
        (3, 3),
    ] {
        let tiny = vec![255u8; tw_s * th_s];
        assert!(detector.detect_on_gray(&tiny, tw_s, th_s).is_empty());
        let view = GrayImageView {
            pixels: &tiny,
            width: tw_s,
            height: th_s,
            stride: tw_s,
        };
        assert_eq!(detector.detect(view), Ok(Vec::new()));
    }

    assert_detections_bit_exact(&detector.detect_on_gray(&img151, w151, h151), &cold151);

    let stride = w151 + 29;
    let mut padded = vec![0xAAu8; stride * h151];
    for (src, dst) in img151
        .chunks_exact(w151)
        .zip(padded.chunks_exact_mut(stride))
    {
        dst[..w151].copy_from_slice(src);
    }
    let strided_res = detector
        .detect(GrayImageView {
            pixels: &padded,
            width: w151,
            height: h151,
            stride,
        })
        .expect("valid strided frame");
    assert_detections_bit_exact(&strided_res, &cold151);

    assert_detections_bit_exact(&detector.detect_on_gray(&img300, w300, h300), &cold300);
}

/// 把 test-images 中 10x10 的 tag36_11_tag 图（1px 白边 + 8x8 码元块）按
/// `cell_px` 尺度与亚像素相位做 4x4 超采样渲染，得到接近低分辨率相机成像的
/// 抗锯齿灰度图。返回 (pixels, side, tag 外框理论四角)。
fn render_tag_scaled(
    tag_gray: &[u8],
    tag_w: u32,
    tag_h: u32,
    cell_px: f32,
    phase: (f32, f32),
    margin: f32,
) -> (Vec<u8>, usize, [[f32; 2]; 4]) {
    let tag_cells = 8f32;
    let tag_px = cell_px * tag_cells;
    let side = (tag_px + 2.0 * margin).ceil() as usize;
    let origin = (margin + phase.0, margin + phase.1);
    let mut pixels = vec![255u8; side * side];
    let sub = 4usize;
    for y in 0..side {
        for x in 0..side {
            let mut acc = 0u32;
            for sy in 0..sub {
                for sx in 0..sub {
                    let px = x as f32 + (sx as f32 + 0.5) / sub as f32;
                    let py = y as f32 + (sy as f32 + 0.5) / sub as f32;
                    let u = (px - origin.0) / cell_px;
                    let v = (py - origin.1) / cell_px;
                    let sample = if (0.0..tag_cells).contains(&u) && (0.0..tag_cells).contains(&v) {
                        let cx = (u.floor() as u32).min(7);
                        let cy = (v.floor() as u32).min(7);
                        let sx0 = (cx + 1).min(tag_w - 1) as usize;
                        let sy0 = (cy + 1).min(tag_h - 1) as usize;
                        tag_gray[sy0 * tag_w as usize + sx0] as u32
                    } else {
                        255
                    };
                    acc += sample;
                }
            }
            pixels[y * side + x] = (acc / (sub * sub) as u32) as u8;
        }
    }
    let corners = [
        [origin.0, origin.1],
        [origin.0 + tag_px, origin.1],
        [origin.0 + tag_px, origin.1 + tag_px],
        [origin.0, origin.1 + tag_px],
    ];
    (pixels, side, corners)
}

#[test]
fn reread_disabled_matches_default_bit_exact() {
    let (tag, tw, th) = to_gray(&test_images_dir().join("tag36_11_00042.png"));
    let (pixels, width, height) = embed_tag_on_white(&tag, tw, th, 153);
    let view = GrayImageView {
        pixels: &pixels,
        width,
        height,
        stride: width,
    };
    let mut baseline = AprilTag2Detector::new();
    let mut disabled = AprilTag2Detector::new().with_reread_near_miss(false);
    assert!(!disabled.reread_near_miss());
    let a = baseline
        .detect(view.clone())
        .expect("baseline detect must succeed");
    let b = disabled
        .detect(view)
        .expect("disabled reread detect must succeed");
    assert_eq!(a.len(), b.len());
    for (x, y) in a.iter().zip(&b) {
        assert_eq!(x.tag_id, y.tag_id);
        assert_eq!(x.hamming, y.hamming);
        assert_eq!(x.center.x.to_bits(), y.center.x.to_bits());
        assert_eq!(x.center.y.to_bits(), y.center.y.to_bits());
        assert_eq!(x.perimeter_px.to_bits(), y.perimeter_px.to_bits());
        for i in 0..4 {
            assert_eq!(x.corners[i].x.to_bits(), y.corners[i].x.to_bits());
            assert_eq!(x.corners[i].y.to_bits(), y.corners[i].y.to_bits());
        }
    }
    assert_eq!(baseline.last_reread_stats().candidates, 0);
    assert_eq!(disabled.last_reread_stats().recovered, 0);
}

#[test]
fn reread_enabled_preserves_accepted_detections_bit_exact() {
    let (tag, tw, th) = to_gray(&test_images_dir().join("tag36_11_00042.png"));
    let (pixels, width, height) = embed_tag_on_white(&tag, tw, th, 153);
    let view = GrayImageView {
        pixels: &pixels,
        width,
        height,
        stride: width,
    };
    let mut baseline = AprilTag2Detector::new();
    let mut reread = AprilTag2Detector::new().with_reread_near_miss(true);
    let a = baseline
        .detect(view.clone())
        .expect("baseline detect must succeed");
    let b = reread.detect(view).expect("reread detect must succeed");
    assert_eq!(a.len(), b.len());
    for (x, y) in a.iter().zip(&b) {
        assert_eq!(x.tag_id, y.tag_id);
        assert_eq!(x.hamming, y.hamming);
        assert_eq!(x.center.x.to_bits(), y.center.x.to_bits());
        assert_eq!(x.center.y.to_bits(), y.center.y.to_bits());
        assert_eq!(x.perimeter_px.to_bits(), y.perimeter_px.to_bits());
        for i in 0..4 {
            assert_eq!(x.corners[i].x.to_bits(), y.corners[i].x.to_bits());
            assert_eq!(x.corners[i].y.to_bits(), y.corners[i].y.to_bits());
        }
    }
}

#[test]
fn reread_near_miss_rescues_low_resolution_subpixel_tags_without_wrong_ids() {
    let (tag, tw, th) = to_gray(&test_images_dir().join("tag36_11_00042.png"));
    let mut baseline = AprilTag2Detector::new();
    let mut reread = AprilTag2Detector::new().with_reread_near_miss(true);
    assert!(reread.reread_near_miss());

    let mut rescued = 0usize;
    let mut triggered = 0usize;
    for &cell_px in &[1.45f32, 1.6, 1.75, 1.9, 2.1, 2.4, 2.8, 3.2] {
        for &(px, py) in &[
            (0.0f32, 0.0f32),
            (0.25, 0.25),
            (0.5, 0.5),
            (0.75, 0.75),
            (0.13, 0.37),
            (0.62, 0.18),
        ] {
            let (pixels, side, _) = render_tag_scaled(&tag, tw, th, cell_px, (px, py), 16.0);
            let view = GrayImageView {
                pixels: &pixels,
                width: side,
                height: side,
                stride: side,
            };
            let base = baseline.detect(view.clone()).expect("baseline detect");
            let got = reread.detect(view).expect("reread detect");
            triggered += reread.last_reread_stats().candidates;
            for det in &got {
                assert!((0..587).contains(&det.tag_id), "invalid id {}", det.tag_id);
                if det.tag_id != 42 {
                    assert!(
                        base.iter().any(|d| d.tag_id == det.tag_id),
                        "reread introduced wrong id {} at cell_px={} phase=({}, {})",
                        det.tag_id,
                        cell_px,
                        px,
                        py
                    );
                }
            }
            if !base.iter().any(|d| d.tag_id == 42) && got.iter().any(|d| d.tag_id == 42) {
                rescued += 1;
            }
        }
    }
    assert!(
        rescued >= 1,
        "expected at least one baseline miss rescued, rescued={rescued}, triggered={triggered}"
    );
    assert!(
        triggered >= 1,
        "expected near-miss trigger on at least one candidate"
    );
}
