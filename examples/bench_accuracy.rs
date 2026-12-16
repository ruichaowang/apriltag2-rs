#![allow(clippy::expect_used)]

use apriltag2_rs::{AprilTag2Detector, GrayImageView, PixelPoint, TagDetection};
use std::collections::BTreeMap;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

fn backend_label() -> &'static str {
    if cfg!(all(target_arch = "aarch64", target_feature = "neon")) {
        "aarch64-neon"
    } else {
        "scalar"
    }
}

fn test_images_dir() -> PathBuf {
    let mut p = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    p.push("tests/test-images");
    p
}

fn to_gray(path: &Path) -> (Vec<u8>, u32, u32) {
    let img = image::open(path).expect("failed to open test image");
    let gray = img.to_luma8();
    let (w, h) = gray.dimensions();
    (gray.to_vec(), w, h)
}

fn embed_tag_on_white(
    tag_gray: &[u8],
    tag_w: u32,
    tag_h: u32,
    canvas_size: u32,
) -> (Vec<u8>, usize, usize) {
    let side = canvas_size as usize;
    let mut out = vec![255u8; side * side];
    let tag_s = tag_w.max(tag_h) as f32;
    let scale = ((canvas_size as f32 * 0.8) / tag_s).max(1.0);
    let scaled_w = (tag_w as f32 * scale) as usize;
    let scaled_h = (tag_h as f32 * scale) as usize;
    let ox = (side - scaled_w) / 2;
    let oy = (side - scaled_h) / 2;

    for y in 0..scaled_h {
        let sy = ((y as f32 / scale) as u32).min(tag_h - 1) as usize;
        for x in 0..scaled_w {
            let sx = ((x as f32 / scale) as u32).min(tag_w - 1) as usize;
            out[(oy + y) * side + (ox + x)] = tag_gray[sy * tag_w as usize + sx];
        }
    }
    (out, side, side)
}

fn upscale_gray(data: &[u8], src_w: u32, src_h: u32, factor: u32) -> Vec<u8> {
    let dst_w = (src_w * factor) as usize;
    let dst_h = (src_h * factor) as usize;
    let mut out = vec![0u8; dst_w * dst_h];
    for y in 0..dst_h {
        let sy = (y as u32 / factor) as usize;
        for x in 0..dst_w {
            let sx = (x as u32 / factor) as usize;
            out[y * dst_w + x] = data[sy * src_w as usize + sx];
        }
    }
    out
}

fn make_synthetic_scene(w: usize, h: usize, add_noise: bool) -> Vec<u8> {
    let mut img = vec![240u8; w * h];
    if add_noise {
        let mut seed: u32 = 0x1234_5678;
        for p in &mut img {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let n = ((seed >> 24) as i32 % 15) - 7;
            *p = (220 + n).clamp(0, 255) as u8;
        }
    }
    let cell = 10usize;
    let tag_px = 8 * cell;
    for gy in 0..3 {
        for gx in 0..4 {
            let ox = 100 + gx * 280;
            let oy = 80 + gy * 240;
            if ox + tag_px >= w || oy + tag_px >= h {
                continue;
            }
            for y in 0..tag_px {
                for x in 0..tag_px {
                    let cx = x / cell;
                    let cy = y / cell;
                    let is_border = cx == 0 || cx == 7 || cy == 0 || cy == 7;
                    let bit = ((cx * 7 + cy * 13 + gx * 3 + gy * 5) & 1) == 0;
                    img[(oy + y) * w + (ox + x)] = if is_border || bit { 20 } else { 235 };
                }
            }
        }
    }
    img
}

fn pad_rows(pixels: &[u8], width: usize, height: usize, padding: usize) -> (Vec<u8>, usize) {
    let stride = width + padding;
    let mut padded: Vec<u8> = (0..stride * height).map(|i| (i % 251) as u8).collect();
    for (src, dst) in pixels
        .chunks_exact(width)
        .zip(padded.chunks_exact_mut(stride))
    {
        dst[..width].copy_from_slice(src);
    }
    (padded, stride)
}

#[derive(Clone, Copy, Debug)]
struct BenchStats {
    median_ms: f64,
    min_ms: f64,
    p95_ms: f64,
}

fn summarize(mut samples: Vec<f64>) -> BenchStats {
    samples.sort_by(|a, b| a.total_cmp(b));
    let n = samples.len();
    let median_ms = samples[n / 2];
    let min_ms = samples[0];
    let p95_idx = ((n as f64 * 0.95).ceil() as usize)
        .saturating_sub(1)
        .min(n - 1);
    let p95_ms = samples[p95_idx];
    BenchStats {
        median_ms,
        min_ms,
        p95_ms,
    }
}

struct RunData {
    backend: String,
    benchmarks: BTreeMap<String, BenchStats>,
    cases: BTreeMap<String, Vec<TagDetection>>,
}

struct LoadedFixtures {
    individual_tags: Vec<(String, Vec<u8>, usize, usize)>,
    mosaic: (Vec<u8>, usize, usize),
    stride_151: (Vec<u8>, usize, usize),
    scene_640: (Vec<u8>, usize, usize),
    scene_1280: (Vec<u8>, usize, usize),
    scene_1920: (Vec<u8>, usize, usize),
}

fn load_fixtures() -> LoadedFixtures {
    let dir = test_images_dir();
    let mut tag_files: Vec<(u32, String, PathBuf)> = Vec::new();
    for entry in fs::read_dir(&dir).expect("cannot read tests/test-images") {
        let entry = entry.expect("bad dir entry");
        let name = entry.file_name().to_string_lossy().to_string();
        if let Some(id) = name
            .strip_suffix(".png")
            .and_then(|s| s.strip_prefix("tag36_11_"))
            .and_then(|n| n.parse::<u32>().ok())
        {
            tag_files.push((id, name, entry.path()));
        }
    }
    tag_files.sort_by_key(|(id, _, _)| *id);

    let mut individual_tags = Vec::with_capacity(tag_files.len());
    for (_, name, path) in &tag_files {
        let (gray, w, h) = to_gray(path);
        let (embedded, sw, sh) = embed_tag_on_white(&gray, w, h, 300);
        individual_tags.push((name.clone(), embedded, sw, sh));
    }

    let (m_gray, mw, mh) = to_gray(&dir.join("mosaic.png"));
    let m_scaled = upscale_gray(&m_gray, mw, mh, 5);
    let mosaic = (m_scaled, (mw * 5) as usize, (mh * 5) as usize);

    let (t42, tw, th) = to_gray(&dir.join("tag36_11_00042.png"));
    let stride_151 = embed_tag_on_white(&t42, tw, th, 151);

    let scene_640 = (make_synthetic_scene(640, 480, false), 640, 480);
    let scene_1280 = (make_synthetic_scene(1280, 800, true), 1280, 800);
    let scene_1920 = (make_synthetic_scene(1920, 1080, true), 1920, 1080);

    LoadedFixtures {
        individual_tags,
        mosaic,
        stride_151,
        scene_640,
        scene_1280,
        scene_1920,
    }
}

fn run_suite(fixtures: &LoadedFixtures) -> RunData {
    let mut detector = AprilTag2Detector::new();
    let mut cases = BTreeMap::new();

    // 1. Accuracy capture across all datasets
    for (name, buf, w, h) in &fixtures.individual_tags {
        let dets = detector.detect_on_gray(buf, *w, *h);
        cases.insert(format!("tag/{name}"), dets);
    }

    let mosaic_dets =
        detector.detect_on_gray(&fixtures.mosaic.0, fixtures.mosaic.1, fixtures.mosaic.2);
    cases.insert("mosaic_5x".to_string(), mosaic_dets);

    let (ref s_buf, sw, sh) = fixtures.stride_151;
    let packed = detector
        .detect(GrayImageView {
            pixels: s_buf,
            width: sw,
            height: sh,
            stride: sw,
        })
        .expect("valid packed stride 151");
    cases.insert("stride_151_pad0".to_string(), packed);
    for padding in [16usize, 64] {
        let (padded, stride) = pad_rows(s_buf, sw, sh, padding);
        let dets = detector
            .detect(GrayImageView {
                pixels: &padded,
                width: sw,
                height: sh,
                stride,
            })
            .expect("valid padded stride 151");
        cases.insert(format!("stride_151_pad{padding}"), dets);
    }

    for (name, (buf, w, h)) in [
        ("synth_640x480", &fixtures.scene_640),
        ("synth_1280x800", &fixtures.scene_1280),
        ("synth_1920x1080", &fixtures.scene_1920),
    ] {
        cases.insert(name.to_string(), detector.detect_on_gray(buf, *w, *h));
    }

    // 2. Performance warmup >= 1.1s
    let tw = Instant::now();
    while tw.elapsed().as_secs_f64() < 1.1 {
        std::hint::black_box(detector.detect_on_gray(
            &fixtures.scene_1280.0,
            fixtures.scene_1280.1,
            fixtures.scene_1280.2,
        ));
    }

    let mut benchmarks = BTreeMap::new();

    // 587 tags batch (reusing single detector)
    let mut batch_times = Vec::with_capacity(5);
    for _ in 0..5 {
        let t0 = Instant::now();
        for (_, buf, w, h) in &fixtures.individual_tags {
            std::hint::black_box(detector.detect_on_gray(buf, *w, *h));
        }
        batch_times.push(t0.elapsed().as_secs_f64() * 1000.0);
    }
    benchmarks.insert("587_tags_reuse".to_string(), summarize(batch_times));

    // Individual resolution & mosaic benchmarks
    let bench_inputs: [(&str, &[u8], usize, usize, usize); 4] = [
        (
            "640x480_clean",
            &fixtures.scene_640.0,
            fixtures.scene_640.1,
            fixtures.scene_640.2,
            60,
        ),
        (
            "1280x800_noisy",
            &fixtures.scene_1280.0,
            fixtures.scene_1280.1,
            fixtures.scene_1280.2,
            30,
        ),
        (
            "1920x1080_noisy",
            &fixtures.scene_1920.0,
            fixtures.scene_1920.1,
            fixtures.scene_1920.2,
            15,
        ),
        (
            "mosaic_5x_1315x1370",
            &fixtures.mosaic.0,
            fixtures.mosaic.1,
            fixtures.mosaic.2,
            10,
        ),
    ];

    for (name, buf, w, h, iters) in bench_inputs {
        // One warmup frame at target size so scratch capacity is settled
        std::hint::black_box(detector.detect_on_gray(buf, w, h));
        let mut samples = Vec::with_capacity(iters);
        for _ in 0..iters {
            let t0 = Instant::now();
            std::hint::black_box(detector.detect_on_gray(buf, w, h));
            samples.push(t0.elapsed().as_secs_f64() * 1000.0);
        }
        benchmarks.insert(name.to_string(), summarize(samples));
    }

    RunData {
        backend: backend_label().to_string(),
        benchmarks,
        cases,
    }
}

fn dump_baseline(path: &Path, data: &RunData) {
    let mut out = String::new();
    out.push_str(&format!("BACKEND {}\n", data.backend));
    for (name, st) in &data.benchmarks {
        out.push_str(&format!(
            "BENCH {} {:.6} {:.6} {:.6}\n",
            name, st.median_ms, st.min_ms, st.p95_ms
        ));
    }
    for (case_name, dets) in &data.cases {
        out.push_str(&format!("CASE {} {}\n", case_name, dets.len()));
        for det in dets {
            out.push_str(&format!(
                "DET {} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {} {:08x}\n",
                det.tag_id,
                det.corners[0].x.to_bits(),
                det.corners[0].y.to_bits(),
                det.corners[1].x.to_bits(),
                det.corners[1].y.to_bits(),
                det.corners[2].x.to_bits(),
                det.corners[2].y.to_bits(),
                det.corners[3].x.to_bits(),
                det.corners[3].y.to_bits(),
                det.center.x.to_bits(),
                det.center.y.to_bits(),
                det.hamming,
                det.perimeter_px.to_bits(),
            ));
        }
    }
    let mut f = fs::File::create(path).expect("failed to create baseline file");
    f.write_all(out.as_bytes())
        .expect("failed to write baseline file");
}

fn parse_f32_hex(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("invalid hex f32"))
}

fn load_baseline(path: &Path) -> RunData {
    let content = fs::read_to_string(path).expect("failed to read baseline file");
    let mut backend = String::from("unknown");
    let mut benchmarks = BTreeMap::new();
    let mut cases: BTreeMap<String, Vec<TagDetection>> = BTreeMap::new();
    let mut current_case: Option<String> = None;

    for line in content.lines() {
        let parts: Vec<&str> = line.split_whitespace().collect();
        if parts.is_empty() {
            continue;
        }
        match parts[0] {
            "BACKEND" => {
                backend = parts[1].to_string();
            }
            "BENCH" => {
                benchmarks.insert(
                    parts[1].to_string(),
                    BenchStats {
                        median_ms: parts[2].parse().expect("bad median"),
                        min_ms: parts[3].parse().expect("bad min"),
                        p95_ms: parts[4].parse().expect("bad p95"),
                    },
                );
            }
            "CASE" => {
                let name = parts[1].to_string();
                let count: usize = parts[2].parse().expect("bad count");
                cases.insert(name.clone(), Vec::with_capacity(count));
                current_case = Some(name);
            }
            "DET" => {
                let det = TagDetection {
                    tag_id: parts[1].parse().expect("bad id"),
                    corners: [
                        PixelPoint {
                            x: parse_f32_hex(parts[2]),
                            y: parse_f32_hex(parts[3]),
                        },
                        PixelPoint {
                            x: parse_f32_hex(parts[4]),
                            y: parse_f32_hex(parts[5]),
                        },
                        PixelPoint {
                            x: parse_f32_hex(parts[6]),
                            y: parse_f32_hex(parts[7]),
                        },
                        PixelPoint {
                            x: parse_f32_hex(parts[8]),
                            y: parse_f32_hex(parts[9]),
                        },
                    ],
                    center: PixelPoint {
                        x: parse_f32_hex(parts[10]),
                        y: parse_f32_hex(parts[11]),
                    },
                    hamming: parts[12].parse().expect("bad hamming"),
                    perimeter_px: parse_f32_hex(parts[13]),
                };
                let case = current_case.as_ref().expect("DET before CASE");
                cases.get_mut(case).expect("missing case").push(det);
            }
            other => panic!("unexpected baseline directive: {other}"),
        }
    }

    RunData {
        backend,
        benchmarks,
        cases,
    }
}

fn det_bit_exact(a: &TagDetection, b: &TagDetection) -> bool {
    a.tag_id == b.tag_id
        && a.hamming == b.hamming
        && a.perimeter_px.to_bits() == b.perimeter_px.to_bits()
        && a.center.x.to_bits() == b.center.x.to_bits()
        && a.center.y.to_bits() == b.center.y.to_bits()
        && (0..4).all(|i| {
            a.corners[i].x.to_bits() == b.corners[i].x.to_bits()
                && a.corners[i].y.to_bits() == b.corners[i].y.to_bits()
        })
}

fn print_single_summary(data: &RunData) {
    let total_dets: usize = data.cases.values().map(Vec::len).sum();
    println!("Backend: {}", data.backend);
    println!(
        "Accuracy cases: {} (total detections: {})",
        data.cases.len(),
        total_dets
    );
    println!();
    println!(
        "{:<22} {:>12} {:>12} {:>12}",
        "Benchmark", "Median (ms)", "Min (ms)", "P95 (ms)"
    );
    println!("{}", "-".repeat(62));
    for (name, st) in &data.benchmarks {
        println!(
            "{:<22} {:>12.2} {:>12.2} {:>12.2}",
            name, st.median_ms, st.min_ms, st.p95_ms
        );
    }
}

fn compare_and_report(base: &RunData, cur: &RunData) -> bool {
    let mut total_cases = 0usize;
    let mut count_match_cases = 0usize;
    let mut id_set_match_cases = 0usize;
    let mut total_base_dets = 0usize;
    let mut total_cur_dets = 0usize;
    let mut missed_tags = 0usize;
    let mut false_positive_tags = 0usize;
    let mut hamming_diffs = 0usize;
    let mut bit_exact_dets = 0usize;
    let mut compared_dets = 0usize;

    let mut max_corner_err = 0.0_f64;
    let mut sum_sq_corner_err = 0.0_f64;
    let mut corner_count = 0usize;
    let mut max_center_err = 0.0_f64;
    let mut max_perim_err = 0.0_f64;

    let mut all_bit_exact = base.cases.len() == cur.cases.len();
    let mut first_diffs: Vec<String> = Vec::new();

    for (name, base_dets) in &base.cases {
        total_cases += 1;
        total_base_dets += base_dets.len();
        let Some(cur_dets) = cur.cases.get(name) else {
            all_bit_exact = false;
            missed_tags += base_dets.len();
            if first_diffs.len() < 10 {
                first_diffs.push(format!("missing case: {name}"));
            }
            continue;
        };
        total_cur_dets += cur_dets.len();
        if base_dets.len() == cur_dets.len() {
            count_match_cases += 1;
        } else {
            all_bit_exact = false;
        }

        let mut base_ids: Vec<i32> = base_dets.iter().map(|d| d.tag_id).collect();
        let mut cur_ids: Vec<i32> = cur_dets.iter().map(|d| d.tag_id).collect();
        base_ids.sort_unstable();
        cur_ids.sort_unstable();
        if base_ids == cur_ids {
            id_set_match_cases += 1;
        } else {
            // Count multiset differences
            let mut bi = 0usize;
            let mut ci = 0usize;
            while bi < base_ids.len() && ci < cur_ids.len() {
                if base_ids[bi] == cur_ids[ci] {
                    bi += 1;
                    ci += 1;
                } else if base_ids[bi] < cur_ids[ci] {
                    missed_tags += 1;
                    bi += 1;
                } else {
                    false_positive_tags += 1;
                    ci += 1;
                }
            }
            missed_tags += base_ids.len() - bi;
            false_positive_tags += cur_ids.len() - ci;
        }

        let n = base_dets.len().min(cur_dets.len());
        for i in 0..n {
            let b = &base_dets[i];
            let c = &cur_dets[i];
            compared_dets += 1;
            if det_bit_exact(b, c) {
                bit_exact_dets += 1;
            } else {
                all_bit_exact = false;
                if first_diffs.len() < 10 {
                    first_diffs.push(format!(
                        "{name}[{i}]: base_id={} cur_id={} base_ham={} cur_ham={}",
                        b.tag_id, c.tag_id, b.hamming, c.hamming
                    ));
                }
            }
            if b.hamming != c.hamming {
                hamming_diffs += 1;
            }
            for k in 0..4 {
                let dx = b.corners[k].x as f64 - c.corners[k].x as f64;
                let dy = b.corners[k].y as f64 - c.corners[k].y as f64;
                let dist = dx.hypot(dy);
                if dist > max_corner_err {
                    max_corner_err = dist;
                }
                sum_sq_corner_err += dx * dx + dy * dy;
                corner_count += 1;
            }
            let cdx = b.center.x as f64 - c.center.x as f64;
            let cdy = b.center.y as f64 - c.center.y as f64;
            let cdist = cdx.hypot(cdy);
            if cdist > max_center_err {
                max_center_err = cdist;
            }
            let perr = (b.perimeter_px as f64 - c.perimeter_px as f64).abs();
            if perr > max_perim_err {
                max_perim_err = perr;
            }
        }
    }

    let rms_corner_err = if corner_count > 0 {
        (sum_sq_corner_err / corner_count as f64).sqrt()
    } else {
        0.0
    };
    let bit_exact_pct = if compared_dets > 0 {
        (bit_exact_dets as f64 / compared_dets as f64) * 100.0
    } else {
        100.0
    };

    println!("=== Backend Info ===");
    println!("Baseline backend : {}", base.backend);
    println!("Current backend  : {}", cur.backend);
    println!();
    println!("=== Accuracy Comparison ===");
    println!("Total cases                : {total_cases}");
    println!(
        "Detection count match      : {count_match_cases}/{total_cases} (base={total_base_dets}, cur={total_cur_dets})"
    );
    println!(
        "ID set exact match         : {id_set_match_cases}/{total_cases} (missed={missed_tags}, false_pos={false_positive_tags})"
    );
    println!("Hamming distance diffs     : {hamming_diffs}");
    println!("Bit-Exact detections       : {bit_exact_dets}/{compared_dets} ({bit_exact_pct:.4}%)");
    println!("Max corner Euclidean error : {max_corner_err:.6e} px");
    println!("RMS corner Euclidean error : {rms_corner_err:.6e} px");
    println!("Max center Euclidean error : {max_center_err:.6e} px");
    println!("Max perimeter abs error    : {max_perim_err:.6e} px");

    if !first_diffs.is_empty() {
        println!("Sample diffs:");
        for d in &first_diffs {
            println!("  - {d}");
        }
    }

    println!();
    println!("=== Performance Comparison ===");
    println!(
        "{:<22} {:>12} {:>12} {:>10} {:>10} {:>10}",
        "Benchmark", "Base (ms)", "Cur (ms)", "Min (ms)", "P95 (ms)", "Speedup"
    );
    println!("{}", "-".repeat(80));
    for (name, cur_st) in &cur.benchmarks {
        if let Some(base_st) = base.benchmarks.get(name) {
            let speedup = base_st.median_ms / cur_st.median_ms;
            println!(
                "{:<22} {:>12.2} {:>12.2} {:>10.2} {:>10.2} {:>9.2}x",
                name, base_st.median_ms, cur_st.median_ms, cur_st.min_ms, cur_st.p95_ms, speedup
            );
        } else {
            println!(
                "{:<22} {:>12} {:>12.2} {:>10.2} {:>10.2} {:>10}",
                name, "N/A", cur_st.median_ms, cur_st.min_ms, cur_st.p95_ms, "N/A"
            );
        }
    }

    all_bit_exact && total_base_dets == total_cur_dets
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut dump_path: Option<PathBuf> = None;
    let mut compare_path: Option<PathBuf> = None;
    let mut assert_bit_exact = false;

    let mut i = 0usize;
    while i < args.len() {
        match args[i].as_str() {
            "--dump-baseline" => {
                i += 1;
                dump_path = Some(PathBuf::from(
                    args.get(i).expect("--dump-baseline requires a path"),
                ));
            }
            "--compare-baseline" => {
                i += 1;
                compare_path = Some(PathBuf::from(
                    args.get(i).expect("--compare-baseline requires a path"),
                ));
            }
            "--assert-bit-exact" => {
                assert_bit_exact = true;
            }
            "-h" | "--help" => {
                println!(
                    "Usage: bench_accuracy [--dump-baseline <path>] [--compare-baseline <path>] [--assert-bit-exact]"
                );
                return ExitCode::SUCCESS;
            }
            other => {
                eprintln!("Unknown argument: {other}");
                return ExitCode::FAILURE;
            }
        }
        i += 1;
    }

    let fixtures = load_fixtures();
    let run = run_suite(&fixtures);

    if let Some(ref p) = dump_path {
        dump_baseline(p, &run);
        print_single_summary(&run);
        println!("\nBaseline written to {}", p.display());
    }

    if let Some(ref p) = compare_path {
        let base = load_baseline(p);
        let is_exact = compare_and_report(&base, &run);
        if assert_bit_exact && !is_exact {
            eprintln!("\nERROR: --assert-bit-exact failed (non-zero bit differences detected)");
            return ExitCode::FAILURE;
        }
    } else if dump_path.is_none() {
        print_single_summary(&run);
    }

    ExitCode::SUCCESS
}
