mod cpp;
mod stages;
mod synthetic;

use apriltag2_rs::{
    AprilTag2Detector, GrayImageView, detect_with_stage_probe,
};
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use cpp::{CppHarness, Result};
use synthetic::SyntheticCase;

struct CaseResult {
    name: String,
    width: usize,
    height: usize,
    stride: usize,
    rust_ids: Vec<i32>,
    cpp_ids: Vec<i32>,
    blackbox: stages::BlackboxReport,
    stage_comparison: Option<stages::StageComparison>,
    raw_diff: Option<stages::RawDiffReport>,
}

struct Cli {
    command: String,
    cpp_ref_dir: Option<PathBuf>,
    input: Option<PathBuf>,
    fp_contract: String,
    opt: String,
    stages: bool,
}

fn print_usage() {
    eprintln!(
        "usage:\n  cpp-parity compare --cpp-ref-dir <dir> --input <file-or-dir> [--fp-contract off|on] [--opt O0|O2] [--stages]\n  cpp-parity synthetic --cpp-ref-dir <dir> [--fp-contract off|on] [--opt O0|O2] [--stages]\n\nAPRILTAG_CPP_REF_DIR may be used instead of --cpp-ref-dir."
    );
}

fn parse_cli() -> Result<Option<Cli>> {
    let mut args = std::env::args().skip(1);
    let Some(command) = args.next() else {
        print_usage();
        return Ok(None);
    };
    if command == "--help" || command == "-h" {
        print_usage();
        return Ok(None);
    }
    if command != "compare" && command != "synthetic" {
        return Err(format!("unknown subcommand: {command}").into());
    }
    let mut cli = Cli {
        command,
        cpp_ref_dir: None,
        input: None,
        fp_contract: "off".to_string(),
        opt: "O2".to_string(),
        stages: false,
    };
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--cpp-ref-dir" => {
                let value = args
                    .next()
                    .ok_or_else(|| "--cpp-ref-dir requires a path".to_string())?;
                cli.cpp_ref_dir = Some(PathBuf::from(value));
            }
            "--input" => {
                let value = args
                    .next()
                    .ok_or_else(|| "--input requires a path".to_string())?;
                cli.input = Some(PathBuf::from(value));
            }
            "--fp-contract" => {
                let value = args
                    .next()
                    .ok_or_else(|| "--fp-contract requires off|on".to_string())?;
                if value != "off" && value != "on" {
                    return Err(format!("invalid --fp-contract value: {value}").into());
                }
                cli.fp_contract = value;
            }
            "--opt" => {
                let value = args
                    .next()
                    .ok_or_else(|| "--opt requires O0|O2".to_string())?;
                if value != "O0" && value != "O2" {
                    return Err(format!("invalid --opt value: {value}").into());
                }
                cli.opt = value;
            }
            "--stages" => {
                cli.stages = true;
            }
            other => {
                return Err(format!("unknown argument: {other}").into());
            }
        }
    }
    if cli.command == "compare" && cli.input.is_none() {
        return Err("compare requires --input <file-or-dir>".into());
    }
    Ok(Some(cli))
}

fn resolve_ref_dir(cli: &Cli) -> Result<PathBuf> {
    if let Some(dir) = &cli.cpp_ref_dir {
        return Ok(dir.clone());
    }
    if let Ok(dir) = std::env::var("APRILTAG_CPP_REF_DIR")
        && !dir.is_empty()
    {
        return Ok(PathBuf::from(dir));
    }
    Err("missing reference C++ directory: pass --cpp-ref-dir <dir> or set APRILTAG_CPP_REF_DIR".into())
}

#[allow(clippy::too_many_arguments)]
fn analyze_case(
    detector: &mut AprilTag2Detector,
    harness: &CppHarness,
    name: &str,
    gray: &[u8],
    width: usize,
    height: usize,
    stride: usize,
    stages_enabled: bool,
) -> Result<CaseResult> {
    let image = GrayImageView {
        pixels: gray,
        width,
        height,
        stride,
    };
    let (rust_dets, probe) = if stages_enabled {
        let (dets, probe) = detect_with_stage_probe(detector, image)?;
        (dets, Some(probe))
    } else {
        let dets = detector.detect(image)?;
        (dets, None)
    };

    let (cpp_json, dumps) = harness.run_image(gray, width, height, stride, stages_enabled)?;
    let cpp_dets_value = cpp_json
        .get("detections")
        .ok_or_else(|| "C++ harness JSON missing detections".to_string())?;
    let cpp_dets = stages::dets_from_json(cpp_dets_value)?;
    let rust_det_records: Vec<stages::Det> = rust_dets.iter().map(stages::det_from_rust).collect();
    let blackbox = stages::compare_blackbox(&rust_det_records, &cpp_dets);

    let (stage_comparison, raw_diff) = if stages_enabled {
        let probe = probe.ok_or_else(|| "missing Rust stage probe".to_string())?;
        let dumps = dumps.ok_or_else(|| "missing C++ raw stage dumps".to_string())?;
        let cpp_stages = cpp_json
            .get("stages")
            .ok_or_else(|| "C++ harness JSON missing stages".to_string())?;
        let rust_stages = stages::rust_stages_json(&probe);
        let stage_comparison =
            stages::compare_stages(cpp_stages, &rust_stages, blackbox.content_diff);
        let raw_diff = stages::compute_raw_diff(&probe, &dumps);
        (Some(stage_comparison), Some(raw_diff))
    } else {
        (None, None)
    };

    Ok(CaseResult {
        name: name.to_string(),
        width,
        height,
        stride,
        rust_ids: rust_dets.iter().map(|d| d.tag_id).collect(),
        cpp_ids: cpp_dets.iter().map(|d| d.tag_id).collect(),
        blackbox,
        stage_comparison,
        raw_diff,
    })
}

fn print_case_result(result: &CaseResult, stages_enabled: bool) {
    let bb = &result.blackbox;
    println!(
        "[case] {} ({}x{}, stride {})",
        result.name, result.width, result.height, result.stride
    );
    println!(
        "  blackbox: rust_n={} cpp_n={} ids_order={} ids_set={} matched={} bit_exact={} max_corner={} max_corner_cyclic={} cyclic_shift={} max_center={} max_perimeter={} max_hamming={} content_diff={}",
        bb.rust_count,
        bb.cpp_count,
        bb.ids_match_order,
        bb.ids_match_set,
        bb.matched_pairs,
        bb.bit_exact,
        bb.max_corner_diff,
        bb.max_corner_diff_cyclic,
        bb.cyclic_shift_detected,
        bb.max_center_diff,
        bb.max_perimeter_diff,
        bb.max_hamming_diff,
        bb.content_diff
    );
    println!("  rust_ids={:?} cpp_ids={:?}", result.rust_ids, result.cpp_ids);
    for detail in &bb.details {
        println!("  bb_detail: {detail}");
    }
    if stages_enabled {
        if let Some(sc) = &result.stage_comparison {
            println!(
                "  stages: first_diff={} returned_order_diff={} unsorted_order_diff={}",
                sc.first_diff_stage.as_deref().unwrap_or("none"),
                sc.returned_order_diff,
                sc.unsorted_order_diff
            );
            for (stage, diffs) in &sc.stage_diffs {
                for diff in diffs {
                    println!("    {stage}: {diff}");
                }
            }
        }
        if let Some(raw) = &result.raw_diff {
            println!(
                "  raw: fim_orig bit_diffs={} max_abs={} | fim_seg len_match={} bit_diffs={} max_abs={} first_diff={:?}",
                raw.fim_orig_bit_diffs,
                raw.fim_orig_max_abs,
                raw.fim_seg_len_match,
                raw.fim_seg_bit_diffs,
                raw.fim_seg_max_abs,
                raw.fim_seg_first_diff
            );
            if !raw.fim_seg_first_diff_details.is_empty() {
                println!("    fim_seg_diff_details: {:?}", raw.fim_seg_first_diff_details);
            }
            println!(
                "  raw2: active_indices len_match={} first_diff={:?} | active_mag len_match={} bit_diffs={} max_abs={} | active_theta len_match={} bit_diffs={} max_abs={}",
                raw.active_index_len_match,
                raw.active_index_first_diff,
                raw.active_mag_len_match,
                raw.active_mag_bit_diffs,
                raw.active_mag_max_abs,
                raw.active_theta_len_match,
                raw.active_theta_bit_diffs,
                raw.active_theta_max_abs
            );
            println!(
                "  raw3: segments count_match={} compared={} max_coord={} max_theta={} max_length={} bit_diffs={} first_diff={:?} | quads count_match={} compared={} max_point={} max_perimeter={} bit_diffs={} first_diff={:?}",
                raw.segment_count_match,
                raw.segments_compared,
                raw.segment_max_coord_diff,
                raw.segment_max_theta_diff,
                raw.segment_max_length_diff,
                raw.segment_bit_diffs,
                raw.segment_first_diff,
                raw.quad_count_match,
                raw.quads_compared,
                raw.quad_max_point_diff,
                raw.quad_max_perimeter_diff,
                raw.quad_bit_diffs,
                raw.quad_first_diff
            );
        }
    }
}

fn is_image_file(path: &Path) -> bool {
    let Some(ext) = path.extension().and_then(|e| e.to_str()) else {
        return false;
    };
    matches!(
        ext.to_ascii_lowercase().as_str(),
        "png" | "jpg" | "jpeg" | "bmp" | "tif" | "tiff" | "webp"
    )
}

fn collect_image_paths(input: &Path) -> Result<Vec<PathBuf>> {
    if input.is_file() {
        return Ok(vec![input.to_path_buf()]);
    }
    if !input.is_dir() {
        return Err(format!("input path does not exist: {}", input.display()).into());
    }
    let mut paths = Vec::new();
    for entry in fs::read_dir(input)
        .map_err(|e| format!("cannot read directory {}: {e}", input.display()))?
    {
        let entry = entry?;
        let path = entry.path();
        if path.is_file() && is_image_file(&path) {
            paths.push(path);
        }
    }
    paths.sort();
    Ok(paths)
}

struct CompareSummary {
    files: usize,
    blackbox_exact_files: usize,
    blackbox_diff_files: usize,
    cyclic_shift_files: usize,
    returned_order_diff_files: usize,
    unsorted_order_diff_files: usize,
    stage_diff_files: usize,
    stage_first_diff_hist: BTreeMap<String, usize>,
    total_rust_dets: usize,
    total_cpp_dets: usize,
    max_corner_diff: f32,
    max_corner_diff_cyclic: f32,
    max_center_diff: f32,
    max_perimeter_diff: f32,
    max_fim_seg_abs: f32,
    max_fim_seg_bit_diffs: usize,
    max_segment_coord_diff: f32,
    max_quad_point_diff: f32,
}

impl Default for CompareSummary {
    fn default() -> Self {
        Self {
            files: 0,
            blackbox_exact_files: 0,
            blackbox_diff_files: 0,
            cyclic_shift_files: 0,
            returned_order_diff_files: 0,
            unsorted_order_diff_files: 0,
            stage_diff_files: 0,
            stage_first_diff_hist: BTreeMap::new(),
            total_rust_dets: 0,
            total_cpp_dets: 0,
            max_corner_diff: 0.0,
            max_corner_diff_cyclic: 0.0,
            max_center_diff: 0.0,
            max_perimeter_diff: 0.0,
            max_fim_seg_abs: 0.0,
            max_fim_seg_bit_diffs: 0,
            max_segment_coord_diff: 0.0,
            max_quad_point_diff: 0.0,
        }
    }
}

fn update_summary(summary: &mut CompareSummary, result: &CaseResult, stages_enabled: bool) {
    summary.files += 1;
    summary.total_rust_dets += result.blackbox.rust_count;
    summary.total_cpp_dets += result.blackbox.cpp_count;
    if result.blackbox.content_diff {
        summary.blackbox_diff_files += 1;
    } else {
        summary.blackbox_exact_files += 1;
    }
    if result.blackbox.cyclic_shift_detected {
        summary.cyclic_shift_files += 1;
    }
    summary.max_corner_diff = summary.max_corner_diff.max(result.blackbox.max_corner_diff);
    summary.max_corner_diff_cyclic = summary
        .max_corner_diff_cyclic
        .max(result.blackbox.max_corner_diff_cyclic);
    summary.max_center_diff = summary.max_center_diff.max(result.blackbox.max_center_diff);
    summary.max_perimeter_diff = summary
        .max_perimeter_diff
        .max(result.blackbox.max_perimeter_diff);
    if stages_enabled {
        if let Some(sc) = &result.stage_comparison {
            if sc.returned_order_diff {
                summary.returned_order_diff_files += 1;
            }
            if sc.unsorted_order_diff {
                summary.unsorted_order_diff_files += 1;
            }
            if sc.first_diff_stage.is_some() {
                summary.stage_diff_files += 1;
                let key = sc
                    .first_diff_stage
                    .clone()
                    .unwrap_or_else(|| "unknown".to_string());
                *summary.stage_first_diff_hist.entry(key).or_insert(0) += 1;
            }
        }
        if let Some(raw) = &result.raw_diff {
            summary.max_fim_seg_abs = summary.max_fim_seg_abs.max(raw.fim_seg_max_abs);
            summary.max_fim_seg_bit_diffs =
                summary.max_fim_seg_bit_diffs.max(raw.fim_seg_bit_diffs);
            summary.max_segment_coord_diff = summary
                .max_segment_coord_diff
                .max(raw.segment_max_coord_diff);
            summary.max_quad_point_diff = summary
                .max_quad_point_diff
                .max(raw.quad_max_point_diff);
        }
    }
}

fn print_summary(summary: &CompareSummary, stages_enabled: bool) {
    println!("=== summary ===");
    println!(
        "files={} blackbox_exact={} blackbox_diff={} cyclic_shift_files={} returned_order_diff_files={} unsorted_order_diff_files={} stage_diff_files={}",
        summary.files,
        summary.blackbox_exact_files,
        summary.blackbox_diff_files,
        summary.cyclic_shift_files,
        summary.returned_order_diff_files,
        summary.unsorted_order_diff_files,
        summary.stage_diff_files
    );
    println!(
        "detections: rust_total={} cpp_total={} max_corner={} max_corner_cyclic={} max_center={} max_perimeter={}",
        summary.total_rust_dets,
        summary.total_cpp_dets,
        summary.max_corner_diff,
        summary.max_corner_diff_cyclic,
        summary.max_center_diff,
        summary.max_perimeter_diff
    );
    if stages_enabled {
        println!(
            "raw: max_fim_seg_abs={} max_fim_seg_bit_diffs={} max_segment_coord_diff={} max_quad_point_diff={}",
            summary.max_fim_seg_abs,
            summary.max_fim_seg_bit_diffs,
            summary.max_segment_coord_diff,
            summary.max_quad_point_diff
        );
        println!("stage_first_diff_hist={:?}", summary.stage_first_diff_hist);
    }
}

fn run_compare(cli: &Cli, harness: &CppHarness) -> Result<()> {
    let input = cli
        .input
        .as_ref()
        .ok_or_else(|| "compare requires --input".to_string())?;
    let paths = collect_image_paths(input)?;
    if paths.is_empty() {
        return Err(format!("no image files found under {}", input.display()).into());
    }
    println!(
        "=== compare: {} file(s), fp-contract={}, opt={}, stages={} ===",
        paths.len(),
        harness.fp_contract,
        harness.opt,
        cli.stages
    );
    println!(
        "harness={} manifest={}",
        harness.binary.display(),
        harness.manifest_path.display()
    );
    let mut detector = AprilTag2Detector::new();
    let mut summary = CompareSummary::default();
    for path in &paths {
        let img = image::open(path)
            .map_err(|e| format!("cannot open image {}: {e}", path.display()))?;
        let gray = img.to_luma8();
        let (width, height) = gray.dimensions();
        let width = width as usize;
        let height = height as usize;
        let name = path
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("image")
            .to_string();
        let pixels = gray.into_raw();
        let result = analyze_case(
            &mut detector,
            harness,
            &name,
            &pixels,
            width,
            height,
            width,
            cli.stages,
        )?;
        print_case_result(&result, cli.stages);
        update_summary(&mut summary, &result, cli.stages);
    }
    print_summary(&summary, cli.stages);
    Ok(())
}

fn run_stride_invariance_check(
    detector: &mut AprilTag2Detector,
    harness: &CppHarness,
    case: &SyntheticCase,
    stages_enabled: bool,
) -> Result<()> {
    let Some(packed) = &case.packed_gray else {
        return Ok(());
    };
    let width = case.width;
    let height = case.height;
    println!(
        "  stride_check: packed(stride={}) vs padded(stride={})",
        width, case.stride
    );

    let packed_rust = detector.detect(GrayImageView {
        pixels: packed,
        width,
        height,
        stride: width,
    })?;
    let padded_rust = detector.detect(GrayImageView {
        pixels: &case.gray,
        width,
        height,
        stride: case.stride,
    })?;
    let packed_rust_records: Vec<stages::Det> =
        packed_rust.iter().map(stages::det_from_rust).collect();
    let padded_rust_records: Vec<stages::Det> =
        padded_rust.iter().map(stages::det_from_rust).collect();
    let rust_cmp = stages::compare_blackbox(&packed_rust_records, &padded_rust_records);

    let (packed_cpp_json, _) = harness.run_image(packed, width, height, width, false)?;
    let (padded_cpp_json, _) =
        harness.run_image(&case.gray, width, height, case.stride, false)?;
    let packed_cpp = stages::dets_from_json(
        packed_cpp_json
            .get("detections")
            .ok_or_else(|| "C++ harness JSON missing detections".to_string())?,
    )?;
    let padded_cpp = stages::dets_from_json(
        padded_cpp_json
            .get("detections")
            .ok_or_else(|| "C++ harness JSON missing detections".to_string())?,
    )?;
    let cpp_cmp = stages::compare_blackbox(&packed_cpp, &padded_cpp);

    let mut stage_equal = None;
    if stages_enabled {
        let mut packed_detector = AprilTag2Detector::new();
        let (_, packed_probe) = detect_with_stage_probe(
            &mut packed_detector,
            GrayImageView {
                pixels: packed,
                width,
                height,
                stride: width,
            },
        )?;
        let (_, padded_probe) = detect_with_stage_probe(
            detector,
            GrayImageView {
                pixels: &case.gray,
                width,
                height,
                stride: case.stride,
            },
        )?;
        let packed_stages = stages::rust_stages_json(&packed_probe);
        let padded_stages = stages::rust_stages_json(&padded_probe);
        stage_equal = Some(packed_stages == padded_stages);
    }
    println!(
        "  stride_check_result: rust_packed_vs_padded content_diff={} max_corner={} | cpp_packed_vs_padded content_diff={} max_corner={} | rust_stage_summary_equal={:?}",
        rust_cmp.content_diff,
        rust_cmp.max_corner_diff,
        cpp_cmp.content_diff,
        cpp_cmp.max_corner_diff,
        stage_equal
    );
    for detail in rust_cmp.details.iter().chain(cpp_cmp.details.iter()) {
        println!("    stride_detail: {detail}");
    }
    Ok(())
}

fn run_synthetic(cli: &Cli, harness: &CppHarness) -> Result<()> {
    println!(
        "=== synthetic: fp-contract={}, opt={}, stages={} ===",
        harness.fp_contract, harness.opt, cli.stages
    );
    println!(
        "harness={} manifest={}",
        harness.binary.display(),
        harness.manifest_path.display()
    );
    let cases = synthetic::synthetic_cases();
    let mut detector = AprilTag2Detector::new();
    let mut summary = CompareSummary::default();
    for case in &cases {
        println!("--- {} ---", case.note);
        let result = analyze_case(
            &mut detector,
            harness,
            &case.name,
            &case.gray,
            case.width,
            case.height,
            case.stride,
            cli.stages,
        )?;
        print_case_result(&result, cli.stages);
        update_summary(&mut summary, &result, cli.stages);
        run_stride_invariance_check(&mut detector, harness, case, cli.stages)?;
    }
    print_summary(&summary, cli.stages);
    Ok(())
}

fn run() -> Result<()> {
    let Some(cli) = parse_cli()? else {
        return Ok(());
    };
    let ref_dir = resolve_ref_dir(&cli)?;
    let harness = CppHarness::prepare(&ref_dir, &cli.fp_contract, &cli.opt)?;
    match cli.command.as_str() {
        "compare" => run_compare(&cli, &harness),
        "synthetic" => run_synthetic(&cli, &harness),
        other => Err(format!("unknown subcommand: {other}").into()),
    }
}

fn main() {
    if let Err(err) = run() {
        eprintln!("error: {err}");
        std::process::exit(1);
    }
}
