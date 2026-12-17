use apriltag2_rs::{ProbeCandidate, ProbeQuad, ProbeSegment, StageProbe, TagDetection};
use serde_json::{json, Map, Value};
use std::collections::{BTreeMap, BTreeSet};

use crate::cpp::RawDumps;

pub type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

const FNV_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
const FNV_PRIME: u64 = 0x0000_0100_0000_01b3;

fn fnv_bytes(mut hash: u64, bytes: &[u8]) -> u64 {
    for &byte in bytes {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(FNV_PRIME);
    }
    hash
}

fn fnv_u32(hash: u64, value: u32) -> u64 {
    fnv_bytes(hash, &value.to_le_bytes())
}

fn fnv_f32(hash: u64, value: f32) -> u64 {
    fnv_bytes(hash, &value.to_bits().to_le_bytes())
}

fn fnv_u64(hash: u64, value: u64) -> u64 {
    fnv_bytes(hash, &value.to_le_bytes())
}

fn hex_u64(value: u64) -> String {
    format!("0x{value:016x}")
}

fn hex_bits(value: u32) -> String {
    format!("0x{value:08x}")
}

fn hash_f32_slice(values: &[f32]) -> u64 {
    let mut hash = FNV_OFFSET;
    for &v in values {
        hash = fnv_f32(hash, v);
    }
    hash
}

fn hash_u32_slice(values: &[u32]) -> u64 {
    let mut hash = FNV_OFFSET;
    for &v in values {
        hash = fnv_u32(hash, v);
    }
    hash
}

fn hash_segments(segments: &[ProbeSegment]) -> u64 {
    let mut hash = FNV_OFFSET;
    for seg in segments {
        hash = fnv_f32(hash, seg.x0);
        hash = fnv_f32(hash, seg.y0);
        hash = fnv_f32(hash, seg.x1);
        hash = fnv_f32(hash, seg.y1);
        hash = fnv_f32(hash, seg.theta);
        hash = fnv_f32(hash, seg.length);
    }
    hash
}

fn hash_quads(quads: &[ProbeQuad]) -> u64 {
    let mut hash = FNV_OFFSET;
    for quad in quads {
        for &(x, y) in &quad.points {
            hash = fnv_f32(hash, x);
            hash = fnv_f32(hash, y);
        }
        hash = fnv_f32(hash, quad.perimeter);
    }
    hash
}

fn hash_candidates(candidates: &[ProbeCandidate]) -> u64 {
    let mut hash = FNV_OFFSET;
    for candidate in candidates {
        let bad = [u8::from(candidate.bad)];
        hash = fnv_bytes(hash, &bad);
        hash = fnv_u64(hash, candidate.tag_code);
    }
    hash
}

fn minmax_bits(values: &[f32]) -> (u32, u32) {
    let mut min_bits = 0u32;
    let mut max_bits = 0u32;
    let mut have_any = false;
    for &value in values {
        let bits = value.to_bits();
        if !have_any {
            min_bits = bits;
            max_bits = bits;
            have_any = true;
            continue;
        }
        let min_value = f32::from_bits(min_bits);
        let max_value = f32::from_bits(max_bits);
        if value < min_value || (value.is_nan() && !min_value.is_nan()) {
            min_bits = bits;
        }
        if value > max_value || (value.is_nan() && !max_value.is_nan()) {
            max_bits = bits;
        }
    }
    (min_bits, max_bits)
}

fn json_f32_bits(value: f32) -> Value {
    Value::from(f64::from(value))
}

pub fn rust_stages_json(probe: &StageProbe) -> Value {
    let mut stages = Map::new();

    let (s0_min, s0_max) = minmax_bits(&probe.fim_orig);
    stages.insert(
        "stage0".to_string(),
        json!({
            "hash": hex_u64(hash_f32_slice(&probe.fim_orig)),
            "min": json_f32_bits(f32::from_bits(s0_min)),
            "max": json_f32_bits(f32::from_bits(s0_max)),
            "min_bits": hex_bits(s0_min),
            "max_bits": hex_bits(s0_max),
        }),
    );

    let (s1_min, s1_max) = minmax_bits(&probe.fim_seg);
    stages.insert(
        "stage1".to_string(),
        json!({
            "hash": hex_u64(hash_f32_slice(&probe.fim_seg)),
            "min": json_f32_bits(f32::from_bits(s1_min)),
            "max": json_f32_bits(f32::from_bits(s1_max)),
            "min_bits": hex_bits(s1_min),
            "max_bits": hex_bits(s1_max),
        }),
    );

    let (mag_min, mag_max) = minmax_bits(&probe.active_mag);
    let (theta_min, theta_max) = minmax_bits(&probe.active_theta);
    stages.insert(
        "stage2".to_string(),
        json!({
            "active_pixels": probe.active_indices.len(),
            "index_hash": hex_u64(hash_u32_slice(&probe.active_indices)),
            "mag_hash": hex_u64(hash_f32_slice(&probe.active_mag)),
            "theta_hash": hex_u64(hash_f32_slice(&probe.active_theta)),
            "mag_min_bits": hex_bits(mag_min),
            "mag_max_bits": hex_bits(mag_max),
            "theta_min_bits": hex_bits(theta_min),
            "theta_max_bits": hex_bits(theta_max),
        }),
    );

    stages.insert(
        "stage3".to_string(),
        json!({
            "edges": probe.edge_count,
            "buckets": probe.edge_bucket_counts,
            "edge_hash": hex_u64(probe.edge_hash),
        }),
    );

    stages.insert(
        "stage4".to_string(),
        json!({
            "active_clusters": probe.active_clusters,
            "cluster_points": probe.cluster_points,
            "clusters_hash": hex_u64(probe.clusters_hash),
        }),
    );

    let first_segments: Vec<Value> = probe
        .segments
        .iter()
        .take(8)
        .map(|seg| {
            json!({
                "x0": json_f32_bits(seg.x0),
                "y0": json_f32_bits(seg.y0),
                "x1": json_f32_bits(seg.x1),
                "y1": json_f32_bits(seg.y1),
                "theta": json_f32_bits(seg.theta),
                "length": json_f32_bits(seg.length),
            })
        })
        .collect();
    let mut sum_x0 = 0.0f64;
    let mut sum_y0 = 0.0f64;
    let mut sum_x1 = 0.0f64;
    let mut sum_y1 = 0.0f64;
    let mut sum_length = 0.0f64;
    for seg in &probe.segments {
        sum_x0 += f64::from(seg.x0);
        sum_y0 += f64::from(seg.y0);
        sum_x1 += f64::from(seg.x1);
        sum_y1 += f64::from(seg.y1);
        sum_length += f64::from(seg.length);
    }
    stages.insert(
        "stage5".to_string(),
        json!({
            "segments": probe.segments.len(),
            "hash": hex_u64(hash_segments(&probe.segments)),
            "first": first_segments,
            "sum_x0": sum_x0,
            "sum_y0": sum_y0,
            "sum_x1": sum_x1,
            "sum_y1": sum_y1,
            "sum_length": sum_length,
        }),
    );

    stages.insert(
        "stage6".to_string(),
        json!({
            "child_links": probe.child_links,
            "pairs_hash": hex_u64(probe.child_pairs_hash),
        }),
    );

    let first_quads: Vec<Value> = probe
        .quads
        .iter()
        .take(8)
        .map(|quad| {
            let points: Vec<Value> = quad
                .points
                .iter()
                .map(|&(x, y)| json!([json_f32_bits(x), json_f32_bits(y)]))
                .collect();
            json!({
                "points": points,
                "perimeter": json_f32_bits(quad.perimeter),
            })
        })
        .collect();
    stages.insert(
        "stage7".to_string(),
        json!({
            "quads": probe.quads.len(),
            "hash": hex_u64(hash_quads(&probe.quads)),
            "first": first_quads,
        }),
    );

    let bad_count = probe
        .stage8_candidates
        .iter()
        .filter(|candidate| candidate.bad)
        .count();
    let first_codes: Vec<Value> = probe
        .stage8_candidates
        .iter()
        .take(16)
        .map(|candidate| Value::String(format!("0x{:x}", candidate.tag_code)))
        .collect();
    let accepted_ids: Vec<i32> = probe
        .stage8_accepted
        .iter()
        .map(|det| det.tag_id)
        .collect();
    stages.insert(
        "stage8".to_string(),
        json!({
            "candidates": probe.stage8_candidates.len(),
            "bad": bad_count,
            "tag_codes_hash": hex_u64(hash_candidates(&probe.stage8_candidates)),
            "first_tag_codes": first_codes,
            "accepted": probe.stage8_accepted.len(),
            "accepted_ids": accepted_ids,
        }),
    );

    let unsorted_order: Vec<i32> = probe
        .detections_pre_sort
        .iter()
        .map(|det| det.tag_id)
        .collect();
    let returned_order: Vec<i32> = probe.detections.iter().map(|det| det.tag_id).collect();
    stages.insert(
        "stage9".to_string(),
        json!({
            "count": probe.detections.len(),
            "unsorted_order": unsorted_order,
            "returned_order": returned_order,
        }),
    );

    Value::Object(stages)
}

fn is_diagnostic_key(key: &str) -> bool {
    matches!(
        key,
        "min"
            | "max"
            | "first"
            | "sum_x0"
            | "sum_y0"
            | "sum_x1"
            | "sum_y1"
            | "sum_length"
            | "detections"
    )
}

fn collect_value_diffs(
    path: &str,
    cpp: Option<&Value>,
    rust: Option<&Value>,
    out: &mut Vec<String>,
) {
    match (cpp, rust) {
        (Some(Value::Object(cpp_map)), Some(Value::Object(rust_map))) => {
            let mut keys: BTreeSet<&str> = BTreeSet::new();
            for key in cpp_map.keys() {
                keys.insert(key.as_str());
            }
            for key in rust_map.keys() {
                keys.insert(key.as_str());
            }
            for key in keys {
                if is_diagnostic_key(key) {
                    continue;
                }
                let child_path = format!("{path}.{key}");
                collect_value_diffs(
                    &child_path,
                    cpp_map.get(key),
                    rust_map.get(key),
                    out,
                );
            }
        }
        (Some(cpp_value), Some(rust_value)) => {
            if cpp_value != rust_value {
                out.push(format!("{path}: cpp={cpp_value} rust={rust_value}"));
            }
        }
        (Some(cpp_value), None) => {
            out.push(format!("{path}: cpp={cpp_value} rust=<missing>"));
        }
        (None, Some(rust_value)) => {
            out.push(format!("{path}: cpp=<missing> rust={rust_value}"));
        }
        (None, None) => {}
    }
}

pub struct StageComparison {
    pub first_diff_stage: Option<String>,
    pub stage_diffs: Vec<(String, Vec<String>)>,
    pub returned_order_diff: bool,
    pub unsorted_order_diff: bool,
}

pub fn compare_stages(
    cpp_stages: &Value,
    rust_stages: &Value,
    blackbox_content_diff: bool,
) -> StageComparison {
    let mut stage_diffs = Vec::new();
    let mut first_diff_stage = None;
    let mut returned_order_diff = false;
    let mut unsorted_order_diff = false;

    for stage_idx in 0..=8 {
        let name = format!("stage{stage_idx}");
        let cpp = cpp_stages.get(&name).and_then(Value::as_object);
        let rust = rust_stages.get(&name).and_then(Value::as_object);
        let mut diffs = Vec::new();
        match (cpp, rust) {
            (Some(cpp_map), Some(rust_map)) => {
                let cpp_value = Value::Object(cpp_map.clone());
                let rust_value = Value::Object(rust_map.clone());
                collect_value_diffs(&name, Some(&cpp_value), Some(&rust_value), &mut diffs);
            }
            (None, None) => {}
            _ => diffs.push(format!("{name}: missing summary in one implementation")),
        }
        if !diffs.is_empty() {
            if first_diff_stage.is_none() {
                first_diff_stage = Some(name.clone());
            }
            stage_diffs.push((name, diffs));
        }
    }

    // Stage 9: compare deduplicated order before Rust's final tag_id sort.
    let mut s9_diffs = Vec::new();
    let cpp_s9 = cpp_stages.get("stage9");
    let rust_s9 = rust_stages.get("stage9");
    let cpp_count = cpp_s9.and_then(|v| v.get("count")).and_then(Value::as_u64);
    let rust_count = rust_s9.and_then(|v| v.get("count")).and_then(Value::as_u64);
    if cpp_count != rust_count {
        s9_diffs.push(format!(
            "stage9.count: cpp={cpp_count:?} rust={rust_count:?}"
        ));
    }
    let cpp_unsorted = cpp_s9.and_then(|v| v.get("unsorted_order")).cloned();
    let rust_unsorted = rust_s9
        .and_then(|v| v.get("unsorted_order"))
        .cloned();
    if cpp_unsorted != rust_unsorted {
        unsorted_order_diff = true;
        s9_diffs.push(format!(
            "stage9.unsorted_order: cpp={cpp_unsorted:?} rust={rust_unsorted:?}"
        ));
    }
    let cpp_returned = cpp_s9.and_then(|v| v.get("returned_order")).cloned();
    let rust_returned = rust_s9
        .and_then(|v| v.get("returned_order"))
        .cloned();
    if cpp_returned != rust_returned {
        returned_order_diff = true;
        s9_diffs.push(format!(
            "stage9.returned_order: cpp={cpp_returned:?} rust={rust_returned:?} (rust returns sorted by tag_id)"
        ));
    }
    if blackbox_content_diff {
        s9_diffs.push("stage9: detection fields differ (see blackbox comparison)".to_string());
    }
    if !s9_diffs.is_empty() {
        if first_diff_stage.is_none() {
            first_diff_stage = Some("stage9".to_string());
        }
        stage_diffs.push(("stage9".to_string(), s9_diffs));
    }

    StageComparison {
        first_diff_stage,
        stage_diffs,
        returned_order_diff,
        unsorted_order_diff,
    }
}

#[derive(Clone, Debug)]
pub struct Det {
    pub tag_id: i32,
    pub hamming: u8,
    pub perimeter: f32,
    pub center: [f32; 2],
    pub corners: [[f32; 2]; 4],
}

pub fn det_from_rust(det: &TagDetection) -> Det {
    Det {
        tag_id: det.tag_id,
        hamming: det.hamming,
        perimeter: det.perimeter_px,
        center: [det.center.x, det.center.y],
        corners: [
            [det.corners[0].x, det.corners[0].y],
            [det.corners[1].x, det.corners[1].y],
            [det.corners[2].x, det.corners[2].y],
            [det.corners[3].x, det.corners[3].y],
        ],
    }
}

fn parse_bits(value: &Value) -> Result<u32> {
    let text = value
        .as_str()
        .ok_or_else(|| "expected hex bit string".to_string())?;
    let hex = text
        .strip_prefix("0x")
        .ok_or_else(|| format!("expected 0x prefix in {text}"))?;
    u32::from_str_radix(hex, 16).map_err(|e| format!("invalid f32 bits {text}: {e}").into())
}

fn parse_bits_f32(value: &Value) -> Result<f32> {
    Ok(f32::from_bits(parse_bits(value)?))
}

pub fn det_from_json(value: &Value) -> Result<Det> {
    let tag_id = value
        .get("tag_id")
        .and_then(Value::as_i64)
        .ok_or_else(|| "missing detection tag_id".to_string())? as i32;
    let hamming = value
        .get("hamming")
        .and_then(Value::as_u64)
        .ok_or_else(|| "missing detection hamming".to_string())? as u8;
    let perimeter = parse_bits_f32(
        value
            .get("perimeter_bits")
            .ok_or_else(|| "missing detection perimeter_bits".to_string())?,
    )?;
    let center_bits = value
        .get("center_bits")
        .and_then(Value::as_array)
        .ok_or_else(|| "missing detection center_bits".to_string())?;
    if center_bits.len() != 2 {
        return Err("center_bits must have 2 entries".into());
    }
    let center = [
        parse_bits_f32(&center_bits[0])?,
        parse_bits_f32(&center_bits[1])?,
    ];
    let corners_bits = value
        .get("corners_bits")
        .and_then(Value::as_array)
        .ok_or_else(|| "missing detection corners_bits".to_string())?;
    if corners_bits.len() != 4 {
        return Err("corners_bits must have 4 entries".into());
    }
    let mut corners = [[0.0f32; 2]; 4];
    for (i, corner) in corners_bits.iter().enumerate() {
        let pair = corner
            .as_array()
            .ok_or_else(|| "corner bits must be an array".to_string())?;
        if pair.len() != 2 {
            return Err("corner bits must have 2 entries".into());
        }
        corners[i] = [parse_bits_f32(&pair[0])?, parse_bits_f32(&pair[1])?];
    }
    Ok(Det {
        tag_id,
        hamming,
        perimeter,
        center,
        corners,
    })
}

pub fn dets_from_json(detections: &Value) -> Result<Vec<Det>> {
    let array = detections
        .as_array()
        .ok_or_else(|| "detections is not an array".to_string())?;
    let mut out = Vec::with_capacity(array.len());
    for value in array {
        out.push(det_from_json(value)?);
    }
    Ok(out)
}

fn abs_diff_f32(a: f32, b: f32) -> f32 {
    if a.to_bits() == b.to_bits() {
        0.0
    } else if a.is_nan() || b.is_nan() {
        f32::INFINITY
    } else {
        (a - b).abs()
    }
}

fn max_abs_f32(a: f32, b: f32) -> f32 {
    if b.is_nan() {
        a
    } else if b > a {
        b
    } else {
        a
    }
}

fn max_corner_diff(a: &Det, b: &Det) -> f32 {
    let mut worst = 0.0f32;
    for i in 0..4 {
        worst = max_abs_f32(
            worst,
            abs_diff_f32(a.corners[i][0], b.corners[i][0]),
        );
        worst = max_abs_f32(
            worst,
            abs_diff_f32(a.corners[i][1], b.corners[i][1]),
        );
    }
    worst
}

fn max_corner_diff_cyclic(a: &Det, b: &Det, shift: usize) -> f32 {
    let mut worst = 0.0f32;
    for (i, corner) in a.corners.iter().enumerate() {
        let j = (i + shift) % 4;
        worst = max_abs_f32(worst, abs_diff_f32(corner[0], b.corners[j][0]));
        worst = max_abs_f32(worst, abs_diff_f32(corner[1], b.corners[j][1]));
    }
    worst
}

pub struct BlackboxReport {
    pub rust_count: usize,
    pub cpp_count: usize,
    pub ids_match_order: bool,
    pub ids_match_set: bool,
    pub matched_pairs: usize,
    pub bit_exact: usize,
    pub max_corner_diff: f32,
    pub max_corner_diff_cyclic: f32,
    pub max_center_diff: f32,
    pub max_perimeter_diff: f32,
    pub max_hamming_diff: usize,
    pub cyclic_shift_detected: bool,
    pub content_diff: bool,
    pub details: Vec<String>,
}

fn greedy_match_group(
    rust_dets: &[Det],
    cpp_dets: &[Det],
    rust_indices: &[usize],
    cpp_indices: &[usize],
) -> Vec<(usize, usize)> {
    let mut unmatched: Vec<usize> = rust_indices.to_vec();
    let mut pairs = Vec::new();
    for &c_idx in cpp_indices {
        let mut best_pos: Option<usize> = None;
        let mut best_dist = f32::INFINITY;
        for (pos, &r_idx) in unmatched.iter().enumerate() {
            let dist = max_corner_diff(&cpp_dets[c_idx], &rust_dets[r_idx]);
            if dist < best_dist {
                best_dist = dist;
                best_pos = Some(pos);
            }
        }
        if let Some(pos) = best_pos {
            let r_idx = unmatched.remove(pos);
            pairs.push((c_idx, r_idx));
        }
    }
    pairs
}

pub fn compare_blackbox(rust_dets: &[Det], cpp_dets: &[Det]) -> BlackboxReport {
    let mut details = Vec::new();
    let rust_ids: Vec<i32> = rust_dets.iter().map(|d| d.tag_id).collect();
    let cpp_ids: Vec<i32> = cpp_dets.iter().map(|d| d.tag_id).collect();
    let ids_match_order = rust_ids == cpp_ids;
    let mut rust_sorted = rust_ids.clone();
    let mut cpp_sorted = cpp_ids.clone();
    rust_sorted.sort_unstable();
    cpp_sorted.sort_unstable();
    let ids_match_set = rust_sorted == cpp_sorted;
    if !ids_match_set {
        details.push(format!(
            "tag_id multiset mismatch: rust={rust_ids:?} cpp={cpp_ids:?}"
        ));
    } else if !ids_match_order {
        details.push(format!(
            "tag_id order mismatch: rust={rust_ids:?} cpp={cpp_ids:?}"
        ));
    }

    let mut rust_groups: BTreeMap<i32, Vec<usize>> = BTreeMap::new();
    for (i, det) in rust_dets.iter().enumerate() {
        rust_groups.entry(det.tag_id).or_default().push(i);
    }
    let mut cpp_groups: BTreeMap<i32, Vec<usize>> = BTreeMap::new();
    for (i, det) in cpp_dets.iter().enumerate() {
        cpp_groups.entry(det.tag_id).or_default().push(i);
    }

    let mut overall_corner_diff = 0.0f32;
    let mut overall_corner_diff_cyclic = 0.0f32;
    let mut max_center_diff = 0.0f32;
    let mut max_perimeter_diff = 0.0f32;
    let mut max_hamming_diff = 0usize;
    let mut matched_pairs = 0usize;
    let mut bit_exact = 0usize;
    let mut cyclic_shift_detected = false;
    let mut pair_details: Vec<(f32, String)> = Vec::new();

    let all_ids: BTreeSet<i32> = rust_groups
        .keys()
        .chain(cpp_groups.keys())
        .copied()
        .collect();
    for id in all_ids {
        let rust_group = rust_groups.get(&id).cloned().unwrap_or_default();
        let cpp_group = cpp_groups.get(&id).cloned().unwrap_or_default();
        if rust_group.len() != cpp_group.len() {
            details.push(format!(
                "tag_id {id}: rust count {} vs cpp count {}",
                rust_group.len(),
                cpp_group.len()
            ));
        }
        let pairs = greedy_match_group(rust_dets, cpp_dets, &rust_group, &cpp_group);
        if pairs.len() != rust_group.len().max(cpp_group.len()) {
            details.push(format!(
                "tag_id {id}: only {} of {} detections matched",
                pairs.len(),
                rust_group.len().max(cpp_group.len())
            ));
        }
        for (c_idx, r_idx) in pairs {
            matched_pairs += 1;
            let rust_det = &rust_dets[r_idx];
            let cpp_det = &cpp_dets[c_idx];
            let raw_corner = max_corner_diff(cpp_det, rust_det);
            overall_corner_diff = max_abs_f32(overall_corner_diff, raw_corner);

            let mut best_shift = 0usize;
            let mut best_shift_diff = raw_corner;
            for shift in 1..4 {
                let diff = max_corner_diff_cyclic(cpp_det, rust_det, shift);
                if diff < best_shift_diff {
                    best_shift_diff = diff;
                    best_shift = shift;
                }
            }
            overall_corner_diff_cyclic =
                max_abs_f32(overall_corner_diff_cyclic, best_shift_diff);
            if best_shift != 0 {
                cyclic_shift_detected = true;
                details.push(format!(
                    "tag_id {id}: corner cycle start shifted by {best_shift} (raw_max={raw_corner:.9}, shifted_max={best_shift_diff:.9})"
                ));
            }
            let center_diff = max_abs_f32(
                max_abs_f32(
                    0.0,
                    abs_diff_f32(cpp_det.center[0], rust_det.center[0]),
                ),
                abs_diff_f32(cpp_det.center[1], rust_det.center[1]),
            );
            max_center_diff = max_abs_f32(max_center_diff, center_diff);
            max_perimeter_diff = max_abs_f32(
                max_perimeter_diff,
                abs_diff_f32(cpp_det.perimeter, rust_det.perimeter),
            );
            max_hamming_diff = max_hamming_diff.max(
                (i32::from(cpp_det.hamming) - i32::from(rust_det.hamming))
                    .unsigned_abs() as usize,
            );

            let exact = cpp_det.tag_id == rust_det.tag_id
                && cpp_det.hamming == rust_det.hamming
                && cpp_det.perimeter.to_bits() == rust_det.perimeter.to_bits()
                && cpp_det.center[0].to_bits() == rust_det.center[0].to_bits()
                && cpp_det.center[1].to_bits() == rust_det.center[1].to_bits()
                && (0..4).all(|i| {
                    cpp_det.corners[i][0].to_bits() == rust_det.corners[i][0].to_bits()
                        && cpp_det.corners[i][1].to_bits()
                            == rust_det.corners[i][1].to_bits()
                });
            if exact {
                bit_exact += 1;
            }
            if !exact || best_shift_diff > 0.0 {
                pair_details.push((
                    best_shift_diff,
                    format!(
                        "tag_id {id}: raw_corner_max={raw_corner:.9}, best_shift={best_shift}, shifted_corner_max={best_shift_diff:.9}, center_max={center_diff:.9}, perimeter_diff={:.9}, hamming_diff={}",
                        abs_diff_f32(cpp_det.perimeter, rust_det.perimeter),
                        (i32::from(cpp_det.hamming) - i32::from(rust_det.hamming)).unsigned_abs()
                    ),
                ));
            }
        }
    }
    pair_details.sort_by(|a, b| b.0.total_cmp(&a.0));
    if !pair_details.is_empty() && details.len() < 20 {
        details.push(format!("matching pairs needing >0 bit diff: {}", pair_details.len()));
        for (_, line) in pair_details.iter().take(8) {
            details.push(line.clone());
        }
    }

    let content_diff = !ids_match_set
        || matched_pairs != rust_dets.len()
        || matched_pairs != cpp_dets.len()
        || bit_exact != matched_pairs
        || max_hamming_diff != 0;

    BlackboxReport {
        rust_count: rust_dets.len(),
        cpp_count: cpp_dets.len(),
        ids_match_order,
        ids_match_set,
        matched_pairs,
        bit_exact,
        max_corner_diff: overall_corner_diff,
        max_corner_diff_cyclic: overall_corner_diff_cyclic,
        max_center_diff,
        max_perimeter_diff,
        max_hamming_diff,
        cyclic_shift_detected,
        content_diff,
        details,
    }
}

pub struct RawDiffReport {
    pub fim_orig_max_abs: f32,
    pub fim_orig_bit_diffs: usize,
    pub fim_seg_len_match: bool,
    pub fim_seg_max_abs: f32,
    pub fim_seg_bit_diffs: usize,
    pub fim_seg_first_diff: Option<usize>,
    pub fim_seg_first_diff_details: Vec<(usize, f32, f32)>,
    pub active_index_len_match: bool,
    pub active_index_first_diff: Option<usize>,
    pub active_mag_len_match: bool,
    pub active_mag_max_abs: f32,
    pub active_mag_bit_diffs: usize,
    pub active_theta_len_match: bool,
    pub active_theta_max_abs: f32,
    pub active_theta_bit_diffs: usize,
    pub segment_count_match: bool,
    pub segments_compared: usize,
    pub segment_max_coord_diff: f32,
    pub segment_max_theta_diff: f32,
    pub segment_max_length_diff: f32,
    pub segment_bit_diffs: usize,
    pub segment_first_diff: Option<(usize, &'static str)>,
    pub quad_count_match: bool,
    pub quads_compared: usize,
    pub quad_max_point_diff: f32,
    pub quad_max_perimeter_diff: f32,
    pub quad_bit_diffs: usize,
    pub quad_first_diff: Option<(usize, &'static str)>,
}

fn compare_f32_slices(cpp: &[f32], rust: &[f32]) -> (usize, f32, Option<usize>) {
    let mut bit_diffs = 0usize;
    let mut max_abs = 0.0f32;
    let mut first = None;
    let n = cpp.len().min(rust.len());
    for i in 0..n {
        if cpp[i].to_bits() != rust[i].to_bits() {
            bit_diffs += 1;
            if first.is_none() {
                first = Some(i);
            }
        }
        max_abs = max_abs_f32(max_abs, abs_diff_f32(cpp[i], rust[i]));
    }
    if cpp.len() != rust.len() {
        bit_diffs += cpp.len().abs_diff(rust.len());
        if first.is_none() {
            first = Some(n);
        }
    }
    (bit_diffs, max_abs, first)
}

pub fn compute_raw_diff(probe: &StageProbe, dumps: &RawDumps) -> RawDiffReport {
    let (fim_orig_bit_diffs, fim_orig_max_abs, _) =
        compare_f32_slices(&dumps.fim_orig, &probe.fim_orig);
    let (fim_seg_bit_diffs, fim_seg_max_abs, fim_seg_first_diff) =
        compare_f32_slices(&dumps.fim_seg, &probe.fim_seg);
    let fim_seg_len_match = dumps.fim_seg.len() == probe.fim_seg.len();
    let mut fim_seg_first_diff_details = Vec::new();
    for i in 0..dumps.fim_seg.len().min(probe.fim_seg.len()) {
        if dumps.fim_seg[i].to_bits() != probe.fim_seg[i].to_bits() {
            fim_seg_first_diff_details.push((i, dumps.fim_seg[i], probe.fim_seg[i]));
            if fim_seg_first_diff_details.len() >= 8 {
                break;
            }
        }
    }

    let active_index_len_match = dumps.active_indices.len() == probe.active_indices.len();
    let active_index_first_diff = dumps
        .active_indices
        .iter()
        .zip(probe.active_indices.iter())
        .position(|(a, b)| a != b)
        .or_else(|| {
            if active_index_len_match {
                None
            } else {
                Some(dumps.active_indices.len().min(probe.active_indices.len()))
            }
        });
    let active_mag_len_match = dumps.active_mag.len() == probe.active_mag.len();
    let (active_mag_bit_diffs, active_mag_max_abs, _) =
        compare_f32_slices(&dumps.active_mag, &probe.active_mag);
    let active_theta_len_match = dumps.active_theta.len() == probe.active_theta.len();
    let (active_theta_bit_diffs, active_theta_max_abs, _) =
        compare_f32_slices(&dumps.active_theta, &probe.active_theta);

    let segment_count_match = dumps.segments.len() == probe.segments.len();
    let segments_compared = dumps.segments.len().min(probe.segments.len());
    let mut segment_max_coord_diff = 0.0f32;
    let mut segment_max_theta_diff = 0.0f32;
    let mut segment_max_length_diff = 0.0f32;
    let mut segment_bit_diffs = 0usize;
    let mut segment_first_diff = None;
    if !segment_count_match && segment_first_diff.is_none() {
        segment_first_diff = Some((segments_compared, "count"));
    }
    for i in 0..segments_compared {
        let c = dumps.segments[i];
        let r = probe.segments[i];
        let rv = [r.x0, r.y0, r.x1, r.y1, r.theta, r.length];
        let names = ["x0", "y0", "x1", "y1", "theta", "length"];
        for k in 0..6 {
            let diff = abs_diff_f32(c[k], rv[k]);
            if c[k].to_bits() != rv[k].to_bits() {
                segment_bit_diffs += 1;
                if segment_first_diff.is_none() {
                    segment_first_diff = Some((i, names[k]));
                }
            }
            if k < 4 {
                segment_max_coord_diff = max_abs_f32(segment_max_coord_diff, diff);
            } else if k == 4 {
                segment_max_theta_diff = max_abs_f32(segment_max_theta_diff, diff);
            } else {
                segment_max_length_diff = max_abs_f32(segment_max_length_diff, diff);
            }
        }
    }

    let quad_count_match = dumps.quads.len() == probe.quads.len();
    let quads_compared = dumps.quads.len().min(probe.quads.len());
    let mut quad_max_point_diff = 0.0f32;
    let mut quad_max_perimeter_diff = 0.0f32;
    let mut quad_bit_diffs = 0usize;
    let mut quad_first_diff = None;
    if !quad_count_match && quad_first_diff.is_none() {
        quad_first_diff = Some((quads_compared, "count"));
    }
    for i in 0..quads_compared {
        let c = dumps.quads[i];
        let r = probe.quads[i];
        let mut rv = [0.0f32; 9];
        for (k, &(x, y)) in r.points.iter().enumerate() {
            rv[k * 2] = x;
            rv[k * 2 + 1] = y;
        }
        rv[8] = r.perimeter;
        for k in 0..9 {
            let diff = abs_diff_f32(c[k], rv[k]);
            if c[k].to_bits() != rv[k].to_bits() {
                quad_bit_diffs += 1;
                if quad_first_diff.is_none() {
                    quad_first_diff = Some((i, if k == 8 { "perimeter" } else { "point" }));
                }
            }
            if k < 8 {
                quad_max_point_diff = max_abs_f32(quad_max_point_diff, diff);
            } else {
                quad_max_perimeter_diff = max_abs_f32(quad_max_perimeter_diff, diff);
            }
        }
    }

    RawDiffReport {
        fim_orig_max_abs,
        fim_orig_bit_diffs,
        fim_seg_len_match,
        fim_seg_max_abs,
        fim_seg_bit_diffs,
        fim_seg_first_diff,
        fim_seg_first_diff_details,
        active_index_len_match,
        active_index_first_diff,
        active_mag_len_match,
        active_mag_max_abs,
        active_mag_bit_diffs,
        active_theta_len_match,
        active_theta_max_abs,
        active_theta_bit_diffs,
        segment_count_match,
        segments_compared,
        segment_max_coord_diff,
        segment_max_theta_diff,
        segment_max_length_diff,
        segment_bit_diffs,
        segment_first_diff,
        quad_count_match,
        quads_compared,
        quad_max_point_diff,
        quad_max_perimeter_diff,
        quad_bit_diffs,
        quad_first_diff,
    }
}
