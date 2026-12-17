use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};

pub type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

const HARNESS_SRC: &str = include_str!("../cpp/harness.cpp");
const PROBE_HEADER_SRC: &str = include_str!("../cpp/parity_probe.h");

const SOURCE_NAMES: &[&str] = &[
    "Edge.cpp",
    "FloatImage.cpp",
    "GLine2D.cpp",
    "GLineSegment2D.cpp",
    "Gaussian.cpp",
    "GrayModel.cpp",
    "Homography33.cpp",
    "MathUtil.cpp",
    "Quad.cpp",
    "Segment.cpp",
    "TagFamily.cpp",
    "UnionFindSimple.cpp",
    "TagDetection.cpp",
    "TagDetector.cpp",
];

const HEADER_NAMES: &[&str] = &[
    "TagDetector.h",
    "TagDetection.h",
    "Homography33.h",
    "TagFamily.h",
    "Tag36h11.h",
];

static TEMP_COUNTER: AtomicU64 = AtomicU64::new(0);

pub struct RawDumps {
    pub fim_orig: Vec<f32>,
    pub fim_seg: Vec<f32>,
    pub active_indices: Vec<u32>,
    pub active_mag: Vec<f32>,
    pub active_theta: Vec<f32>,
    pub segments: Vec<[f32; 6]>,
    pub quads: Vec<[f32; 9]>,
}

pub struct CppHarness {
    pub binary: PathBuf,
    pub manifest_path: PathBuf,
    pub tmp_dir: PathBuf,
    pub fp_contract: String,
    pub opt: String,
}

fn fnv_bytes(mut hash: u64, bytes: &[u8]) -> u64 {
    for &byte in bytes {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    hash
}

fn fnv_text(text: &str) -> String {
    format!("0x{:016x}", fnv_bytes(0xcbf2_9ce4_8422_2325, text.as_bytes()))
}

fn normalize_newlines(text: &str) -> String {
    text.replace("\r\n", "\n")
}

fn strip_opencv_includes(src: &str) -> (String, usize) {
    let mut out = String::with_capacity(src.len());
    let mut removed = 0usize;
    for line in src.lines() {
        let trimmed = line.trim_start();
        if trimmed.starts_with("#include") && trimmed.contains("opencv") {
            removed += 1;
            continue;
        }
        out.push_str(line);
        out.push('\n');
    }
    (out, removed)
}

fn remove_line_containing(src: &str, needle: &str) -> (String, usize) {
    let mut out = String::with_capacity(src.len());
    let mut removed = 0usize;
    for line in src.lines() {
        if line.contains(needle) {
            removed += 1;
            continue;
        }
        out.push_str(line);
        out.push('\n');
    }
    (out, removed)
}

fn insert_before_unique(src: &str, anchor: &str, insertion: &str) -> Result<String> {
    let mut matches = src.match_indices(anchor);
    let Some((pos, _)) = matches.next() else {
        return Err(format!("anchor not found while preprocessing C++ source: {anchor}").into());
    };
    if matches.next().is_some() {
        return Err(format!("anchor appears more than once while preprocessing: {anchor}").into());
    }
    let mut out = String::with_capacity(src.len() + insertion.len());
    out.push_str(&src[..pos]);
    out.push_str(insertion);
    out.push_str(&src[pos..]);
    Ok(out)
}

fn replace_required(src: &str, from: &str, to: &str) -> Result<(String, usize)> {
    let count = src.matches(from).count();
    if count == 0 {
        return Err(format!("pattern not found while preprocessing C++ source: {from}").into());
    }
    Ok((src.replace(from, to), count))
}

fn scrub_debug_statements(src: &str) -> (String, usize) {
    let bytes = src.as_bytes();
    let len = bytes.len();
    let mut out: Vec<u8> = Vec::with_capacity(len);
    let mut i = 0usize;
    let mut removed = 0usize;

    while i < len {
        if bytes[i] == b'/' && i + 1 < len && bytes[i + 1] == b'/' {
            let start = i;
            while i < len && bytes[i] != b'\n' {
                i += 1;
            }
            out.extend_from_slice(&bytes[start..i]);
            continue;
        }
        if bytes[i] == b'/' && i + 1 < len && bytes[i + 1] == b'*' {
            let start = i;
            i += 2;
            while i + 1 < len && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                i += 1;
            }
            i = (i + 2).min(len);
            out.extend_from_slice(&bytes[start..i]);
            continue;
        }
        if bytes[i] == b'"' || bytes[i] == b'\'' {
            let quote = bytes[i];
            let start = i;
            i += 1;
            while i < len {
                if bytes[i] == b'\\' {
                    i = (i + 2).min(len);
                    continue;
                }
                if bytes[i] == quote {
                    i += 1;
                    break;
                }
                i += 1;
            }
            out.extend_from_slice(&bytes[start..i]);
            continue;
        }
        if bytes[i].is_ascii_alphabetic() || bytes[i] == b'_' {
            let start = i;
            while i < len && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_') {
                i += 1;
            }
            let ident = &bytes[start..i];
            let prev_is_ident = start > 0
                && (bytes[start - 1].is_ascii_alphanumeric()
                    || matches!(bytes[start - 1], b'_' | b'.' | b'>'));
            if prev_is_ident {
                out.extend_from_slice(&bytes[start..i]);
                continue;
            }

            let mut skip_statement = false;
            if ident == b"printf" {
                let mut j = i;
                while j < len && bytes[j].is_ascii_whitespace() {
                    j += 1;
                }
                if j < len && bytes[j] == b'(' {
                    skip_statement = true;
                }
            } else if ident == b"std" {
                // Match std::cout / std::cerr.
                let tail = &bytes[i..];
                if tail.starts_with(b"::cout") || tail.starts_with(b"::cerr") {
                    let mut j = i + 6;
                    while j < len && bytes[j].is_ascii_whitespace() {
                        j += 1;
                    }
                    if j + 1 < len && bytes[j] == b'<' && bytes[j + 1] == b'<' {
                        skip_statement = true;
                    }
                }
            } else if ident == b"cout" || ident == b"cerr" {
                let mut j = i;
                while j < len && bytes[j].is_ascii_whitespace() {
                    j += 1;
                }
                if j + 1 < len && bytes[j] == b'<' && bytes[j + 1] == b'<' {
                    skip_statement = true;
                }
            }

            if skip_statement {
                let end = skip_to_semicolon(bytes, start);
                out.push(b';');
                i = end;
                removed += 1;
                continue;
            }

            out.extend_from_slice(&bytes[start..i]);
            continue;
        }

        out.push(bytes[i]);
        i += 1;
    }

    (String::from_utf8_lossy(&out).into_owned(), removed)
}

fn skip_to_semicolon(bytes: &[u8], start: usize) -> usize {
    let len = bytes.len();
    let mut i = start;
    let mut paren_depth = 0i32;
    while i < len {
        match bytes[i] {
            b'"' | b'\'' => {
                let quote = bytes[i];
                i += 1;
                while i < len {
                    if bytes[i] == b'\\' {
                        i = (i + 2).min(len);
                        continue;
                    }
                    if bytes[i] == quote {
                        i += 1;
                        break;
                    }
                    i += 1;
                }
            }
            b'/' if i + 1 < len && bytes[i + 1] == b'/' => {
                while i < len && bytes[i] != b'\n' {
                    i += 1;
                }
            }
            b'/' if i + 1 < len && bytes[i + 1] == b'*' => {
                i += 2;
                while i + 1 < len && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                    i += 1;
                }
                i = (i + 2).min(len);
            }
            b'(' => {
                paren_depth += 1;
                i += 1;
            }
            b')' => {
                paren_depth -= 1;
                i += 1;
            }
            b';' if paren_depth <= 0 => return i + 1,
            _ => i += 1,
        }
    }
    len
}

fn target_build_root() -> PathBuf {
    if let Ok(exe) = std::env::current_exe()
        && let Some(target_dir) = exe.parent().and_then(|p| p.parent())
    {
        return target_dir.join("cpp-parity-build");
    }
    PathBuf::from("target/cpp-parity-build")
}

fn check_ref_dir(ref_dir: &Path) -> Result<()> {
    let required = [
        "include/apriltags/TagDetector.h",
        "include/apriltags/TagDetection.h",
        "include/apriltags/Homography33.h",
        "include/apriltags/Tag36h11.h",
        "src/TagDetector.cpp",
        "eigen/Eigen/Dense",
    ];
    for rel in required {
        let path = ref_dir.join(rel);
        if !path.exists() {
            return Err(format!(
                "reference AprilTags C++ tree is missing {rel} under {} (set APRILTAG_CPP_REF_DIR or pass --cpp-ref-dir)",
                ref_dir.display()
            )
            .into());
        }
    }
    Ok(())
}

fn collect_source_hashes(ref_dir: &Path) -> Result<BTreeMap<String, String>> {
    let mut hashes = BTreeMap::new();
    for name in SOURCE_NAMES {
        let rel = format!("src/{name}");
        let path = ref_dir.join(&rel);
        let bytes = fs::read(&path)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let text = String::from_utf8_lossy(&bytes);
        hashes.insert(rel, fnv_text(&text));
    }
    for name in HEADER_NAMES {
        let rel = format!("include/apriltags/{name}");
        let path = ref_dir.join(&rel);
        let bytes = fs::read(&path)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let text = String::from_utf8_lossy(&bytes);
        hashes.insert(rel, fnv_text(&text));
    }
    Ok(hashes)
}

fn write_file(path: &Path, content: &str) -> Result<()> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    fs::write(path, content)?;
    Ok(())
}

fn preprocess_sources(ref_dir: &Path, build_dir: &Path) -> Result<Vec<String>> {
    let mut steps: Vec<String> = Vec::new();
    let src_out = build_dir.join("src");
    let inc_out = build_dir.join("include");
    fs::create_dir_all(&src_out)?;
    fs::create_dir_all(inc_out.join("apriltags"))?;

    // Write the probe header and harness source from embedded copies.
    write_file(&inc_out.join("parity_probe.h"), PROBE_HEADER_SRC)?;
    write_file(&build_dir.join("harness.cpp"), HARNESS_SRC)?;
    steps.push(
        "Wrote embedded cpp/parity_probe.h and cpp/harness.cpp into the local build cache."
            .to_string(),
    );

    // Patched headers.
    let tag_detection_h_path = ref_dir.join("include/apriltags/TagDetection.h");
    let tag_detection_h = normalize_newlines(&fs::read_to_string(&tag_detection_h_path)?);
    let (mut tag_detection_h, removed_includes) = strip_opencv_includes(&tag_detection_h);
    let (patched, removed_draw) = remove_line_containing(&tag_detection_h, "void draw(cv::Mat&");
    tag_detection_h = patched;
    steps.push(format!(
        "TagDetection.h: removed {removed_includes} OpenCV include line(s) and {removed_draw} cv-dependent draw declaration."
    ));
    write_file(
        &inc_out.join("apriltags/TagDetection.h"),
        &tag_detection_h,
    )?;

    let homography_h_path = ref_dir.join("include/apriltags/Homography33.h");
    let homography_h = normalize_newlines(&fs::read_to_string(&homography_h_path)?);
    let (homography_h, _) = strip_opencv_includes(&homography_h);
    let (homography_h, stable_replaced) =
        replace_required(&homography_h, "#define STABLE_H", "// #define STABLE_H")?;
    if stable_replaced > 0 {
        steps.push(
            "Homography33.h: disabled STABLE_H so Homography33 uses the pure Eigen JacobiSVD path instead of cv::findHomography."
                .to_string(),
        );
    }
    write_file(
        &inc_out.join("apriltags/Homography33.h"),
        &homography_h,
    )?;

    let tag_detector_h_path = ref_dir.join("include/apriltags/TagDetector.h");
    let tag_detector_h = normalize_newlines(&fs::read_to_string(&tag_detector_h_path)?);
    let (tag_detector_h, removed_includes) = strip_opencv_includes(&tag_detector_h);
    let shim = "#include <vector>\n\nnamespace cv {\nstruct Mat {\n    int cols;\n    int rows;\n    const unsigned char* data;\n    int stride;\n};\n}\n";
    let (tag_detector_h, _) =
        replace_required(&tag_detector_h, "#include <vector>\n", shim)?;
    steps.push(format!(
        "TagDetector.h: removed {removed_includes} OpenCV include line(s) and injected a minimal cv::Mat {{cols, rows, data, stride}} shim."
    ));
    write_file(
        &inc_out.join("apriltags/TagDetector.h"),
        &tag_detector_h,
    )?;

    // Patched sources.
    for name in SOURCE_NAMES {
        let path = ref_dir.join("src").join(name);
        let text = normalize_newlines(&fs::read_to_string(&path)?);
        let (mut text, removed_includes) = strip_opencv_includes(&text);

        if *name == "TagDetection.cpp" {
            let marker = "Eigen::Matrix4d TagDetection::getRelativeTransform";
            let Some(pos) = text.find(marker) else {
                return Err(
                    "TagDetection.cpp: cannot find getRelativeTransform marker to strip OpenCV-dependent methods".into(),
                );
            };
            text.truncate(pos);
            text.push_str("\n}  // namespace AprilTags\n");
            steps.push(format!(
                "TagDetection.cpp: removed {removed_includes} OpenCV include line(s); truncated cv-dependent getRelativeTransform/getRelativeTranslationRotation/draw definitions."
            ));
        } else if *name == "TagDetector.cpp" {
            let (patched, stride_replacements) = replace_required(
                &text,
                "image.data[i]",
                "image.data[y * image.stride + x]",
            )?;
            text = patched;
            if stride_replacements == 0 {
                return Err("TagDetector.cpp: expected image.data[i] read site".into());
            }
            text = insert_before_unique(
                &text,
                "#include \"apriltags/XYWeight.h\"",
                "#include \"apriltags/XYWeight.h\"\n#include \"parity_probe.h\"\n",
            )?;
            text = insert_before_unique(
                &text,
                "std::pair<int, int> opticalCenter(width / 2, height / 2);",
                "parity_probe_stage0(fimOrig);\n    ",
            )?;
            text = insert_before_unique(
                &text,
                "FloatImage fimTheta(",
                "parity_probe_stage1(fimSeg);\n    ",
            )?;
            text = insert_before_unique(
                &text,
                "UnionFindSimple uf(fimSeg.getWidth()",
                "parity_probe_stage2(fimTheta, fimMag);\n    ",
            )?;
            text = insert_before_unique(
                &text,
                "Edge::mergeEdges(edges, uf, tmin, tmax, mmin, mmax);",
                "Edge::mergeEdges(edges, uf, tmin, tmax, mmin, mmax);\n        parity_probe_stage3(edges);\n",
            )?;
            text = insert_before_unique(
                &text,
                "std::vector<Segment> segments;",
                "parity_probe_stage4(clusters);\n    ",
            )?;
            text = insert_before_unique(
                &text,
                "// Step six: For each segment",
                "parity_probe_stage5(segments);\n\n    ",
            )?;
            text = insert_before_unique(
                &text,
                "vector<Quad> quads;",
                "parity_probe_stage6(segments);\n    ",
            )?;
            text = insert_before_unique(
                &text,
                "std::vector<TagDetection> detections;",
                "parity_probe_stage7(quads);\n\n    ",
            )?;
            text = insert_before_unique(
                &text,
                "if (!bad) {\n            TagDetection thisTagDetection;",
                "parity_probe_stage8_code(static_cast<int>(qi), bad, tagCode);\n\n        ",
            )?;
            text = insert_before_unique(
                &text,
                "std::vector<TagDetection> goodDetections;",
                "parity_probe_stage8_done(detections);\n\n    ",
            )?;
            text = insert_before_unique(
                &text,
                "return goodDetections;",
                "parity_probe_stage9(goodDetections);\n\n    ",
            )?;
            steps.push(format!(
                "TagDetector.cpp: removed {removed_includes} OpenCV include line(s); redirected grayscale reads to image.data[y * image.stride + x] ({stride_replacements} site); inserted parity_probe_stage0..9 hooks."
            ));
        } else {
            let detail = if removed_includes > 0 {
                format!("removed {removed_includes} OpenCV include line(s)")
            } else {
                "copied unchanged (except debug print scrub)".to_string()
            };
            steps.push(format!("{name}: {detail}."));
        }

        let (scrubbed, removed_prints) = scrub_debug_statements(&text);
        if removed_prints > 0 {
            steps.push(format!(
                "{name}: scrubbed {removed_prints} debug printf/cout statement(s)."
            ));
        }
        write_file(&src_out.join(name), &scrubbed)?;
    }

    // Also copy the minimal remaining headers needed through the reference
    // include path (we rely on -I<ref>/include for unmodified headers).
    Ok(steps)
}

impl CppHarness {
    pub fn prepare(ref_dir: &Path, fp_contract: &str, opt: &str) -> Result<Self> {
        check_ref_dir(ref_dir)?;
        if fp_contract != "off" && fp_contract != "on" {
            return Err(format!("unsupported --fp-contract value: {fp_contract}").into());
        }
        if opt != "O0" && opt != "O2" {
            return Err(format!("unsupported --opt value: {opt}").into());
        }

        let build_root = target_build_root();
        let config_name = format!("fp_{}_opt_{}", fp_contract, opt);
        let cache_dir = build_root.join(&config_name);
        fs::create_dir_all(&cache_dir)?;
        let build_dir = cache_dir.join("build");
        let binary = cache_dir.join("harness");
        let manifest_path = cache_dir.join("manifest.json");
        let tmp_dir = build_root.join("tmp");
        fs::create_dir_all(&tmp_dir)?;

        let compiler = std::env::var("CXX").unwrap_or_else(|_| "c++".to_string());
        let source_hashes = collect_source_hashes(ref_dir)?;
        let harness_hash = fnv_text(HARNESS_SRC);
        let probe_hash = fnv_text(PROBE_HEADER_SRC);
        let ref_include = ref_dir.join("include");
        let ref_eigen = ref_dir.join("eigen");
        let build_include = build_dir.join("include");
        let compile_flags = vec![
            "-std=c++17".to_string(),
            format!("-{opt}"),
            format!("-ffp-contract={fp_contract}"),
            format!("-I{}", build_include.display()),
            format!("-I{}", ref_include.display()),
            format!("-I{}", ref_eigen.display()),
            "-w".to_string(),
        ];

        let manifest_matches = if binary.exists() && manifest_path.exists() {
            match fs::read_to_string(&manifest_path)
                .ok()
                .and_then(|text| serde_json::from_str::<Value>(&text).ok())
            {
                Some(manifest) => {
                    manifest.get("compiler").and_then(Value::as_str) == Some(compiler.as_str())
                        && manifest.get("config_fp_contract").and_then(Value::as_str)
                            == Some(fp_contract)
                        && manifest.get("config_opt").and_then(Value::as_str) == Some(opt)
                        && manifest.get("harness_hash").and_then(Value::as_str)
                            == Some(harness_hash.as_str())
                        && manifest.get("probe_header_hash").and_then(Value::as_str)
                            == Some(probe_hash.as_str())
                        && manifest.get("source_hashes").and_then(Value::as_object)
                            == Some(
                                &source_hashes
                                    .iter()
                                    .map(|(k, v)| (k.clone(), Value::String(v.clone())))
                                    .collect::<serde_json::Map<String, Value>>(),
                            )
                }
                None => false,
            }
        } else {
            false
        };

        if !manifest_matches {
            if build_dir.exists() {
                fs::remove_dir_all(&build_dir)?;
            }
            let steps = preprocess_sources(ref_dir, &build_dir)?;

            let mut command = Command::new(&compiler);
            command
                .arg("-std=c++17")
                .arg(format!("-{opt}"))
                .arg(format!("-ffp-contract={fp_contract}"))
                .arg(format!("-I{}", build_include.display()))
                .arg(format!("-I{}", ref_include.display()))
                .arg(format!("-I{}", ref_eigen.display()))
                .arg("-w")
                .arg("-o")
                .arg(&binary)
                .arg(build_dir.join("harness.cpp"))
                .arg(build_dir.join("src/TagDetection.cpp"))
                .arg(build_dir.join("src/TagDetector.cpp"));
            for name in SOURCE_NAMES {
                if *name == "TagDetection.cpp" || *name == "TagDetector.cpp" {
                    continue;
                }
                command.arg(build_dir.join("src").join(name));
            }

            let output = command
                .output()
                .map_err(|e| format!("failed to launch C++ compiler '{compiler}': {e}"))?;
            if !output.status.success() {
                return Err(format!(
                    "C++ harness compilation failed (status {}):\nstdout:\n{}\nstderr:\n{}",
                    output.status,
                    String::from_utf8_lossy(&output.stdout),
                    String::from_utf8_lossy(&output.stderr)
                )
                .into());
            }

            let manifest = json!({
                "compiler": compiler,
                "reference_dir": ref_dir.display().to_string(),
                "config_fp_contract": fp_contract,
                "config_opt": opt,
                "compile_flags": compile_flags,
                "preprocessing_steps": steps,
                "source_hashes": source_hashes,
                "harness_hash": harness_hash,
                "probe_header_hash": probe_hash,
                "source_files": SOURCE_NAMES,
                "header_files": HEADER_NAMES,
            });
            fs::write(&manifest_path, serde_json::to_string_pretty(&manifest)?)?;
        }

        Ok(Self {
            binary,
            manifest_path,
            tmp_dir,
            fp_contract: fp_contract.to_string(),
            opt: opt.to_string(),
        })
    }

    pub fn run_image(
        &self,
        gray: &[u8],
        width: usize,
        height: usize,
        stride: usize,
        want_dump: bool,
    ) -> Result<(Value, Option<RawDumps>)> {
        if stride < width {
            return Err("stride must be >= width".into());
        }
        let required = stride
            .checked_mul(height)
            .ok_or_else(|| "stride * height overflow".to_string())?;
        if gray.len() < required {
            return Err(format!(
                "gray buffer too small: have {}, need {required}",
                gray.len()
            )
            .into());
        }

        let id = TEMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let pid = std::process::id();
        let input_path = self.tmp_dir.join(format!("input_{pid}_{id}.raw"));
        let dump_dir = self.tmp_dir.join(format!("dump_{pid}_{id}"));
        fs::write(&input_path, &gray[..required])?;

        let mut command = Command::new(&self.binary);
        command
            .arg("--input")
            .arg(&input_path)
            .arg("--width")
            .arg(width.to_string())
            .arg("--height")
            .arg(height.to_string())
            .arg("--stride")
            .arg(stride.to_string());
        if want_dump {
            fs::create_dir_all(&dump_dir)?;
            command.arg("--dump-dir").arg(&dump_dir);
        }

        let output = command.output();
        let _ = fs::remove_file(&input_path);
        let output = output.map_err(|e| format!("failed to launch C++ harness: {e}"))?;
        if !output.status.success() {
            let _ = fs::remove_dir_all(&dump_dir);
            return Err(format!(
                "C++ harness failed (status {}):\nstdout:\n{}\nstderr:\n{}",
                output.status,
                String::from_utf8_lossy(&output.stdout),
                String::from_utf8_lossy(&output.stderr)
            )
            .into());
        }
        let json: Value = serde_json::from_slice(&output.stdout).map_err(|e| {
            format!(
                "failed to parse C++ harness JSON: {e}\nstdout:\n{}\nstderr:\n{}",
                String::from_utf8_lossy(&output.stdout),
                String::from_utf8_lossy(&output.stderr)
            )
        })?;

        let dumps = if want_dump {
            let result = (|| -> Result<RawDumps> {
                let fim_orig = read_f32_file(&dump_dir.join("fim_orig.bin"))?;
                let fim_seg = read_f32_file(&dump_dir.join("fim_seg.bin"))?;
                let active_indices = read_u32_file(&dump_dir.join("active_indices.bin"))?;
                let active_mag = read_f32_file(&dump_dir.join("active_mag.bin"))?;
                let active_theta = read_f32_file(&dump_dir.join("active_theta.bin"))?;
                let segment_flat = read_f32_file(&dump_dir.join("segments.bin"))?;
                if segment_flat.len() % 6 != 0 {
                    return Err("segments dump length is not a multiple of 6".into());
                }
                let segments = segment_flat.as_chunks::<6>().0.to_vec();
                let quad_flat = read_f32_file(&dump_dir.join("quads.bin"))?;
                if quad_flat.len() % 9 != 0 {
                    return Err("quads dump length is not a multiple of 9".into());
                }
                let quads = quad_flat.as_chunks::<9>().0.to_vec();
                Ok(RawDumps {
                    fim_orig,
                    fim_seg,
                    active_indices,
                    active_mag,
                    active_theta,
                    segments,
                    quads,
                })
            })();
            let _ = fs::remove_dir_all(&dump_dir);
            Some(result?)
        } else {
            None
        };

        Ok((json, dumps))
    }
}

fn read_f32_file(path: &Path) -> Result<Vec<f32>> {
    let bytes = fs::read(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    if bytes.len() % 4 != 0 {
        return Err(format!("{} size is not a multiple of 4", path.display()).into());
    }
    Ok(bytes
        .as_chunks::<4>()
        .0
        .iter()
        .map(|&chunk| f32::from_le_bytes(chunk))
        .collect())
}

fn read_u32_file(path: &Path) -> Result<Vec<u32>> {
    let bytes = fs::read(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    if bytes.len() % 4 != 0 {
        return Err(format!("{} size is not a multiple of 4", path.display()).into());
    }
    Ok(bytes
        .as_chunks::<4>()
        .0
        .iter()
        .map(|&chunk| u32::from_le_bytes(chunk))
        .collect())
}
