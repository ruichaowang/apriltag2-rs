use apriltag2_rs::tag36h11_code;

pub struct SyntheticCase {
    pub name: String,
    pub note: String,
    pub width: usize,
    pub height: usize,
    pub stride: usize,
    pub gray: Vec<u8>,
    pub packed_gray: Option<Vec<u8>>,
}

fn cell_is_dark(code: u64, cx: u32, cy: u32) -> bool {
    if cx == 0 || cx == 7 || cy == 0 || cy == 7 {
        return true;
    }
    let ix = cx - 1;
    let iy = cy - 1;
    // Bit 35 is the top-left data cell, bit 0 the bottom-right; a set bit
    // means a white cell in the Tag36h11 encoding (detector sets bit when
    // sampled intensity is above the local threshold).
    let bit = (5 - iy) * 6 + (5 - ix);
    ((code >> bit) & 1) == 0
}

#[allow(clippy::too_many_arguments)]
fn draw_axis_tag(
    canvas: &mut [u8],
    width: usize,
    height: usize,
    tag_id: i32,
    cell_px: i32,
    origin_x: i32,
    origin_y: i32,
    black: u8,
    white: u8,
) -> bool {
    let Some(code) = tag36h11_code(tag_id) else {
        return false;
    };
    if cell_px <= 0 {
        return false;
    }
    for cy in 0..8u32 {
        for cx in 0..8u32 {
            let dark = cell_is_dark(code, cx, cy);
            let color = if dark { black } else { white };
            let x0 = origin_x + (cx as i32) * cell_px;
            let y0 = origin_y + (cy as i32) * cell_px;
            let x1 = x0 + cell_px;
            let y1 = y0 + cell_px;
            let sx0 = x0.max(0) as usize;
            let sy0 = y0.max(0) as usize;
            let sx1 = x1.min(width as i32).max(0) as usize;
            let sy1 = y1.min(height as i32).max(0) as usize;
            if sx0 >= sx1 || sy0 >= sy1 {
                continue;
            }
            for y in sy0..sy1 {
                for x in sx0..sx1 {
                    canvas[y * width + x] = color;
                }
            }
        }
    }
    true
}

#[allow(clippy::too_many_arguments)]
fn draw_axis_tag_with_data_colors(
    canvas: &mut [u8],
    width: usize,
    height: usize,
    tag_id: i32,
    cell_px: i32,
    origin_x: i32,
    origin_y: i32,
    border_black: u8,
    border_white: u8,
    data_black: u8,
    data_white: u8,
) -> bool {
    let Some(code) = tag36h11_code(tag_id) else {
        return false;
    };
    if cell_px <= 0 {
        return false;
    }
    for cy in 0..8u32 {
        for cx in 0..8u32 {
            let dark = cell_is_dark(code, cx, cy);
            let is_border = cx == 0 || cx == 7 || cy == 0 || cy == 7;
            let color = if is_border {
                if dark { border_black } else { border_white }
            } else if dark {
                data_black
            } else {
                data_white
            };
            let x0 = origin_x + (cx as i32) * cell_px;
            let y0 = origin_y + (cy as i32) * cell_px;
            let x1 = x0 + cell_px;
            let y1 = y0 + cell_px;
            let sx0 = x0.max(0) as usize;
            let sy0 = y0.max(0) as usize;
            let sx1 = x1.min(width as i32).max(0) as usize;
            let sy1 = y1.min(height as i32).max(0) as usize;
            if sx0 >= sx1 || sy0 >= sy1 {
                continue;
            }
            for y in sy0..sy1 {
                for x in sx0..sx1 {
                    canvas[y * width + x] = color;
                }
            }
        }
    }
    true
}

fn tag_color_local(
    code: u64,
    lx: f32,
    ly: f32,
    side: f32,
    black: u8,
    white: u8,
    bg: u8,
) -> u8 {
    if lx < 0.0 || ly < 0.0 || lx >= side || ly >= side {
        return bg;
    }
    let cell = side / 8.0;
    let cx = ((lx / cell).floor() as i32).clamp(0, 7) as u32;
    let cy = ((ly / cell).floor() as i32).clamp(0, 7) as u32;
    if cell_is_dark(code, cx, cy) {
        black
    } else {
        white
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_rotated_tag(
    canvas: &mut [u8],
    width: usize,
    height: usize,
    tag_id: i32,
    side: f32,
    center_x: f32,
    center_y: f32,
    angle_deg: f32,
    black: u8,
    white: u8,
    bg: u8,
) -> bool {
    let Some(code) = tag36h11_code(tag_id) else {
        return false;
    };
    let angle = angle_deg.to_radians();
    let (sin_a, cos_a) = angle.sin_cos();
    let radius = side * 0.75 + 2.0;
    let x_min = ((center_x - radius).floor() as i32).max(0) as usize;
    let y_min = ((center_y - radius).floor() as i32).max(0) as usize;
    let x_max = ((center_x + radius).ceil() as i32)
        .min(width as i32)
        .max(0) as usize;
    let y_max = ((center_y + radius).ceil() as i32)
        .min(height as i32)
        .max(0) as usize;
    const SAMPLES: i32 = 4;
    for py in y_min..y_max {
        for px in x_min..x_max {
            let mut sum = 0u32;
            for sy in 0..SAMPLES {
                for sx in 0..SAMPLES {
                    let px_f = px as f32 + (sx as f32 + 0.5) / SAMPLES as f32;
                    let py_f = py as f32 + (sy as f32 + 0.5) / SAMPLES as f32;
                    let dx = px_f - center_x;
                    let dy = py_f - center_y;
                    // Inverse rotation to tag-local coordinates with top-left origin.
                    let lx = dx * cos_a + dy * sin_a + side * 0.5;
                    let ly = -dx * sin_a + dy * cos_a + side * 0.5;
                    sum += u32::from(tag_color_local(code, lx, ly, side, black, white, bg));
                }
            }
            canvas[py * width + px] = (sum / (SAMPLES * SAMPLES) as u32) as u8;
        }
    }
    true
}

fn pad_stride(gray: &[u8], width: usize, height: usize, extra: usize) -> (Vec<u8>, usize) {
    let stride = width + extra;
    let mut padded = vec![0u8; stride * height];
    for y in 0..height {
        for x in 0..stride {
            padded[y * stride + x] = if x < width {
                gray[y * width + x]
            } else {
                // Deterministic non-zero padding; reading it would corrupt parity.
                ((y * 37 + x * 11 + 7) % 251) as u8
            };
        }
    }
    (padded, stride)
}

fn make_canvas(width: usize, height: usize, bg: u8) -> Vec<u8> {
    vec![bg; width * height]
}

fn pattern_image(width: usize, height: usize) -> Vec<u8> {
    let mut img = vec![0u8; width * height];
    for y in 0..height {
        for x in 0..width {
            img[y * width + x] = ((x * 37 + y * 53 + 17) % 256) as u8;
        }
    }
    img
}

pub fn synthetic_cases() -> Vec<SyntheticCase> {
    let mut cases = Vec::new();

    // 1. Tiny size boundary cases.
    for &(name, w, h) in &[
        ("small_2x2", 2usize, 2usize),
        ("small_2x16", 2, 16),
        ("small_16x2", 16, 2),
        ("small_3x3", 3, 3),
    ] {
        let gray = pattern_image(w, h);
        cases.push(SyntheticCase {
            name: name.to_string(),
            note: "tiny image dimension boundary".to_string(),
            width: w,
            height: h,
            stride: w,
            gray,
            packed_gray: None,
        });
    }

    // 2. Non-zero stride (packed vs stride = width + 17).
    let w = 160usize;
    let h = 160usize;
    let bg = 245u8;
    let mut base = make_canvas(w, h, bg);
    let _ = draw_axis_tag(&mut base, w, h, 42, 8, 48, 48, 20, 235);
    let (padded, stride) = pad_stride(&base, w, h, 17);
    cases.push(SyntheticCase {
        name: "stride_w_plus_17".to_string(),
        note: "tag 42 with row stride = width + 17 and noisy padding".to_string(),
        width: w,
        height: h,
        stride,
        gray: padded,
        packed_gray: Some(base),
    });

    // 3. Left/top edge tags touching or crossing the image border.
    for &(name, ox, oy) in &[
        ("edge_top_left_origin0", 0i32, 0i32),
        ("edge_top_left_neg4", -4, -4),
        ("edge_top_left_neg8", -8, -8),
        ("edge_left_centered_y", -6, 48),
    ] {
        let w = 160usize;
        let h = 160usize;
        let mut img = make_canvas(w, h, bg);
        let _ = draw_axis_tag(&mut img, w, h, 42, 8, ox, oy, 20, 235);
        cases.push(SyntheticCase {
            name: name.to_string(),
            note: format!("tag 42 placed at origin ({ox},{oy}) near image border"),
            width: w,
            height: h,
            stride: w,
            gray: img,
            packed_gray: None,
        });
    }

    // Fully visible tags placed close enough to the top/left image border that
    // border-cell sampling interpolates to negative pixel coordinates around
    // -1.5..-0.5, exercising (int)(p + 0.5) vs round() differences.
    for &(name, ox, oy, cell) in &[
        ("edge_visible_origin3_cell8", 3i32, 3i32, 8i32),
        ("edge_visible_origin4_cell10", 4, 4, 10),
        ("edge_visible_origin5_cell10", 5, 5, 10),
    ] {
        let w = 160usize;
        let h = 160usize;
        let mut img = make_canvas(w, h, bg);
        let _ = draw_axis_tag(&mut img, w, h, 42, cell, ox, oy, 20, 235);
        cases.push(SyntheticCase {
            name: name.to_string(),
            note: format!(
                "fully visible tag 42 near top-left border at origin ({ox},{oy}), cell={cell}px"
            ),
            width: w,
            height: h,
            stride: w,
            gray: img,
            packed_gray: None,
        });
    }

    // Near-border tag with data cells close to the fitted threshold: the
    // negative border-ring samples included by C++ `(int)(p + 0.5)` (which
    // truncates toward zero) but skipped by Rust `round() < 0` change the
    // white-model threshold and can flip near-threshold bits.
    for &(name, ox, oy, cell, data_dark, data_white, bg_thr) in &[
        (
            "edge_threshold_origin3_cell8",
            3i32, 3i32, 8i32, 112u8, 138u8, 170u8,
        ),
        (
            "edge_threshold_origin4_cell10",
            4, 4, 10, 112, 138, 170,
        ),
        (
            "edge_threshold_origin3_cell8_wide",
            3, 3, 8, 100, 150, 190,
        ),
    ] {
        let w = 160usize;
        let h = 160usize;
        let mut img = make_canvas(w, h, bg_thr);
        let _ = draw_axis_tag_with_data_colors(
            &mut img, w, h, 42, cell, ox, oy, 20, 235, data_dark, data_white,
        );
        cases.push(SyntheticCase {
            name: name.to_string(),
            note: format!(
                "near-border tag 42 at origin ({ox},{oy}) cell={cell}px with near-threshold data cells (dark={data_dark}, white={data_white}, bg={bg_thr})"
            ),
            width: w,
            height: h,
            stride: w,
            gray: img,
            packed_gray: None,
        });
    }

    // Like above, but dark image-edge strips at x=0 / y=0 make the pixels
    // clamped by C++ (int)(p + 0.5) into index 0 different from the normal
    // background. Rust round() skips those samples, so the fitted white model
    // and the decoded tag code differ.
    for &(name, origin, cell) in &[
        ("edge_rounding_strip_origin3_cell8", 3i32, 8i32),
        ("edge_rounding_strip_origin4_cell10", 4, 10),
    ] {
        let w = 160usize;
        let h = 160usize;
        let mut img = make_canvas(w, h, 235);
        // Keep the first three and last two columns at a constant dark value
        // so the legacy C++ Gaussian horizontal boundary quirk does not also
        // perturb Stage 1; only the negative-coordinate sampling rounding in
        // Step 8 remains as the variable under test.
        for y in 0..h {
            for x in [0usize, 1, 2, w - 2, w - 1] {
                img[y * w + x] = 60;
            }
        }
        let _ = draw_axis_tag_with_data_colors(
            &mut img, w, h, 42, cell, origin, origin, 20, 235, 112, 138,
        );
        cases.push(SyntheticCase {
            name: name.to_string(),
            note: format!(
                "tag 42 at origin ({origin},{origin}) cell={cell}px with dark x=0/y=0 strips and near-threshold data cells (test negative sampling rounding)"
            ),
            width: w,
            height: h,
            stride: w,
            gray: img,
            packed_gray: None,
        });
    }

    // 4. Rotated / multi-scale tags, including 45 degrees.
    {
        let w = 220usize;
        let h = 220usize;
        let mut img = make_canvas(w, h, bg);
        let _ = draw_rotated_tag(&mut img, w, h, 42, 100.0, 110.0, 110.0, 45.0, 20, 235, bg);
        cases.push(SyntheticCase {
            name: "rotated_45deg_tag42".to_string(),
            note: "single tag 42 rotated 45 degrees (supersampled)".to_string(),
            width: w,
            height: h,
            stride: w,
            gray: img,
            packed_gray: None,
        });
    }
    {
        let w = 220usize;
        let h = 220usize;
        let mut img = make_canvas(w, h, bg);
        let _ = draw_rotated_tag(&mut img, w, h, 17, 112.0, 110.0, 110.0, 15.0, 20, 235, bg);
        cases.push(SyntheticCase {
            name: "rotated_15deg_tag17".to_string(),
            note: "single tag 17 rotated 15 degrees".to_string(),
            width: w,
            height: h,
            stride: w,
            gray: img,
            packed_gray: None,
        });
    }
    {
        let w = 420usize;
        let h = 240usize;
        let mut img = make_canvas(w, h, bg);
        let _ = draw_rotated_tag(&mut img, w, h, 42, 96.0, 90.0, 120.0, 0.0, 20, 235, bg);
        let _ = draw_rotated_tag(&mut img, w, h, 17, 128.0, 230.0, 120.0, 30.0, 20, 235, bg);
        let _ = draw_rotated_tag(&mut img, w, h, 7, 72.0, 360.0, 120.0, 90.0, 20, 235, bg);
        cases.push(SyntheticCase {
            name: "multiscale_multirotation".to_string(),
            note: "three tags at different scales and rotations".to_string(),
            width: w,
            height: h,
            stride: w,
            gray: img,
            packed_gray: None,
        });
    }

    // 5. Low-contrast tag near the threshold boundary.
    {
        let w = 180usize;
        let h = 180usize;
        let mut img = make_canvas(w, h, 150);
        let _ = draw_axis_tag(&mut img, w, h, 42, 9, 54, 54, 105, 135);
        cases.push(SyntheticCase {
            name: "low_contrast_tag42".to_string(),
            note: "low contrast tag 42: black=105 white=135 background=150".to_string(),
            width: w,
            height: h,
            stride: w,
            gray: img,
            packed_gray: None,
        });
    }
    {
        let w = 180usize;
        let h = 180usize;
        let mut img = make_canvas(w, h, 140);
        let _ = draw_axis_tag(&mut img, w, h, 42, 9, 54, 54, 100, 130);
        // Mild deterministic noise keeps bit samples near the fitted threshold.
        let mut seed = 0x1234_5678u32;
        for pixel in &mut img {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let noise = ((seed >> 24) as i32 % 5) - 2;
            *pixel = ((*pixel as i32 + noise).clamp(0, 255)) as u8;
        }
        cases.push(SyntheticCase {
            name: "low_contrast_noisy_tag42".to_string(),
            note: "low contrast tag 42 with +-2 deterministic noise".to_string(),
            width: w,
            height: h,
            stride: w,
            gray: img,
            packed_gray: None,
        });
    }

    // 6. Repeated / near-overlapping multiple tags.
    {
        let w = 360usize;
        let h = 180usize;
        let mut img = make_canvas(w, h, bg);
        let _ = draw_axis_tag(&mut img, w, h, 42, 10, 20, 50, 20, 235);
        let _ = draw_axis_tag(&mut img, w, h, 42, 10, 120, 50, 20, 235);
        let _ = draw_axis_tag(&mut img, w, h, 17, 8, 220, 58, 20, 235);
        cases.push(SyntheticCase {
            name: "repeated_two_tag42_plus_tag17".to_string(),
            note: "two tag 42 instances plus tag 17, all upright".to_string(),
            width: w,
            height: h,
            stride: w,
            gray: img,
            packed_gray: None,
        });
    }
    {
        let w = 300usize;
        let h = 180usize;
        let mut img = make_canvas(w, h, bg);
        let _ = draw_axis_tag(&mut img, w, h, 42, 10, 20, 50, 20, 235);
        let _ = draw_axis_tag(&mut img, w, h, 42, 10, 95, 50, 20, 235);
        let _ = draw_axis_tag(&mut img, w, h, 17, 8, 170, 58, 20, 235);
        cases.push(SyntheticCase {
            name: "near_overlap_two_tag42_plus_tag17".to_string(),
            note: "two tag 42 instances overlapping by 5 px plus tag 17".to_string(),
            width: w,
            height: h,
            stride: w,
            gray: img,
            packed_gray: None,
        });
    }

    cases
}
