// SPDX-License-Identifier: LGPL-2.1-only

//! Legacy AprilTags/AprilTag2 detector — pure Rust implementation.
//!
//! This crate ports the legacy AprilTags C++ detector core to Rust and keeps
//! behavior aligned with the C++ `TagDetector::extractTags(gray)` path.
//!
//! Core pipeline:
//!
//! 1. 灰度归一化 + 高斯平滑
//! 2. 梯度计算（方向 + 幅值）
//! 3. Union-Find 边缘聚类
//! 4. 最小二乘线段拟合
//! 5. 空间哈希（Gridder）链接线段，搜索 4 段环路（Quad）
//! 6. 自适应阈值采样 + 位解码
//! 7. 重叠检测去重
//!
//! # 使用示例
//!
//! ```no_run
//! use apriltag2_rs::AprilTag2Detector;
//!
//! let width = 1usize;
//! let height = 1usize;
//! let gray_data = vec![0u8; width * height];
//! let mut detector = AprilTag2Detector::new();
//! let detections = detector.detect_on_gray(&gray_data, width, height);
//! for d in &detections {
//!     println!("Tag {} at center ({}, {})", d.tag_id, d.center.x, d.center.y);
//! }
//! ```

use std::sync::LazyLock;

/// Tag36h11 编码表（587 个条目，来自 AprilTag2 C++ 头文件）
const TAG36H11_CODES: &[u64] = &[
    0xd5d628584,
    0xd97f18b49,
    0xdd280910e,
    0xe479e9c98,
    0xebcbca822,
    0xf31dab3ac,
    0x056a5d085,
    0x10652e1d4,
    0x22b1dfead,
    0x265ad0472,
    0x34fe91b86,
    0x3ff962cd5,
    0x43a25329a,
    0x474b4385f,
    0x4e9d243e9,
    0x5246149ae,
    0x5997f5538,
    0x683bb6c4c,
    0x6be4a7211,
    0x7e3158eea,
    0x81da494af,
    0x858339a74,
    0x8cd51a5fe,
    0x9f21cc2d7,
    0xa2cabc89c,
    0xadc58d9eb,
    0xb16e7dfb0,
    0xb8c05eb3a,
    0xd25ef139d,
    0xd607e1962,
    0xe4aba3076,
    0x2dde6a3da,
    0x43d40c678,
    0x5620be351,
    0x64c47fa65,
    0x686d7002a,
    0x6c16605ef,
    0x6fbf50bb4,
    0x8d06d39dc,
    0x9f53856b5,
    0xadf746dc9,
    0xbc9b084dd,
    0xd290aa77b,
    0xd9e28b305,
    0xe4dd5c454,
    0xfad2fe6f2,
    0x181a8151a,
    0x26be42c2e,
    0x2e10237b8,
    0x405cd5491,
    0x7742eab1c,
    0x85e6ac230,
    0x8d388cdba,
    0x9f853ea93,
    0xc41ea2445,
    0xcf1973594,
    0x14a34a333,
    0x31eacd15b,
    0x6c79d2dab,
    0x73cbb3935,
    0x89c155bd3,
    0x8d6a46198,
    0x91133675d,
    0xa708d89fb,
    0xae5ab9585,
    0xb9558a6d4,
    0xb98743ab2,
    0xd6cec68da,
    0x1506bcaef,
    0x4becd217a,
    0x4f95c273f,
    0x658b649dd,
    0xa76c4b1b7,
    0xecf621f56,
    0x1c8a56a57,
    0x3628e92ba,
    0x53706c0e2,
    0x5e6b3d231,
    0x7809cfa94,
    0xe97eead6f,
    0x5af40604a,
    0x7492988ad,
    0xed5994712,
    0x5eceaf9ed,
    0x7c1632815,
    0xc1a0095b4,
    0xe9e25d52b,
    0x3a6705419,
    0xa8333012f,
    0x4ce5704d0,
    0x508e60a95,
    0x877476120,
    0xa864e950d,
    0xea45cfce7,
    0x19da047e8,
    0x24d4d5937,
    0x6e079cc9b,
    0x99f2e11d7,
    0x33aa50429,
    0x499ff26c7,
    0x50f1d3251,
    0x66e7754ef,
    0x96ad633ce,
    0x9a5653993,
    0xaca30566c,
    0xc298a790a,
    0x8be44b65d,
    0xdc68f354b,
    0x16f7f919b,
    0x4dde0e826,
    0xd548cbd9f,
    0xe0439ceee,
    0xfd8b1fd16,
    0x76521bb7b,
    0xd92375742,
    0xcab16d40c,
    0x730c9dd72,
    0xad9ba39c2,
    0xb14493f87,
    0x52b15651f,
    0x185409cad,
    0x77ae2c68d,
    0x94f5af4b5,
    0x0a13bad55,
    0x61ea437cd,
    0xa022399e2,
    0x203b163d1,
    0x7bba8f40e,
    0x95bc9442d,
    0x41c0b5358,
    0x8e9c6cc81,
    0x0eb549670,
    0x9da3a0b51,
    0xd832a67a1,
    0xdcd4350bc,
    0x4aa05fdd2,
    0x60c7bb44e,
    0x4b358b96c,
    0x067299b45,
    0xb9c89b5fa,
    0x6975acaea,
    0x62b8f7afa,
    0x33567c3d7,
    0xbac139950,
    0xa5927c62a,
    0x5c916e6a4,
    0x260ecb7d5,
    0x29b7bbd9a,
    0x903205f26,
    0xae72270a4,
    0x3d2ec51a7,
    0x82ea55324,
    0x11a6f3427,
    0x1ca1c4576,
    0xa40c81aef,
    0xbddccd730,
    0x0e617561e,
    0x969317b0f,
    0x67f781364,
    0x610912f96,
    0xb2549fdfc,
    0x06e5aaa6b,
    0xb6c475339,
    0xc56836a4d,
    0x844e351eb,
    0x4647f83b4,
    0x0908a04f5,
    0x7f51034c9,
    0xaee537fca,
    0x5e92494ba,
    0xd445808f4,
    0x28d68b563,
    0x04d25374b,
    0x2bc065f65,
    0x96dc3ea0c,
    0x4b2ade817,
    0x07c3fd502,
    0xe768b5caf,
    0x17605cf6c,
    0x182741ee4,
    0x62846097c,
    0x72b5ebf80,
    0x263da6e13,
    0xfa841bcb5,
    0x7e45e8c69,
    0x653c81fa0,
    0x7443b5e70,
    0x0a5234afd,
    0x74756f24e,
    0x157ebf02a,
    0x82ef46939,
    0x80d420264,
    0x2aeed3e98,
    0xb0a1dd4f8,
    0xb5436be13,
    0x7b7b4b13b,
    0x1ce80d6d3,
    0x16c08427d,
    0xee54462dd,
    0x1f7644cce,
    0x9c7b5cc92,
    0xe369138f8,
    0x5d5a66e91,
    0x485d62f49,
    0xe6e819e94,
    0xb1f340eb5,
    0x09d198ce2,
    0xd60717437,
    0x0196b856c,
    0xf0a6173a5,
    0x12c0e1ec6,
    0x62b82d5cf,
    0xad154c067,
    0xce3778832,
    0x6b0a7b864,
    0x4c7686694,
    0x5058ff3ec,
    0xd5e21ea23,
    0x9ff4a76ee,
    0x9dd981019,
    0x1bad4d30a,
    0xc601896d1,
    0x973439b48,
    0x1ce7431a8,
    0x57a8021d6,
    0xf9dba96e6,
    0x83a2e4e7c,
    0x8ea585380,
    0xaf6c0e744,
    0x875b73bab,
    0xda34ca901,
    0x2ab9727ef,
    0xd39f21b9a,
    0x8a10b742f,
    0x5f8952dba,
    0xf8da71ab0,
    0xc25f9df96,
    0x06f8a5d94,
    0xe42e63e1a,
    0xb78409d1b,
    0x792229add,
    0x5acf8c455,
    0x2fc29a9b0,
    0xea486237b,
    0xb0c9685a0,
    0x1ad748a47,
    0x03b4712d5,
    0xf29216d30,
    0x8dad65e49,
    0x0a2cf09dd,
    0x0b5f174c6,
    0xe54f57743,
    0xb9cf54d78,
    0x4a312a88a,
    0x27babc962,
    0xb86897111,
    0xf2ff6c116,
    0x82274bd8a,
    0x97023505e,
    0x52d46edd1,
    0x585c1f538,
    0xbddd00e43,
    0x5590b74df,
    0x729404a1f,
    0x65320855e,
    0xd3d4b6956,
    0x7ae374f14,
    0x2d7a60e06,
    0x315cd9b5e,
    0xfd36b4eac,
    0xf1df7642b,
    0x55db27726,
    0x8f15ebc19,
    0x992f8c531,
    0x62dea2a40,
    0x928275cab,
    0x69c263cb9,
    0xa774cca9e,
    0x266b2110e,
    0x1b14acbb8,
    0x624b8a71b,
    0x1c539406b,
    0x3086d529b,
    0x0111dd66e,
    0x98cd630bf,
    0x8b9d1ffdc,
    0x72b2f61e7,
    0x9ed9d672b,
    0x96cdd15f3,
    0x6366c2504,
    0x6ca9df73a,
    0xa066d60f0,
    0xe7a4b8add,
    0x8264647ef,
    0xaa195bf81,
    0x9a3db8244,
    0x014d2df6a,
    0x0b63265b7,
    0x2f010de73,
    0x97e774986,
    0x248affc29,
    0xfb57dcd11,
    0x0b1a7e4d9,
    0x4bfa2d07d,
    0x54e5cdf96,
    0x4c15c1c86,
    0xcd9c61166,
    0x499380b2a,
    0x540308d09,
    0x8b63fe66f,
    0xc81aeb35e,
    0x86fe0bd5c,
    0xce2480c2a,
    0x1ab29ee60,
    0x8048daa15,
    0xdbfeb2d39,
    0x567c9858c,
    0x2b6edc5bc,
    0x2078fca82,
    0xadacc22aa,
    0xb92486f49,
    0x51fac5964,
    0x691ee6420,
    0xf63b3e129,
    0x39be7e572,
    0xda2ce6c74,
    0x20cf17a5c,
    0xee55f9b6e,
    0xfb8572726,
    0xb2c2de548,
    0xcaa9bce92,
    0xae9182db3,
    0x74b6e5bd1,
    0x137b252af,
    0x51f686881,
    0xd672f6c02,
    0x654146ce4,
    0xf944bc825,
    0xe8327f809,
    0x76a73fd59,
    0xf79da4cb4,
    0x956f8099b,
    0x7b5f2655c,
    0xd06b114a6,
    0xd0697ca50,
    0x27c390797,
    0xbc61ed9b2,
    0xcc12dd19b,
    0xeb7818d2c,
    0x092fcecda,
    0x89ded4ea1,
    0x256a0ba34,
    0xb6948e627,
    0x1ef6b1054,
    0x8639294a2,
    0xeda3780a4,
    0x39ee2af1d,
    0xcd257edc5,
    0x2d9d6bc22,
    0x121d3b47d,
    0x37e23f8ad,
    0x119f31cf6,
    0x2c97f4f09,
    0xd502abfe0,
    0x10bc3ca77,
    0x53d7190ef,
    0x90c3e62a6,
    0x7e9ebf675,
    0x979ce23d1,
    0x27f0c98e9,
    0xeafb4ae59,
    0x7ca7fe2bd,
    0x1490ca8f6,
    0x9123387ba,
    0xb3bc73888,
    0x3ea87e325,
    0x4888964aa,
    0xa0188a6b9,
    0xcd383c666,
    0x40029a3fd,
    0xe1c00ac5c,
    0x39e6f2b6e,
    0xde664f622,
    0xe979a75e8,
    0x7c6b4c86c,
    0xfd492e071,
    0x8fbb35118,
    0x40b4a09b7,
    0xaf80bd6da,
    0x70e0b2521,
    0x2f5c54d93,
    0x3f4a118d5,
    0x09c1897b9,
    0x079776eac,
    0x084b00b17,
    0x3a95ad90e,
    0x28c544095,
    0x39d457c05,
    0x7a3791a78,
    0xbb770e22e,
    0x9a822bd6c,
    0x68a4b1fed,
    0xa5fd27b3b,
    0x0c3995b79,
    0xd1519dff1,
    0x8e7eee359,
    0xcd3ca50b1,
    0xb73b8b793,
    0x57aca1c43,
    0xec2655277,
    0x785a2c1b3,
    0x75a07985a,
    0xa4b01eb69,
    0xa18a11347,
    0xdb1f28ca3,
    0x877ec3e25,
    0x31f6341b8,
    0x1363a3a4c,
    0x075d8b9ba,
    0x7ae0792a9,
    0xa83a21651,
    0x7f08f9fb5,
    0x0d0cf73a9,
    0xb04dcc98e,
    0xf65c7b0f8,
    0x65ddaf69a,
    0x2cf9b86b3,
    0x14cb51e25,
    0xf48027b5b,
    0x0ec26ea8b,
    0x44bafd45c,
    0xb12c7c0c4,
    0x959fd9d82,
    0xc77c9725a,
    0x48a22d462,
    0x8398e8072,
    0xec89b05ce,
    0xbb682d4c9,
    0xe5a86d2ff,
    0x358f01134,
    0x8556ddcf6,
    0x67584b6e2,
    0x11609439f,
    0x08488816e,
    0xaaf1a2c46,
    0xf879898cf,
    0x8bbe5e2f7,
    0x101eee363,
    0x690f69377,
    0xf5bd93cd9,
    0xcea4c2bf6,
    0x9550be706,
    0x2c5b38a60,
    0xe72033547,
    0x4458b0629,
    0xee8d9ed41,
    0xd2f918d72,
    0x78dc39fd3,
    0x8212636f6,
    0x7450a72a7,
    0xc4f0cf4c6,
    0x367bcddcd,
    0xc1caf8cc6,
    0xa7f5b853d,
    0x9d536818b,
    0x535e021b0,
    0xa7eb8729e,
    0x422a67b49,
    0x929e928a6,
    0x48e8aefcc,
    0xa9897393c,
    0x5eb81d37e,
    0x1e80287b7,
    0x34770d903,
    0x2eef86728,
    0x59266ccb6,
    0x0110bba61,
    0x1dfd284ef,
    0x447439d1b,
    0xfece0e599,
    0x9309f3703,
    0x80764d1dd,
    0x353f1e6a0,
    0x2c1c12dcc,
    0xc1d21b9d7,
    0x457ee453e,
    0xd66faf540,
    0x44831e652,
    0xcfd49a848,
    0x9312d4133,
    0x3f097d3ee,
    0x8c9ebef7a,
    0xa99e29e88,
    0x0e9fab22c,
    0x4e748f4fb,
    0xecdee4288,
    0xabce5f1d0,
    0xc42f6876c,
    0x7ed402ea0,
    0xe5c4242c3,
    0xd5b2c31ae,
    0x286863be6,
    0x160444d94,
    0x5f0f5808e,
    0xae3d44b2a,
    0x9f5c5d109,
    0x8ad9316d7,
    0x3422ba064,
    0x2fed11d56,
    0xbea6e3e04,
    0x04b029eec,
    0x6deed7435,
    0x3718ce17c,
    0x55857f5e2,
    0x2edac7b62,
    0x085d6c512,
    0xd6ca88e0f,
    0x2b7e1fc69,
    0xa699d5c1b,
    0xf05ad74de,
    0x4cf5fb56d,
    0x5725e07e1,
    0x72f18a2de,
    0x1cec52609,
    0x48534243c,
    0x2523a4d69,
    0x35c1b80d1,
    0xa4d7338a7,
    0x0db1af012,
    0xe61a9475d,
    0x05df03f91,
    0x97ae260bb,
    0x32d627fef,
    0xb640f73c2,
    0x45a1ac9c6,
    0x6a2202de1,
    0x57d3e25f2,
    0x5aa9f986e,
    0x0cc859d8a,
    0xe3ec6cca8,
    0x54e95e1ae,
    0x446887b06,
    0x7516732be,
    0x3817ac8f5,
    0x3e26d938c,
    0xaa81bc235,
    0xdf387ca1b,
    0x0f3a3b3f2,
    0xb4bf69677,
    0xae21868ed,
    0x81e1d2d9d,
    0xa0a9ea14c,
    0x8eee297a9,
    0x4740c0559,
    0xe8b141837,
    0xac69e0a3d,
    0x9ed83a1e1,
    0x5edb55ecb,
    0x07340fe81,
    0x50dfbc6bf,
    0x4f583508a,
    0xcb1fb78bc,
    0x4025ced2f,
    0x39791ebec,
    0x53ee388f1,
    0x7d6c0bd23,
    0x93a995fbe,
    0x8a41728de,
    0x2fe70e053,
    0xab3db443a,
    0x1364edb05,
    0x47b6eeed6,
    0x12e71af01,
    0x52ff83587,
    0x3a1575dd8,
    0x3feaa3564,
    0xeacf78ba7,
    0x0872b94f8,
    0xda8ddf9a2,
    0x9aa920d2b,
    0x1f350ed36,
    0x18a5e861f,
    0x2c35b89c3,
    0x3347ac48a,
    0x7f23e022e,
    0x2459068fb,
    0xe83be4b73,
];
const _: () = assert!(
    TAG36H11_CODES.len() == 587,
    "TAG36H11_CODES must have 587 entries"
);

/// 返回指定 Tag36h11 标签 ID 的 36-bit 码字；ID 越界时返回 `None`。
///
/// 码字位序与检测器解码内部使用的 `TAG36H11_CODES` 表一致，供独立复核或
/// 合成渲染等下游验证工具使用。
pub fn tag36h11_code(tag_id: i32) -> Option<u64> {
    usize::try_from(tag_id)
        .ok()
        .and_then(|idx| TAG36H11_CODES.get(idx).copied())
}

/// 像素坐标点（f32 精度）
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PixelPoint {
    pub x: f32,
    pub y: f32,
}

impl From<(f32, f32)> for PixelPoint {
    fn from((x, y): (f32, f32)) -> Self {
        Self { x, y }
    }
}

impl PixelPoint {
    /// 转换为元组，方便与旧代码交互
    pub fn to_tuple(self) -> (f32, f32) {
        (self.x, self.y)
    }
}

/// 灰度图像视图（零拷贝借用）
///
/// `stride` 为每行字节数，必须 `>= width`。
/// `pixels` 长度必须 `>= stride * height`。
#[derive(Clone, Debug)]
pub struct GrayImageView<'a> {
    pub pixels: &'a [u8],
    pub width: usize,
    pub height: usize,
    pub stride: usize,
}

/// 检测错误类型
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum DetectionError {
    /// 图像尺寸为零
    InvalidDimensions,
    /// stride < width 或 buffer 不足
    BufferTooSmall,
}

impl std::fmt::Display for DetectionError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidDimensions => write!(f, "invalid image dimensions"),
            Self::BufferTooSmall => write!(f, "buffer too small for given dimensions"),
        }
    }
}

impl std::error::Error for DetectionError {}

/// 单个 Tag 检测结果
///
/// 字段语义：
/// - `tag_id`: AprilTag ID
/// - `corners`: 四个角点，顺序为 **从 quad 的 homography 逆变换得到**，
///   起点和旋转方向由 `best_rot` 决定，与上游 C++ AprilTag2 一致
/// - `center`: Tag 中心坐标
/// - `hamming`: 汉明距离（解码错误位数）
/// - `perimeter_px`: 观测周长（px）
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TagDetection {
    pub tag_id: i32,
    pub corners: [PixelPoint; 4],
    pub center: PixelPoint,
    pub hamming: u8,
    pub perimeter_px: f32,
}

/// 候选级双线性重读统计（仅当 `reread_near_miss` 开启时更新）。
///
/// `candidates` 为主检解码失败且与字典最小汉明距离落在 `2..=4` 的
/// Quad 数量；`recovered` 为双线性重读后以 `hamming <= 1` 通过验收
/// 并进入 Step 9 去重的数量。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RereadStats {
    pub candidates: usize,
    pub recovered: usize,
}

// ---------------------------------------------------------------------------
// Math utilities
// ---------------------------------------------------------------------------

/// 将弧度归一化到 [-π, π] 区间
#[inline]
fn mod2pi(x: f32) -> f32 {
    let two_pi = 2.0 * std::f32::consts::PI;
    x - two_pi * (x / two_pi).round()
}

/// 与 `mod2pi` 严格逐位等价的快速路径：利用 `TWO_PI = 2.0 * PI` 尾数精确倍增性质，
/// 对常见区间 `[-2π, 2π]` 免除浮点除法与 `round`。
#[inline(always)]
fn mod2pi_fast(x: f32) -> f32 {
    const PI: f32 = std::f32::consts::PI;
    const TWO_PI: f32 = 2.0 * std::f32::consts::PI;
    if x > -PI && x < PI {
        x + 0.0
    } else if (PI..=TWO_PI).contains(&x) {
        x - TWO_PI
    } else if (-TWO_PI..=-PI).contains(&x) {
        x + TWO_PI
    } else {
        mod2pi(x)
    }
}

/// 计算两点间欧氏距离的平方
#[inline]
fn dist2(a: (f32, f32), b: (f32, f32)) -> f32 {
    let dx = a.0 - b.0;
    let dy = a.1 - b.1;
    dx * dx + dy * dy
}

/// 归一化灰度浮点图像
///
/// 用于存储归一化到 [0, 1] 的灰度图像，以及高斯平滑后的中间结果。
#[derive(Clone)]
struct FloatImage {
    data: Vec<f32>,
    width: usize,
    height: usize,
}

impl FloatImage {
    fn empty() -> Self {
        Self {
            data: Vec::new(),
            width: 0,
            height: 0,
        }
    }

    fn resize(&mut self, width: usize, height: usize) {
        self.width = width;
        self.height = height;
        self.data.resize(width * height, 0.0);
    }

    fn resize_zero_border(&mut self, width: usize, height: usize) {
        self.resize(width, height);
        if width < 3 || height < 3 {
            self.data.fill(0.0);
            return;
        }
        // Top row (y == 0) and bottom row (y == height - 1)
        self.data[..width].fill(0.0);
        self.data[(height - 1) * width..].fill(0.0);
        // Left (x == 0) and right (x == width - 1) columns for interior rows
        for y in 1..height - 1 {
            let row = y * width;
            self.data[row] = 0.0;
            self.data[row + width - 1] = 0.0;
        }
    }

    fn load_from_u8(&mut self, data: &[u8], width: usize, height: usize, stride: usize) {
        self.resize(width, height);
        fn normalize(dst: &mut [f32], src: &[u8]) {
            for (dst, &src) in dst.iter_mut().zip(src) {
                *dst = src as f32 / 255.0;
            }
        }
        if stride == width {
            normalize(&mut self.data, data);
        } else {
            for (dst, row) in self
                .data
                .chunks_exact_mut(width)
                .zip(data.chunks_exact(stride))
            {
                normalize(dst, &row[..width]);
            }
        }
    }

    #[inline]
    fn get(&self, x: usize, y: usize) -> f32 {
        self.data[y * self.width + x]
    }

    /// 以整数像素中心为采样点的双线性插值；越界或非有限坐标返回 `None`。
    #[inline]
    fn bilinear_get(&self, x: f32, y: f32) -> Option<f32> {
        if self.width == 0 || self.height == 0 || !x.is_finite() || !y.is_finite() {
            return None;
        }
        let max_x = (self.width - 1) as f32;
        let max_y = (self.height - 1) as f32;
        if x < 0.0 || y < 0.0 || x > max_x || y > max_y {
            return None;
        }
        let x0 = x.floor() as usize;
        let y0 = y.floor() as usize;
        let x1 = (x0 + 1).min(self.width - 1);
        let y1 = (y0 + 1).min(self.height - 1);
        let tx = x - x0 as f32;
        let ty = y - y0 as f32;
        let v00 = self.get(x0, y0);
        let v10 = self.get(x1, y0);
        let v01 = self.get(x0, y1);
        let v11 = self.get(x1, y1);
        let top = v00 + (v10 - v00) * tx;
        let bottom = v01 + (v11 - v01) * tx;
        Some(top + (bottom - top) * ty)
    }
    #[inline]
    fn width(&self) -> usize {
        self.width
    }
    #[inline]
    fn height(&self) -> usize {
        self.height
    }
}

// ---------------------------------------------------------------------------
// Gaussian filter kernel & 3-tap separable convolution
// ---------------------------------------------------------------------------

/// Exact coefficients of `make_gaussian(0.8, 3)` (verified bit-exact in unit tests).
const SEG_GAUSSIAN_KERNEL_3: [f32; 3] = [
    f32::from_bits(0x3e74_bae9),
    f32::from_bits(0x3f05_a28b),
    f32::from_bits(0x3e74_bae9),
];

#[cfg(test)]
fn make_gaussian(sigma: f32, sz: usize) -> Vec<f32> {
    // Match C++ Gaussian::makeGaussianFilter exactly:
    // double inv_variance = 1./(2*sigma*sigma) — sigma is float, 2*sigma*sigma is float,
    // then 1. (double) / float promotes float to double.
    let sigma_sq_f32 = 2.0f32 * sigma * sigma; // float computation like C++
    let inv_variance = 1.0_f64 / sigma_sq_f32 as f64; // double division like C++
    let center = sz / 2; // integer division like C++: j = i - n/2
    let mut k = vec![0.0f32; sz];
    let mut sum = 0.0f32; // C++ uses float sum
    for (i, k_i) in k.iter_mut().enumerate().take(sz) {
        let j = i as f64 - center as f64;
        *k_i = ((-j * j * inv_variance).exp()) as f32;
        sum += *k_i;
    }
    for v in k.iter_mut() {
        *v /= sum;
    }
    k
}

#[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
#[inline]
#[target_feature(enable = "neon")]
fn load4_f32(a: [f32; 4]) -> core::arch::aarch64::float32x4_t {
    use core::arch::aarch64::*;
    let v = vdupq_n_f32(a[0]);
    let v = vsetq_lane_f32::<1>(a[1], v);
    let v = vsetq_lane_f32::<2>(a[2], v);
    vsetq_lane_f32::<3>(a[3], v)
}

#[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
#[inline]
#[target_feature(enable = "neon")]
fn store4_f32(v: core::arch::aarch64::float32x4_t) -> [f32; 4] {
    use core::arch::aarch64::*;
    [
        vgetq_lane_f32::<0>(v),
        vgetq_lane_f32::<1>(v),
        vgetq_lane_f32::<2>(v),
        vgetq_lane_f32::<3>(v),
    ]
}

/// Scalar interior 3-tap horizontal Gaussian convolution (`x in 1..w-1`).
///
/// Mirrors C++ `Gaussian::convolveSymmetricCentered` exactly:
/// computes `(f32 * f32)` in single precision, then widens and sums in `f64`
/// in `k = 2, 1, 0` order (`r * h2 + c * h1 + l * h0`).
#[inline]
fn convolve_horiz_3_interior_scalar(src_row: &[f32], dst_interior: &mut [f32], k: [f32; 3]) {
    let [h0, h1, h2] = k;
    for (out, &[l, c, r]) in dst_interior.iter_mut().zip(src_row.array_windows::<3>()) {
        let mut acc = 0.0f64;
        acc += (r * h2) as f64;
        acc += (c * h1) as f64;
        acc += (l * h0) as f64;
        *out = acc as f32;
    }
}

#[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
#[inline]
#[target_feature(enable = "neon")]
fn convolve_horiz_3_row_neon(src_row: &[f32], dst_row: &mut [f32], k: [f32; 3]) {
    use core::arch::aarch64::*;
    let w = src_row.len();
    let [h0, h1, h2] = k;
    let vh0 = vdupq_n_f32(h0);
    let vh1 = vdupq_n_f32(h1);
    let vh2 = vdupq_n_f32(h2);

    // x = 0 (left clamped boundary, k = 2, 1, 0)
    let mut acc_l = 0.0f64;
    acc_l += (src_row[1] * h2) as f64;
    acc_l += (src_row[0] * h1) as f64;
    acc_l += (src_row[0] * h0) as f64;
    dst_row[0] = acc_l as f32;

    // Interior x in 1..w-1 (4-lane NEON, exact f32*f32 -> f64 order k = 2, 1, 0)
    let dst_interior = &mut dst_row[1..w - 1];
    let (dst_chunks, dst_rem) = dst_interior.as_chunks_mut::<4>();
    for (chunk_idx, out_chunk) in dst_chunks.iter_mut().enumerate() {
        let i = chunk_idx * 4;
        let Some(&[s0, s1, s2, s3, s4, s5]) = src_row.get(i..i + 6).and_then(|s| s.as_array::<6>())
        else {
            break;
        };
        let v_r = load4_f32([s2, s3, s4, s5]);
        let v_c = load4_f32([s1, s2, s3, s4]);
        let v_l = load4_f32([s0, s1, s2, s3]);
        let p2 = vmulq_f32(v_r, vh2);
        let p1 = vmulq_f32(v_c, vh1);
        let p0 = vmulq_f32(v_l, vh0);

        let lo = vaddq_f64(
            vaddq_f64(
                vcvt_f64_f32(vget_low_f32(p2)),
                vcvt_f64_f32(vget_low_f32(p1)),
            ),
            vcvt_f64_f32(vget_low_f32(p0)),
        );
        let hi = vaddq_f64(
            vaddq_f64(vcvt_high_f64_f32(p2), vcvt_high_f64_f32(p1)),
            vcvt_high_f64_f32(p0),
        );
        let out = vcvt_high_f32_f64(vcvt_f32_f64(lo), hi);
        *out_chunk = store4_f32(out);
    }
    if !dst_rem.is_empty() {
        let tail = dst_chunks.len() * 4;
        convolve_horiz_3_interior_scalar(&src_row[tail..], dst_rem, k);
    }

    // x = w - 1 (right clamped boundary, k = 2, 1, 0)
    let mut acc_r = 0.0f64;
    acc_r += (src_row[w - 1] * h2) as f64;
    acc_r += (src_row[w - 1] * h1) as f64;
    acc_r += (src_row[w - 2] * h0) as f64;
    dst_row[w - 1] = acc_r as f32;
}

#[cfg(all(test, target_arch = "aarch64", target_feature = "neon"))]
#[inline]
#[target_feature(enable = "neon")]
fn convolve_horiz_3_neon(src: &[f32], tmp: &mut [f32], w: usize, hh: usize, k: [f32; 3]) {
    for y in 0..hh {
        let row_off = y * w;
        convolve_horiz_3_row_neon(
            &src[row_off..row_off + w],
            &mut tmp[row_off..row_off + w],
            k,
        );
    }
}

#[inline]
fn convolve_horiz_3_small_row(src_row: &[f32], dst_row: &mut [f32], k: [f32; 3]) {
    let w = src_row.len();
    for (x, out) in dst_row.iter_mut().enumerate() {
        let mut acc = 0.0f64;
        for (ki, &kv) in k.iter().enumerate().rev() {
            let sx = ((x as isize) + (ki as isize) - 1).clamp(0, w as isize - 1) as usize;
            acc += (src_row[sx] * kv) as f64;
        }
        *out = acc as f32;
    }
}

#[cfg(any(test, not(all(target_arch = "aarch64", target_feature = "neon"))))]
#[inline]
fn convolve_horiz_3_row_scalar(src_row: &[f32], dst_row: &mut [f32], k: [f32; 3]) {
    let w = src_row.len();
    let [h0, h1, h2] = k;

    let mut acc_l = 0.0f64;
    acc_l += (src_row[1] * h2) as f64;
    acc_l += (src_row[0] * h1) as f64;
    acc_l += (src_row[0] * h0) as f64;
    dst_row[0] = acc_l as f32;

    convolve_horiz_3_interior_scalar(src_row, &mut dst_row[1..w - 1], k);

    let mut acc_r = 0.0f64;
    acc_r += (src_row[w - 1] * h2) as f64;
    acc_r += (src_row[w - 1] * h1) as f64;
    acc_r += (src_row[w - 2] * h0) as f64;
    dst_row[w - 1] = acc_r as f32;
}

#[cfg(all(test, target_arch = "aarch64", target_feature = "neon"))]
fn convolve_horiz_3_scalar(src: &[f32], tmp: &mut [f32], w: usize, hh: usize, k: [f32; 3]) {
    for y in 0..hh {
        let row_off = y * w;
        convolve_horiz_3_row_scalar(
            &src[row_off..row_off + w],
            &mut tmp[row_off..row_off + w],
            k,
        );
    }
}

/// Vertical 3-tap convolution for one row. Preserves the exact scalar
/// IEEE-754 evaluation order: `((0 + r2*v2) + r1*v1) + r0*v0` as f64, then f32.
#[inline]
fn convolve_vert_3_row_scalar(
    row0: &[f32],
    row1: &[f32],
    row2: &[f32],
    out_row: &mut [f32],
    k: [f32; 3],
) {
    let [v0, v1, v2] = k;
    for x in 0..out_row.len() {
        let mut acc = 0.0f64;
        acc += (row2[x] * v2) as f64;
        acc += (row1[x] * v1) as f64;
        acc += (row0[x] * v0) as f64;
        out_row[x] = acc as f32;
    }
}

#[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
#[inline]
#[target_feature(enable = "neon")]
fn convolve_vert_3_neon(
    row0: &[f32],
    row1: &[f32],
    row2: &[f32],
    out_row: &mut [f32],
    k: [f32; 3],
) {
    use core::arch::aarch64::*;
    let [v0, v1, v2] = k;
    let vv0 = vdupq_n_f32(v0);
    let vv1 = vdupq_n_f32(v1);
    let vv2 = vdupq_n_f32(v2);
    let zero = vdupq_n_f64(0.0);

    let (chunks, rem) = out_row.as_chunks_mut::<4>();
    for (chunk_idx, out_chunk) in chunks.iter_mut().enumerate() {
        let i = chunk_idx * 4;
        let (Some(&[a0, a1, a2, a3]), Some(&[b0, b1, b2, b3]), Some(&[c0, c1, c2, c3])) = (
            row0.get(i..i + 4).and_then(|s| s.as_array::<4>()),
            row1.get(i..i + 4).and_then(|s| s.as_array::<4>()),
            row2.get(i..i + 4).and_then(|s| s.as_array::<4>()),
        ) else {
            break;
        };
        let p2 = vmulq_f32(load4_f32([c0, c1, c2, c3]), vv2);
        let p1 = vmulq_f32(load4_f32([b0, b1, b2, b3]), vv1);
        let p0 = vmulq_f32(load4_f32([a0, a1, a2, a3]), vv0);

        let lo = vaddq_f64(
            vaddq_f64(
                vaddq_f64(zero, vcvt_f64_f32(vget_low_f32(p2))),
                vcvt_f64_f32(vget_low_f32(p1)),
            ),
            vcvt_f64_f32(vget_low_f32(p0)),
        );
        let hi = vaddq_f64(
            vaddq_f64(
                vaddq_f64(zero, vcvt_high_f64_f32(p2)),
                vcvt_high_f64_f32(p1),
            ),
            vcvt_high_f64_f32(p0),
        );
        let out = vcvt_high_f32_f64(vcvt_f32_f64(lo), hi);
        *out_chunk = store4_f32(out);
    }
    if !rem.is_empty() {
        let tail = chunks.len() * 4;
        convolve_vert_3_row_scalar(&row0[tail..], &row1[tail..], &row2[tail..], rem, k);
    }
}

#[inline]
fn convolve_horiz_3_row(src_row: &[f32], dst_row: &mut [f32], k: [f32; 3]) {
    if src_row.len() < 3 {
        convolve_horiz_3_small_row(src_row, dst_row, k);
        return;
    }
    #[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
    {
        // SAFETY: `cfg(all(target_arch = "aarch64", target_feature = "neon"))` statically
        // guarantees NEON is enabled for this compilation target.
        unsafe { convolve_horiz_3_row_neon(src_row, dst_row, k) };
    }
    #[cfg(not(all(target_arch = "aarch64", target_feature = "neon")))]
    {
        convolve_horiz_3_row_scalar(src_row, dst_row, k);
    }
}

#[inline]
fn convolve_vert_3_row(row0: &[f32], row1: &[f32], row2: &[f32], out_row: &mut [f32], k: [f32; 3]) {
    #[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
    {
        // SAFETY: `cfg(all(target_arch = "aarch64", target_feature = "neon"))` statically
        // guarantees NEON is enabled for this compilation target.
        unsafe { convolve_vert_3_neon(row0, row1, row2, out_row, k) };
    }
    #[cfg(not(all(target_arch = "aarch64", target_feature = "neon")))]
    {
        convolve_vert_3_row_scalar(row0, row1, row2, out_row, k);
    }
}

/// 1D separable 3-tap Gaussian convolution (`src -> dst`, centered, same-size output).
///
/// Horizontal and vertical passes are fused into a streaming pipeline over a
/// 3-row ring buffer (`3 * width` floats), avoiding a frame-sized temporary.
fn filter_gaussian_3x3(
    src: &FloatImage,
    dst: &mut FloatImage,
    k: [f32; 3],
    ring_rows: &mut Vec<f32>,
) {
    let w = src.width;
    let hh = src.height;
    dst.resize(w, hh);
    if w == 0 || hh == 0 {
        return;
    }
    if ring_rows.len() < 3 * w {
        ring_rows.resize(3 * w, 0.0);
    }

    // Horizontal row 0 into slot 0.
    convolve_horiz_3_row(&src.data[0..w], &mut ring_rows[0..w], k);

    for y in 0..hh {
        // Produce the horizontal row needed for the next vertical output row.
        let new_row = y + 1;
        if new_row < hh {
            let slot = new_row % 3;
            convolve_horiz_3_row(
                &src.data[new_row * w..(new_row + 1) * w],
                &mut ring_rows[slot * w..(slot + 1) * w],
                k,
            );
        }

        let y0 = y.saturating_sub(1);
        let y1 = y;
        let y2 = (y + 1).min(hh - 1);
        let s0 = (y0 % 3) * w;
        let s1 = (y1 % 3) * w;
        let s2 = (y2 % 3) * w;
        let row0 = &ring_rows[s0..s0 + w];
        let row1 = &ring_rows[s1..s1 + w];
        let row2 = &ring_rows[s2..s2 + w];
        let out_row = &mut dst.data[y * w..(y + 1) * w];
        convolve_vert_3_row(row0, row1, row2, out_row, k);
    }
}

/// Scalar gradient pass for interior pixels (`x in 1..w-1, y in 1..h-1`).
#[inline]
fn compute_gradient_row_scalar(
    row_prev: &[f32],
    row_curr: &[f32],
    row_next: &[f32],
    mag_out: &mut [f32],
    theta_out: &mut [f32],
) {
    for (i, (mag_dst, theta_dst)) in mag_out.iter_mut().zip(theta_out.iter_mut()).enumerate() {
        let x = i + 1;
        let ix = row_curr[x + 1] - row_curr[x - 1];
        let iy = row_next[x] - row_prev[x];
        let mag = ix.mul_add(ix, iy * iy);
        if mag >= Edge::MIN_MAG {
            *theta_dst = iy.atan2(ix);
        }
        *mag_dst = mag;
    }
}

#[cfg(any(test, not(all(target_arch = "aarch64", target_feature = "neon"))))]
fn compute_gradient_scalar(
    seg: &[f32],
    w: usize,
    h: usize,
    mag_buf: &mut [f32],
    theta_buf: &mut [f32],
) {
    if w < 3 || h < 3 {
        return;
    }
    for y in 1..h - 1 {
        let row_prev = &seg[(y - 1) * w..y * w];
        let row_curr = &seg[y * w..(y + 1) * w];
        let row_next = &seg[(y + 1) * w..(y + 2) * w];
        let mag_out = &mut mag_buf[y * w + 1..y * w + w - 1];
        let theta_out = &mut theta_buf[y * w + 1..y * w + w - 1];
        compute_gradient_row_scalar(row_prev, row_curr, row_next, mag_out, theta_out);
    }
}

#[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
#[inline]
#[target_feature(enable = "neon")]
fn compute_gradient_neon(
    seg: &[f32],
    w: usize,
    h: usize,
    mag_buf: &mut [f32],
    theta_buf: &mut [f32],
) {
    use core::arch::aarch64::*;
    if w < 3 || h < 3 {
        return;
    }
    let min_mag_v = vdupq_n_f32(Edge::MIN_MAG);

    for y in 1..h - 1 {
        let row_prev = &seg[(y - 1) * w..y * w];
        let row_curr = &seg[y * w..(y + 1) * w];
        let row_next = &seg[(y + 1) * w..(y + 2) * w];
        let mag_out = &mut mag_buf[y * w + 1..y * w + w - 1];
        let theta_out = &mut theta_buf[y * w + 1..y * w + w - 1];

        let (mag_chunks, mag_rem) = mag_out.as_chunks_mut::<4>();
        let (theta_chunks, theta_rem) = theta_out.as_chunks_mut::<4>();

        for (chunk_idx, (mag_c, theta_c)) in mag_chunks
            .iter_mut()
            .zip(theta_chunks.iter_mut())
            .enumerate()
        {
            let i = chunk_idx * 4;
            let Some(&[c0, c1, c2, c3, c4, c5]) =
                row_curr.get(i..i + 6).and_then(|s| s.as_array::<6>())
            else {
                break;
            };
            let Some(&[p0, p1, p2, p3]) =
                row_prev.get(i + 1..i + 5).and_then(|s| s.as_array::<4>())
            else {
                break;
            };
            let Some(&[n0, n1, n2, n3]) =
                row_next.get(i + 1..i + 5).and_then(|s| s.as_array::<4>())
            else {
                break;
            };

            let ix = vsubq_f32(load4_f32([c2, c3, c4, c5]), load4_f32([c0, c1, c2, c3]));
            let iy = vsubq_f32(load4_f32([n0, n1, n2, n3]), load4_f32([p0, p1, p2, p3]));
            // Exact match to scalar `ix.mul_add(ix, iy * iy)`
            let mag = vfmaq_f32(vmulq_f32(iy, iy), ix, ix);
            *mag_c = store4_f32(mag);

            let mask = vcgeq_f32(mag, min_mag_v);
            if vmaxvq_u32(mask) != 0 {
                let ix_arr = store4_f32(ix);
                let iy_arr = store4_f32(iy);
                for lane in 0..4 {
                    if mag_c[lane] >= Edge::MIN_MAG {
                        theta_c[lane] = iy_arr[lane].atan2(ix_arr[lane]);
                    }
                }
            }
        }

        if !mag_rem.is_empty() {
            let tail = mag_chunks.len() * 4;
            compute_gradient_row_scalar(
                &row_prev[tail..],
                &row_curr[tail..],
                &row_next[tail..],
                mag_rem,
                theta_rem,
            );
        }
    }
}

#[inline]
fn compute_gradient(seg: &FloatImage, fim_mag: &mut FloatImage, fim_theta: &mut FloatImage) {
    let w = seg.width();
    let h = seg.height();
    #[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
    {
        // SAFETY: `cfg(all(target_arch = "aarch64", target_feature = "neon"))` statically
        // guarantees NEON is enabled for this compilation target.
        unsafe { compute_gradient_neon(&seg.data, w, h, &mut fim_mag.data, &mut fim_theta.data) };
    }
    #[cfg(not(all(target_arch = "aarch64", target_feature = "neon")))]
    {
        compute_gradient_scalar(&seg.data, w, h, &mut fim_mag.data, &mut fim_theta.data);
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
struct UfNode {
    parent: u32,
    size: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct RangeStats {
    tmin: f32,
    tmax: f32,
    mmin: f32,
    mmax: f32,
}

/// 并查集，用于边缘像素聚类
struct UnionFindSimple {
    nodes: Vec<UfNode>,
}

impl UnionFindSimple {
    fn new(n: usize) -> Self {
        let mut uf = Self { nodes: Vec::new() };
        uf.reset(n);
        uf
    }

    fn reset(&mut self, n: usize) {
        self.nodes.clear();
        self.nodes.extend((0..n as u32).map(|p| UfNode { parent: p, size: 1 }));
    }

    fn clear(&mut self) {
        self.nodes.clear();
    }

    #[inline(always)]
    fn push_singleton(&mut self) -> u32 {
        let id = self.nodes.len() as u32;
        self.nodes.push(UfNode {
            parent: id,
            size: 1,
        });
        id
    }

    #[inline(always)]
    fn get_representative(&mut self, mut a: u32) -> u32 {
        while self.nodes[a as usize].parent != a {
            let p = self.nodes[a as usize].parent;
            let gp = self.nodes[p as usize].parent;
            self.nodes[a as usize].parent = gp;
            a = gp;
        }
        a
    }

    #[inline(always)]
    fn get_set_size(&self, a: u32) -> u32 {
        self.nodes[a as usize].size
    }

    #[inline(always)]
    fn connect_roots(&mut self, root_a: u32, root_b: u32) -> u32 {
        debug_assert_eq!(self.nodes[root_a as usize].parent, root_a);
        debug_assert_eq!(self.nodes[root_b as usize].parent, root_b);
        if root_a == root_b {
            return root_a;
        }
        let sa = self.nodes[root_a as usize].size;
        let sb = self.nodes[root_b as usize].size;
        if sa > sb {
            // a is larger — b joins a, return a (matches C++ asz > bsz branch)
            self.nodes[root_b as usize].parent = root_a;
            self.nodes[root_a as usize].size = sa + sb;
            root_a
        } else {
            // b is larger or equal — a joins b, return b (matches C++ else branch)
            self.nodes[root_a as usize].parent = root_b;
            self.nodes[root_b as usize].size = sb + sa;
            root_b
        }
    }
}

// ---------------------------------------------------------------------------
// Edge
// ---------------------------------------------------------------------------

#[derive(Clone, Copy)]
struct Edge {
    aid_a: u32,
    aid_b: u32,
}

#[derive(Clone, Copy)]
struct CompactEdge(u32);

impl CompactEdge {
    const DELTA_BITS: u32 = 12;
    const DELTA_MASK: u32 = (1 << Self::DELTA_BITS) - 1;
    const MAX_AID: u32 = (1 << (32 - Self::DELTA_BITS)) - 1;
    const MAX_WIDTH: usize = (Self::DELTA_MASK as usize) + 1;

    #[inline(always)]
    fn pack(aid_a: u32, aid_b: u32) -> Self {
        let delta = aid_b - aid_a;
        debug_assert!(aid_a <= Self::MAX_AID);
        debug_assert!(delta <= Self::DELTA_MASK);
        Self((aid_a << Self::DELTA_BITS) | delta)
    }

    #[inline(always)]
    fn unpack(self) -> (u32, u32) {
        let a = self.0 >> Self::DELTA_BITS;
        let b = a + (self.0 & Self::DELTA_MASK);
        (a, b)
    }
}

impl Edge {
    const MIN_MAG: f32 = 0.004;
    const MAX_EDGE_COST: f32 = 30.0 * std::f32::consts::PI / 180.0;
    const WEIGHT_SCALE: usize = 100;
    const THETA_THRESH: f32 = 100.0;
    const MAG_THRESH: f32 = 1200.0;

    /// 要求 `theta0, theta1 ∈ [-π, π]`（由 `atan2` 保证），从而 `|theta1 - theta0| <= 2π`。
    #[inline(always)]
    fn edge_cost(theta0: f32, theta1: f32) -> Option<usize> {
        const PI: f32 = std::f32::consts::PI;
        const TWO_PI: f32 = 2.0 * std::f32::consts::PI;
        let mut theta_err = (theta1 - theta0).abs();
        debug_assert!(theta_err <= TWO_PI || theta_err.is_nan());
        if theta_err >= PI {
            theta_err = TWO_PI - theta_err;
        }
        if theta_err > Self::MAX_EDGE_COST {
            return None;
        }
        Some(((theta_err / Self::MAX_EDGE_COST) * Self::WEIGHT_SCALE as f32) as usize)
    }

    fn migrate_compact_to_wide(
        compact: &mut [Vec<CompactEdge>; Edge::WEIGHT_SCALE + 1],
        wide: &mut [Vec<Edge>; Edge::WEIGHT_SCALE + 1],
    ) {
        for (cb, wb) in compact.iter_mut().zip(wide.iter_mut()) {
            wb.reserve(cb.len());
            for e in cb.drain(..) {
                let (aid_a, aid_b) = e.unpack();
                wb.push(Edge { aid_a, aid_b });
            }
        }
    }

    #[inline(always)]
    fn try_push_edge_compact(
        theta0: f32,
        aid_a: u32,
        nb_aid: u32,
        nb_theta: f32,
        buckets: &mut [Vec<CompactEdge>; Edge::WEIGHT_SCALE + 1],
    ) {
        if nb_aid == u32::MAX {
            return;
        }
        if let Some(c) = Self::edge_cost(theta0, nb_theta) {
            buckets[c].push(CompactEdge::pack(aid_a, nb_aid));
        }
    }

    #[inline(always)]
    fn try_push_edge_wide(
        theta0: f32,
        aid_a: u32,
        nb_aid: u32,
        nb_theta: f32,
        buckets: &mut [Vec<Edge>; Edge::WEIGHT_SCALE + 1],
    ) {
        if nb_aid == u32::MAX {
            return;
        }
        if let Some(c) = Self::edge_cost(theta0, nb_theta) {
            buckets[c].push(Edge {
                aid_a,
                aid_b: nb_aid,
            });
        }
    }

    #[inline(always)]
    fn merge_pair(aid_a: u32, aid_b: u32, uf: &mut UnionFindSimple, stats: &mut [RangeStats]) {
        let two_pi = 2.0 * std::f32::consts::PI;
        let ida = uf.get_representative(aid_a);
        let idb = uf.get_representative(aid_b);
        if ida == idb {
            return;
        }
        let sza = uf.get_set_size(ida);
        let szb = uf.get_set_size(idb);
        let ia = ida as usize;
        let ib = idb as usize;
        let sa = stats[ia];
        let sb = stats[ib];
        // Two-argument mod2pi: ref + mod2pi(v - ref), then subtract b_center
        // matches C++: bshift = MathUtil::mod2pi(a_center, b_center) - b_center
        let a_center = (sa.tmin + sa.tmax) * 0.5;
        let b_center = (sb.tmin + sb.tmax) * 0.5;
        let bshift = a_center + mod2pi_fast(b_center - a_center) - b_center;
        let mut tmaxab = sa.tmax.max(sb.tmax + bshift);
        let tminab = sa.tmin.min(sb.tmin + bshift);
        if tmaxab - tminab > two_pi {
            tmaxab = tminab + two_pi;
        }
        let mminab = sa.mmin.min(sb.mmin);
        let mmaxab = sa.mmax.max(sb.mmax);
        let costab = tmaxab - tminab;
        let costa = sa.tmax - sa.tmin;
        let costb = sb.tmax - sb.tmin;
        let sz_sum = (sza + szb) as f32;
        if costab <= costa.min(costb) + Self::THETA_THRESH / sz_sum
            && (mmaxab - mminab)
                <= (sa.mmax - sa.mmin).min(sb.mmax - sb.mmin) + Self::MAG_THRESH / sz_sum
        {
            let idab = uf.connect_roots(ida, idb) as usize;
            stats[idab] = RangeStats {
                tmin: tminab,
                tmax: tmaxab,
                mmin: mminab,
                mmax: mmaxab,
            };
        }
    }

    fn merge_edges_compact(
        edges: &[CompactEdge],
        uf: &mut UnionFindSimple,
        stats: &mut [RangeStats],
    ) {
        for &e in edges {
            let (aid_a, aid_b) = e.unpack();
            Self::merge_pair(aid_a, aid_b, uf, stats);
        }
    }

    fn merge_edges_wide(edges: &[Edge], uf: &mut UnionFindSimple, stats: &mut [RangeStats]) {
        for &e in edges {
            Self::merge_pair(e.aid_a, e.aid_b, uf, stats);
        }
    }
}

// ---------------------------------------------------------------------------
// Segment fitting and line geometry
// ---------------------------------------------------------------------------

#[derive(Clone, Default)]
struct XYWeight {
    x: f32,
    y: f32,
    w: f32,
}

fn lsq_fit_xyw(points: &[XYWeight]) -> ((f32, f32), (f32, f32)) {
    // Match C++ GLine2D::lsqFitXYW + GLineSegment2D::lsqFitXYW + normalizeP() exactly.
    let mut mxx = 0.0f32;
    let mut myy = 0.0f32;
    let mut mxy = 0.0f32;
    let mut mx = 0.0f32;
    let mut my = 0.0f32;
    let mut n = 0.0f32;
    for p in points {
        my = p.y.mul_add(p.w, my);
        mx = p.x.mul_add(p.w, mx);
        myy = (p.y * p.y).mul_add(p.w, myy);
        mxx = (p.x * p.x).mul_add(p.w, mxx);
        mxy = (p.x * p.y).mul_add(p.w, mxy);
        n += p.w;
    }
    if n < 1e-10 {
        return ((0.0, 0.0), (0.0, 0.0));
    }
    let ex = mx / n;
    let ey = my / n;
    // Match C++ assembly at -O0 on ARM64:
    // - Cxx/Cyy: compiled as separate fmul (via square() call) then fsub -- no FMA
    // - Cxy: compiled as fmsub (FMA) because it's a*b+c in one expression without function call
    let cxx = mxx / n - (mx / n) * (mx / n);
    let cyy = myy / n - (my / n) * (my / n);
    let cxy = (-(mx / n)).mul_add(my / n, mxy / n); // fmsub: mxy/n - (mx/n)*(my/n) with FMA
    let phi = 0.5f32 * (-2.0 * cxy).atan2(cyy - cxx);
    // Match C++ GLine2D::normalizeSlope(): fmadd(dx, dx, dy*dy) then sqrt
    let (dx_raw, dy_raw) = (-phi.sin(), phi.cos());
    let mag = dx_raw.mul_add(dx_raw, dy_raw * dy_raw).sqrt();
    let (dx, dy) = (dx_raw / mag, dy_raw / mag);
    // C++ getLineCoordinate: fmadd(pt.first, dx, pt.second*dy) -- pt.second*dy first as f32
    let mut tmin = f32::INFINITY;
    let mut tmax = f32::NEG_INFINITY;
    for p in points {
        let t = p.x.mul_add(dx, p.y * dy);
        if t < tmin {
            tmin = t;
        }
        if t > tmax {
            tmax = t;
        }
    }
    // C++ normalizeP(): dotprod = fmsub(dy, p.first, dx*p.second) = dx*p.second - dy*p.first
    // i.e., dx*ey computed as f32 first, then fma(-dy, ex, dx*ey)
    let dotprod = (-dy).mul_add(ex, dx * ey);
    let px = -dy * dotprod;
    let py = dx * dotprod;
    // C++ getPointOfCoordinate: fmadd(coord, dx, p.first), fmadd(coord, dy, p.second)
    (
        (tmin.mul_add(dx, px), tmin.mul_add(dy, py)),
        (tmax.mul_add(dx, px), tmax.mul_add(dy, py)),
    )
}

/// 线段拟合结果
///
/// 包含线段端点、方向角、长度以及子节点索引列表（用于 quad 搜索）。
#[derive(Clone)]
struct Segment {
    children: Vec<usize>,
    x0: f32,
    y0: f32,
    x1: f32,
    y1: f32,
    theta: f32,
    length: f32,
}

impl Segment {
    const MIN_LINE_LENGTH: f32 = 4.0;

    fn new() -> Self {
        Self {
            children: Vec::new(),
            x0: 0.0,
            y0: 0.0,
            x1: 0.0,
            y1: 0.0,
            theta: 0.0,
            length: 0.0,
        }
    }

    fn from_fit(p0: (f32, f32), p1: (f32, f32)) -> Self {
        let mut s = Self::new();
        s.x0 = p0.0;
        s.y0 = p0.1;
        s.x1 = p1.0;
        s.y1 = p1.1;
        s.length = dist2(p0, p1).sqrt();
        s
    }
}

/// 二维固定网格，用于快速查找相邻线段
///
/// 将线段端点按网格单元分组，加速 quad 搜索中的邻近线段查询。
/// 每个网格桶使用扁平侵入式链表：`head[cell]` 存最近插入的段索引，
/// `next[seg]` 指向上一个插入到同一桶的段（头插 + 正序遍历等价于原 LIFO）。
struct Gridder {
    head: Vec<i32>,
    dirty_cells: Vec<u32>,
    next: Vec<i32>,
    width: usize,
    height: usize,
    n_cells_x: usize,
    n_cells_y: usize,
    cell_size: f32,
}

impl Gridder {
    fn new() -> Self {
        Self {
            head: Vec::new(),
            dirty_cells: Vec::new(),
            next: Vec::new(),
            width: 0,
            height: 0,
            n_cells_x: 0,
            n_cells_y: 0,
            cell_size: 1.0,
        }
    }

    fn reset(&mut self, width: usize, height: usize, cell_size: usize, segment_count: usize) {
        let cell_size = cell_size as f32;
        let n_cells_x = (width as f32 / cell_size + 1.0) as usize;
        let n_cells_y = (height as f32 / cell_size + 1.0) as usize;
        let cell_count = n_cells_x * n_cells_y;
        if self.head.len() != cell_count {
            self.head.clear();
            self.head.resize(cell_count, -1);
            self.dirty_cells.clear();
        } else {
            for &cell in &self.dirty_cells {
                self.head[cell as usize] = -1;
            }
            self.dirty_cells.clear();
        }
        self.next.clear();
        self.next.resize(segment_count, -1);
        self.width = width;
        self.height = height;
        self.n_cells_x = n_cells_x;
        self.n_cells_y = n_cells_y;
        self.cell_size = cell_size;
    }

    fn add(&mut self, x: f32, y: f32, seg_idx: usize) {
        // Match C++ Gridder::add (ix >= 0 && iy >= 0): reject negative and
        // non-finite coordinates before the float-to-usize cast, which would
        // otherwise saturate them into cell (0, 0).
        if x < 0.0 || y < 0.0 || !x.is_finite() || !y.is_finite() {
            return;
        }
        let cx = (x / self.cell_size) as usize;
        let cy = (y / self.cell_size) as usize;
        if cx >= self.n_cells_x || cy >= self.n_cells_y {
            return;
        }
        let cell = cy * self.n_cells_x + cx;
        let old_head = self.head[cell];
        if old_head == -1 {
            self.dirty_cells.push(cell as u32);
        }
        debug_assert!(seg_idx <= i32::MAX as usize);
        debug_assert!(seg_idx < self.next.len());
        self.next[seg_idx] = old_head;
        self.head[cell] = seg_idx as i32;
    }

    fn find<F>(&self, x: f32, y: f32, radius: f32, mut f: F)
    where
        F: FnMut(usize),
    {
        let r = radius.max(1.0);
        // Match C++ Gridder: width/height are in pixels, compute cell count the same way
        let n_cells_x = self.n_cells_x as isize;
        let n_cells_y = self.n_cells_y as isize;
        let mut cx_min = ((x - r) / self.cell_size) as isize;
        let mut cx_max = ((x + r) / self.cell_size) as isize;
        let mut cy_min = ((y - r) / self.cell_size) as isize;
        let mut cy_max = ((y + r) / self.cell_size) as isize;
        // Clamp to valid grid bounds (match C++ Gridder Iterator clamping)
        cx_min = cx_min.max(0);
        cx_min = cx_min.min(n_cells_x - 1);
        cx_max = cx_max.max(0);
        cx_max = cx_max.min(n_cells_x - 1);
        cy_min = cy_min.max(0);
        cy_min = cy_min.min(n_cells_y - 1);
        cy_max = cy_max.max(0);
        cy_max = cy_max.min(n_cells_y - 1);
        for cy in cy_min..=cy_max {
            for cx in cx_min..=cx_max {
                let mut idx = self.head[cy as usize * self.n_cells_x + cx as usize];
                // LIFO order matches the previous reverse iteration over insertion order.
                while idx != -1 {
                    f(idx as usize);
                    idx = self.next[idx as usize];
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Line intersection
// ---------------------------------------------------------------------------

fn line_intersection(
    p1: (f32, f32),
    p2: (f32, f32),
    p3: (f32, f32),
    p4: (f32, f32),
) -> Option<(f32, f32)> {
    // Match C++ GLine2D::intersectionWith exactly:
    // getDx()/getDy() return the RAW (non-normalized) stored dx/dy.
    // getFirst()/getSecond() return the raw reference point (x0, y0) since normalizeP is never called.
    // So BOTH parent and child use their raw (x1-x0, y1-y0) direction vectors.
    let m00 = p2.0 - p1.0; // parent raw dx
    let m10 = p2.1 - p1.1; // parent raw dy
    let m01 = -(p4.0 - p3.0); // -child raw dx (NOT normalized)
    let m11 = -(p4.1 - p3.1); // -child raw dy (NOT normalized)
    // Match C++: m00*m11 - m01*m10 as separate operations (no FMA)
    let det = m00 * m11 - m01 * m10;
    if det.abs() < 1e-10 {
        return None;
    }
    let i00 = m11 / det;
    let i01 = -m01 / det;
    // Child reference = (p3.0, p3.1) = child.x0, child.y0 (no normalizeP)
    let b00 = p3.0 - p1.0;
    let b10 = p3.1 - p1.1;
    let x00 = i00 * b00 + i01 * b10;
    Some((m00 * x00 + p1.0, m10 * x00 + p1.1))
}

// ---------------------------------------------------------------------------
// Homography33 — matches C++ exactly: accumulates A'A incrementally via addCorrespondence,
// then finds the eigenvector of the smallest eigenvalue via Jacobi iteration.
// This matches C++ Homography33::compute() using Eigen::JacobiSVD<MatrixXd>.
// ---------------------------------------------------------------------------

/// Jacobi eigenvalue decomposition for a 9×9 symmetric matrix.
/// Returns eigenvectors as columns sorted by eigenvalue ascending (last = smallest).
/// Matches Eigen::JacobiSVD behavior for symmetric PSD matrices.
#[allow(clippy::needless_range_loop)]
fn jacobi_eigen_9x9(a_in: &[[f64; 9]; 9]) -> [[f64; 9]; 9] {
    let n = 9usize;
    let mut a = *a_in;
    let mut v = [[0.0f64; 9]; 9];
    for (i, row) in v.iter_mut().enumerate().take(n) {
        row[i] = 1.0;
    }

    for _ in 0..200 {
        // Find off-diagonal element with largest absolute value
        let mut max_val = 0.0f64;
        let mut p = 0usize;
        let mut q = 1usize;
        for (i, a_row) in a.iter().enumerate().take(n) {
            for j in i + 1..n {
                let v = a_row[j].abs();
                if v > max_val {
                    max_val = v;
                    p = i;
                    q = j;
                }
            }
        }
        if max_val < 1e-14 {
            break;
        }

        // Stable Givens angle (Numerical Recipes symmetric Jacobi)
        let (c, s) = {
            let apq = a[p][q];
            let tau = (a[q][q] - a[p][p]) / (2.0 * apq);
            let t = if tau >= 0.0 {
                1.0 / (tau + (1.0 + tau * tau).sqrt())
            } else {
                1.0 / (tau - (1.0 + tau * tau).sqrt())
            };
            let c = 1.0 / (1.0 + t * t).sqrt();
            (c, t * c)
        };

        // Update diagonal (numerically stable: t = s/c)
        let t_val = s / c;
        let app_new = a[p][p] - t_val * a[p][q];
        let aqq_new = a[q][q] + t_val * a[p][q];

        a[p][p] = app_new;
        a[q][q] = aqq_new;
        a[p][q] = 0.0;
        a[q][p] = 0.0;

        // Update off-diagonal rows (symmetric: a[k][p]=a[p][k], a[k][q]=a[q][k])
        for k in 0..n {
            if k == p || k == q {
                continue;
            }
            let apk = c * a[p][k] - s * a[q][k];
            let aqk = s * a[p][k] + c * a[q][k];
            a[p][k] = apk;
            a[k][p] = apk;
            a[q][k] = aqk;
            a[k][q] = aqk;
        }

        for row in v.iter_mut().take(n) {
            let vpk = c * row[p] - s * row[q];
            let vqk = s * row[p] + c * row[q];
            row[p] = vpk;
            row[q] = vqk;
        }
    }

    // Sort columns of v by eigenvalue ascending (a[i][i]) — last column = smallest eigenvalue
    let mut order: [usize; 9] = [0, 1, 2, 3, 4, 5, 6, 7, 8];
    order.sort_by(|&i, &j| {
        a[i][i]
            .partial_cmp(&a[j][j])
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    let mut result = [[0.0f64; 9]; 9];
    for (new_col, &old_col) in order.iter().enumerate() {
        for row in 0..n {
            result[row][new_col] = v[row][old_col];
        }
    }
    result
}

/// 单应性矩阵估计器
///
/// 通过 2D-2D 对应点累积 A'A 矩阵，使用 Jacobi 特征分解求解最小特征值对应的
/// 特征向量作为单应性参数。匹配 C++ `Homography33` 实现。
#[derive(Clone)]
struct Homography33 {
    cxy: (f32, f32),
    fa: [[f64; 9]; 9], // upper triangle of A'A, matches C++ fA
    h: [f64; 9],
    valid: bool,
}

impl Homography33 {
    fn new(cxy: (f32, f32)) -> Self {
        Self {
            cxy,
            fa: [[0.0; 9]; 9],
            h: [0.0; 9],
            valid: false,
        }
    }

    /// Matches C++ Homography33::addCorrespondence exactly.
    /// Accumulates A'A from 3 equation rows per correspondence.
    fn add_correspondence(&mut self, world_x: f32, world_y: f32, image_x: f32, image_y: f32) {
        self.valid = false;
        let wx = world_x as f64;
        let wy = world_y as f64;
        let ix = (image_x - self.cxy.0) as f64;
        let iy = (image_y - self.cxy.1) as f64;

        // Row type 0: [-wx, -wy, -1, 0, 0, 0, wx*iy, wy*iy, iy]  (cols 3-8)
        let a03 = -wx;
        let a04 = -wy;
        let a05 = -1.0;
        let a06 = wx * iy;
        let a07 = wy * iy;
        let a08 = iy;
        self.fa[3][3] += a03 * a03;
        self.fa[3][4] += a03 * a04;
        self.fa[3][5] += a03 * a05;
        self.fa[3][6] += a03 * a06;
        self.fa[3][7] += a03 * a07;
        self.fa[3][8] += a03 * a08;
        self.fa[4][4] += a04 * a04;
        self.fa[4][5] += a04 * a05;
        self.fa[4][6] += a04 * a06;
        self.fa[4][7] += a04 * a07;
        self.fa[4][8] += a04 * a08;
        self.fa[5][5] += a05 * a05;
        self.fa[5][6] += a05 * a06;
        self.fa[5][7] += a05 * a07;
        self.fa[5][8] += a05 * a08;
        self.fa[6][6] += a06 * a06;
        self.fa[6][7] += a06 * a07;
        self.fa[6][8] += a06 * a08;
        self.fa[7][7] += a07 * a07;
        self.fa[7][8] += a07 * a08;
        self.fa[8][8] += a08 * a08;

        // Row type 1: [wx, wy, 1, 0, 0, 0, -wx*ix, -wy*ix, -ix]  (cols 0-2, 6-8)
        let a10 = wx;
        let a11 = wy;
        let a12 = 1.0;
        let a16 = -wx * ix;
        let a17 = -wy * ix;
        let a18 = -ix;
        self.fa[0][0] += a10 * a10;
        self.fa[0][1] += a10 * a11;
        self.fa[0][2] += a10 * a12;
        self.fa[0][6] += a10 * a16;
        self.fa[0][7] += a10 * a17;
        self.fa[0][8] += a10 * a18;
        self.fa[1][1] += a11 * a11;
        self.fa[1][2] += a11 * a12;
        self.fa[1][6] += a11 * a16;
        self.fa[1][7] += a11 * a17;
        self.fa[1][8] += a11 * a18;
        self.fa[2][2] += a12 * a12;
        self.fa[2][6] += a12 * a16;
        self.fa[2][7] += a12 * a17;
        self.fa[2][8] += a12 * a18;
        self.fa[6][6] += a16 * a16;
        self.fa[6][7] += a16 * a17;
        self.fa[6][8] += a16 * a18;
        self.fa[7][7] += a17 * a17;
        self.fa[7][8] += a17 * a18;
        self.fa[8][8] += a18 * a18;

        // Row type 2: [-wx*iy, -wy*iy, -iy, wx*ix, wy*ix, ix, 0, 0, 0]  (cols 0-5)
        let a20 = -wx * iy;
        let a21 = -wy * iy;
        let a22 = -iy;
        let a23 = wx * ix;
        let a24 = wy * ix;
        let a25 = ix;
        self.fa[0][0] += a20 * a20;
        self.fa[0][1] += a20 * a21;
        self.fa[0][2] += a20 * a22;
        self.fa[0][3] += a20 * a23;
        self.fa[0][4] += a20 * a24;
        self.fa[0][5] += a20 * a25;
        self.fa[1][1] += a21 * a21;
        self.fa[1][2] += a21 * a22;
        self.fa[1][3] += a21 * a23;
        self.fa[1][4] += a21 * a24;
        self.fa[1][5] += a21 * a25;
        self.fa[2][2] += a22 * a22;
        self.fa[2][3] += a22 * a23;
        self.fa[2][4] += a22 * a24;
        self.fa[2][5] += a22 * a25;
        self.fa[3][3] += a23 * a23;
        self.fa[3][4] += a23 * a24;
        self.fa[3][5] += a23 * a25;
        self.fa[4][4] += a24 * a24;
        self.fa[4][5] += a24 * a25;
        self.fa[5][5] += a25 * a25;
    }

    #[allow(clippy::needless_range_loop)]
    fn compute(&mut self) {
        if self.valid {
            return;
        }
        // Make symmetric (copy upper triangle to lower)
        let mut a = self.fa;
        for i in 0..9 {
            for j in i + 1..9 {
                a[j][i] = a[i][j];
            }
        }
        // Jacobi eigendecomposition: first column of result = eigenvector of smallest eigenvalue
        let eigvecs = jacobi_eigen_9x9(&a);
        for (eigvec_row, h_i) in eigvecs.iter().zip(self.h.iter_mut()) {
            *h_i = eigvec_row[0];
        }
        self.valid = true;
    }

    /// 单应性矩阵投影（带计算）
    #[allow(dead_code)]
    fn project(&mut self, x: f32, y: f32) -> (f32, f32) {
        self.compute();
        self.project_computed(x, y)
    }

    /// Project without recomputing — assumes compute() was already called.
    #[allow(dead_code)]
    fn project_computed(&self, x: f32, y: f32) -> (f32, f32) {
        let ix = self.h[0] * x as f64 + self.h[1] * y as f64 + self.h[2];
        let iy = self.h[3] * x as f64 + self.h[4] * y as f64 + self.h[5];
        let z = self.h[6] * x as f64 + self.h[7] * y as f64 + self.h[8];
        if z.abs() < 1e-10 {
            return (0.0, 0.0);
        }
        ((ix / z) as f32 + self.cxy.0, (iy / z) as f32 + self.cxy.1)
    }

    fn get_h(&self) -> [f64; 9] {
        self.h
    }
    fn get_cxy(&self) -> (f32, f32) {
        self.cxy
    }
}

/// 自适应双线性灰度模型
///
/// 通过二元多项式曲面拟合（基函数 [x, y, xy, 1]），为 bit 采样提供自适应阈值。
/// 匹配 C++ `GrayModel` 实现。
struct GrayModel {
    // Accumulate A'A (4x4 upper triangle) and A'b (4x1)
    // basis: [x, y, x*y, 1]
    aa: [[f64; 4]; 4],
    b: [f64; 4],
    v: [f64; 4],
    nobs: usize,
    dirty: bool,
}

impl GrayModel {
    fn new() -> Self {
        Self {
            aa: [[0.0; 4]; 4],
            b: [0.0; 4],
            v: [0.0; 4],
            nobs: 0,
            dirty: false,
        }
    }

    fn add_observation(&mut self, x: f32, y: f32, gray: f32) {
        // Match C++ GrayModel::addObservation: products computed as float, then stored in double.
        let xy = x * y; // f32 * f32 = f32
        // basis [x, y, x*y, 1] — accumulate upper triangle of A'A
        self.aa[0][0] += (x * x) as f64;
        self.aa[0][1] += xy as f64;
        self.aa[0][2] += (x * xy) as f64;
        self.aa[0][3] += x as f64;
        self.aa[1][1] += (y * y) as f64;
        self.aa[1][2] += (y * xy) as f64;
        self.aa[1][3] += y as f64;
        self.aa[2][2] += (xy * xy) as f64;
        self.aa[2][3] += xy as f64;
        self.aa[3][3] += 1.0;
        self.b[0] += (x * gray) as f64;
        self.b[1] += (y * gray) as f64;
        self.b[2] += (xy * gray) as f64;
        self.b[3] += gray as f64;
        self.nobs += 1;
        self.dirty = true;
    }

    fn interpolate(&mut self, x: f32, y: f32) -> f32 {
        if self.dirty {
            self.compute();
        }
        // Match C++: v[0]*x + v[1]*y + v[2]*x*y + v[3], where v is double and
        // x,y promote to double before the x*y product.
        (self.v[0] * x as f64 + self.v[1] * y as f64 + self.v[2] * x as f64 * y as f64 + self.v[3])
            as f32
    }

    #[allow(clippy::needless_range_loop)]
    fn compute(&mut self) {
        self.dirty = false;
        if self.nobs >= 6 {
            // Fill symmetric lower triangle
            let mut a = self.aa;
            for i in 0..4 {
                for j in i + 1..4 {
                    a[j][i] = a[i][j];
                }
            }
            // Solve 4x4 system via Cramer or Gaussian elimination
            if let Some(sol) = solve4x4(&a, &self.b) {
                self.v = sol;
                return;
            }
        }
        // Fallback: constant model
        self.v = [0.0; 4];
        self.v[3] = if self.nobs > 0 {
            self.b[3] / self.nobs as f64
        } else {
            0.0
        };
    }
}

/// Solve 4x4 linear system A*x = b using Gaussian elimination with partial pivoting.
#[allow(clippy::needless_range_loop)]
fn solve4x4(a: &[[f64; 4]; 4], b: &[f64; 4]) -> Option<[f64; 4]> {
    let mut m = [[0.0f64; 5]; 4];
    for i in 0..4 {
        for j in 0..4 {
            m[i][j] = a[i][j];
        }
        m[i][4] = b[i];
    }
    for col in 0..4 {
        // partial pivot
        let mut max_row = col;
        for row in col + 1..4 {
            if m[row][col].abs() > m[max_row][col].abs() {
                max_row = row;
            }
        }
        m.swap(col, max_row);
        if m[col][col].abs() < 1e-12 {
            return None;
        }
        let pivot = m[col][col];
        for m_col in m[col].iter_mut().skip(col) {
            *m_col /= pivot;
        }
        for row in 0..4 {
            if row == col {
                continue;
            }
            let factor = m[row][col];
            for j in col..5 {
                m[row][j] -= factor * m[col][j];
            }
        }
    }
    Some([m[0][4], m[1][4], m[2][4], m[3][4]])
}

/// 四边形（Quad）
///
/// 由 4 条线段首尾相连构成的候选 Tag 边界框。包含角点、周长和单应性矩阵。
struct Quad {
    quad_points: [(f32, f32); 4],
    observed_perimeter: f32,
    homography: Homography33,
}

/// Quad 搜索过程中的统计计数器
struct QuadSearchStats {
    quad_reject_parallel: usize,
    quad_reject_winding: usize,
    quad_reject_edge: usize,
    quad_reject_aspect: usize,
    quad_accept: usize,
}

impl Quad {
    const MAX_ASPECT_RATIO: f32 = 32.0;
    const MIN_EDGE_LENGTH: f32 = 6.0; // matches C++ Quad::minimumEdgeLength = 6

    fn new(quad_points: [(f32, f32); 4], optical_center: (f32, f32)) -> Self {
        let mut homography = Homography33::new(optical_center);
        // Map from tag coords (-1,-1)..(1,1) to pixel coords
        homography.add_correspondence(-1.0, -1.0, quad_points[0].0, quad_points[0].1);
        homography.add_correspondence(1.0, -1.0, quad_points[1].0, quad_points[1].1);
        homography.add_correspondence(1.0, 1.0, quad_points[2].0, quad_points[2].1);
        homography.add_correspondence(-1.0, 1.0, quad_points[3].0, quad_points[3].1);
        Self {
            quad_points,
            observed_perimeter: 0.0,
            homography,
        }
    }

    /// Matches C++ Quad::interpolate() with INTERPOLATE define — bilinear interpolation of corners.
    fn interpolate(&self, x: f32, y: f32) -> (f32, f32) {
        let p0 = self.quad_points[0];
        let p3 = self.quad_points[3];
        let p01 = (self.quad_points[1].0 - p0.0, self.quad_points[1].1 - p0.1);
        let p32 = (self.quad_points[2].0 - p3.0, self.quad_points[2].1 - p3.1);
        let t = (x + 1.0) / 2.0;
        let s = (y + 1.0) / 2.0;
        let r1 = (p0.0 + p01.0 * t, p0.1 + p01.1 * t);
        let r2 = (p3.0 + p32.0 * t, p3.1 + p32.1 * t);
        (r1.0 + (r2.0 - r1.0) * s, r1.1 + (r2.1 - r1.1) * s)
    }

    fn interpolate01(&self, x: f32, y: f32) -> (f32, f32) {
        self.interpolate(2.0 * x - 1.0, 2.0 * y - 1.0)
    }

    /// Recursive search for 4-segment loops forming a quad.
    fn search(
        path: &mut [usize; 5],
        parent_idx: usize,
        depth: usize,
        quads: &mut Vec<Self>,
        segments: &[Segment],
        optical_center: (f32, f32),
        stats: &mut QuadSearchStats,
    ) {
        if depth == 4 {
            if path[4] == path[0] {
                let mut p: [(f32, f32); 4] = [(0.0, 0.0); 4];
                let mut calc_perimeter = 0.0;
                let mut bad = false;

                for i in 0..4 {
                    let sa = &segments[path[i]];
                    let sb = &segments[path[i + 1]];
                    if let Some(inter) = line_intersection(
                        (sa.x0, sa.y0),
                        (sa.x1, sa.y1),
                        (sb.x0, sb.y0),
                        (sb.x1, sb.y1),
                    ) {
                        p[i] = inter;
                        calc_perimeter += sa.length;
                    } else {
                        stats.quad_reject_parallel += 1;
                        bad = true;
                    }
                }

                if !bad {
                    // Check winding order
                    let t0 = (p[1].1 - p[0].1).atan2(p[1].0 - p[0].0);
                    let t1 = (p[2].1 - p[1].1).atan2(p[2].0 - p[1].0);
                    let t2 = (p[3].1 - p[2].1).atan2(p[3].0 - p[2].0);
                    let t3 = (p[0].1 - p[3].1).atan2(p[0].0 - p[3].0);
                    let ttheta =
                        mod2pi(t1 - t0) + mod2pi(t2 - t1) + mod2pi(t3 - t2) + mod2pi(t0 - t3);
                    if !(-7.0..=-5.0).contains(&ttheta) {
                        stats.quad_reject_winding += 1;
                        bad = true;
                    }
                }

                if !bad {
                    let d0 = dist2(p[0], p[1]).sqrt();
                    let d1 = dist2(p[1], p[2]).sqrt();
                    let d2 = dist2(p[2], p[3]).sqrt();
                    let d3 = dist2(p[3], p[0]).sqrt();
                    let d4 = dist2(p[0], p[2]).sqrt();
                    let d5 = dist2(p[1], p[3]).sqrt();
                    if d0 < Self::MIN_EDGE_LENGTH
                        || d1 < Self::MIN_EDGE_LENGTH
                        || d2 < Self::MIN_EDGE_LENGTH
                        || d3 < Self::MIN_EDGE_LENGTH
                        || d4 < Self::MIN_EDGE_LENGTH
                        || d5 < Self::MIN_EDGE_LENGTH
                    {
                        stats.quad_reject_edge += 1;
                        bad = true;
                    }

                    let dmax = d0.max(d1).max(d2).max(d3);
                    let dmin = d0.min(d1).min(d2).min(d3);
                    if dmax > dmin * Self::MAX_ASPECT_RATIO {
                        stats.quad_reject_aspect += 1;
                        bad = true;
                    }
                }

                if !bad {
                    let mut q = Self::new(p, optical_center);
                    q.observed_perimeter = calc_perimeter;
                    quads.push(q);
                    stats.quad_accept += 1;
                }
            }
            return;
        }

        let parent = &segments[parent_idx];
        for &child_idx in &parent.children {
            let child = &segments[child_idx];
            // Pruning: require child theta <= first segment theta
            if child.theta > segments[path[0]].theta {
                continue;
            }
            path[depth + 1] = child_idx;
            Self::search(
                path,
                child_idx,
                depth + 1,
                quads,
                segments,
                optical_center,
                stats,
            );
        }
    }
}

/// Tag 家族定义
///
/// 当前使用 Tag36h11：36 位编码，最小汉明距离 11，可纠正 1 位错误。
struct TagFamily {
    #[allow(dead_code)]
    bits: usize,
    dimension: usize,
    min_hamming_distance: usize,
    error_recovery_bits: usize,
    codes: &'static [u64],
    black_border: usize,
    lookup12: Option<&'static TagLookup12>,
}

#[cfg(any(test, not(all(target_arch = "aarch64", target_feature = "neon"))))]
fn decode_codes_scalar(
    codes: &[u64],
    rotations: [u64; 4],
    error_recovery_bits: usize,
    min_hamming_distance: usize,
) -> Option<(usize, usize, usize)> {
    let mut best_id = 0;
    let mut best_ham = usize::MAX;
    let mut best_rot = 0;
    let unique_early_exit = min_hamming_distance > 2 * error_recovery_bits;

    for (id, &code) in codes.iter().enumerate() {
        for (rot, &rotated) in rotations.iter().enumerate() {
            let ham = (rotated ^ code).count_ones() as usize;
            if ham < best_ham {
                best_ham = ham;
                best_id = id;
                best_rot = rot;
            }
        }
        if unique_early_exit && best_ham <= error_recovery_bits {
            return Some((best_id, best_ham, best_rot));
        }
    }

    if best_ham <= error_recovery_bits {
        Some((best_id, best_ham, best_rot))
    } else {
        None
    }
}

#[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
#[inline]
#[target_feature(enable = "neon")]
fn decode_codes_neon(
    codes: &[u64],
    rotations: [u64; 4],
    error_recovery_bits: usize,
    min_hamming_distance: usize,
) -> Option<(usize, usize, usize)> {
    use core::arch::aarch64::*;
    let rot01 = vsetq_lane_u64::<1>(rotations[1], vdupq_n_u64(rotations[0]));
    let rot23 = vsetq_lane_u64::<1>(rotations[3], vdupq_n_u64(rotations[2]));
    let unique_early_exit = min_hamming_distance > 2 * error_recovery_bits;

    let mut best_id = 0usize;
    let mut best_ham = usize::MAX;
    let mut best_rot = 0usize;

    for (id, &code) in codes.iter().enumerate() {
        let vc = vdupq_n_u64(code);
        let h01 = vpaddlq_u32(vpaddlq_u16(vpaddlq_u8(vcntq_u8(vreinterpretq_u8_u64(
            veorq_u64(rot01, vc),
        )))));
        let h23 = vpaddlq_u32(vpaddlq_u16(vpaddlq_u8(vcntq_u8(vreinterpretq_u8_u64(
            veorq_u64(rot23, vc),
        )))));

        #[cfg(target_endian = "little")]
        {
            let h0123 = vuzp1q_u32(vreinterpretq_u32_u64(h01), vreinterpretq_u32_u64(h23));
            if (vminvq_u32(h0123) as usize) < best_ham {
                let hams = [
                    vgetq_lane_u32::<0>(h0123) as usize,
                    vgetq_lane_u32::<1>(h0123) as usize,
                    vgetq_lane_u32::<2>(h0123) as usize,
                    vgetq_lane_u32::<3>(h0123) as usize,
                ];
                for (rot, ham) in hams.into_iter().enumerate() {
                    if ham < best_ham {
                        best_ham = ham;
                        best_id = id;
                        best_rot = rot;
                    }
                }
                if unique_early_exit && best_ham <= error_recovery_bits {
                    return Some((best_id, best_ham, best_rot));
                }
            }
        }
        #[cfg(not(target_endian = "little"))]
        {
            let hams = [
                vgetq_lane_u64::<0>(h01) as usize,
                vgetq_lane_u64::<1>(h01) as usize,
                vgetq_lane_u64::<0>(h23) as usize,
                vgetq_lane_u64::<1>(h23) as usize,
            ];
            for (rot, ham) in hams.into_iter().enumerate() {
                if ham < best_ham {
                    best_ham = ham;
                    best_id = id;
                    best_rot = rot;
                }
            }
            if unique_early_exit && best_ham <= error_recovery_bits {
                return Some((best_id, best_ham, best_rot));
            }
        }
    }

    if best_ham <= error_recovery_bits {
        Some((best_id, best_ham, best_rot))
    } else {
        None
    }
}

#[cfg(any(test, not(all(target_arch = "aarch64", target_feature = "neon"))))]
fn decode_with_nearest_scalar(
    codes: &[u64],
    rotations: [u64; 4],
    error_recovery_bits: usize,
    min_hamming_distance: usize,
) -> (Option<(usize, usize, usize)>, usize) {
    let mut best_id = 0usize;
    let mut best_ham = usize::MAX;
    let mut best_rot = 0usize;
    let unique_early_exit = min_hamming_distance > 2 * error_recovery_bits;
    for (id, &code) in codes.iter().enumerate() {
        for (rot, &rotated) in rotations.iter().enumerate() {
            let ham = (rotated ^ code).count_ones() as usize;
            if ham < best_ham {
                best_ham = ham;
                best_id = id;
                best_rot = rot;
            }
        }
        if unique_early_exit && best_ham <= error_recovery_bits {
            return (Some((best_id, best_ham, best_rot)), best_ham);
        }
    }
    let accepted = if best_ham <= error_recovery_bits {
        Some((best_id, best_ham, best_rot))
    } else {
        None
    };
    (accepted, best_ham)
}

#[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
#[inline]
#[target_feature(enable = "neon")]
fn decode_with_nearest_neon(
    codes: &[u64],
    rotations: [u64; 4],
    error_recovery_bits: usize,
    min_hamming_distance: usize,
) -> (Option<(usize, usize, usize)>, usize) {
    use core::arch::aarch64::*;
    let rot01 = vsetq_lane_u64::<1>(rotations[1], vdupq_n_u64(rotations[0]));
    let rot23 = vsetq_lane_u64::<1>(rotations[3], vdupq_n_u64(rotations[2]));
    let unique_early_exit = min_hamming_distance > 2 * error_recovery_bits;
    let mut best_id = 0usize;
    let mut best_ham = usize::MAX;
    let mut best_rot = 0usize;
    for (id, &code) in codes.iter().enumerate() {
        let vc = vdupq_n_u64(code);
        let h01 = vpaddlq_u32(vpaddlq_u16(vpaddlq_u8(vcntq_u8(vreinterpretq_u8_u64(
            veorq_u64(rot01, vc),
        )))));
        let h23 = vpaddlq_u32(vpaddlq_u16(vpaddlq_u8(vcntq_u8(vreinterpretq_u8_u64(
            veorq_u64(rot23, vc),
        )))));
        #[cfg(target_endian = "little")]
        {
            let h0123 = vuzp1q_u32(vreinterpretq_u32_u64(h01), vreinterpretq_u32_u64(h23));
            if (vminvq_u32(h0123) as usize) < best_ham {
                let hams = [
                    vgetq_lane_u32::<0>(h0123) as usize,
                    vgetq_lane_u32::<1>(h0123) as usize,
                    vgetq_lane_u32::<2>(h0123) as usize,
                    vgetq_lane_u32::<3>(h0123) as usize,
                ];
                for (rot, ham) in hams.into_iter().enumerate() {
                    if ham < best_ham {
                        best_ham = ham;
                        best_id = id;
                        best_rot = rot;
                    }
                }
                if unique_early_exit && best_ham <= error_recovery_bits {
                    return (Some((best_id, best_ham, best_rot)), best_ham);
                }
            }
        }
        #[cfg(not(target_endian = "little"))]
        {
            let hams = [
                vgetq_lane_u64::<0>(h01) as usize,
                vgetq_lane_u64::<1>(h01) as usize,
                vgetq_lane_u64::<0>(h23) as usize,
                vgetq_lane_u64::<1>(h23) as usize,
            ];
            for (rot, ham) in hams.into_iter().enumerate() {
                if ham < best_ham {
                    best_ham = ham;
                    best_id = id;
                    best_rot = rot;
                }
            }
            if unique_early_exit && best_ham <= error_recovery_bits {
                return (Some((best_id, best_ham, best_rot)), best_ham);
            }
        }
    }
    let accepted = if best_ham <= error_recovery_bits {
        Some((best_id, best_ham, best_rot))
    } else {
        None
    };
    (accepted, best_ham)
}

/// 12-bit bucket CSR index over 36-bit tag codes.
struct LookupTable12 {
    offsets: Box<[u16]>,
    ids: Vec<u16>,
}

impl LookupTable12 {
    fn build(codes: &[u64], shift: u32) -> Self {
        debug_assert!(codes.len() <= u16::MAX as usize);
        let mut counts = [0u16; 4096];
        for &code in codes {
            let key = ((code >> shift) & 0xFFF) as usize;
            counts[key] += 1;
        }
        let mut offsets = vec![0u16; 4097].into_boxed_slice();
        let mut sum = 0u16;
        for (bucket, slot) in counts.iter_mut().enumerate() {
            let count = *slot;
            offsets[bucket] = sum;
            // Reuse `counts` as the insertion cursor to avoid a second 8 KiB stack array.
            *slot = sum;
            sum += count;
        }
        offsets[4096] = sum;

        let mut ids = vec![0u16; codes.len()];
        for (id, &code) in codes.iter().enumerate() {
            let key = ((code >> shift) & 0xFFF) as usize;
            let pos = counts[key] as usize;
            ids[pos] = id as u16;
            counts[key] += 1;
        }
        Self { offsets, ids }
    }

    #[inline]
    fn bucket(&self, key: usize) -> &[u16] {
        let start = self.offsets[key] as usize;
        let end = self.offsets[key + 1] as usize;
        &self.ids[start..end]
    }
}

/// Pigeonhole-decoded 12-bit lookup index for Tag36h11 codes.
///
/// With `error_recovery_bits <= 1`, any matching code differs from the rotated
/// observation in at most one bit, so either the low 12 bits or the middle 12
/// bits must be identical. Querying both buckets yields all candidates and the
/// exact popcount check preserves the original minimum-Hamming/id/rot order.
struct TagLookup12 {
    t0: LookupTable12,
    t1: LookupTable12,
    min_same_code_rotation_distance: usize,
}

/// Shared read-only CSR tables for the fixed Tag36h11 code set.
static TAG36H11_LOOKUP12: LazyLock<TagLookup12> =
    LazyLock::new(|| TagLookup12::build(TAG36H11_CODES));

impl TagLookup12 {
    fn build(codes: &[u64]) -> Self {
        let mut min_same_code_rotation_distance = usize::MAX;
        for &code in codes {
            let r90 = TagFamily::rotate90(code, 6);
            let r180 = TagFamily::rotate90(r90, 6);
            let r270 = TagFamily::rotate90(r180, 6);
            for rotated in [r90, r180, r270] {
                min_same_code_rotation_distance =
                    min_same_code_rotation_distance.min((code ^ rotated).count_ones() as usize);
            }
        }
        Self {
            t0: LookupTable12::build(codes, 0),
            t1: LookupTable12::build(codes, 12),
            min_same_code_rotation_distance,
        }
    }

    #[inline]
    fn decode(
        &self,
        codes: &[u64],
        rotations: [u64; 4],
        error_recovery_bits: usize,
        min_hamming_distance: usize,
    ) -> Option<(usize, usize, usize)> {
        debug_assert!(error_recovery_bits <= 1);
        // When error-correction balls around every code and rotation are disjoint,
        // the first hit within `error_recovery_bits` is the unique optimum.
        let unique_early_exit = min_hamming_distance > 2 * error_recovery_bits
            && self.min_same_code_rotation_distance >= 12
            && self.min_same_code_rotation_distance > 2 * error_recovery_bits;
        let mut best_id = 0usize;
        let mut best_ham = usize::MAX;
        let mut best_rot = 0usize;
        for (rot, &rotated) in rotations.iter().enumerate() {
            let queries = [
                (&self.t0, (rotated & 0xFFF) as usize),
                (&self.t1, ((rotated >> 12) & 0xFFF) as usize),
            ];
            for (table, key) in queries {
                for &id_u16 in table.bucket(key) {
                    let id = id_u16 as usize;
                    let ham = (rotated ^ codes[id]).count_ones() as usize;
                    if ham <= error_recovery_bits {
                        if unique_early_exit {
                            return Some((id, ham, rot));
                        }
                        if ham < best_ham
                            || (ham == best_ham
                                && (id < best_id || (id == best_id && rot < best_rot)))
                        {
                            best_ham = ham;
                            best_id = id;
                            best_rot = rot;
                        }
                    }
                }
            }
        }
        if best_ham <= error_recovery_bits {
            Some((best_id, best_ham, best_rot))
        } else {
            None
        }
    }
}

impl TagFamily {
    fn new(black_border: usize) -> Self {
        let bits = 36usize;
        let min_hamming_distance = 11usize;
        let error_recovery_bits = 1usize;
        let codes = TAG36H11_CODES;
        let lookup12 = if bits == 36
            && error_recovery_bits <= 1
            && min_hamming_distance > 2 * error_recovery_bits
            && codes.len() <= u16::MAX as usize
        {
            Some(&*TAG36H11_LOOKUP12)
        } else {
            None
        };
        Self {
            bits,
            dimension: 6,
            min_hamming_distance,
            error_recovery_bits,
            codes,
            black_border,
            lookup12,
        }
    }

    fn rotate90(w: u64, d: usize) -> u64 {
        let mut wr: u64 = 0;
        // C++ AprilTag2 uses column-major: bit position b = row + d*col
        // rotate90: for r from d-1 to 0, for c from 0 to d-1, read bit (r + d*c) from original
        for r in (0..d).rev() {
            for c in 0..d {
                let b = r + d * c;
                wr <<= 1;
                if (w & (1u64 << b)) != 0 {
                    wr |= 1;
                }
            }
        }
        wr
    }

    fn decode(&self, r_code: u64) -> Option<(usize, usize, usize)> {
        let r90 = Self::rotate90(r_code, self.dimension);
        let r180 = Self::rotate90(r90, self.dimension);
        let rotations = [r_code, r90, r180, Self::rotate90(r180, self.dimension)];

        if let Some(lookup) = self.lookup12 {
            return lookup.decode(
                self.codes,
                rotations,
                self.error_recovery_bits,
                self.min_hamming_distance,
            );
        }

        #[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
        {
            // SAFETY: `cfg(all(target_arch = "aarch64", target_feature = "neon"))` statically
            // guarantees NEON is enabled for this compilation target.
            unsafe {
                decode_codes_neon(
                    self.codes,
                    rotations,
                    self.error_recovery_bits,
                    self.min_hamming_distance,
                )
            }
        }
        #[cfg(not(all(target_arch = "aarch64", target_feature = "neon")))]
        {
            decode_codes_scalar(
                self.codes,
                rotations,
                self.error_recovery_bits,
                self.min_hamming_distance,
            )
        }
    }

    /// 主检优先走 12-bit O(1) 查表；仅主检未命中时线性扫描统计学典最小汉明距离。
    ///
    /// 返回 `(accepted, best_ham)`：`accepted` 与 `decode` 一致；主检未命中时
    /// `best_ham` 为候选码字到字典的最小汉明距离，供候选级双线性重读判断是否
    /// 落在 `2..=4`。主检命中时不触发线性扫描。
    fn decode_with_nearest(&self, r_code: u64) -> (Option<(usize, usize, usize)>, usize) {
        if let Some(decoded) = self.decode(r_code) {
            return (Some(decoded), decoded.1);
        }

        let r90 = Self::rotate90(r_code, self.dimension);
        let r180 = Self::rotate90(r90, self.dimension);
        let rotations = [r_code, r90, r180, Self::rotate90(r180, self.dimension)];

        #[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
        {
            // SAFETY: `cfg(all(target_arch = "aarch64", target_feature = "neon"))` statically
            // guarantees NEON is enabled for this compilation target.
            unsafe {
                decode_with_nearest_neon(
                    self.codes,
                    rotations,
                    self.error_recovery_bits,
                    self.min_hamming_distance,
                )
            }
        }
        #[cfg(not(all(target_arch = "aarch64", target_feature = "neon")))]
        {
            decode_with_nearest_scalar(
                self.codes,
                rotations,
                self.error_recovery_bits,
                self.min_hamming_distance,
            )
        }
    }
}

/// 点按像素扫描顺序写入；拟合前只对簇的根编号排序。
#[derive(Default)]
struct Clusters {
    slots: Vec<u32>,
    slot_aids: Vec<u32>,
    ranges: Vec<(u32, std::ops::Range<usize>)>,
    points: Vec<XYWeight>,
}

impl Clusters {
    fn reset(&mut self) {
        for aid in self.slot_aids.drain(..) {
            self.slots[aid as usize] = u32::MAX;
        }
        self.ranges.clear();
        self.points.clear();
    }

    fn ensure_slots(&mut self, n_active: usize) {
        if self.slots.len() < n_active {
            self.slots.resize(n_active, u32::MAX);
        }
    }

    // 并查集给出该簇的成员数，每个扫描到的像素只写一次。
    #[inline(always)]
    fn push(&mut self, rep_aid: u32, root_px: u32, capacity: usize, point: XYWeight) {
        let slot = &mut self.slots[rep_aid as usize];
        if *slot == u32::MAX {
            *slot = self.ranges.len() as u32;
            self.slot_aids.push(rep_aid);
            let start = self.points.len();
            self.ranges.push((root_px, start..start));
            self.points.resize(start + capacity, XYWeight::default());
        }
        let range = &mut self.ranges[*slot as usize].1;
        self.points[range.end] = point;
        range.end += 1;
    }
}

struct DetectorScratch {
    fim_orig: FloatImage,
    fim_seg: FloatImage,
    fim_theta: FloatImage,
    fim_mag: FloatImage,
    gauss_rows: Vec<f32>,
    uf: UnionFindSimple,
    active_pixels: Vec<u32>,
    stats: Vec<RangeStats>,
    row_aid_curr: Vec<u32>,
    row_aid_next: Vec<u32>,
    row_theta_curr: Vec<f32>,
    row_theta_next: Vec<f32>,
    row_xs_curr: Vec<u32>,
    row_xs_next: Vec<u32>,
    edge_buckets: [Vec<CompactEdge>; Edge::WEIGHT_SCALE + 1],
    wide_edge_buckets: [Vec<Edge>; Edge::WEIGHT_SCALE + 1],
    clusters: Clusters,
    segments: Vec<Segment>,
    gridder: Gridder,
    child_additions: Vec<(usize, usize)>,
    quads: Vec<Quad>,
    detections: Vec<TagDetection>,
    final_detections: Vec<TagDetection>,
}

impl DetectorScratch {
    fn new() -> Self {
        Self {
            fim_orig: FloatImage::empty(),
            fim_seg: FloatImage::empty(),
            fim_theta: FloatImage::empty(),
            fim_mag: FloatImage::empty(),
            gauss_rows: Vec::new(),
            uf: UnionFindSimple::new(0),
            active_pixels: Vec::new(),
            stats: Vec::new(),
            row_aid_curr: Vec::new(),
            row_aid_next: Vec::new(),
            row_theta_curr: Vec::new(),
            row_theta_next: Vec::new(),
            row_xs_curr: Vec::new(),
            row_xs_next: Vec::new(),
            edge_buckets: std::array::from_fn(|_| Vec::new()),
            wide_edge_buckets: std::array::from_fn(|_| Vec::new()),
            clusters: Clusters::default(),
            segments: Vec::new(),
            gridder: Gridder::new(),
            child_additions: Vec::new(),
            quads: Vec::new(),
            detections: Vec::new(),
            final_detections: Vec::new(),
        }
    }

    fn prepare(&mut self, width: usize, height: usize) {
        // `fim_theta` is written by `compute_gradient` for every pixel with `mag >= MIN_MAG`
        // and only read after checking `mag >= MIN_MAG`, so full-frame zeroing is unnecessary.
        self.fim_theta.resize(width, height);
        // `compute_gradient` overwrites every interior pixel (`1..w-1, 1..h-1`) of `fim_mag`,
        // so only the 1px outer border (or full image when w < 3 || h < 3) needs zeroing.
        self.fim_mag.resize_zero_border(width, height);
        // Compact active-ID arrays are populated sequentially in Step 4a, avoiding
        // full-frame allocation and per-pixel sparse reset across frames.
        self.uf.clear();
        self.active_pixels.clear();
        self.stats.clear();
        if self.row_aid_curr.len() < width {
            self.row_aid_curr.resize(width, u32::MAX);
            self.row_aid_next.resize(width, u32::MAX);
            self.row_theta_curr.resize(width, 0.0);
            self.row_theta_next.resize(width, 0.0);
        }

        for bucket in &mut self.edge_buckets {
            bucket.clear();
        }
        for bucket in &mut self.wide_edge_buckets {
            bucket.clear();
        }

        self.clusters.reset();
        self.segments.clear();
        self.child_additions.clear();
        self.quads.clear();
        self.detections.clear();
        self.final_detections.clear();
    }
}

/// 在同一 Quad 网格点上用双线性插值重读黑白边灰度模型与 36-bit 数据位。
///
/// 返回 `Some(tag_code)` 表示所有数据位均位于图像内；边界观测越界时按主检
/// 语义跳过。调用方再以 `family.decode` 做严格 `hamming <= 1` 验收。
fn bilinear_quad_code(img: &FloatImage, quad: &Quad, family: &TagFamily) -> Option<u64> {
    let dd = 2 * family.black_border + family.dimension;
    let mut black_model = GrayModel::new();
    let mut white_model = GrayModel::new();
    let dd_i32 = dd as i32;
    for iy in -1..=dd_i32 {
        let y = (iy as f32 + 0.5) / dd as f32;
        let y_white = iy == -1 || iy == dd_i32;
        let y_black = iy == 0 || iy == dd_i32 - 1;
        for ix in -1..=dd_i32 {
            let is_white = y_white || ix == -1 || ix == dd_i32;
            let is_black = !is_white && (y_black || ix == 0 || ix == dd_i32 - 1);
            if !is_white && !is_black {
                continue;
            }
            let x = (ix as f32 + 0.5) / dd as f32;
            let (px, py) = quad.interpolate01(x, y);
            let Some(v) = img.bilinear_get(px, py) else {
                continue;
            };
            if is_white {
                white_model.add_observation(x, y, v);
            } else {
                black_model.add_observation(x, y, v);
            }
        }
    }

    let mut tag_code: u64 = 0;
    for iy in (0..family.dimension).rev() {
        let y = (family.black_border as f32 + iy as f32 + 0.5) / dd as f32;
        for ix in 0..family.dimension {
            let x = (family.black_border as f32 + ix as f32 + 0.5) / dd as f32;
            let (px, py) = quad.interpolate01(x, y);
            let v = img.bilinear_get(px, py)?;
            let threshold = (black_model.interpolate(x, y) + white_model.interpolate(x, y)) * 0.5;
            tag_code <<= 1;
            if v > threshold {
                tag_code |= 1;
            }
        }
    }
    Some(tag_code)
}

/// 将已解码 Quad 按与主检一致的角点排序写入检测列表。
fn push_decoded_detection(
    quad: &mut Quad,
    tag_id: usize,
    ham_dist: usize,
    rotation: usize,
    detections: &mut Vec<TagDetection>,
) {
    // C++: rotate homography by `rotation * 90°` CCW, then project (-1,-1)
    // to find the bottom-left corner of the tag in image space.
    // R = [[c,-s,0],[s,c,0],[0,0,1]], R*[-1,-1,1]^T = [-c+s, -s-c, 1]^T
    let angle = rotation as f64 * std::f64::consts::PI / 2.0;
    let (c, s) = (angle.cos(), angle.sin());
    let rx = -c + s;
    let ry = -s - c;
    quad.homography.compute();
    let h = quad.homography.get_h();
    let cxy = quad.homography.get_cxy();
    let ix = h[0] * rx + h[1] * ry + h[2];
    let iy = h[3] * rx + h[4] * ry + h[5];
    let z = h[6] * rx + h[7] * ry + h[8];
    let bottom_left: (f32, f32) = if z.abs() < 1e-10 {
        (0.0, 0.0)
    } else {
        ((ix / z) as f32 + cxy.0, (iy / z) as f32 + cxy.1)
    };

    // Find quad corner closest to bottom_left, reorder from there
    let mut best_rot = 0;
    let mut best_dist = f32::MAX;
    for (i, &qp) in quad.quad_points.iter().enumerate() {
        let d = dist2(bottom_left, qp).sqrt();
        if d < best_dist {
            best_dist = d;
            best_rot = i;
        }
    }
    let mut ordered_corners = [(0.0f32, 0.0f32); 4];
    for (i, dest) in ordered_corners.iter_mut().enumerate() {
        *dest = quad.quad_points[(i + best_rot) % 4];
    }

    let center = quad.interpolate01(0.5, 0.5);
    detections.push(TagDetection {
        tag_id: tag_id as i32,
        corners: [
            PixelPoint::from(ordered_corners[0]),
            PixelPoint::from(ordered_corners[1]),
            PixelPoint::from(ordered_corners[2]),
            PixelPoint::from(ordered_corners[3]),
        ],
        center: PixelPoint::from(center),
        hamming: ham_dist as u8,
        perimeter_px: quad.observed_perimeter,
    });
}

#[cfg(feature = "parity-probe")]
const PARITY_FNV_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
#[cfg(feature = "parity-probe")]
const PARITY_FNV_PRIME: u64 = 0x0000_0100_0000_01b3;

#[cfg(feature = "parity-probe")]
#[inline]
fn parity_hash_bytes(mut hash: u64, bytes: &[u8]) -> u64 {
    for &byte in bytes {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(PARITY_FNV_PRIME);
    }
    hash
}

#[cfg(feature = "parity-probe")]
#[inline]
fn parity_hash_u32(hash: u64, value: u32) -> u64 {
    parity_hash_bytes(hash, &value.to_le_bytes())
}

#[cfg(feature = "parity-probe")]
#[inline]
fn parity_hash_f32(hash: u64, value: f32) -> u64 {
    parity_hash_bytes(hash, &value.to_bits().to_le_bytes())
}

/// 白盒探针记录的线段字段。
#[cfg(feature = "parity-probe")]
#[doc(hidden)]
#[derive(Clone, Copy, Debug)]
pub struct ProbeSegment {
    pub x0: f32,
    pub y0: f32,
    pub x1: f32,
    pub y1: f32,
    pub theta: f32,
    pub length: f32,
}

/// 白盒探针记录的 Quad 字段。
#[cfg(feature = "parity-probe")]
#[doc(hidden)]
#[derive(Clone, Copy, Debug)]
pub struct ProbeQuad {
    pub points: [(f32, f32); 4],
    pub perimeter: f32,
}

/// 白盒探针记录的 Step 8 解码前候选。
#[cfg(feature = "parity-probe")]
#[doc(hidden)]
#[derive(Clone, Copy, Debug)]
pub struct ProbeCandidate {
    pub bad: bool,
    pub tag_code: u64,
}

/// Stage 0→9 白盒探针结果（仅 `parity-probe` feature 可用）。
#[cfg(feature = "parity-probe")]
#[doc(hidden)]
#[derive(Clone, Debug, Default)]
pub struct StageProbe {
    pub width: usize,
    pub height: usize,
    pub fim_orig: Vec<f32>,
    pub fim_seg: Vec<f32>,
    pub active_indices: Vec<u32>,
    pub active_mag: Vec<f32>,
    pub active_theta: Vec<f32>,
    pub edge_count: usize,
    pub edge_bucket_counts: Vec<usize>,
    pub edge_hash: u64,
    pub active_clusters: usize,
    pub cluster_points: usize,
    pub clusters_hash: u64,
    pub segments: Vec<ProbeSegment>,
    pub child_links: usize,
    pub child_pairs_hash: u64,
    pub quads: Vec<ProbeQuad>,
    pub stage8_candidates: Vec<ProbeCandidate>,
    pub stage8_accepted: Vec<TagDetection>,
    pub detections_pre_sort: Vec<TagDetection>,
    pub detections: Vec<TagDetection>,
}

#[cfg(feature = "parity-probe")]
impl StageProbe {
    fn new(width: usize, height: usize, fim_orig: &FloatImage) -> Self {
        Self {
            width,
            height,
            fim_orig: fim_orig.data.clone(),
            ..Self::default()
        }
    }

    fn capture_stage1(&mut self, fim_seg: &FloatImage) {
        self.fim_seg = fim_seg.data.clone();
    }

    fn capture_stage2(&mut self, fim_mag: &FloatImage, fim_theta: &FloatImage) {
        let w = fim_mag.width;
        let h = fim_mag.height;
        for y in 0..h.saturating_sub(1) {
            for x in 0..w.saturating_sub(1) {
                let idx = y * w + x;
                let mag = fim_mag.data[idx];
                if mag < Edge::MIN_MAG {
                    continue;
                }
                self.active_indices.push(idx as u32);
                self.active_mag.push(mag);
                self.active_theta.push(fim_theta.data[idx]);
            }
        }
    }

    fn capture_stage3_compact(
        &mut self,
        buckets: &[Vec<CompactEdge>; Edge::WEIGHT_SCALE + 1],
        active_pixels: &[u32],
    ) {
        let mut hash = PARITY_FNV_OFFSET;
        let mut count = 0usize;
        self.edge_bucket_counts.clear();
        self.edge_bucket_counts.reserve(buckets.len());
        for (cost, bucket) in buckets.iter().enumerate() {
            self.edge_bucket_counts.push(bucket.len());
            count += bucket.len();
            for &edge in bucket {
                let (aid_a, aid_b) = edge.unpack();
                let pixel_idx_a = active_pixels[aid_a as usize];
                let pixel_idx_b = active_pixels[aid_b as usize];
                hash = parity_hash_u32(hash, cost as u32);
                hash = parity_hash_u32(hash, pixel_idx_a);
                hash = parity_hash_u32(hash, pixel_idx_b);
            }
        }
        self.edge_count = count;
        self.edge_hash = hash;
    }

    fn capture_stage3_wide(
        &mut self,
        buckets: &[Vec<Edge>; Edge::WEIGHT_SCALE + 1],
        active_pixels: &[u32],
    ) {
        let mut hash = PARITY_FNV_OFFSET;
        let mut count = 0usize;
        self.edge_bucket_counts.clear();
        self.edge_bucket_counts.reserve(buckets.len());
        for (cost, bucket) in buckets.iter().enumerate() {
            self.edge_bucket_counts.push(bucket.len());
            count += bucket.len();
            for &edge in bucket {
                let pixel_idx_a = active_pixels[edge.aid_a as usize];
                let pixel_idx_b = active_pixels[edge.aid_b as usize];
                hash = parity_hash_u32(hash, cost as u32);
                hash = parity_hash_u32(hash, pixel_idx_a);
                hash = parity_hash_u32(hash, pixel_idx_b);
            }
        }
        self.edge_count = count;
        self.edge_hash = hash;
    }

    fn capture_stage4(&mut self, clusters: &Clusters) {
        self.active_clusters = clusters.ranges.len();
        self.cluster_points = 0;
        let mut hash = PARITY_FNV_OFFSET;
        for (root, range) in &clusters.ranges {
            hash = parity_hash_u32(hash, *root);
            let count = range.end - range.start;
            self.cluster_points += count;
            hash = parity_hash_u32(hash, count as u32);
            for point in &clusters.points[range.clone()] {
                hash = parity_hash_f32(hash, point.x);
                hash = parity_hash_f32(hash, point.y);
                hash = parity_hash_f32(hash, point.w);
            }
        }
        self.clusters_hash = hash;
    }

    fn capture_stage5(&mut self, segments: &[Segment]) {
        self.segments = segments
            .iter()
            .map(|s| ProbeSegment {
                x0: s.x0,
                y0: s.y0,
                x1: s.x1,
                y1: s.y1,
                theta: s.theta,
                length: s.length,
            })
            .collect();
    }

    fn capture_stage6(&mut self, segments: &[Segment]) {
        let mut hash = PARITY_FNV_OFFSET;
        let mut links = 0usize;
        for (parent, segment) in segments.iter().enumerate() {
            for &child in &segment.children {
                links += 1;
                hash = parity_hash_u32(hash, parent as u32);
                hash = parity_hash_u32(hash, child as u32);
            }
        }
        self.child_links = links;
        self.child_pairs_hash = hash;
    }

    fn capture_stage7(&mut self, quads: &[Quad]) {
        self.quads = quads
            .iter()
            .map(|q| ProbeQuad {
                points: q.quad_points,
                perimeter: q.observed_perimeter,
            })
            .collect();
    }

    fn capture_stage8_accepted(&mut self, detections: &[TagDetection]) {
        self.stage8_accepted = detections.to_vec();
    }

    fn capture_stage9_pre_sort(&mut self, detections: &[TagDetection]) {
        self.detections_pre_sort = detections.to_vec();
    }

    fn capture_stage9(&mut self, detections: &[TagDetection]) {
        self.detections = detections.to_vec();
    }
}

/// 运行检测并返回 Stage 0→9 白盒探针摘要（仅 `parity-probe` feature 可用）。
#[cfg(feature = "parity-probe")]
#[doc(hidden)]
pub fn detect_with_stage_probe(
    detector: &mut AprilTag2Detector,
    image: GrayImageView<'_>,
) -> Result<(Vec<TagDetection>, StageProbe), DetectionError> {
    let detections = detector.detect(image)?;
    let probe = detector.last_stage_probe.take().unwrap_or_default();
    Ok((detections, probe))
}

/// AprilTag2 检测器主结构体
///
/// 封装了 Tag36h11 家族定义和完整的检测流程。
pub struct AprilTag2Detector {
    family: TagFamily,
    scratch: DetectorScratch,
    reread_near_miss: bool,
    last_reread_stats: RereadStats,
    #[cfg(feature = "parity-probe")]
    last_stage_probe: Option<StageProbe>,
}

impl Default for AprilTag2Detector {
    fn default() -> Self {
        Self::new()
    }
}

impl AprilTag2Detector {
    /// 创建新的检测器实例，使用 Tag36h11 家族（黑边框宽度 = 1）
    pub fn new() -> Self {
        Self {
            family: TagFamily::new(1),
            scratch: DetectorScratch::new(),
            reread_near_miss: false,
            last_reread_stats: RereadStats::default(),
            #[cfg(feature = "parity-probe")]
            last_stage_probe: None,
        }
    }

    /// 开启或关闭“主检失败候选的双线性重读”（默认关闭）。
    ///
    /// 关闭时检测路径保持与原实现逐位一致；开启后主检仍先走 12-bit 查表，
    /// 仅对主检失败且字典最小汉明距离落在 `2..=4` 的 Quad 用双线性插值重读，
    /// 并以 `hamming <= 1` 验收后进入既有的角点排序与 Step 9 去重流程。
    pub fn with_reread_near_miss(mut self, enabled: bool) -> Self {
        self.reread_near_miss = enabled;
        self
    }

    /// 设置是否开启候选级双线性重读（默认 `false`）。
    pub fn set_reread_near_miss(&mut self, enabled: bool) {
        self.reread_near_miss = enabled;
    }

    /// 当前是否开启候选级双线性重读。
    pub fn reread_near_miss(&self) -> bool {
        self.reread_near_miss
    }

    /// 最近一次检测的重读触发与救回统计。
    pub fn last_reread_stats(&self) -> RereadStats {
        self.last_reread_stats
    }

    /// 在灰度图像上检测 AprilTag（新 API）
    ///
    /// 接受 `GrayImageView`（带 stride），返回 `Result`。
    /// 不读取环境变量，诊断由调用方控制。
    pub fn detect(
        &mut self,
        image: GrayImageView<'_>,
    ) -> Result<Vec<TagDetection>, DetectionError> {
        if image.width == 0 || image.height == 0 {
            return Err(DetectionError::InvalidDimensions);
        }
        let npixels = image
            .width
            .checked_mul(image.height)
            .ok_or(DetectionError::InvalidDimensions)?;
        if npixels > u32::MAX as usize {
            return Err(DetectionError::InvalidDimensions);
        }
        if image.stride < image.width {
            return Err(DetectionError::BufferTooSmall);
        }
        let required = image
            .stride
            .checked_mul(image.height)
            .ok_or(DetectionError::BufferTooSmall)?;
        if image.pixels.len() < required {
            return Err(DetectionError::BufferTooSmall);
        }
        Ok(self.detect_impl(image.pixels, image.width, image.height, image.stride))
    }

    /// 在灰度图像上检测 AprilTag（兼容 API）
    ///
    /// 输入为紧排行，行步长等于宽度。
    /// 保留以兼容现有调用方，新代码应直接使用 `detect()`。
    pub fn detect_on_gray(
        &mut self,
        gray_data: &[u8],
        width: usize,
        height: usize,
    ) -> Vec<TagDetection> {
        if width == 0 || height == 0 {
            return Vec::new();
        }
        let Some(required) = width.checked_mul(height) else {
            return Vec::new();
        };
        if required > u32::MAX as usize || gray_data.len() < required {
            return Vec::new();
        }
        self.detect_impl(gray_data, width, height, width)
    }

    /// 检测实现（内部）
    fn detect_impl(
        &mut self,
        gray_data: &[u8],
        width: usize,
        height: usize,
        stride: usize,
    ) -> Vec<TagDetection> {
        self.detect_impl_inner::<{ CompactEdge::MAX_AID }>(gray_data, width, height, stride)
    }

    fn detect_impl_inner<const MAX_COMPACT_AID: u32>(
        &mut self,
        gray_data: &[u8],
        width: usize,
        height: usize,
        stride: usize,
    ) -> Vec<TagDetection> {
        if width == 0
            || height == 0
            || stride < width
            || width
                .checked_mul(height)
                .is_none_or(|n| n > u32::MAX as usize)
            || stride
                .checked_mul(height)
                .is_none_or(|req| gray_data.len() < req)
        {
            return Vec::new();
        }
        let family = &self.family;
        let scratch = &mut self.scratch;
        let reread_near_miss = self.reread_near_miss;
        let mut reread_candidates = 0usize;
        let mut reread_recovered = 0usize;
        scratch.prepare(width, height);

        // Step 1: Convert to FloatImage (normalized grayscale)
        scratch
            .fim_orig
            .load_from_u8(gray_data, width, height, stride);
        #[cfg(feature = "parity-probe")]
        let mut stage_probe = StageProbe::new(width, height, &scratch.fim_orig);
        let optical_center = (width as f32 / 2.0, height as f32 / 2.0);

        // Step 2: Gaussian smoothing for segmentation (segSigma=0.8, 3-tap separable)
        // C++: sigma=0 (no filter for bit sampling), segSigma=0.8 (for gradient)
        filter_gaussian_3x3(
            &scratch.fim_orig,
            &mut scratch.fim_seg,
            SEG_GAUSSIAN_KERNEL_3,
            &mut scratch.gauss_rows,
        );
        #[cfg(feature = "parity-probe")]
        stage_probe.capture_stage1(&scratch.fim_seg);

        // Step 3: Compute gradient (theta + magnitude) from segmentation image
        let w = scratch.fim_seg.width();
        let h = scratch.fim_seg.height();
        compute_gradient(
            &scratch.fim_seg,
            &mut scratch.fim_mag,
            &mut scratch.fim_theta,
        );
        #[cfg(feature = "parity-probe")]
        stage_probe.capture_stage2(&scratch.fim_mag, &scratch.fim_theta);

        // Step 4: Union-Find edge extraction with compact active-pixel IDs.
        // Outer 1px border of `fim_mag` is strictly 0.0 (< MIN_MAG), so active
        // pixels and valid neighbor edges only live in interior `1..w-1, 1..h-1`.
        let mut use_wide_edges = w > CompactEdge::MAX_WIDTH;
        if w >= 3 && h >= 3 {
            #[inline]
            #[allow(clippy::too_many_arguments)]
            fn scan_active_row(
                y: usize,
                w: usize,
                mag_data: &[f32],
                theta_data: &[f32],
                active_pixels: &mut Vec<u32>,
                uf: &mut UnionFindSimple,
                stats: &mut Vec<RangeStats>,
                row_aid: &mut [u32],
                row_theta: &mut [f32],
                row_xs: &mut Vec<u32>,
            ) {
                row_xs.clear();
                let row_base = y * w;
                let mag_row = &mag_data[row_base..row_base + w];
                let theta_row = &theta_data[row_base..row_base + w];
                for x in 1..w - 1 {
                    let mag0 = mag_row[x];
                    if mag0 < Edge::MIN_MAG {
                        continue;
                    }
                    let theta0 = theta_row[x];
                    let aid = uf.push_singleton();
                    active_pixels.push((row_base + x) as u32);
                    stats.push(RangeStats {
                        tmin: theta0,
                        tmax: theta0,
                        mmin: mag0,
                        mmax: mag0,
                    });
                    row_aid[x] = aid;
                    row_theta[x] = theta0;
                    row_xs.push(x as u32);
                }
            }

            scan_active_row(
                1,
                w,
                &scratch.fim_mag.data,
                &scratch.fim_theta.data,
                &mut scratch.active_pixels,
                &mut scratch.uf,
                &mut scratch.stats,
                &mut scratch.row_aid_curr,
                &mut scratch.row_theta_curr,
                &mut scratch.row_xs_curr,
            );

            for y in 1..h - 1 {
                if y + 1 < h - 1 {
                    scan_active_row(
                        y + 1,
                        w,
                        &scratch.fim_mag.data,
                        &scratch.fim_theta.data,
                        &mut scratch.active_pixels,
                        &mut scratch.uf,
                        &mut scratch.stats,
                        &mut scratch.row_aid_next,
                        &mut scratch.row_theta_next,
                        &mut scratch.row_xs_next,
                    );
                } else {
                    scratch.row_xs_next.clear();
                }

                if !use_wide_edges
                    && scratch
                        .row_xs_curr
                        .last()
                        .is_some_and(|&lx| scratch.row_aid_curr[lx as usize] > MAX_COMPACT_AID)
                {
                    Edge::migrate_compact_to_wide(
                        &mut scratch.edge_buckets,
                        &mut scratch.wide_edge_buckets,
                    );
                    use_wide_edges = true;
                }

                let aid_curr = &scratch.row_aid_curr[..w];
                let theta_curr = &scratch.row_theta_curr[..w];
                let aid_next = &scratch.row_aid_next[..w];
                let theta_next = &scratch.row_theta_next[..w];
                if !use_wide_edges {
                    for &x_u32 in &scratch.row_xs_curr {
                        let x = x_u32 as usize;
                        let aid = aid_curr[x];
                        let theta0 = theta_curr[x];
                        Edge::try_push_edge_compact(
                            theta0,
                            aid,
                            aid_curr[x + 1],
                            theta_curr[x + 1],
                            &mut scratch.edge_buckets,
                        );
                        Edge::try_push_edge_compact(
                            theta0,
                            aid,
                            aid_next[x],
                            theta_next[x],
                            &mut scratch.edge_buckets,
                        );
                        Edge::try_push_edge_compact(
                            theta0,
                            aid,
                            aid_next[x + 1],
                            theta_next[x + 1],
                            &mut scratch.edge_buckets,
                        );
                        Edge::try_push_edge_compact(
                            theta0,
                            aid,
                            aid_next[x - 1],
                            theta_next[x - 1],
                            &mut scratch.edge_buckets,
                        );
                    }
                } else {
                    for &x_u32 in &scratch.row_xs_curr {
                        let x = x_u32 as usize;
                        let aid = aid_curr[x];
                        let theta0 = theta_curr[x];
                        Edge::try_push_edge_wide(
                            theta0,
                            aid,
                            aid_curr[x + 1],
                            theta_curr[x + 1],
                            &mut scratch.wide_edge_buckets,
                        );
                        Edge::try_push_edge_wide(
                            theta0,
                            aid,
                            aid_next[x],
                            theta_next[x],
                            &mut scratch.wide_edge_buckets,
                        );
                        Edge::try_push_edge_wide(
                            theta0,
                            aid,
                            aid_next[x + 1],
                            theta_next[x + 1],
                            &mut scratch.wide_edge_buckets,
                        );
                        Edge::try_push_edge_wide(
                            theta0,
                            aid,
                            aid_next[x - 1],
                            theta_next[x - 1],
                            &mut scratch.wide_edge_buckets,
                        );
                    }
                }

                for &x_u32 in &scratch.row_xs_curr {
                    scratch.row_aid_curr[x_u32 as usize] = u32::MAX;
                }
                std::mem::swap(&mut scratch.row_aid_curr, &mut scratch.row_aid_next);
                std::mem::swap(&mut scratch.row_theta_curr, &mut scratch.row_theta_next);
                std::mem::swap(&mut scratch.row_xs_curr, &mut scratch.row_xs_next);
            }

            for &x_u32 in &scratch.row_xs_curr {
                scratch.row_aid_curr[x_u32 as usize] = u32::MAX;
            }
            scratch.row_xs_curr.clear();
        }
        // 按整数代价从低到高合并，同代价的边保持像素扫描顺序。
        if !use_wide_edges {
            for bucket in &scratch.edge_buckets {
                Edge::merge_edges_compact(bucket, &mut scratch.uf, &mut scratch.stats);
            }
            #[cfg(feature = "parity-probe")]
            stage_probe.capture_stage3_compact(&scratch.edge_buckets, &scratch.active_pixels);
        } else {
            for bucket in &scratch.wide_edge_buckets {
                Edge::merge_edges_wide(bucket, &mut scratch.uf, &mut scratch.stats);
            }
            #[cfg(feature = "parity-probe")]
            stage_probe.capture_stage3_wide(&scratch.wide_edge_buckets, &scratch.active_pixels);
        }

        // Step 5: Collect cluster statistics
        let min_seg_size = 4u32; // matches C++ Segment::minimumSegmentSize = 4
        scratch.clusters.ensure_slots(scratch.active_pixels.len());
        // Active pixels were pushed in raster (y, x) order during Step 4.
        let mut cur_y = 0usize;
        let mut row_start = 0usize;
        let mut next_row_start = w;
        for (aid, &idx_u32) in scratch.active_pixels.iter().enumerate() {
            let aid_u32 = aid as u32;
            let node = scratch.uf.nodes[aid];
            if node.parent == aid_u32 && node.size < min_seg_size {
                continue;
            }
            let rep_aid = scratch.uf.get_representative(aid_u32);
            let size = scratch.uf.get_set_size(rep_aid);
            if size < min_seg_size {
                continue;
            }
            let idx = idx_u32 as usize;
            while idx >= next_row_start {
                cur_y += 1;
                row_start = next_row_start;
                next_row_start += w;
            }
            let x = idx - row_start;
            let root_px = scratch.active_pixels[rep_aid as usize];
            scratch.clusters.push(
                rep_aid,
                root_px,
                size as usize,
                XYWeight {
                    x: x as f32,
                    y: cur_y as f32,
                    w: scratch.fim_mag.data[idx],
                },
            );
        }

        // Step 6: Fit line segments to clusters
        // C++ uses std::map<int, vector<XYWeight>> which iterates in sorted key order.
        scratch
            .clusters
            .ranges
            .sort_unstable_by_key(|(root, _)| *root);
        #[cfg(feature = "parity-probe")]
        stage_probe.capture_stage4(&scratch.clusters);
        for (_, range) in &scratch.clusters.ranges {
            let points = &scratch.clusters.points[range.clone()];
            let (p0, p1) = lsq_fit_xyw(points);
            let length = dist2(p0, p1).sqrt();
            if length < Segment::MIN_LINE_LENGTH {
                continue;
            }

            let mut seg = Segment::from_fit(p0, p1);
            seg.theta = (p1.1 - p0.1).atan2(p1.0 - p0.0);

            // Determine orientation (dark on left, white on right)
            let mut flip = 0.0;
            let mut noflip = 0.0;
            for pt in points {
                let theta = scratch.fim_theta.get(pt.x as usize, pt.y as usize);
                let mag = scratch.fim_mag.get(pt.x as usize, pt.y as usize);
                let err = mod2pi(theta - seg.theta);
                if err < 0.0 {
                    noflip += mag;
                } else {
                    flip += mag;
                }
            }
            if flip > noflip {
                seg.theta += std::f32::consts::PI;
            }

            // Ensure p0->p1 direction matches theta
            let dot = (p1.0 - p0.0) * seg.theta.cos() + (p1.1 - p0.1) * seg.theta.sin();
            if dot > 0.0 {
                std::mem::swap(&mut seg.x0, &mut seg.x1);
                std::mem::swap(&mut seg.y0, &mut seg.y1);
            }

            scratch.segments.push(seg);
        }

        #[cfg(feature = "parity-probe")]
        stage_probe.capture_stage5(&scratch.segments);

        // Step 7: Chain segments via Gridder, search for 4-segment loops
        let grid_size = 10;
        scratch
            .gridder
            .reset(w, h, grid_size, scratch.segments.len());
        for (i, seg) in scratch.segments.iter().enumerate() {
            scratch.gridder.add(seg.x0, seg.y0, i);
        }

        // Find children
        let n = scratch.segments.len();
        for i in 0..n {
            let sx = scratch.segments[i].x1;
            let sy = scratch.segments[i].y1;
            let sr = 0.5 * scratch.segments[i].length;
            let p0 = (scratch.segments[i].x0, scratch.segments[i].y0);
            let p1 = (scratch.segments[i].x1, scratch.segments[i].y1);
            let parent_theta = scratch.segments[i].theta;
            let parent_len = scratch.segments[i].length;

            scratch.gridder.find(sx, sy, sr, |child_idx| {
                // Skip self-links: in C++, these are counted separately as self_pass_all
                if child_idx == i {
                    return;
                }
                let child = &scratch.segments[child_idx];
                if mod2pi(child.theta - parent_theta) > 0.0 {
                    return;
                }

                let p = line_intersection(p0, p1, (child.x0, child.y0), (child.x1, child.y1));
                if let Some(inter) = p {
                    let pd = dist2(inter, p1).sqrt();
                    let cd = dist2(inter, (child.x0, child.y0)).sqrt();
                    let max_pd_cd = pd.max(cd);
                    if max_pd_cd <= parent_len {
                        scratch.child_additions.push((i, child_idx));
                    }
                }
            });
        }
        for &(pi, ci) in &scratch.child_additions {
            scratch.segments[pi].children.push(ci);
        }
        #[cfg(feature = "parity-probe")]
        stage_probe.capture_stage6(&scratch.segments);

        // Search for 4-segment loops
        let mut stats = QuadSearchStats {
            quad_reject_parallel: 0,
            quad_reject_winding: 0,
            quad_reject_edge: 0,
            quad_reject_aspect: 0,
            quad_accept: 0,
        };
        for i in 0..scratch.segments.len() {
            let mut path = [i; 5];
            Quad::search(
                &mut path,
                i,
                0,
                &mut scratch.quads,
                &scratch.segments,
                optical_center,
                &mut stats,
            );
        }
        #[cfg(feature = "parity-probe")]
        stage_probe.capture_stage7(&scratch.quads);

        // Step 8: Decode quads
        let dd = 2 * family.black_border + family.dimension;

        for quad in &mut scratch.quads {
            // Find threshold by sampling border and data regions
            let mut black_model = GrayModel::new();
            let mut white_model = GrayModel::new();

            let dd_i32 = dd as i32;
            for iy in -1..=dd_i32 {
                let y = (iy as f32 + 0.5) / dd as f32;
                let y_white = iy == -1 || iy == dd_i32;
                let y_black = iy == 0 || iy == dd_i32 - 1;
                for ix in -1..=dd_i32 {
                    let is_white = y_white || ix == -1 || ix == dd_i32;
                    let is_black = !is_white && (y_black || ix == 0 || ix == dd_i32 - 1);
                    if !is_white && !is_black {
                        continue;
                    }
                    let x = (ix as f32 + 0.5) / dd as f32;
                    let (px, py) = quad.interpolate01(x, y);
                    // Match C++: check irx < 0 explicitly (negative f32 as usize saturates to 0, not caught by >= w)
                    let irx = px.round() as i32;
                    let iry = py.round() as i32;
                    if irx < 0 || iry < 0 || irx as usize >= w || iry as usize >= h {
                        continue;
                    }
                    let v = scratch.fim_orig.get(irx as usize, iry as usize);
                    if is_white {
                        white_model.add_observation(x, y, v);
                    } else {
                        black_model.add_observation(x, y, v);
                    }
                }
            }

            // Read bits
            let mut bad = false;
            let mut tag_code: u64 = 0;
            for iy in (0..family.dimension).rev() {
                let y = (family.black_border as f32 + iy as f32 + 0.5) / dd as f32;
                for ix in 0..family.dimension {
                    let x = (family.black_border as f32 + ix as f32 + 0.5) / dd as f32;
                    let (px, py) = quad.interpolate01(x, y);
                    // Match C++: check irx < 0 explicitly (negative f32 as usize saturates to 0)
                    let irx = px.round() as i32;
                    let iry = py.round() as i32;
                    if irx < 0 || iry < 0 || irx as usize >= w || iry as usize >= h {
                        bad = true;
                        continue;
                    }
                    let threshold =
                        (black_model.interpolate(x, y) + white_model.interpolate(x, y)) * 0.5;
                    let v = scratch.fim_orig.get(irx as usize, iry as usize);
                    tag_code <<= 1;
                    if v > threshold {
                        tag_code |= 1;
                    }
                }
            }

            #[cfg(feature = "parity-probe")]
            stage_probe.stage8_candidates.push(ProbeCandidate { bad, tag_code });

            if bad {
                continue;
            }

            // Decode（主检优先走 12-bit 查表；可选候选级双线性重读仅在主检未命中时触发）
            let decoded = if reread_near_miss {
                let (accepted, best_ham) = family.decode_with_nearest(tag_code);
                match accepted {
                    Some(decoded) => Some(decoded),
                    None if (2..=4).contains(&best_ham) => {
                        reread_candidates += 1;
                        match bilinear_quad_code(&scratch.fim_orig, quad, family)
                            .and_then(|code| family.decode(code))
                        {
                            Some(decoded) => {
                                reread_recovered += 1;
                                Some(decoded)
                            }
                            None => None,
                        }
                    }
                    None => None,
                }
            } else {
                family.decode(tag_code)
            };
            if let Some((tag_id, ham_dist, rotation)) = decoded {
                push_decoded_detection(quad, tag_id, ham_dist, rotation, &mut scratch.detections);
            }
        }

        #[cfg(feature = "parity-probe")]
        stage_probe.capture_stage8_accepted(&scratch.detections);

        // Step 9: Remove overlapping duplicate detections — matches C++ TagDetector step 9.
        // Overlap: same ID AND center distance < average quad "radius" (perimeter/8).
        // Conflict resolution: keep lower hamming distance; if equal, keep larger perimeter.
        for &det in &scratch.detections {
            let mut conflict_idx: Option<usize> = None;
            for (i, other) in scratch.final_detections.iter().enumerate() {
                if det.tag_id != other.tag_id {
                    continue;
                }
                let radius = (dist2(det.corners[0].to_tuple(), det.corners[1].to_tuple()).sqrt()
                    + dist2(det.corners[1].to_tuple(), det.corners[2].to_tuple()).sqrt()
                    + dist2(det.corners[2].to_tuple(), det.corners[3].to_tuple()).sqrt()
                    + dist2(det.corners[3].to_tuple(), det.corners[0].to_tuple()).sqrt()
                    + dist2(other.corners[0].to_tuple(), other.corners[1].to_tuple()).sqrt()
                    + dist2(other.corners[1].to_tuple(), other.corners[2].to_tuple()).sqrt()
                    + dist2(other.corners[2].to_tuple(), other.corners[3].to_tuple()).sqrt()
                    + dist2(other.corners[3].to_tuple(), other.corners[0].to_tuple()).sqrt())
                    / 16.0;
                if dist2(det.center.to_tuple(), other.center.to_tuple()).sqrt() < radius {
                    conflict_idx = Some(i);
                    break;
                }
            }
            match conflict_idx {
                None => {
                    scratch.final_detections.push(det);
                }
                Some(i) => {
                    // keep the better detection: lower hamming wins; same hamming → larger perimeter
                    if det.hamming < scratch.final_detections[i].hamming
                        || (det.hamming == scratch.final_detections[i].hamming
                            && det.perimeter_px > scratch.final_detections[i].perimeter_px)
                    {
                        scratch.final_detections[i] = det;
                    }
                }
            }
        }

        #[cfg(feature = "parity-probe")]
        stage_probe.capture_stage9_pre_sort(&scratch.final_detections);
        scratch.final_detections.sort_by_key(|d| d.tag_id);
        self.last_reread_stats = RereadStats {
            candidates: reread_candidates,
            recovered: reread_recovered,
        };
        #[cfg(feature = "parity-probe")]
        {
            stage_probe.capture_stage9(&scratch.final_detections);
            self.last_stage_probe = Some(stage_probe);
        }
        scratch.final_detections.clone()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn seg_gaussian_kernel_matches_make_gaussian_bit_exact() {
        let computed = make_gaussian(0.8f32, 3);
        assert_eq!(computed.len(), SEG_GAUSSIAN_KERNEL_3.len());
        for (c, k) in computed.iter().zip(SEG_GAUSSIAN_KERNEL_3.iter()) {
            assert_eq!(c.to_bits(), k.to_bits());
        }
    }

    #[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
    #[test]
    fn neon_horiz_gaussian_matches_scalar_bit_exact() {
        let mut seed = 0x9e37_79b9u32;
        for w in [3usize, 4, 5, 7, 8, 9, 15, 16, 17, 151, 153, 155] {
            let h = 7usize;
            let mut src = vec![0.0f32; w * h];
            for v in &mut src {
                seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                *v = ((seed >> 24) as u8) as f32 / 255.0;
            }
            let mut out_scalar = vec![0.0f32; w * h];
            let mut out_neon = vec![0.0f32; w * h];

            convolve_horiz_3_scalar(&src, &mut out_scalar, w, h, SEG_GAUSSIAN_KERNEL_3);
            // SAFETY: Test is gated by `cfg(all(target_arch = "aarch64", target_feature = "neon"))`.
            unsafe {
                convolve_horiz_3_neon(&src, &mut out_neon, w, h, SEG_GAUSSIAN_KERNEL_3);
            }

            for i in 0..w * h {
                assert_eq!(
                    out_scalar[i].to_bits(),
                    out_neon[i].to_bits(),
                    "horiz gaussian mismatch at w={w} idx={i}"
                );
            }
        }
        // Also exercise tiny widths < 3 via filter_gaussian_3x3 without panicking
        for w in [1usize, 2] {
            let mut src = FloatImage::empty();
            src.load_from_u8(&vec![128u8; w * 3], w, 3, w);
            let mut dst = FloatImage::empty();
            let mut tmp = Vec::new();
            filter_gaussian_3x3(&src, &mut dst, SEG_GAUSSIAN_KERNEL_3, &mut tmp);
            assert_eq!(dst.data.len(), w * 3);
        }
    }

    #[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
    #[test]
    fn neon_gradient_matches_scalar_bit_exact() {
        let mut seed = 0x243f_6a88u32;
        for w in [1usize, 2, 3, 4, 5, 7, 8, 15, 16, 151, 153, 155] {
            let h = 9usize;
            let mut seg = vec![0.0f32; w * h];
            for (idx, v) in seg.iter_mut().enumerate() {
                seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                // Mix flat strips (below MIN_MAG) and high-contrast edges
                *v = if (idx / w) % 3 == 0 {
                    0.5
                } else {
                    ((seed >> 24) as u8) as f32 / 255.0
                };
            }
            let mut mag_s = vec![0.0f32; w * h];
            let mut theta_s = vec![0.0f32; w * h];
            let mut mag_n = vec![0.0f32; w * h];
            let mut theta_n = vec![0.0f32; w * h];

            compute_gradient_scalar(&seg, w, h, &mut mag_s, &mut theta_s);
            // SAFETY: Test is gated by `cfg(all(target_arch = "aarch64", target_feature = "neon"))`.
            unsafe {
                compute_gradient_neon(&seg, w, h, &mut mag_n, &mut theta_n);
            }

            for i in 0..w * h {
                assert_eq!(
                    mag_s[i].to_bits(),
                    mag_n[i].to_bits(),
                    "mag mismatch at w={w} idx={i}"
                );
                assert_eq!(
                    theta_s[i].to_bits(),
                    theta_n[i].to_bits(),
                    "theta mismatch at w={w} idx={i}"
                );
            }
        }
    }

    #[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
    #[test]
    fn neon_decode_matches_scalar_bit_exact() {
        let family = TagFamily::new(1);
        let check = |r_code: u64| {
            let r90 = TagFamily::rotate90(r_code, family.dimension);
            let r180 = TagFamily::rotate90(r90, family.dimension);
            let rots = [
                r_code,
                r90,
                r180,
                TagFamily::rotate90(r180, family.dimension),
            ];
            let s = decode_codes_scalar(
                family.codes,
                rots,
                family.error_recovery_bits,
                family.min_hamming_distance,
            );
            // SAFETY: Test is gated by `cfg(all(target_arch = "aarch64", target_feature = "neon"))`.
            let n = unsafe {
                decode_codes_neon(
                    family.codes,
                    rots,
                    family.error_recovery_bits,
                    family.min_hamming_distance,
                )
            };
            assert_eq!(s, n, "decode mismatch for r_code=0x{r_code:09x}");
        };

        // All 587 valid codes: exact + rotated + 1-bit flipped
        for (idx, &code) in TAG36H11_CODES.iter().enumerate() {
            check(code);
            check(code ^ (1u64 << (idx % 36)));
            let r90 = TagFamily::rotate90(code, 6);
            check(r90);
            check(r90 ^ (1u64 << ((idx * 7) % 36)));
        }

        // Pseudo-random non-matching codes
        let mut state = 0xdead_beef_cafe_babe_u64;
        for _ in 0..500 {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            check(state & ((1u64 << 36) - 1));
        }
    }

    #[test]
    fn union_find_connect_roots_preserves_tie_break_direction() {
        let mut uf = UnionFindSimple::new(6);
        // Equal size (1 == 1): a joins b, returns b.
        let r01 = uf.connect_roots(0, 1);
        assert_eq!(r01, 1);
        assert_eq!(uf.get_representative(0), 1);
        assert_eq!(uf.get_set_size(1), 2);

        // Larger a (size 2) vs smaller b (size 1): b joins a, returns a.
        let r12 = uf.connect_roots(1, 2);
        assert_eq!(r12, 1);
        assert_eq!(uf.get_representative(2), 1);
        assert_eq!(uf.get_set_size(1), 3);

        // Smaller a (size 1) vs larger b (size 3): a joins b, returns b.
        let r31 = uf.connect_roots(3, 1);
        assert_eq!(r31, 1);
        assert_eq!(uf.get_representative(3), 1);
        assert_eq!(uf.get_set_size(1), 4);

        // Same root is a no-op.
        assert_eq!(uf.connect_roots(1, 1), 1);
        assert_eq!(uf.get_set_size(1), 4);

        // Equal size (2 == 2): a joins b, returns b.
        let mut uf2 = UnionFindSimple::new(4);
        let ra = uf2.connect_roots(0, 1); // root 1, size 2
        let rb = uf2.connect_roots(2, 3); // root 3, size 2
        assert_eq!(uf2.connect_roots(ra, rb), rb);
        assert_eq!(uf2.get_representative(0), rb);
        assert_eq!(uf2.get_set_size(rb), 4);
    }

    struct ReferenceGridder {
        cells: Vec<Vec<usize>>,
        n_cells_x: usize,
        n_cells_y: usize,
        cell_size: f32,
    }

    impl ReferenceGridder {
        fn new() -> Self {
            Self {
                cells: Vec::new(),
                n_cells_x: 0,
                n_cells_y: 0,
                cell_size: 1.0,
            }
        }

        fn reset(&mut self, width: usize, height: usize, cell_size: usize) {
            let cell_size = cell_size as f32;
            let n_cells_x = (width as f32 / cell_size + 1.0) as usize;
            let n_cells_y = (height as f32 / cell_size + 1.0) as usize;
            self.cells = vec![Vec::new(); n_cells_x * n_cells_y];
            self.n_cells_x = n_cells_x;
            self.n_cells_y = n_cells_y;
            self.cell_size = cell_size;
        }

        fn add(&mut self, x: f32, y: f32, seg_idx: usize) {
            if x < 0.0 || y < 0.0 || !x.is_finite() || !y.is_finite() {
                return;
            }
            let cx = (x / self.cell_size) as usize;
            let cy = (y / self.cell_size) as usize;
            if cx >= self.n_cells_x || cy >= self.n_cells_y {
                return;
            }
            self.cells[cy * self.n_cells_x + cx].push(seg_idx);
        }

        fn find(&self, x: f32, y: f32, radius: f32) -> Vec<usize> {
            let r = radius.max(1.0);
            let n_cells_x = self.n_cells_x as isize;
            let n_cells_y = self.n_cells_y as isize;
            let mut cx_min = ((x - r) / self.cell_size) as isize;
            let mut cx_max = ((x + r) / self.cell_size) as isize;
            let mut cy_min = ((y - r) / self.cell_size) as isize;
            let mut cy_max = ((y + r) / self.cell_size) as isize;
            cx_min = cx_min.max(0).min(n_cells_x - 1);
            cx_max = cx_max.max(0).min(n_cells_x - 1);
            cy_min = cy_min.max(0).min(n_cells_y - 1);
            cy_max = cy_max.max(0).min(n_cells_y - 1);
            let mut out = Vec::new();
            for cy in cy_min..=cy_max {
                for cx in cx_min..=cx_max {
                    let cell = &self.cells[cy as usize * self.n_cells_x + cx as usize];
                    out.extend(cell.iter().rev().copied());
                }
            }
            out
        }
    }

    fn gridder_find(gridder: &Gridder, x: f32, y: f32, radius: f32) -> Vec<usize> {
        let mut out = Vec::new();
        gridder.find(x, y, radius, |idx| out.push(idx));
        out
    }

    fn assert_gridder_matches_reference(
        gridder: &Gridder,
        reference: &ReferenceGridder,
        queries: &[(f32, f32, f32)],
    ) {
        for &(x, y, radius) in queries {
            assert_eq!(
                gridder_find(gridder, x, y, radius),
                reference.find(x, y, radius),
                "gridder mismatch for query ({x}, {y}, {radius})"
            );
        }
    }

    #[test]
    fn gridder_add_rejects_negative_and_non_finite_coordinates() {
        let mut gridder = Gridder::new();
        let mut reference = ReferenceGridder::new();
        gridder.reset(100, 100, 10, 8);
        reference.reset(100, 100, 10);
        let rejected = [
            (-5.0f32, 5.0f32),
            (5.0, -5.0),
            (-0.001, 5.0),
            (f32::NAN, 5.0),
            (5.0, f32::INFINITY),
            (f32::NEG_INFINITY, 5.0),
        ];
        for (idx, &(x, y)) in rejected.iter().enumerate() {
            gridder.add(x, y, idx);
            reference.add(x, y, idx);
        }
        gridder.add(5.0, 5.0, 7);
        reference.add(5.0, 5.0, 7);
        // Negative coordinates must not saturate into cell (0, 0).
        assert_eq!(gridder_find(&gridder, 50.0, 50.0, 1000.0), vec![7]);
        assert_gridder_matches_reference(
            &gridder,
            &reference,
            &[(50.0, 50.0, 1000.0), (5.0, 5.0, 1.0)],
        );
    }

    #[test]
    fn gridder_matches_reference_order_and_reuse() {
        let mut gridder = Gridder::new();
        let mut reference = ReferenceGridder::new();
        let queries = [
            (-100.0, -100.0, 1000.0),
            (0.0, 0.0, 1.0),
            (5.0, 5.0, 1.0),
            (15.0, 25.0, 12.0),
            (f32::NAN, f32::NAN, 1.0),
            (f32::NAN, 5.0, f32::NAN),
            (-5.0, -5.0, 1.0),
            (1.0e9, 1.0e9, 1.0e9),
        ];

        // Same bucket insertion yields LIFO order [3, 2, 1, 0].
        gridder.reset(100, 100, 10, 4);
        reference.reset(100, 100, 10);
        for idx in 0..4 {
            gridder.add(5.0, 5.0, idx);
            reference.add(5.0, 5.0, idx);
        }
        assert_eq!(gridder_find(&gridder, 5.0, 5.0, 1.0), vec![3, 2, 1, 0]);
        assert_gridder_matches_reference(&gridder, &reference, &queries);

        // Cross-cell traversal preserves (cy, cx, bucket-LIFO) order.
        gridder.reset(100, 100, 10, 12);
        reference.reset(100, 100, 10);
        let points = [
            (15.0, 15.0),
            (5.0, 15.0),
            (15.0, 5.0),
            (25.0, 25.0),
            (5.0, 5.0),
            (15.0, 15.0),
            (5.0, 5.0),
            (25.0, 5.0),
            (35.0, 5.0),
            (45.0, 5.0),
            (55.0, 5.0),
            (65.0, 5.0),
        ];
        for (idx, &(x, y)) in points.iter().enumerate() {
            gridder.add(x, y, idx);
            reference.add(x, y, idx);
        }
        assert_eq!(
            gridder_find(&gridder, 50.0, 50.0, 1000.0),
            vec![6, 4, 2, 7, 8, 9, 10, 11, 1, 5, 0, 3]
        );
        assert_gridder_matches_reference(&gridder, &reference, &queries);

        // Same-size repeated reset clears every previously non-empty bucket.
        gridder.reset(100, 100, 10, 12);
        reference.reset(100, 100, 10);
        assert!(gridder_find(&gridder, 5.0, 5.0, 1000.0).is_empty());
        assert_gridder_matches_reference(&gridder, &reference, &queries);
        gridder.add(5.0, 5.0, 1);
        reference.add(5.0, 5.0, 1);
        assert_eq!(gridder_find(&gridder, 5.0, 5.0, 1.0), vec![1]);

        // 10x20 -> 20x10 keeps the same cell count but changes the layout.
        gridder.reset(100, 200, 10, 6);
        reference.reset(100, 200, 10);
        let layout_a = [
            (5.0, 5.0),
            (15.0, 15.0),
            (95.0, 195.0),
            (5.0, 195.0),
            (95.0, 5.0),
            (15.0, 15.0),
        ];
        for (idx, &(x, y)) in layout_a.iter().enumerate() {
            gridder.add(x, y, idx);
            reference.add(x, y, idx);
        }
        assert_gridder_matches_reference(&gridder, &reference, &queries);
        gridder.reset(200, 100, 10, 5);
        reference.reset(200, 100, 10);
        assert!(gridder_find(&gridder, 5.0, 5.0, 1000.0).is_empty());
        let layout_b = [
            (5.0, 5.0),
            (15.0, 15.0),
            (195.0, 95.0),
            (5.0, 95.0),
            (195.0, 5.0),
        ];
        for (idx, &(x, y)) in layout_b.iter().enumerate() {
            gridder.add(x, y, idx);
            reference.add(x, y, idx);
        }
        assert_gridder_matches_reference(&gridder, &reference, &queries);

        // Large -> small -> large reuse leaves no stale head/next reachable.
        gridder.reset(1000, 1000, 10, 20);
        reference.reset(1000, 1000, 10);
        for idx in 0..20 {
            let x = (idx * 37) as f32;
            let y = (idx * 53) as f32;
            gridder.add(x, y, idx);
            reference.add(x, y, idx);
        }
        assert_gridder_matches_reference(&gridder, &reference, &queries);
        gridder.reset(30, 20, 10, 5);
        reference.reset(30, 20, 10);
        assert!(gridder_find(&gridder, 10.0, 10.0, 1000.0).is_empty());
        for idx in 0..5 {
            let x = 5.0 + idx as f32;
            gridder.add(x, 5.0, idx);
            reference.add(x, 5.0, idx);
        }
        assert_gridder_matches_reference(&gridder, &reference, &queries);
        gridder.reset(1000, 1000, 10, 20);
        reference.reset(1000, 1000, 10);
        assert!(gridder_find(&gridder, 10.0, 10.0, 1000.0).is_empty());
        for idx in 0..20 {
            let x = (idx * 29) as f32;
            let y = (idx * 41) as f32;
            gridder.add(x, y, idx);
            reference.add(x, y, idx);
        }
        assert_gridder_matches_reference(&gridder, &reference, &queries);

        // Negative, NaN, and out-of-range coordinates match the reference semantics.
        gridder.reset(100, 100, 10, 8);
        reference.reset(100, 100, 10);
        let invalid_points = [
            (-5.0, -5.0),
            (f32::NAN, 5.0),
            (5.0, f32::NAN),
            (f32::INFINITY, 5.0),
            (5.0, f32::INFINITY),
            (100.0, 5.0),
            (105.0, 5.0),
            (110.0, 5.0),
        ];
        for (idx, &(x, y)) in invalid_points.iter().enumerate() {
            gridder.add(x, y, idx);
            reference.add(x, y, idx);
        }
        assert_gridder_matches_reference(&gridder, &reference, &queries);
        assert_eq!(
            gridder_find(&gridder, -5.0, -5.0, 1.0),
            reference.find(-5.0, -5.0, 1.0)
        );

        // Empty segment set must never invoke the callback.
        gridder.reset(100, 100, 10, 0);
        reference.reset(100, 100, 10);
        for &(x, y, radius) in &queries {
            let mut calls = 0usize;
            gridder.find(x, y, radius, |_| calls += 1);
            assert_eq!(calls, 0);
            assert!(reference.find(x, y, radius).is_empty());
        }
    }

    #[test]
    fn detect_on_gray_short_buffer_does_not_touch_fim_orig() {
        let mut detector = AprilTag2Detector::new();
        let w = 32usize;
        let h = 24usize;
        let img: Vec<u8> = (0..w * h).map(|i| ((i * 73 + 19) & 0xff) as u8).collect();
        let _ = detector.detect_on_gray(&img, w, h);
        let saved_orig: Vec<u32> = detector
            .scratch
            .fim_orig
            .data
            .iter()
            .map(|v| v.to_bits())
            .collect();
        assert_eq!(saved_orig.len(), w * h);

        // Short by 1 byte, missing last row, empty slice, zero dims, multiplication overflow
        assert!(detector.detect_on_gray(&img[..w * h - 1], w, h).is_empty());
        assert!(
            detector
                .detect_on_gray(&img[..w * (h - 1)], w, h)
                .is_empty()
        );
        assert!(detector.detect_on_gray(&[], w, h).is_empty());
        assert!(detector.detect_on_gray(&img, 0, h).is_empty());
        assert!(detector.detect_on_gray(&img, w, 0).is_empty());
        assert!(detector.detect_on_gray(&img, usize::MAX, 2).is_empty());

        // `fim_orig` must remain untouched after rejected calls.
        let after_orig: Vec<u32> = detector
            .scratch
            .fim_orig
            .data
            .iter()
            .map(|v| v.to_bits())
            .collect();
        assert_eq!(saved_orig, after_orig);
    }

    fn assert_detections_bit_exact(a: &[TagDetection], b: &[TagDetection]) {
        assert_eq!(a.len(), b.len());
        for (da, db) in a.iter().zip(b.iter()) {
            assert_eq!(da.tag_id, db.tag_id);
            assert_eq!(da.hamming, db.hamming);
            assert_eq!(da.center.x.to_bits(), db.center.x.to_bits());
            assert_eq!(da.center.y.to_bits(), db.center.y.to_bits());
            assert_eq!(da.perimeter_px.to_bits(), db.perimeter_px.to_bits());
            for i in 0..4 {
                assert_eq!(da.corners[i].x.to_bits(), db.corners[i].x.to_bits());
                assert_eq!(da.corners[i].y.to_bits(), db.corners[i].y.to_bits());
            }
        }
    }

    #[test]
    fn sparse_union_find_reset_matches_cold_across_reused_sizes() {
        let mut detector = AprilTag2Detector::new();
        let sizes = [
            (1usize, 1usize),
            (2, 2),
            (2, 17),
            (17, 2),
            (3, 3),
            (31, 23),
            (31, 23),
            (192, 128),
            (128, 192),
            (31, 23),
            (192, 128),
        ];
        for (frame_idx, (w, h)) in sizes.into_iter().enumerate() {
            let img: Vec<u8> = (0..w * h)
                .map(|i| ((i * 73 + frame_idx * 37 + 19) & 0xff) as u8)
                .collect();
            let reused = detector.detect_on_gray(&img, w, h);
            let cold = AprilTag2Detector::new().detect_on_gray(&img, w, h);
            assert_detections_bit_exact(&reused, &cold);

            // Compact union-find only allocates nodes for active pixels, and rolling row maps are clean.
            assert_eq!(
                detector.scratch.uf.nodes.len(),
                detector.scratch.active_pixels.len()
            );
            assert!(
                detector.scratch.row_aid_curr[..w]
                    .iter()
                    .all(|&v| v == u32::MAX)
            );
            assert!(
                detector.scratch.row_aid_next[..w]
                    .iter()
                    .all(|&v| v == u32::MAX)
            );
        }

        // Black frame after a high-contrast striped frame must not inherit stale union-find links.
        let (w, h) = (192usize, 128usize);
        let mut detector = AprilTag2Detector::new();
        let stripe_width = 12usize;
        let textured: Vec<u8> = (0..w * h)
            .map(|i| {
                let x = i % w;
                if (x / stripe_width).is_multiple_of(2) {
                    20
                } else {
                    235
                }
            })
            .collect();
        let textured_detections = detector.detect_on_gray(&textured, w, h);
        assert_eq!(
            textured_detections,
            AprilTag2Detector::new().detect_on_gray(&textured, w, h)
        );
        assert!(!detector.scratch.active_pixels.is_empty());
        assert!(detector.scratch.uf.nodes.iter().any(|n| n.size >= 4));

        let black = vec![0u8; w * h];
        assert!(detector.detect_on_gray(&black, w, h).is_empty());
        assert!(detector.scratch.active_pixels.is_empty());
        assert!(detector.scratch.uf.nodes.is_empty());
        assert!(
            detector.scratch.row_aid_curr[..w]
                .iter()
                .all(|&v| v == u32::MAX)
        );
        assert_eq!(
            detector.detect_on_gray(&black, w, h),
            AprilTag2Detector::new().detect_on_gray(&black, w, h)
        );
    }

    #[test]
    fn filter_gaussian_3x3_streaming_matches_two_pass_scalar_bit_exact() {
        let mut seed = 0x51ed_270bu32;
        for w in [1usize, 2, 3, 4, 5, 7, 16, 1919] {
            for h in [1usize, 2, 3, 4, 5] {
                let mut src = FloatImage::empty();
                src.resize(w, h);
                for v in &mut src.data {
                    seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                    *v = ((seed >> 24) as u8) as f32 / 255.0;
                }

                // Reference: full horizontal pass over the frame, then scalar vertical pass.
                let mut tmp = vec![0.0f32; w * h];
                for y in 0..h {
                    let row = &mut tmp[y * w..(y + 1) * w];
                    if w < 3 {
                        convolve_horiz_3_small_row(
                            &src.data[y * w..(y + 1) * w],
                            row,
                            SEG_GAUSSIAN_KERNEL_3,
                        );
                    } else {
                        convolve_horiz_3_row_scalar(
                            &src.data[y * w..(y + 1) * w],
                            row,
                            SEG_GAUSSIAN_KERNEL_3,
                        );
                    }
                }
                let mut expected = FloatImage::empty();
                expected.resize(w, h);
                for y in 0..h {
                    let sy0 = y.saturating_sub(1) * w;
                    let sy1 = y * w;
                    let sy2 = (y + 1).min(h - 1) * w;
                    convolve_vert_3_row_scalar(
                        &tmp[sy0..sy0 + w],
                        &tmp[sy1..sy1 + w],
                        &tmp[sy2..sy2 + w],
                        &mut expected.data[sy1..sy1 + w],
                        SEG_GAUSSIAN_KERNEL_3,
                    );
                }

                let mut dst = FloatImage::empty();
                let mut ring_rows = Vec::new();
                filter_gaussian_3x3(&src, &mut dst, SEG_GAUSSIAN_KERNEL_3, &mut ring_rows);
                assert_eq!(dst.data.len(), expected.data.len());
                for (i, (a, b)) in dst.data.iter().zip(expected.data.iter()).enumerate() {
                    assert_eq!(
                        a.to_bits(),
                        b.to_bits(),
                        "streaming gaussian mismatch at w={w} h={h} idx={i}"
                    );
                }
            }
        }
    }

    #[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
    #[test]
    fn neon_vert_gaussian_matches_scalar_bit_exact() {
        let mut seed = 0x9e37_79b9u32;
        for w in [1usize, 2, 3, 4, 5, 7, 16, 1919] {
            // Direct row-level vertical kernel comparison, including negative values.
            let mut rows = [vec![0.0f32; w], vec![0.0f32; w], vec![0.0f32; w]];
            for row in &mut rows {
                for v in row.iter_mut() {
                    seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                    let unit = ((seed >> 24) as u8) as f32 / 255.0;
                    *v = unit - 0.5;
                }
            }
            let mut out_scalar = vec![0.0f32; w];
            let mut out_neon = vec![0.0f32; w];
            convolve_vert_3_row_scalar(
                &rows[0],
                &rows[1],
                &rows[2],
                &mut out_scalar,
                SEG_GAUSSIAN_KERNEL_3,
            );
            // SAFETY: Test is gated by `cfg(all(target_arch = "aarch64", target_feature = "neon"))`.
            unsafe {
                convolve_vert_3_neon(
                    &rows[0],
                    &rows[1],
                    &rows[2],
                    &mut out_neon,
                    SEG_GAUSSIAN_KERNEL_3,
                );
            }
            for i in 0..w {
                assert_eq!(
                    out_scalar[i].to_bits(),
                    out_neon[i].to_bits(),
                    "vert gaussian mismatch at w={w} idx={i}"
                );
            }

            // Full streaming filter vs scalar two-pass reference for heights 1..5.
            for h in [1usize, 2, 3, 4, 5] {
                let mut src = FloatImage::empty();
                src.resize(w, h);
                for v in &mut src.data {
                    seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                    *v = ((seed >> 24) as u8) as f32 / 255.0;
                }
                let mut tmp = vec![0.0f32; w * h];
                for y in 0..h {
                    let row = &mut tmp[y * w..(y + 1) * w];
                    if w < 3 {
                        convolve_horiz_3_small_row(
                            &src.data[y * w..(y + 1) * w],
                            row,
                            SEG_GAUSSIAN_KERNEL_3,
                        );
                    } else {
                        convolve_horiz_3_row_scalar(
                            &src.data[y * w..(y + 1) * w],
                            row,
                            SEG_GAUSSIAN_KERNEL_3,
                        );
                    }
                }
                let mut expected = FloatImage::empty();
                expected.resize(w, h);
                for y in 0..h {
                    let sy0 = y.saturating_sub(1) * w;
                    let sy1 = y * w;
                    let sy2 = (y + 1).min(h - 1) * w;
                    convolve_vert_3_row_scalar(
                        &tmp[sy0..sy0 + w],
                        &tmp[sy1..sy1 + w],
                        &tmp[sy2..sy2 + w],
                        &mut expected.data[sy1..sy1 + w],
                        SEG_GAUSSIAN_KERNEL_3,
                    );
                }
                let mut dst = FloatImage::empty();
                let mut ring_rows = Vec::new();
                filter_gaussian_3x3(&src, &mut dst, SEG_GAUSSIAN_KERNEL_3, &mut ring_rows);
                for (i, (a, b)) in dst.data.iter().zip(expected.data.iter()).enumerate() {
                    assert_eq!(
                        a.to_bits(),
                        b.to_bits(),
                        "neon streaming gaussian mismatch at w={w} h={h} idx={i}"
                    );
                }
            }
        }
    }

    #[test]
    fn lookup_decode_matches_scalar_exhaustive() {
        let lookup = &*TAG36H11_LOOKUP12;
        let check = |r_code: u64| {
            let r90 = TagFamily::rotate90(r_code, 6);
            let r180 = TagFamily::rotate90(r90, 6);
            let rots = [r_code, r90, r180, TagFamily::rotate90(r180, 6)];
            let scalar = decode_codes_scalar(TAG36H11_CODES, rots, 1, 11);
            let via_lookup = lookup.decode(TAG36H11_CODES, rots, 1, 11);
            assert_eq!(
                scalar, via_lookup,
                "lookup decode mismatch for r_code=0x{r_code:09x}"
            );
        };

        // Every code, every rotation, exact plus all 36 single-bit flips:
        // 587 * 4 * 37 = 86,876 patterns.
        let mut checked = 0usize;
        for &code in TAG36H11_CODES {
            let mut base = code;
            for _rot in 0..4 {
                check(base);
                for bit in 0..36 {
                    check(base ^ (1u64 << bit));
                }
                base = TagFamily::rotate90(base, 6);
                checked += 37;
            }
        }
        assert_eq!(checked, 587 * 4 * 37);

        // Deterministic pseudo-random 36-bit noise codes.
        let mut state = 0xdead_beef_cafe_babe_u64;
        for _ in 0..100_000 {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            check(state & ((1u64 << 36) - 1));
        }

        // Error-free (0 bit) recovery on exact codes.
        for &code in TAG36H11_CODES {
            let r90 = TagFamily::rotate90(code, 6);
            let r180 = TagFamily::rotate90(r90, 6);
            let rots = [code, r90, r180, TagFamily::rotate90(r180, 6)];
            assert_eq!(
                lookup.decode(TAG36H11_CODES, rots, 0, 11),
                decode_codes_scalar(TAG36H11_CODES, rots, 0, 11)
            );
        }
    }

    #[test]
    fn tag36h11_rotation_min_hamming_distances() {
        let code_rotations = |code: u64| {
            let r90 = TagFamily::rotate90(code, 6);
            let r180 = TagFamily::rotate90(r90, 6);
            let r270 = TagFamily::rotate90(r180, 6);
            [code, r90, r180, r270]
        };

        let mut min_same_code_rotation = usize::MAX;
        for &code in TAG36H11_CODES {
            let rots = code_rotations(code);
            for i in 0..4 {
                for j in (i + 1)..4 {
                    let dist = (rots[i] ^ rots[j]).count_ones() as usize;
                    min_same_code_rotation = min_same_code_rotation.min(dist);
                }
            }
        }

        let rotated_sets: Vec<[u64; 4]> = TAG36H11_CODES
            .iter()
            .map(|&code| code_rotations(code))
            .collect();
        let mut min_cross_code_rotation = usize::MAX;
        for (i, ri) in rotated_sets.iter().enumerate() {
            for rj in rotated_sets.iter().skip(i + 1) {
                for &a in ri {
                    for &b in rj {
                        let dist = (a ^ b).count_ones() as usize;
                        min_cross_code_rotation = min_cross_code_rotation.min(dist);
                    }
                }
            }
        }

        assert!(
            min_same_code_rotation >= 12,
            "same-code rotation distance dropped to {min_same_code_rotation}"
        );
        assert!(
            min_cross_code_rotation >= 11,
            "cross-code rotation distance dropped to {min_cross_code_rotation}"
        );
        assert_eq!(
            TAG36H11_LOOKUP12.min_same_code_rotation_distance,
            min_same_code_rotation
        );
    }

    #[test]
    fn nearest_decode_scalar_matches_accepted_decode_and_reports_distance() {
        let code = TAG36H11_CODES[42];
        let r90 = TagFamily::rotate90(code, 6);
        let r180 = TagFamily::rotate90(r90, 6);
        let rotations = [code, r90, r180, TagFamily::rotate90(r180, 6)];
        let (accepted, best_ham) = decode_with_nearest_scalar(TAG36H11_CODES, rotations, 1, 11);
        assert_eq!(accepted, Some((42, 0, 0)));
        assert_eq!(best_ham, 0);

        let corrupted = code ^ (1u64 << 3) ^ (1u64 << 7) ^ (1u64 << 11);
        let r90 = TagFamily::rotate90(corrupted, 6);
        let r180 = TagFamily::rotate90(r90, 6);
        let rotations = [corrupted, r90, r180, TagFamily::rotate90(r180, 6)];
        let (accepted, best_ham) = decode_with_nearest_scalar(TAG36H11_CODES, rotations, 1, 11);
        assert_eq!(accepted, None);
        assert_eq!(best_ham, 3);
    }

    #[test]
    fn family_decode_with_nearest_uses_lookup_then_reports_miss_distance() {
        let family = TagFamily::new(1);
        assert!(family.lookup12.is_some());

        let code = TAG36H11_CODES[42];
        assert_eq!(family.decode_with_nearest(code), (Some((42, 0, 0)), 0));

        let one_bit = code ^ (1u64 << 5);
        assert_eq!(family.decode_with_nearest(one_bit), (Some((42, 1, 0)), 1));

        let corrupted = code ^ (1u64 << 3) ^ (1u64 << 7) ^ (1u64 << 11);
        assert_eq!(family.decode_with_nearest(corrupted), (None, 3));

        assert_eq!(tag36h11_code(42), Some(code));
        assert_eq!(tag36h11_code(587), None);
        assert_eq!(tag36h11_code(-1), None);
    }

    #[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
    #[test]
    fn neon_decode_with_nearest_matches_scalar() {
        let check = |r_code: u64| {
            let r90 = TagFamily::rotate90(r_code, 6);
            let r180 = TagFamily::rotate90(r90, 6);
            let rotations = [r_code, r90, r180, TagFamily::rotate90(r180, 6)];
            let scalar = decode_with_nearest_scalar(TAG36H11_CODES, rotations, 1, 11);
            // SAFETY: Test is gated by `cfg(all(target_arch = "aarch64", target_feature = "neon"))`.
            let neon = unsafe { decode_with_nearest_neon(TAG36H11_CODES, rotations, 1, 11) };
            assert_eq!(scalar, neon, "nearest decode mismatch for 0x{r_code:09x}");
        };
        check(TAG36H11_CODES[42]);
        check(TAG36H11_CODES[42] ^ (1u64 << 5));
        check(TAG36H11_CODES[42] ^ (1u64 << 3) ^ (1u64 << 7) ^ (1u64 << 11));
        let mut state = 0x1234_5678_9abc_def0_u64;
        for _ in 0..64 {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            check(state & ((1u64 << 36) - 1));
        }
    }

    #[test]
    fn prepare_tiny_and_poisoned_scratch_does_not_leak() {
        let mut detector = AprilTag2Detector::new();

        // Pre-poison buffers with extreme / NaN values and verify `< 3px` images clear fim_mag fully.
        for (w, h) in [(1usize, 1usize), (2, 2), (2, 7), (7, 2)] {
            detector.scratch.fim_theta.data = vec![f32::NAN; 128];
            detector.scratch.fim_mag.data = vec![999.0; 128];
            let img = vec![200u8; w * h];
            assert!(detector.detect_on_gray(&img, w, h).is_empty());
            assert_eq!(detector.scratch.fim_mag.data.len(), w * h);
            assert!(
                detector
                    .scratch
                    .fim_mag
                    .data
                    .iter()
                    .all(|&v| v.to_bits() == 0.0f32.to_bits()),
                "fim_mag must be fully zeroed for {w}x{h}"
            );
        }

        // Pre-poison buffers before a larger frame and check 1px border is 0.0 and no NaN leaks.
        let w = 25usize;
        let h = 19usize;
        detector.scratch.fim_theta.data = vec![f32::NAN; w * h * 2];
        detector.scratch.fim_mag.data = vec![999.0; w * h * 2];
        let mut img = vec![120u8; w * h];
        for y in 4..h - 4 {
            for x in 4..w - 4 {
                img[y * w + x] = if (x + y) % 2 == 0 { 20 } else { 240 };
            }
        }
        let dets_poisoned = detector.detect_on_gray(&img, w, h);
        let dets_cold = AprilTag2Detector::new().detect_on_gray(&img, w, h);
        assert_eq!(dets_poisoned, dets_cold);

        // Verify 1px outer border of fim_mag is exactly 0.0.
        for x in 0..w {
            assert_eq!(detector.scratch.fim_mag.get(x, 0).to_bits(), 0);
            assert_eq!(detector.scratch.fim_mag.get(x, h - 1).to_bits(), 0);
        }
        for y in 0..h {
            assert_eq!(detector.scratch.fim_mag.get(0, y).to_bits(), 0);
            assert_eq!(detector.scratch.fim_mag.get(w - 1, y).to_bits(), 0);
        }
    }

    #[test]
    fn mod2pi_fast_and_edge_cost_match_reference_bit_exact() {
        const PI: f32 = std::f32::consts::PI;
        const TWO_PI: f32 = 2.0 * std::f32::consts::PI;
        let critical = [
            0.0f32,
            -0.0f32,
            f32::MIN_POSITIVE,
            -f32::MIN_POSITIVE,
            f32::from_bits(1),
            -f32::from_bits(1),
            PI.next_down(),
            PI,
            PI.next_up(),
            (-PI).next_down(),
            -PI,
            (-PI).next_up(),
            TWO_PI.next_down(),
            TWO_PI,
            TWO_PI.next_up(),
            (-TWO_PI).next_down(),
            -TWO_PI,
            (-TWO_PI).next_up(),
            3.0 * PI,
            -3.0 * PI,
            100.0,
            -100.0,
        ];
        for &x in &critical {
            assert_eq!(
                mod2pi_fast(x).to_bits(),
                mod2pi(x).to_bits(),
                "mod2pi_fast bit mismatch for {x:?}"
            );
        }
        assert!(mod2pi_fast(f32::NAN).is_nan());
        assert!(mod2pi_fast(f32::INFINITY).is_nan());
        assert!(mod2pi_fast(f32::NEG_INFINITY).is_nan());

        // Dense grid over [-2pi, 2pi]
        let steps = 4096usize;
        for i in 0..=steps {
            let x = -TWO_PI + (2.0 * TWO_PI) * (i as f32 / steps as f32);
            assert_eq!(
                mod2pi_fast(x).to_bits(),
                mod2pi(x).to_bits(),
                "mod2pi_fast mismatch at step {i} ({x:?})"
            );
        }

        // Verify Edge::edge_cost matches `mod2pi(theta1 - theta0).abs()` across [-pi, pi]^2
        let angles = [
            -PI,
            (-PI).next_up(),
            -PI + Edge::MAX_EDGE_COST,
            -PI / 2.0,
            -Edge::MAX_EDGE_COST,
            -0.0,
            0.0,
            Edge::MAX_EDGE_COST.next_down(),
            Edge::MAX_EDGE_COST,
            Edge::MAX_EDGE_COST.next_up(),
            PI / 2.0,
            PI - Edge::MAX_EDGE_COST,
            PI.next_down(),
            PI,
        ];
        for &t0 in &angles {
            for &t1 in &angles {
                let ref_err = mod2pi(t1 - t0).abs();
                let expected = if ref_err > Edge::MAX_EDGE_COST {
                    None
                } else {
                    Some(((ref_err / Edge::MAX_EDGE_COST) * Edge::WEIGHT_SCALE as f32) as usize)
                };
                assert_eq!(
                    Edge::edge_cost(t0, t1),
                    expected,
                    "edge_cost mismatch for t0={t0:?}, t1={t1:?}"
                );
            }
        }
    }

    #[test]
    fn compact_edge_pack_unpack_and_migration_preserve_order() {
        let boundary_pairs = [
            (0u32, 1u32),
            (0, CompactEdge::DELTA_MASK),
            (12345, 12345 + 1920),
            (CompactEdge::MAX_AID, CompactEdge::MAX_AID + 1),
            (
                CompactEdge::MAX_AID,
                CompactEdge::MAX_AID + CompactEdge::DELTA_MASK,
            ),
        ];
        for (a, b) in boundary_pairs {
            let packed = CompactEdge::pack(a, b);
            assert_eq!(packed.unpack(), (a, b));
        }

        let mut compact: [Vec<CompactEdge>; Edge::WEIGHT_SCALE + 1] =
            std::array::from_fn(|_| Vec::new());
        let mut wide: [Vec<Edge>; Edge::WEIGHT_SCALE + 1] = std::array::from_fn(|_| Vec::new());
        compact[0].push(CompactEdge::pack(10, 11));
        compact[0].push(CompactEdge::pack(10, 200));
        compact[50].push(CompactEdge::pack(
            CompactEdge::MAX_AID,
            CompactEdge::MAX_AID + CompactEdge::DELTA_MASK,
        ));
        compact[100].push(CompactEdge::pack(0, 4095));

        Edge::migrate_compact_to_wide(&mut compact, &mut wide);
        assert!(compact.iter().all(Vec::is_empty));
        assert_eq!(wide[0].len(), 2);
        assert_eq!((wide[0][0].aid_a, wide[0][0].aid_b), (10, 11));
        assert_eq!((wide[0][1].aid_a, wide[0][1].aid_b), (10, 200));
        assert_eq!(wide[50].len(), 1);
        assert_eq!(
            (wide[50][0].aid_a, wide[50][0].aid_b),
            (
                CompactEdge::MAX_AID,
                CompactEdge::MAX_AID + CompactEdge::DELTA_MASK
            )
        );
        assert_eq!(wide[100].len(), 1);
        assert_eq!((wide[100][0].aid_a, wide[100][0].aid_b), (0, 4095));
    }

    #[test]
    fn wide_edge_fallback_and_dimension_transitions_match_compact_path() {
        // Render Tag36h11 ID 0 into a 10x10 module pattern (white border + black border + 6x6 code)
        let code = TAG36H11_CODES[0];
        let cell = 6usize;
        let tag_px = 10 * cell;
        let h = 80usize;
        let ox = 10usize;
        let oy = 10usize;

        let make_canvas = |w: usize| -> Vec<u8> {
            let mut img = vec![240u8; w * h];
            for my in 0..10 {
                for mx in 0..10 {
                    let is_white = if my == 0 || my == 9 || mx == 0 || mx == 9 {
                        true
                    } else if my == 1 || my == 8 || mx == 1 || mx == 8 {
                        false
                    } else {
                        let bit_idx = (my - 2) * 6 + (mx - 2);
                        ((code >> (35 - bit_idx)) & 1) != 0
                    };
                    let val = if is_white { 240u8 } else { 15u8 };
                    for dy in 0..cell {
                        for dx in 0..cell {
                            img[(oy + my * cell + dy) * w + (ox + mx * cell + dx)] = val;
                        }
                    }
                }
            }
            img
        };

        // w = 4096 hits exact CompactEdge::MAX_WIDTH; w = 4097 forces wide_edge_buckets path.
        let img_compact = make_canvas(CompactEdge::MAX_WIDTH);
        let img_wide = make_canvas(CompactEdge::MAX_WIDTH + 1);
        let img_small = make_canvas(tag_px + 20);

        let mut detector = AprilTag2Detector::new();
        let det_wide = detector.detect_on_gray(&img_wide, CompactEdge::MAX_WIDTH + 1, h);
        let det_compact = detector.detect_on_gray(&img_compact, CompactEdge::MAX_WIDTH, h);
        let det_tiny = detector.detect_on_gray(&[128u8; 4], 2, 2);
        let det_small = detector.detect_on_gray(&img_small, tag_px + 20, h);

        assert_eq!(det_wide.len(), 1);
        assert_eq!(det_wide[0].tag_id, 0);
        assert!(det_tiny.is_empty());
        assert_detections_bit_exact(&det_wide, &det_compact);
        assert_detections_bit_exact(&det_wide, &det_small);
        assert!(detector.scratch.row_aid_curr.iter().all(|&v| v == u32::MAX));
        assert!(detector.scratch.row_aid_next.iter().all(|&v| v == u32::MAX));

        // End-to-end mid-frame migration: force compact -> wide migration mid-tag
        // (including edges whose aid_b crosses MAX_COMPACT_AID before the migrating row)
        // and verify bit-exact parity against the pure compact path.
        let small_w = tag_px + 20;
        let mut mig_detector = AprilTag2Detector::new();
        let det_migrated = mig_detector.detect_impl_inner::<64>(&img_small, small_w, h, small_w);
        assert!(
            mig_detector.scratch.active_pixels.len() > 65,
            "test canvas must exceed forced compact limit to exercise mid-frame migration"
        );
        assert!(
            mig_detector
                .scratch
                .edge_buckets
                .iter()
                .all(Vec::is_empty),
            "compact buckets must be drained on migration"
        );
        assert!(
            mig_detector
                .scratch
                .wide_edge_buckets
                .iter()
                .any(|b| !b.is_empty()),
            "wide buckets must receive migrated and subsequent edges"
        );
        assert_detections_bit_exact(&det_small, &det_migrated);
        #[cfg(feature = "parity-probe")]
        {
            let mut compact_probe_det = AprilTag2Detector::new();
            let _ = compact_probe_det.detect_on_gray(&img_small, small_w, h);
            let p_compact = compact_probe_det.last_stage_probe.as_ref();
            let p_migrated = mig_detector.last_stage_probe.as_ref();
            assert!(p_compact.is_some() && p_migrated.is_some());
            if let (Some(pc), Some(pm)) = (p_compact, p_migrated) {
                assert_eq!(pc.edge_count, pm.edge_count);
                assert_eq!(pc.edge_hash, pm.edge_hash);
                assert_eq!(pc.edge_bucket_counts, pm.edge_bucket_counts);
                assert_eq!(pc.clusters_hash, pm.clusters_hash);
            }
        }
    }
}
