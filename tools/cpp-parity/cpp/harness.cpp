// Pure C++ (no OpenCV) harness that runs the legacy AprilTags TagDetector
// pipeline on a raw 8-bit grayscale buffer with an explicit row stride and
// emits black-box detections plus Stage 0..9 white-box summaries as JSON.
//
// This file is built against a local, read-only reference copy of the legacy
// AprilTags C++ sources selected at runtime via --cpp-ref-dir or
// APRILTAG_CPP_REF_DIR. The reference tree is never modified.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "apriltags/Edge.h"
#include "apriltags/FloatImage.h"
#include "apriltags/Quad.h"
#include "apriltags/Segment.h"
#include "apriltags/Tag36h11.h"
#include "apriltags/TagDetection.h"
#include "apriltags/TagDetector.h"
#include "apriltags/XYWeight.h"
#include "parity_probe.h"

namespace {

constexpr uint64_t kFnvOffset = 0xcbf29ce484222325ULL;
constexpr uint64_t kFnvPrime = 0x100000001b3ULL;

uint64_t hash_bytes(uint64_t hash, const unsigned char* data, size_t len) {
  for (size_t i = 0; i < len; ++i) {
    hash ^= static_cast<uint64_t>(data[i]);
    hash *= kFnvPrime;
  }
  return hash;
}

uint64_t hash_u32(uint64_t hash, uint32_t value) {
  unsigned char bytes[4] = {
      static_cast<unsigned char>(value & 0xffu),
      static_cast<unsigned char>((value >> 8) & 0xffu),
      static_cast<unsigned char>((value >> 16) & 0xffu),
      static_cast<unsigned char>((value >> 24) & 0xffu),
  };
  return hash_bytes(hash, bytes, sizeof(bytes));
}

uint64_t hash_u64(uint64_t hash, uint64_t value) {
  for (int i = 0; i < 8; ++i) {
    unsigned char byte = static_cast<unsigned char>((value >> (i * 8)) & 0xffu);
    hash = hash_bytes(hash, &byte, 1);
  }
  return hash;
}

uint64_t hash_f32(uint64_t hash, float value) {
  uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  return hash_u32(hash, bits);
}

uint32_t f32_bits(float value) {
  uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  return bits;
}

float bits_f32(uint32_t bits) {
  float value = 0.0f;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

std::string hex_u32(uint32_t value) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "0x%08x", value);
  return buf;
}

std::string hex_u64(uint64_t value) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "0x%016llx", static_cast<unsigned long long>(value));
  return buf;
}

std::string hex_code(unsigned long long value) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "0x%llx", value);
  return buf;
}

std::string json_num(double value) {
  if (!std::isfinite(value)) {
    return "null";
  }
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.9g", value);
  return buf;
}

struct DetectionRecord {
  int tag_id = 0;
  int hamming = 0;
  float corners[4][2] = {};
  float center[2] = {};
  float perimeter = 0.0f;
};

struct SegmentRecord {
  float x0 = 0.0f;
  float y0 = 0.0f;
  float x1 = 0.0f;
  float y1 = 0.0f;
  float theta = 0.0f;
  float length = 0.0f;
};

struct QuadRecord {
  float points[4][2] = {};
  float perimeter = 0.0f;
};

struct CandidateRecord {
  bool bad = false;
  unsigned long long tag_code = 0;
};

struct ProbeState {
  bool enabled = false;
  std::vector<float> fim_orig;
  std::vector<float> fim_seg;
  std::vector<uint32_t> active_indices;
  std::vector<float> active_mag;
  std::vector<float> active_theta;
  uint64_t edge_count = 0;
  std::vector<uint64_t> edge_buckets;
  uint64_t edge_hash = kFnvOffset;
  uint64_t active_clusters = 0;
  uint64_t cluster_points = 0;
  uint64_t clusters_hash = kFnvOffset;
  std::vector<SegmentRecord> segments;
  uint64_t child_links = 0;
  uint64_t child_pairs_hash = kFnvOffset;
  std::vector<QuadRecord> quads;
  std::vector<CandidateRecord> candidates;
  std::vector<int> accepted_ids;
  std::vector<DetectionRecord> final_detections;

  void reset() {
    fim_orig.clear();
    fim_seg.clear();
    active_indices.clear();
    active_mag.clear();
    active_theta.clear();
    edge_count = 0;
    edge_buckets.assign(101, 0);
    edge_hash = kFnvOffset;
    active_clusters = 0;
    cluster_points = 0;
    clusters_hash = kFnvOffset;
    segments.clear();
    child_links = 0;
    child_pairs_hash = kFnvOffset;
    quads.clear();
    candidates.clear();
    accepted_ids.clear();
    final_detections.clear();
  }
};

ProbeState g_probe;

DetectionRecord to_record(const AprilTags::TagDetection& det) {
  DetectionRecord rec;
  rec.tag_id = det.id;
  rec.hamming = det.hammingDistance;
  for (int i = 0; i < 4; ++i) {
    rec.corners[i][0] = det.p[i].first;
    rec.corners[i][1] = det.p[i].second;
  }
  rec.center[0] = det.cxy.first;
  rec.center[1] = det.cxy.second;
  rec.perimeter = det.observedPerimeter;
  return rec;
}

template <typename T>
void minmax_values(const std::vector<T>& values, uint32_t* min_bits, uint32_t* max_bits) {
  uint32_t min_value = 0;
  uint32_t max_value = 0;
  bool have_any = false;
  for (float value : values) {
    uint32_t bits = f32_bits(value);
    if (!have_any) {
      min_value = bits;
      max_value = bits;
      have_any = true;
      continue;
    }
    float current_min = bits_f32(min_value);
    float current_max = bits_f32(max_value);
    if (value < current_min || (std::isnan(value) && !std::isnan(current_min))) {
      min_value = bits;
    }
    if (value > current_max || (std::isnan(value) && !std::isnan(current_max))) {
      max_value = bits;
    }
  }
  *min_bits = have_any ? min_value : 0u;
  *max_bits = have_any ? max_value : 0u;
}

void write_detection_json(std::ostringstream& os, const DetectionRecord& rec) {
  os << "{";
  os << "\"tag_id\":" << rec.tag_id << ",";
  os << "\"hamming\":" << rec.hamming << ",";
  os << "\"perimeter_px\":" << json_num(rec.perimeter) << ",";
  os << "\"perimeter_bits\":\"" << hex_u32(f32_bits(rec.perimeter)) << "\",";
  os << "\"center\":[" << json_num(rec.center[0]) << "," << json_num(rec.center[1]) << "],";
  os << "\"center_bits\":[\"" << hex_u32(f32_bits(rec.center[0])) << "\",\""
     << hex_u32(f32_bits(rec.center[1])) << "\"],";
  os << "\"corners\":[";
  for (int i = 0; i < 4; ++i) {
    if (i != 0) os << ",";
    os << "[" << json_num(rec.corners[i][0]) << "," << json_num(rec.corners[i][1]) << "]";
  }
  os << "],\"corners_bits\":[";
  for (int i = 0; i < 4; ++i) {
    if (i != 0) os << ",";
    os << "[\"" << hex_u32(f32_bits(rec.corners[i][0])) << "\",\""
       << hex_u32(f32_bits(rec.corners[i][1])) << "\"]";
  }
  os << "]}";
}

void write_detection_list(std::ostringstream& os, const std::vector<DetectionRecord>& dets) {
  os << "[";
  for (size_t i = 0; i < dets.size(); ++i) {
    if (i != 0) os << ",";
    write_detection_json(os, dets[i]);
  }
  os << "]";
}

uint64_t hash_stage5(const std::vector<SegmentRecord>& segments) {
  uint64_t hash = kFnvOffset;
  for (const auto& seg : segments) {
    hash = hash_f32(hash, seg.x0);
    hash = hash_f32(hash, seg.y0);
    hash = hash_f32(hash, seg.x1);
    hash = hash_f32(hash, seg.y1);
    hash = hash_f32(hash, seg.theta);
    hash = hash_f32(hash, seg.length);
  }
  return hash;
}

uint64_t hash_stage7(const std::vector<QuadRecord>& quads) {
  uint64_t hash = kFnvOffset;
  for (const auto& quad : quads) {
    for (int i = 0; i < 4; ++i) {
      hash = hash_f32(hash, quad.points[i][0]);
      hash = hash_f32(hash, quad.points[i][1]);
    }
    hash = hash_f32(hash, quad.perimeter);
  }
  return hash;
}

uint64_t hash_stage8(const std::vector<CandidateRecord>& candidates) {
  uint64_t hash = kFnvOffset;
  for (const auto& candidate : candidates) {
    unsigned char bad = candidate.bad ? 1u : 0u;
    hash = hash_bytes(hash, &bad, 1);
    hash = hash_u64(hash, static_cast<uint64_t>(candidate.tag_code));
  }
  return hash;
}

void write_f32_le(std::ofstream& out, float value) {
  uint32_t bits = f32_bits(value);
  char bytes[4] = {static_cast<char>(bits & 0xffu), static_cast<char>((bits >> 8) & 0xffu),
                   static_cast<char>((bits >> 16) & 0xffu),
                   static_cast<char>((bits >> 24) & 0xffu)};
  out.write(bytes, 4);
}

void write_u32_le(std::ofstream& out, uint32_t value) {
  char bytes[4] = {static_cast<char>(value & 0xffu), static_cast<char>((value >> 8) & 0xffu),
                   static_cast<char>((value >> 16) & 0xffu),
                   static_cast<char>((value >> 24) & 0xffu)};
  out.write(bytes, 4);
}

void write_dump(const std::string& dir, const ProbeState& probe) {
  std::filesystem::create_directories(dir);
  auto open_out = [&](const std::string& name) -> std::ofstream {
    std::ofstream out(dir + "/" + name, std::ios::binary);
    if (!out) {
      throw std::runtime_error("cannot open dump file: " + name);
    }
    return out;
  };

  {
    std::ofstream out = open_out("fim_orig.bin");
    for (float v : probe.fim_orig) write_f32_le(out, v);
  }
  {
    std::ofstream out = open_out("fim_seg.bin");
    for (float v : probe.fim_seg) write_f32_le(out, v);
  }
  {
    std::ofstream out = open_out("active_indices.bin");
    for (uint32_t v : probe.active_indices) write_u32_le(out, v);
  }
  {
    std::ofstream out = open_out("active_mag.bin");
    for (float v : probe.active_mag) write_f32_le(out, v);
  }
  {
    std::ofstream out = open_out("active_theta.bin");
    for (float v : probe.active_theta) write_f32_le(out, v);
  }
  {
    std::ofstream out = open_out("segments.bin");
    for (const auto& seg : probe.segments) {
      write_f32_le(out, seg.x0);
      write_f32_le(out, seg.y0);
      write_f32_le(out, seg.x1);
      write_f32_le(out, seg.y1);
      write_f32_le(out, seg.theta);
      write_f32_le(out, seg.length);
    }
  }
  {
    std::ofstream out = open_out("quads.bin");
    for (const auto& quad : probe.quads) {
      for (int i = 0; i < 4; ++i) {
        write_f32_le(out, quad.points[i][0]);
        write_f32_le(out, quad.points[i][1]);
      }
      write_f32_le(out, quad.perimeter);
    }
  }
}

std::string build_json(int width, int height, int stride,
                       const std::vector<DetectionRecord>& detections,
                       const ProbeState& probe) {
  std::ostringstream os;
  os << "{";
  os << "\"width\":" << width << ",\"height\":" << height << ",\"stride\":" << stride << ",";
  os << "\"detections\":";
  write_detection_list(os, detections);
  os << ",\"stages\":{";

  // Stage 0
  uint32_t s0_min = 0, s0_max = 0;
  minmax_values(probe.fim_orig, &s0_min, &s0_max);
  uint64_t s0_hash = kFnvOffset;
  for (float v : probe.fim_orig) s0_hash = hash_f32(s0_hash, v);
  os << "\"stage0\":{\"hash\":\"" << hex_u64(s0_hash) << "\",";
  os << "\"min\":" << json_num(static_cast<double>(bits_f32(s0_min))) << ",";
  os << "\"max\":" << json_num(static_cast<double>(bits_f32(s0_max))) << ",";
  os << "\"min_bits\":\"" << hex_u32(s0_min) << "\",";
  os << "\"max_bits\":\"" << hex_u32(s0_max) << "\"},";

  // Stage 1
  uint32_t s1_min = 0, s1_max = 0;
  minmax_values(probe.fim_seg, &s1_min, &s1_max);
  uint64_t s1_hash = kFnvOffset;
  for (float v : probe.fim_seg) s1_hash = hash_f32(s1_hash, v);
  os << "\"stage1\":{\"hash\":\"" << hex_u64(s1_hash) << "\",";
  os << "\"min\":" << json_num(static_cast<double>(bits_f32(s1_min))) << ",";
  os << "\"max\":" << json_num(static_cast<double>(bits_f32(s1_max))) << ",";
  os << "\"min_bits\":\"" << hex_u32(s1_min) << "\",";
  os << "\"max_bits\":\"" << hex_u32(s1_max) << "\"},";

  // Stage 2
  uint64_t s2_index_hash = kFnvOffset;
  for (uint32_t v : probe.active_indices) s2_index_hash = hash_u32(s2_index_hash, v);
  uint64_t s2_mag_hash = kFnvOffset;
  for (float v : probe.active_mag) s2_mag_hash = hash_f32(s2_mag_hash, v);
  uint64_t s2_theta_hash = kFnvOffset;
  for (float v : probe.active_theta) s2_theta_hash = hash_f32(s2_theta_hash, v);
  uint32_t s2_mag_min = 0, s2_mag_max = 0, s2_theta_min = 0, s2_theta_max = 0;
  minmax_values(probe.active_mag, &s2_mag_min, &s2_mag_max);
  minmax_values(probe.active_theta, &s2_theta_min, &s2_theta_max);
  os << "\"stage2\":{";
  os << "\"active_pixels\":" << probe.active_indices.size() << ",";
  os << "\"index_hash\":\"" << hex_u64(s2_index_hash) << "\",";
  os << "\"mag_hash\":\"" << hex_u64(s2_mag_hash) << "\",";
  os << "\"theta_hash\":\"" << hex_u64(s2_theta_hash) << "\",";
  os << "\"mag_min_bits\":\"" << hex_u32(s2_mag_min) << "\",";
  os << "\"mag_max_bits\":\"" << hex_u32(s2_mag_max) << "\",";
  os << "\"theta_min_bits\":\"" << hex_u32(s2_theta_min) << "\",";
  os << "\"theta_max_bits\":\"" << hex_u32(s2_theta_max) << "\"},";

  // Stage 3
  os << "\"stage3\":{\"edges\":" << probe.edge_count << ",\"buckets\":[";
  for (size_t i = 0; i < probe.edge_buckets.size(); ++i) {
    if (i != 0) os << ",";
    os << probe.edge_buckets[i];
  }
  os << "],\"edge_hash\":\"" << hex_u64(probe.edge_hash) << "\"},";

  // Stage 4
  os << "\"stage4\":{\"active_clusters\":" << probe.active_clusters
     << ",\"cluster_points\":" << probe.cluster_points << ",\"clusters_hash\":\""
     << hex_u64(probe.clusters_hash) << "\"},";

  // Stage 5
  double sum_x0 = 0.0, sum_y0 = 0.0, sum_x1 = 0.0, sum_y1 = 0.0, sum_len = 0.0;
  for (const auto& seg : probe.segments) {
    sum_x0 += seg.x0;
    sum_y0 += seg.y0;
    sum_x1 += seg.x1;
    sum_y1 += seg.y1;
    sum_len += seg.length;
  }
  os << "\"stage5\":{\"segments\":" << probe.segments.size() << ",\"hash\":\""
     << hex_u64(hash_stage5(probe.segments)) << "\",";
  os << "\"first\":[";
  size_t first_segments = std::min<size_t>(probe.segments.size(), 8);
  for (size_t i = 0; i < first_segments; ++i) {
    const auto& seg = probe.segments[i];
    if (i != 0) os << ",";
    os << "{\"x0\":" << json_num(seg.x0) << ",\"y0\":" << json_num(seg.y0)
       << ",\"x1\":" << json_num(seg.x1) << ",\"y1\":" << json_num(seg.y1)
       << ",\"theta\":" << json_num(seg.theta) << ",\"length\":" << json_num(seg.length)
       << "}";
  }
  os << "],\"sum_x0\":" << json_num(sum_x0) << ",\"sum_y0\":" << json_num(sum_y0)
     << ",\"sum_x1\":" << json_num(sum_x1) << ",\"sum_y1\":" << json_num(sum_y1)
     << ",\"sum_length\":" << json_num(sum_len) << "},";

  // Stage 6
  os << "\"stage6\":{\"child_links\":" << probe.child_links << ",\"pairs_hash\":\""
     << hex_u64(probe.child_pairs_hash) << "\"},";

  // Stage 7
  os << "\"stage7\":{\"quads\":" << probe.quads.size() << ",\"hash\":\""
     << hex_u64(hash_stage7(probe.quads)) << "\",\"first\":[";
  size_t first_quads = std::min<size_t>(probe.quads.size(), 8);
  for (size_t i = 0; i < first_quads; ++i) {
    const auto& quad = probe.quads[i];
    if (i != 0) os << ",";
    os << "{\"points\":[";
    for (int k = 0; k < 4; ++k) {
      if (k != 0) os << ",";
      os << "[" << json_num(quad.points[k][0]) << "," << json_num(quad.points[k][1]) << "]";
    }
    os << "],\"perimeter\":" << json_num(quad.perimeter) << "}";
  }
  os << "]},";

  // Stage 8
  size_t bad_count = 0;
  for (const auto& candidate : probe.candidates) {
    if (candidate.bad) ++bad_count;
  }
  os << "\"stage8\":{\"candidates\":" << probe.candidates.size() << ",\"bad\":" << bad_count
     << ",\"tag_codes_hash\":\"" << hex_u64(hash_stage8(probe.candidates))
     << "\",\"first_tag_codes\":[";
  size_t first_codes = std::min<size_t>(probe.candidates.size(), 16);
  for (size_t i = 0; i < first_codes; ++i) {
    if (i != 0) os << ",";
    os << "\"" << hex_code(probe.candidates[i].tag_code) << "\"";
  }
  os << "],\"accepted\":" << probe.accepted_ids.size() << ",\"accepted_ids\":[";
  for (size_t i = 0; i < probe.accepted_ids.size(); ++i) {
    if (i != 0) os << ",";
    os << probe.accepted_ids[i];
  }
  os << "]},";

  // Stage 9
  std::vector<int> order;
  order.reserve(probe.final_detections.size());
  for (const auto& det : probe.final_detections) order.push_back(det.tag_id);
  os << "\"stage9\":{\"count\":" << probe.final_detections.size() << ",\"unsorted_order\":[";
  for (size_t i = 0; i < order.size(); ++i) {
    if (i != 0) os << ",";
    os << order[i];
  }
  os << "],\"returned_order\":[";
  for (size_t i = 0; i < order.size(); ++i) {
    if (i != 0) os << ",";
    os << order[i];
  }
  os << "],\"detections\":";
  write_detection_list(os, probe.final_detections);
  os << "}";

  os << "}}";
  return os.str();
}

bool parse_int_arg(const char* text, long* value) {
  char* end = nullptr;
  long parsed = std::strtol(text, &end, 10);
  if (end == text || *end != '\0') {
    return false;
  }
  *value = parsed;
  return true;
}

std::vector<unsigned char> read_input_file(const std::string& path, size_t required) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw std::runtime_error("cannot open input file: " + path);
  }
  in.seekg(0, std::ios::end);
  std::streamoff size = in.tellg();
  if (size < 0) {
    throw std::runtime_error("cannot determine input file size: " + path);
  }
  if (static_cast<size_t>(size) < required) {
    throw std::runtime_error("input buffer smaller than stride * height");
  }
  std::vector<unsigned char> data(required);
  in.seekg(0, std::ios::beg);
  if (required > 0) {
    in.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(required));
    if (!in) {
      throw std::runtime_error("failed to read input buffer");
    }
  }
  return data;
}

}  // namespace

namespace AprilTags {

void parity_probe_stage0(const FloatImage& fim_orig) {
  if (!g_probe.enabled) return;
  const auto& pixels = fim_orig.getFloatImagePixels();
  g_probe.fim_orig.assign(pixels.begin(), pixels.end());
}

void parity_probe_stage1(const FloatImage& fim_seg) {
  if (!g_probe.enabled) return;
  const auto& pixels = fim_seg.getFloatImagePixels();
  g_probe.fim_seg.assign(pixels.begin(), pixels.end());
}

void parity_probe_stage2(const FloatImage& fim_theta, const FloatImage& fim_mag) {
  if (!g_probe.enabled) return;
  const int width = fim_mag.getWidth();
  const int height = fim_mag.getHeight();
  for (int y = 0; y + 1 < height; ++y) {
    for (int x = 0; x + 1 < width; ++x) {
      const float mag = fim_mag.get(x, y);
      if (mag < Edge::minMag) continue;
      g_probe.active_indices.push_back(static_cast<uint32_t>(y * width + x));
      g_probe.active_mag.push_back(mag);
      g_probe.active_theta.push_back(fim_theta.get(x, y));
    }
  }
}

void parity_probe_stage3(const std::vector<Edge>& edges) {
  if (!g_probe.enabled) return;
  g_probe.edge_buckets.assign(101, 0);
  uint64_t hash = kFnvOffset;
  for (const auto& edge : edges) {
    hash = hash_u32(hash, static_cast<uint32_t>(edge.cost));
    hash = hash_u32(hash, static_cast<uint32_t>(edge.pixelIdxA));
    hash = hash_u32(hash, static_cast<uint32_t>(edge.pixelIdxB));
    if (edge.cost >= 0 && edge.cost <= 100) {
      g_probe.edge_buckets[static_cast<size_t>(edge.cost)] += 1;
    }
  }
  g_probe.edge_count = edges.size();
  g_probe.edge_hash = hash;
}

void parity_probe_stage4(const std::map<int, std::vector<XYWeight>>& clusters) {
  if (!g_probe.enabled) return;
  g_probe.active_clusters = clusters.size();
  g_probe.cluster_points = 0;
  uint64_t hash = kFnvOffset;
  for (const auto& entry : clusters) {
    hash = hash_u32(hash, static_cast<uint32_t>(entry.first));
    hash = hash_u32(hash, static_cast<uint32_t>(entry.second.size()));
    g_probe.cluster_points += entry.second.size();
    for (const auto& point : entry.second) {
      hash = hash_f32(hash, point.x);
      hash = hash_f32(hash, point.y);
      hash = hash_f32(hash, point.weight);
    }
  }
  g_probe.clusters_hash = hash;
}

void parity_probe_stage5(const std::vector<Segment>& segments) {
  if (!g_probe.enabled) return;
  g_probe.segments.clear();
  g_probe.segments.reserve(segments.size());
  for (const auto& seg : segments) {
    SegmentRecord rec;
    rec.x0 = seg.getX0();
    rec.y0 = seg.getY0();
    rec.x1 = seg.getX1();
    rec.y1 = seg.getY1();
    rec.theta = seg.getTheta();
    rec.length = seg.getLength();
    g_probe.segments.push_back(rec);
  }
}

void parity_probe_stage6(const std::vector<Segment>& segments) {
  if (!g_probe.enabled) return;
  uint64_t hash = kFnvOffset;
  uint64_t links = 0;
  const Segment* base = segments.empty() ? nullptr : segments.data();
  for (size_t i = 0; i < segments.size(); ++i) {
    for (const Segment* child : segments[i].children) {
      ++links;
      uint32_t child_index = 0;
      if (base != nullptr && child != nullptr) {
        child_index = static_cast<uint32_t>(child - base);
      }
      hash = hash_u32(hash, static_cast<uint32_t>(i));
      hash = hash_u32(hash, child_index);
    }
  }
  g_probe.child_links = links;
  g_probe.child_pairs_hash = hash;
}

void parity_probe_stage7(const std::vector<Quad>& quads) {
  if (!g_probe.enabled) return;
  g_probe.quads.clear();
  g_probe.quads.reserve(quads.size());
  for (const auto& quad : quads) {
    QuadRecord rec;
    for (int i = 0; i < 4; ++i) {
      rec.points[i][0] = quad.quadPoints[static_cast<size_t>(i)].first;
      rec.points[i][1] = quad.quadPoints[static_cast<size_t>(i)].second;
    }
    rec.perimeter = quad.observedPerimeter;
    g_probe.quads.push_back(rec);
  }
}

void parity_probe_stage8_code(int quad_index, bool bad, unsigned long long tag_code) {
  (void)quad_index;
  if (!g_probe.enabled) return;
  CandidateRecord rec;
  rec.bad = bad;
  rec.tag_code = tag_code;
  g_probe.candidates.push_back(rec);
}

void parity_probe_stage8_done(const std::vector<TagDetection>& detections) {
  if (!g_probe.enabled) return;
  g_probe.accepted_ids.clear();
  g_probe.accepted_ids.reserve(detections.size());
  for (const auto& det : detections) {
    g_probe.accepted_ids.push_back(det.id);
  }
}

void parity_probe_stage9(const std::vector<TagDetection>& detections) {
  if (!g_probe.enabled) return;
  g_probe.final_detections.clear();
  g_probe.final_detections.reserve(detections.size());
  for (const auto& det : detections) {
    g_probe.final_detections.push_back(to_record(det));
  }
}

}  // namespace AprilTags

int main(int argc, char** argv) {
  std::string input_path;
  std::string dump_dir;
  long width = -1;
  long height = -1;
  long stride = -1;

  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "--input" && i + 1 < argc) {
      input_path = argv[++i];
    } else if (arg == "--dump-dir" && i + 1 < argc) {
      dump_dir = argv[++i];
    } else if (arg == "--width" && i + 1 < argc) {
      if (!parse_int_arg(argv[++i], &width)) {
        std::cerr << "invalid --width\n";
        return 2;
      }
    } else if (arg == "--height" && i + 1 < argc) {
      if (!parse_int_arg(argv[++i], &height)) {
        std::cerr << "invalid --height\n";
        return 2;
      }
    } else if (arg == "--stride" && i + 1 < argc) {
      if (!parse_int_arg(argv[++i], &stride)) {
        std::cerr << "invalid --stride\n";
        return 2;
      }
    } else {
      std::cerr << "unknown or incomplete argument: " << arg << "\n";
      return 2;
    }
  }

  if (input_path.empty() || width <= 0 || height <= 0 || stride < width) {
    std::cerr << "usage: harness --input PATH --width W --height H --stride S "
                 "[--dump-dir DIR]\n";
    return 2;
  }

  try {
    const size_t required = static_cast<size_t>(stride) * static_cast<size_t>(height);
    std::vector<unsigned char> raw = read_input_file(input_path, required);

    cv::Mat image;
    image.cols = static_cast<int>(width);
    image.rows = static_cast<int>(height);
    image.data = raw.data();
    image.stride = static_cast<int>(stride);

    AprilTags::TagDetector detector(AprilTags::tagCodes36h11, 1);
    g_probe.reset();
    g_probe.enabled = true;
    std::vector<AprilTags::TagDetection> detections = detector.extractTags(image);
    g_probe.enabled = false;

    std::vector<DetectionRecord> records;
    records.reserve(detections.size());
    for (const auto& det : detections) {
      records.push_back(to_record(det));
    }

    if (!dump_dir.empty()) {
      write_dump(dump_dir, g_probe);
    }

    std::cout << build_json(static_cast<int>(width), static_cast<int>(height),
                            static_cast<int>(stride), records, g_probe)
              << "\n";
  } catch (const std::exception& err) {
    std::cerr << "harness error: " << err.what() << "\n";
    return 1;
  }
  return 0;
}
