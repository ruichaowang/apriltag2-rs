#ifndef CPP_PARITY_PROBE_H
#define CPP_PARITY_PROBE_H

#include <map>
#include <vector>

#include "apriltags/Edge.h"
#include "apriltags/FloatImage.h"
#include "apriltags/Quad.h"
#include "apriltags/Segment.h"
#include "apriltags/TagDetection.h"
#include "apriltags/XYWeight.h"

namespace AprilTags {

// Stage 0: normalized grayscale image.
void parity_probe_stage0(const FloatImage& fim_orig);

// Stage 1: Gaussian-blurred segmentation image.
void parity_probe_stage1(const FloatImage& fim_seg);

// Stage 2: gradient direction and magnitude.
void parity_probe_stage2(const FloatImage& fim_theta, const FloatImage& fim_mag);

// Stage 3/4: edges after stable cost sort and active clusters.
void parity_probe_stage3(const std::vector<Edge>& edges);
void parity_probe_stage4(const std::map<int, std::vector<XYWeight>>& clusters);

// Stage 5: fitted line segments.
void parity_probe_stage5(const std::vector<Segment>& segments);

// Stage 6: parent/child segment links built with the spatial gridder.
void parity_probe_stage6(const std::vector<Segment>& segments);

// Stage 7: candidate quads found by the 4-segment loop search.
void parity_probe_stage7(const std::vector<Quad>& quads);

// Stage 8: observed tag codes before decoding and accepted detections.
void parity_probe_stage8_code(int quad_index, bool bad, unsigned long long tag_code);
void parity_probe_stage8_done(const std::vector<TagDetection>& detections);

// Stage 9: final deduplicated detections in C++ output order.
void parity_probe_stage9(const std::vector<TagDetection>& detections);

}  // namespace AprilTags

#endif  // CPP_PARITY_PROBE_H
