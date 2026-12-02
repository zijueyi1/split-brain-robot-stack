// decode.hpp — internal interface shared by the post-processing units.
//
// Not installed and not part of the package API: yolo_postprocess.hpp stays the
// only public header. These are the two halves of the decode that used to sit
// as file-static functions above the entry point in one 200-line translation
// unit, split so that the box maths and the suppression pass can be read (and
// changed) without scrolling past each other.
#pragma once

#include <cstdint>
#include <vector>

#include "robot_ai/yolo_postprocess.hpp"

namespace robot_ai {
namespace detail {

// One pyramid level: score threshold gates the cell, DFL turns the 4x16
// distribution into (cx, cy, w, h) in grid units, then it is scaled to pixels.
int process_branch_fp32(
    const float* box_tensor,     // [1, 64, H, W]  NCHW
    const float* score_tensor,   // [1, 80, H, W]  NCHW
    const float* score_sum,      // [1, 1,  H, W]  NCHW (nullptr if only 2 oups/branch)
    int grid_h, int grid_w,
    int stride, int dfl_len,
    float conf_threshold,
    std::vector<float>& boxes,   // out: x, y, w, h per candidate
    std::vector<float>& scores,  // out: best class score per candidate
    std::vector<int>&   class_ids);

// Greedy per-class suppression, boxes already in pixels.
void nms_per_class(const std::vector<float>& boxes,
                   const std::vector<float>& scores,
                   const std::vector<int>&   class_ids,
                   int total,
                   float nms_threshold,
                   std::vector<Detection>& out);

}  // namespace detail
}  // namespace robot_ai
