// decode.cpp -- one pyramid level: gate by score, DFL, place the box.
//
// Split out of yolo_postprocess.cpp. Everything here works on a single output
// tensor triple of the RKNN result (box / class scores / score_sum) and knows
// nothing about the other two scales, the image size, or suppression.

#include "decode.hpp"

#include <array>
#include <cmath>
#include <cstddef>

namespace robot_ai {
namespace detail {

static constexpr int kClasses        = 80;
static constexpr int kMaxDflChannels = 64;

// ── DFL (Distribution Focal Loss) on CPU ────────────────────────
static void compute_dfl(const float* tensor, int dfl_len, float box[4]) {
  for (int b = 0; b < 4; b++) {
    float exp_sum = 0.0f;
    float acc_sum = 0.0f;
    for (int i = 0; i < dfl_len; i++) {
      float e = std::exp(tensor[i + b * dfl_len]);
      exp_sum += e;
      acc_sum += e * static_cast<float>(i);
    }
    box[b] = (exp_sum > 0.0f) ? (acc_sum / exp_sum) : 0.0f;
  }
}

static inline int clamp_i(float v, int lo, int hi) {
  int iv = static_cast<int>(v);
  return iv < lo ? lo : (iv > hi ? hi : iv);
}

// ── Process one branch (one scale) ───────────────────────────────
int process_branch_fp32(
    const float* box_tensor,     // [1, 64, H, W]  NCHW
    const float* score_tensor,   // [1, 80, H, W]  NCHW
    const float* score_sum,      // [1, 1,  H, W]  NCHW  (nullptr if only 2 oups/branch)
    int grid_h, int grid_w,
    int stride, int dfl_len,
    float conf_threshold,
    std::vector<float>& boxes,
    std::vector<float>& scores,
    std::vector<int>&   class_ids)
{
  if (!box_tensor || !score_tensor || grid_h <= 0 || grid_w <= 0 ||
      dfl_len <= 0 || dfl_len > kMaxDflChannels / 4) {
    return 0;
  }

  int valid = 0;
  int grid_len = grid_h * grid_w;

  for (int gy = 0; gy < grid_h; gy++) {
    for (int gx = 0; gx < grid_w; gx++) {
      int offset = gy * grid_w + gx;

      // Quick reject via score_sum
      if (score_sum && score_sum[offset] < conf_threshold)
        continue;

      // Find max class
      float max_score = 0.0f;
      int   max_cls   = -1;
      for (int c = 0; c < kClasses; c++) {
        float s = score_tensor[offset + c * grid_len];
        if (s > conf_threshold && s > max_score) {
          max_score = s;
          max_cls   = c;
        }
      }
      if (max_cls < 0) continue;

      // DFL + decode box
      std::array<float, kMaxDflChannels> before_dfl{};
      for (int k = 0; k < 4 * dfl_len; k++)
        before_dfl[static_cast<size_t>(k)] = box_tensor[offset + k * grid_len];

      float box[4];
      compute_dfl(before_dfl.data(), dfl_len, box);

      float x1 = (-box[0] + static_cast<float>(gx) + 0.5f) * static_cast<float>(stride);
      float y1 = (-box[1] + static_cast<float>(gy) + 0.5f) * static_cast<float>(stride);
      float x2 = ( box[2] + static_cast<float>(gx) + 0.5f) * static_cast<float>(stride);
      float y2 = ( box[3] + static_cast<float>(gy) + 0.5f) * static_cast<float>(stride);

      boxes.push_back(x1);
      boxes.push_back(y1);
      boxes.push_back(x2 - x1);
      boxes.push_back(y2 - y1);
      scores.push_back(max_score);
      class_ids.push_back(max_cls);
      valid++;
    }
  }
  return valid;
}

// ── IoU for NMS ──────────────────────────────────────────────────
}  // namespace detail
}  // namespace robot_ai
