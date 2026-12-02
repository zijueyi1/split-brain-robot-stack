// yolo_postprocess.cpp — YOLOv8 detection decode entry point.
// Matches rknn_model_zoo-2.3.0 optimized ONNX output format.
//
// This file is the orchestration only: work out the three scales from
// output_dims, run each through decode.cpp, suppress in nms.cpp, then scale the
// surviving boxes from model space back to image space. The two halves it calls
// used to live here as file-static helpers.
#include "robot_ai/yolo_postprocess.hpp"

#include "decode.hpp"

#include <vector>

namespace robot_ai {

// ── Public entry point ────────────────────────────────────────────
std::vector<Detection> yolo_postprocess(
    float* const* output_bufs,
    const int*    output_dims,
    bool          is_quant,
    const int32_t* deq_zp,
    const float*   deq_scale,
    int model_w, int model_h,
    int img_w, int img_h,
    float conf_threshold,
    float nms_threshold)
{
  (void)is_quant;
  (void)deq_zp;
  (void)deq_scale;

  const int n_output    = 9;
  const int n_branches  = 3;
  const int out_per_br  = n_output / n_branches;

  // dfl_len from first box tensor: dims[1] = 64 → 64/4 = 16
  int dfl_len = output_dims[0 * 4 + 1] / 4;

  std::vector<float> all_boxes, all_scores;
  std::vector<int>   all_classes;

  for (int b = 0; b < n_branches; b++) {
    int box_idx   = b * out_per_br;
    int score_idx = b * out_per_br + 1;
    int sum_idx   = b * out_per_br + 2;

    int grid_h = output_dims[box_idx * 4 + 2];
    int grid_w = output_dims[box_idx * 4 + 3];
    int stride = model_h / grid_h;

    float* box_tensor   = output_bufs[box_idx];
    float* score_tensor = output_bufs[score_idx];
    float* sum_tensor   = (out_per_br >= 3) ? output_bufs[sum_idx] : nullptr;

    detail::process_branch_fp32(box_tensor, score_tensor, sum_tensor,
                        grid_h, grid_w, stride, dfl_len, conf_threshold,
                        all_boxes, all_scores, all_classes);
  }

  int total = static_cast<int>(all_classes.size());
  std::vector<Detection> results;

  if (total > 0) {
    detail::nms_per_class(all_boxes, all_scores, all_classes, total, nms_threshold, results);

    float sx = static_cast<float>(img_w) / static_cast<float>(model_w);
    float sy = static_cast<float>(img_h) / static_cast<float>(model_h);
    for (auto& d : results) {
      d.x1 *= sx; d.y1 *= sy;
      d.x2 *= sx; d.y2 *= sy;
    }
  }
  return results;
}

}  // namespace robot_ai
