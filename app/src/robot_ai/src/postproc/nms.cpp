// nms.cpp -- per-class greedy suppression.
//
// Split out of yolo_postprocess.cpp. Greedy by descending score, per class: two
// detections of different classes never suppress each other, matching the
// previous single-file pass.

#include "decode.hpp"

#include <algorithm>

namespace robot_ai {
namespace detail {

static float calc_iou(const float* a, const float* b) {
  float xx1 = std::max(a[0], b[0]);
  float yy1 = std::max(a[1], b[1]);
  float xx2 = std::min(a[0] + a[2], b[0] + b[2]);
  float yy2 = std::min(a[1] + a[3], b[1] + b[3]);
  float iw  = std::max(0.0f, xx2 - xx1);
  float ih  = std::max(0.0f, yy2 - yy1);
  float i   = iw * ih;
  float u   = a[2] * a[3] + b[2] * b[3] - i;
  return (u > 0.0f) ? i / u : 0.0f;
}

// ── Per-class NMS with score sorting ─────────────────────────────
void nms_per_class(const std::vector<float>& boxes,
                          const std::vector<float>& scores,
                          const std::vector<int>&   class_ids,
                          int total,
                          float nms_threshold,
                          std::vector<Detection>& out) {
  std::vector<int> idx(total);
  for (int i = 0; i < total; i++) idx[i] = i;
  std::sort(idx.begin(), idx.end(), [&](int a, int b) {
    return scores[a] > scores[b];
  });

  std::vector<bool> suppressed(total, false);

  for (int i = 0; i < total; i++) {
    int p = idx[i];
    if (suppressed[p]) continue;

    out.push_back({boxes[p*4+0], boxes[p*4+1], boxes[p*4+0] + boxes[p*4+2],
                   boxes[p*4+1] + boxes[p*4+3], class_ids[p], scores[p]});

    for (int j = i + 1; j < total; j++) {
      int q = idx[j];
      if (suppressed[q]) continue;
      if (class_ids[q] != class_ids[p]) continue;
      if (calc_iou(&boxes[p * 4], &boxes[q * 4]) > nms_threshold)
        suppressed[q] = true;
    }
  }
}
}  // namespace detail
}  // namespace robot_ai
