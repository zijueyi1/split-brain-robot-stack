#include "decode.hpp"
#include "robot_ai/keepout_projection.hpp"
#include "robot_ai/yolo_postprocess.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <vector>

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond) do { \
  ++g_checks; \
  if (!(cond)) { \
    std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    ++g_failures; \
  } \
} while (0)

static void test_decode_dfl_bounds() {
  std::vector<float> boxes;
  std::vector<float> scores;
  std::vector<int> class_ids;

  std::vector<float> box_buf(128, 0.0f);
  std::vector<float> score_buf(80, 0.0f);
  std::vector<float> sum_buf(1, 0.9f);
  score_buf[0] = 0.9f;

  /* Null tensor pointers and invalid grid sizes must fail closed returning 0. */
  CHECK(robot_ai::detail::process_branch_fp32(
      nullptr, score_buf.data(), sum_buf.data(), 1, 1, 8, 16, 0.5f,
      boxes, scores, class_ids) == 0);
  CHECK(robot_ai::detail::process_branch_fp32(
      box_buf.data(), nullptr, sum_buf.data(), 1, 1, 8, 16, 0.5f,
      boxes, scores, class_ids) == 0);
  CHECK(robot_ai::detail::process_branch_fp32(
      box_buf.data(), score_buf.data(), sum_buf.data(), 0, 1, 8, 16, 0.5f,
      boxes, scores, class_ids) == 0);
  CHECK(robot_ai::detail::process_branch_fp32(
      box_buf.data(), score_buf.data(), sum_buf.data(), 1, -1, 8, 16, 0.5f,
      boxes, scores, class_ids) == 0);

  /* DFL length bounds: <= 0 or > 16 (e.g. 0, 17, 32) must return 0 with no stack overflow. */
  const int bad_dfl[] = { -1, 0, 17, 32 };
  for (int dfl_len : bad_dfl) {
    CHECK(robot_ai::detail::process_branch_fp32(
        box_buf.data(), score_buf.data(), sum_buf.data(), 1, 1, 8, dfl_len, 0.5f,
        boxes, scores, class_ids) == 0);
  }
  CHECK(boxes.empty() && scores.empty() && class_ids.empty());

  /* Extreme negative logits produce exp_sum == 0.0f: compute_dfl must yield 0.0f (no NaN). */
  std::vector<float> neg_box(64, -1000.0f);
  int valid = robot_ai::detail::process_branch_fp32(
      neg_box.data(), score_buf.data(), sum_buf.data(), 1, 1, 8, 16, 0.5f,
      boxes, scores, class_ids);
  CHECK(valid == 1);
  CHECK(boxes.size() == 4u);
  for (float v : boxes) {
    CHECK(std::isfinite(v));
  }
  /* With box[0..3] == 0, x1=y1=4, w=h=0. */
  CHECK(std::fabs(boxes[0] - 4.0f) < 1e-5f);
  CHECK(std::fabs(boxes[1] - 4.0f) < 1e-5f);
  CHECK(std::fabs(boxes[2]) < 1e-5f);
  CHECK(std::fabs(boxes[3]) < 1e-5f);

  /* 2-output-per-branch path (score_sum == nullptr) must still decode valid detections. */
  boxes.clear();
  scores.clear();
  class_ids.clear();
  std::fill(neg_box.begin(), neg_box.end(), 0.0f);
  valid = robot_ai::detail::process_branch_fp32(
      neg_box.data(), score_buf.data(), nullptr, 1, 1, 8, 16, 0.5f,
      boxes, scores, class_ids);
  CHECK(valid == 1);
  CHECK(class_ids.size() == 1u && class_ids[0] == 0);
  /* Uniform DFL logits give expectation (0 + ... + 15) / 16 = 7.5 -> width = 15 * 8 = 120. */
  CHECK(std::fabs(boxes[2] - 120.0f) < 1e-3f);
  CHECK(std::fabs(boxes[3] - 120.0f) < 1e-3f);
}

static void test_yolo_postprocess_e2e_and_nms() {
  /* Build 3-branch output layout (80x80, 40x40, 20x20) with dfl_len=16. */
  const int gh[3] = {80, 40, 20};
  std::vector<std::vector<float>> bufs(9);
  int dims[9 * 4] = {};
  for (int b = 0; b < 3; ++b) {
    const int gl = gh[b] * gh[b];
    bufs[static_cast<size_t>(b * 3 + 0)].assign(static_cast<size_t>(64 * gl), 0.0f);
    bufs[static_cast<size_t>(b * 3 + 1)].assign(static_cast<size_t>(80 * gl), 0.0f);
    bufs[static_cast<size_t>(b * 3 + 2)].assign(static_cast<size_t>(gl), 0.0f);

    dims[(b * 3 + 0) * 4 + 0] = 1;
    dims[(b * 3 + 0) * 4 + 1] = 64;
    dims[(b * 3 + 0) * 4 + 2] = gh[b];
    dims[(b * 3 + 0) * 4 + 3] = gh[b];

    dims[(b * 3 + 1) * 4 + 0] = 1;
    dims[(b * 3 + 1) * 4 + 1] = 80;
    dims[(b * 3 + 1) * 4 + 2] = gh[b];
    dims[(b * 3 + 1) * 4 + 3] = gh[b];

    dims[(b * 3 + 2) * 4 + 0] = 1;
    dims[(b * 3 + 2) * 4 + 1] = 1;
    dims[(b * 3 + 2) * 4 + 2] = gh[b];
    dims[(b * 3 + 2) * 4 + 3] = gh[b];
  }

  /* Branch 0 (80x80, stride=8): two overlapping class-0 candidates + one class-1 candidate. */
  const int gl0 = 80 * 80;
  const int cell_a = 10 * 80 + 10;
  const int cell_b = 10 * 80 + 11;
  bufs[1][static_cast<size_t>(cell_a + 0 * gl0)] = 0.90f;
  bufs[2][static_cast<size_t>(cell_a)] = 0.90f;
  bufs[1][static_cast<size_t>(cell_b + 0 * gl0)] = 0.70f;
  bufs[1][static_cast<size_t>(cell_b + 1 * gl0)] = 0.80f;
  bufs[2][static_cast<size_t>(cell_b)] = 0.80f;

  float* ptrs[9] = {};
  for (int i = 0; i < 9; ++i) {
    ptrs[i] = bufs[static_cast<size_t>(i)].data();
  }

  auto dets = robot_ai::yolo_postprocess(
      ptrs, dims, false, nullptr, nullptr,
      640, 640, 1280, 720, 0.5f, 0.45f);
  CHECK(dets.size() == 2u);
  if (dets.size() == 2u) {
    CHECK(dets[0].class_id == 0 && std::fabs(dets[0].confidence - 0.90f) < 1e-5f);
    CHECK(dets[1].class_id == 1 && std::fabs(dets[1].confidence - 0.80f) < 1e-5f);
    /* Model 640x640 -> 1280x720 scaling check. */
    CHECK(std::fabs((dets[0].x2 - dets[0].x1) - 120.0f * 2.0f) < 1e-2f);
    CHECK(std::fabs((dets[0].y2 - dets[0].y1) - 120.0f * (720.0f / 640.0f)) < 1e-2f);
  }

  /* End-to-end dfl_len=32 (dims[1]=128) and dfl_len=17 (dims[1]=68) must be rejected safely. */
  dims[1] = 128;
  auto dets_32 = robot_ai::yolo_postprocess(
      ptrs, dims, false, nullptr, nullptr, 640, 640, 1280, 720, 0.5f, 0.45f);
  CHECK(dets_32.empty());

  dims[1] = 68;
  auto dets_17 = robot_ai::yolo_postprocess(
      ptrs, dims, false, nullptr, nullptr, 640, 640, 1280, 720, 0.5f, 0.45f);
  CHECK(dets_17.empty());
}

static void test_keepout_projection() {
  /* 1280x720 color mapped onto 640x480 depth with +12 px depth-space baseline offset. */
  const int color_w = 1280;
  const int color_h = 720;
  const int depth_w = 640;
  const int depth_h = 480;

  const auto mid = robot_ai::project_color_to_depth_pixel(
      640.0f, 360.0f, color_w, color_h, depth_w, depth_h, 12);
  CHECK(mid.u == 332 && mid.v == 240);

  const auto origin = robot_ai::project_color_to_depth_pixel(
      0.0f, 0.0f, color_w, color_h, depth_w, depth_h, 12);
  CHECK(origin.u == 12 && origin.v == 0);

  const auto neg_off = robot_ai::project_color_to_depth_pixel(
      0.0f, 0.0f, color_w, color_h, depth_w, depth_h, -20);
  CHECK(neg_off.u == 0 && neg_off.v == 0);

  const auto br = robot_ai::project_color_to_depth_pixel(
      1279.0f, 719.0f, color_w, color_h, depth_w, depth_h, 12);
  CHECK(br.u == depth_w - 1 && br.v == depth_h - 1);

  /* Out-of-range coordinates (negative, past right/bottom, huge finite, NaN). */
  const auto oob_neg = robot_ai::project_color_to_depth_pixel(
      -200.0f, -150.0f, color_w, color_h, depth_w, depth_h, 12);
  CHECK(oob_neg.u == 0 && oob_neg.v == 0);

  const auto oob_pos = robot_ai::project_color_to_depth_pixel(
      2500.0f, 1500.0f, color_w, color_h, depth_w, depth_h, 12);
  CHECK(oob_pos.u == depth_w - 1 && oob_pos.v == depth_h - 1);

  const auto oob_huge = robot_ai::project_color_to_depth_pixel(
      1e20f, -1e20f, color_w, color_h, depth_w, depth_h, 12);
  CHECK(oob_huge.u == depth_w - 1 && oob_huge.v == 0);

  const auto bad_nan = robot_ai::project_color_to_depth_pixel(
      std::numeric_limits<float>::quiet_NaN(), 360.0f, color_w, color_h, depth_w, depth_h, 12);
  CHECK(bad_nan.u == 0 && bad_nan.v == 0);

  const auto bad_dim = robot_ai::project_color_to_depth_pixel(
      100.0f, 100.0f, 0, color_h, depth_w, depth_h, 12);
  CHECK(bad_dim.u == 0 && bad_dim.v == 0);

  /* Depth sampling across 640x480 depth buffer driven from 1280x720 color coordinates. */
  std::vector<uint16_t> depth(static_cast<size_t>(depth_w * depth_h), 0U);
  for (int dv = -2; dv <= 2; ++dv) {
    for (int du = -2; du <= 2; ++du) {
      depth[static_cast<size_t>((240 + dv) * depth_w + (332 + du))] = 2500U;
    }
  }
  depth[static_cast<size_t>(240 * depth_w + 335)] = 1850U; /* minimum valid sample in window */
  depth[static_cast<size_t>(240 * depth_w + 336)] = 10000U; /* >= 10000 must be ignored */
  /* Plant an out-of-window spike at 640x480 if baseline offset were skipped (at u=320). */
  depth[static_cast<size_t>(240 * depth_w + 318)] = 400U;

  const float dist = robot_ai::sample_depth_window_m(
      depth.data(), depth.size(), depth_w, depth_h,
      640.0f, 360.0f, color_w, color_h, 12, 1.0f);
  CHECK(std::fabs(dist - 1.85f) < 1e-5f);

  /* Boundary clamping on out-of-range color coords must stay within 640x480 under ASAN. */
  depth[static_cast<size_t>(479 * depth_w + 639)] = 3200U;
  const float edge_dist = robot_ai::sample_depth_window_m(
      depth.data(), depth.size(), depth_w, depth_h,
      2000.0f, 1200.0f, color_w, color_h, 12, 1.0f);
  CHECK(std::fabs(edge_dist - 3.2f) < 1e-5f);

  /* Truncated depth buffer must fall back safely without reading out of bounds. */
  const float trunc_dist = robot_ai::sample_depth_window_m(
      depth.data(), depth.size() - 1u, depth_w, depth_h,
      640.0f, 360.0f, color_w, color_h, 12, 1.0f);
  CHECK(std::fabs(trunc_dist - 1.0f) < 1e-5f);

  /* Back-projection uses CameraInfo intrinsics or color_w/2 fallback center. */
  const auto pt = robot_ai::backproject_color_pixel(
      960.0f, 360.0f, 2.0f, color_w, color_h, 800.0f, 800.0f, -1.0f, -1.0f);
  CHECK(std::fabs(pt.x - (320.0f * 2.0f / 800.0f)) < 1e-5f);
  CHECK(std::fabs(pt.y - 0.0f) < 1e-5f);
  CHECK(std::fabs(pt.z - 2.0f) < 1e-5f);
}

int main() {
  test_decode_dfl_bounds();
  test_yolo_postprocess_e2e_and_nms();
  test_keepout_projection();

  std::printf("test_robot_ai: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures ? 1 : 0;
}
