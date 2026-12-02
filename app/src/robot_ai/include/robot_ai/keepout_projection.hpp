// keepout_projection.hpp -- pure geometry and depth-window sampling helpers
// shared between the obstacle publisher node and host behavioral tests.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace robot_ai {

struct DepthPixel {
  int u;
  int v;
};

struct Point3D {
  float x;
  float y;
  float z;
};

inline DepthPixel project_color_to_depth_pixel(
    float cx, float cy,
    int color_w, int color_h,
    int depth_w, int depth_h,
    int baseline_offset_px)
{
  if (color_w <= 0 || color_h <= 0 || depth_w <= 0 || depth_h <= 0 ||
      !std::isfinite(cx) || !std::isfinite(cy)) {
    return {0, 0};
  }

  const float sx = static_cast<float>(depth_w) / static_cast<float>(color_w);
  const float sy = static_cast<float>(depth_h) / static_cast<float>(color_h);
  const double u_rounded = std::round(static_cast<double>(cx * sx)) +
                           static_cast<double>(baseline_offset_px);
  const double v_rounded = std::round(static_cast<double>(cy * sy));

  const int u_max = depth_w - 1;
  const int v_max = depth_h - 1;
  const int u0 = (u_rounded <= 0.0) ? 0
      : ((u_rounded >= static_cast<double>(u_max)) ? u_max : static_cast<int>(u_rounded));
  const int v0 = (v_rounded <= 0.0) ? 0
      : ((v_rounded >= static_cast<double>(v_max)) ? v_max : static_cast<int>(v_rounded));
  return {u0, v0};
}

inline float sample_depth_window_m(
    const uint16_t* depth_data, size_t depth_elems,
    int depth_w, int depth_h,
    float cx, float cy,
    int color_w, int color_h,
    int baseline_offset_px,
    float fallback_dist_m = 1.0f)
{
  if (!depth_data || depth_w <= 0 || depth_h <= 0 || color_w <= 0 || color_h <= 0 ||
      !std::isfinite(cx) || !std::isfinite(cy)) {
    return fallback_dist_m;
  }

  const size_t w = static_cast<size_t>(depth_w);
  const size_t h = static_cast<size_t>(depth_h);
  if (w > std::numeric_limits<size_t>::max() / h || depth_elems < w * h) {
    return fallback_dist_m;
  }

  const DepthPixel center = project_color_to_depth_pixel(
      cx, cy, color_w, color_h, depth_w, depth_h, baseline_offset_px);

  uint16_t samples[625];
  int ns = 0;
  for (int dv = -12; dv <= 12; ++dv) {
    for (int du = -12; du <= 12; ++du) {
      const int u = std::clamp(center.u + du, 0, depth_w - 1);
      const int v = std::clamp(center.v + dv, 0, depth_h - 1);
      const uint16_t raw = depth_data[static_cast<size_t>(v) * w + static_cast<size_t>(u)];
      if (raw > 0 && raw < 10000) {
        samples[ns++] = raw;
      }
    }
  }

  if (ns >= 5) {
    std::sort(samples, samples + ns);
    return static_cast<float>(samples[0]) * 0.001f;
  }
  if (ns > 0) {
    return static_cast<float>(samples[0]) * 0.001f;
  }
  return fallback_dist_m;
}

inline Point3D backproject_color_pixel(
    float cx, float cy, float dist_m,
    int color_w, int color_h,
    float fx_val, float fy_val,
    float cx_val, float cy_val)
{
  const float fx = (fx_val > 0.0f) ? fx_val : 570.34f;
  const float fy = (fy_val > 0.0f) ? fy_val : 570.34f;
  const float px = (cx_val >= 0.0f) ? cx_val
      : ((color_w > 0) ? (static_cast<float>(color_w) * 0.5f) : 320.0f);
  const float py = (cy_val >= 0.0f) ? cy_val
      : ((color_h > 0) ? (static_cast<float>(color_h) * 0.5f) : 240.0f);
  return {
      (cx - px) * dist_m / fx,
      (cy - py) * dist_m / fy,
      dist_m
  };
}

}  // namespace robot_ai
