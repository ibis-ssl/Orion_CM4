// このファイルは path_follower.h の実装を担当する。
// transport 非依存を保つため、標準の数値・メモリヘッダのみを使用する。

#include "path_follower.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace orion
{
namespace
{

constexpr float kMinSegmentLengthM = 0.05f;
constexpr float kSegmentTieMarginM = 0.02f;
constexpr uint64_t kPathResetGapMs = 30;
constexpr uint64_t kStopPointTimeoutMs = 500;
constexpr float kStopPointSpeedThresholdMps = 0.10f;
constexpr float kPi = 3.14159265358979323846f;

bool isImplausible(float v) { return !(std::fabs(v) < kImplausibleMagnitude); }

float dist2(const float a[2], const float b[2])
{
  return std::hypot(b[0] - a[0], b[1] - a[1]);
}

void projectOntoSegment(
  const float p[2], const float a[2], const float b[2], float out_proj[2], float * out_dist, float * out_s)
{
  const float dx = b[0] - a[0];
  const float dy = b[1] - a[1];
  const float len2 = dx * dx + dy * dy;
  if (len2 < 1e-10f) {
    out_proj[0] = a[0];
    out_proj[1] = a[1];
    *out_dist = dist2(p, a);
    *out_s = 0.f;
    return;
  }
  const float t = std::clamp(((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2, 0.f, 1.f);
  out_proj[0] = a[0] + t * dx;
  out_proj[1] = a[1] + t * dy;
  *out_dist = dist2(p, out_proj);
  *out_s = t * std::sqrt(len2);
}

bool isStopPoint(const PathCommand & cmd, uint8_t idx)
{
  return idx > 0 && idx + 1 < cmd.vertex_count && cmd.vertex_tol[idx] <= 0.f;
}

float computeVertexSpeedLimit(
  const PathCommand & cmd,
  uint8_t idx,
  const PathFollowerState & state,
  const PositionControllerConfig & config)
{
  if (idx + 1 >= cmd.vertex_count) {
    return std::max(0.f, cmd.end_speed);
  }
  if (idx == 0) {
    return 1e6f;
  }
  if (cmd.vertex_tol[idx] <= 0.f) {
    return 0.f;
  }

  float prev_dx = cmd.vertices[idx][0] - cmd.vertices[idx - 1][0];
  float prev_dy = cmd.vertices[idx][1] - cmd.vertices[idx - 1][1];
  float prev_len = std::hypot(prev_dx, prev_dy);
  // 頂点 1 の進入方向は雑音対策として保持している直前区間方向を優先する
  if (idx == 1 && state.has_prev_dir) {
    prev_dx = state.prev_dir[0];
    prev_dy = state.prev_dir[1];
    prev_len = std::hypot(prev_dx, prev_dy);
  }

  const float next_dx = cmd.vertices[idx + 1][0] - cmd.vertices[idx][0];
  const float next_dy = cmd.vertices[idx + 1][1] - cmd.vertices[idx][1];
  const float next_len = std::hypot(next_dx, next_dy);
  if (prev_len < 1e-4f || next_len < 1e-4f) {
    return 1e6f;
  }

  const float cos_phi = std::clamp((prev_dx * next_dx + prev_dy * next_dy) / (prev_len * next_len), -1.f, 1.f);
  const float phi = std::acos(cos_phi);
  if (phi < kPi / 180.f) {
    return 1e6f;
  }
  if (phi > 170.f * kPi / 180.f) {
    return 0.f;
  }

  const float half_phi = 0.5f * phi;
  const float cos_half = std::cos(half_phi);
  const float tan_half = std::tan(half_phi);
  // 区間 0 (機体->頂点 1) は L_i から外す
  const float ref_len = (idx == 1) ? next_len : std::min(prev_len, next_len);
  const float r_tol = (1.f - cos_half > 1e-6f) ? (cmd.vertex_tol[idx] * cos_half / (1.f - cos_half)) : 1e6f;
  const float r_seg = (tan_half > 1e-6f) ? (ref_len / (2.f * tan_half)) : 1e6f;
  const float radius = std::max(0.f, std::min(r_tol, r_seg));
  const float lat_acc = std::max(0.1f, config.lateral_acceleration);
  return std::sqrt(lat_acc * radius);
}

float computeBrakingLimitFromArc(
  const PathCommand & cmd,
  uint8_t start_seg,
  float s_in_seg,
  float base_limit,
  const PathFollowerState & state,
  const PositionControllerConfig & config,
  bool * out_corner_limited)
{
  float limit = std::max(0.f, base_limit);
  const float decel = std::max(0.1f, config.path_deceleration);
  const float seg_len = dist2(cmd.vertices[start_seg], cmd.vertices[start_seg + 1]);
  float dist_along = std::max(0.f, seg_len - s_in_seg);

  for (uint8_t v = start_seg + 1; v < cmd.vertex_count; ++v) {
    const float v_i = computeVertexSpeedLimit(cmd, v, state, config);
    if (v_i < base_limit) {
      const float v_braking = std::sqrt(v_i * v_i + 2.f * decel * dist_along);
      if (v_braking < limit) {
        limit = v_braking;
        if (out_corner_limited != nullptr && v + 1 < cmd.vertex_count) {
          *out_corner_limited = true;
        }
      }
    }
    if (v + 1 < cmd.vertex_count) {
      dist_along += dist2(cmd.vertices[v], cmd.vertices[v + 1]);
    }
  }
  return limit;
}

}  // namespace

void resetPathFollowerState(PathFollowerState * state)
{
  if (state == nullptr) return;
  *state = PathFollowerState();
}

PathFollowerOutput evaluatePathFollower(
  const PathCommand & path_cmd,
  const float current_pos[2],
  float base_linear_vel_limit,
  const PositionControllerConfig & config,
  uint64_t now_ms,
  bool is_mode4,
  bool last_at_target,
  const float measured_velocity[2],
  PathFollowerState * state)
{
  PathFollowerOutput out;
  out.linear_velocity_limit = std::max(0.f, base_linear_vel_limit);

  if (!is_mode4 || !path_cmd.valid) {
    if (state != nullptr && (!is_mode4 || (now_ms > state->last_path_used_ms && now_ms - state->last_path_used_ms > kPathResetGapMs))) {
      resetPathFollowerState(state);
    }
    return out;
  }

  // 経路の検査
  if (path_cmd.vertex_count < 2 || path_cmd.vertex_count > 4 ||
      path_cmd.end_speed < 0.f || path_cmd.end_speed > base_linear_vel_limit + 1e-3f ||
      isImplausible(path_cmd.end_speed)) {
    out.rejected = true;
    return out;
  }
  for (uint8_t i = 0; i < path_cmd.vertex_count; ++i) {
    if (isImplausible(path_cmd.vertices[i][0]) || isImplausible(path_cmd.vertices[i][1])) {
      out.rejected = true;
      return out;
    }
    // 頂点間距離の下限は区間 1 以降にのみ課す
    if (i >= 2 && dist2(path_cmd.vertices[i - 1], path_cmd.vertices[i]) < kMinSegmentLengthM) {
      out.rejected = true;
      return out;
    }
  }

  // 世代番号が変わった場合は保持をリセット
  if (state->has_retained && state->retained_generation != path_cmd.generation) {
    resetPathFollowerState(state);
  }

  // 保持頂点に一致する区間を探す
  uint8_t base_seg = 0;
  if (state->has_retained) {
    for (uint8_t i = 0; i + 1 < path_cmd.vertex_count; ++i) {
      if (std::memcmp(state->retained_vertex_raw, path_cmd.vertex_raw[i], 4) == 0) {
        base_seg = i;
        break;
      }
    }
  }

  // 候補区間は base_seg と (未通過の停止点より先でなければ) base_seg + 1
  const uint8_t max_seg = path_cmd.vertex_count - 2;
  uint8_t cand_end = base_seg;
  if (base_seg < max_seg && !isStopPoint(path_cmd, base_seg + 1)) {
    cand_end = base_seg + 1;
  }

  uint8_t best_seg = base_seg;
  float best_dist = 1e9f;
  float best_s = 0.f;
  for (uint8_t seg = base_seg; seg <= cand_end; ++seg) {
    float proj[2] = {};
    float d = 0.f;
    float s = 0.f;
    projectOntoSegment(current_pos, path_cmd.vertices[seg], path_cmd.vertices[seg + 1], proj, &d, &s);
    // 距離差が 2 cm 以内なら前の区間を優先する
    if (seg == base_seg || d < best_dist - kSegmentTieMarginM) {
      best_dist = d;
      best_seg = seg;
      best_s = s;
    }
  }

  // 現在の区間の終端頂点の通過判定
  const uint8_t end_vertex = best_seg + 1;
  if (end_vertex + 1 < path_cmd.vertex_count) {
    const float dist_to_end = dist2(current_pos, path_cmd.vertices[end_vertex]);
    if (isStopPoint(path_cmd, end_vertex)) {
      if (dist_to_end <= config.position_tolerance) {
        if (!state->waiting_at_stop_point) {
          state->waiting_at_stop_point = true;
          state->stop_point_entered_ms = now_ms;
        }
        const float speed = std::hypot(measured_velocity[0], measured_velocity[1]);
        const bool timed_out = (now_ms >= state->stop_point_entered_ms) &&
                               (now_ms - state->stop_point_entered_ms >= kStopPointTimeoutMs);
        if ((last_at_target && speed <= kStopPointSpeedThresholdMps) || timed_out) {
          best_seg++;
          best_s = 0.f;
          state->waiting_at_stop_point = false;
        }
      } else {
        state->waiting_at_stop_point = false;
      }
    } else {
      const float pass_tol = std::max(path_cmd.vertex_tol[end_vertex], config.position_tolerance);
      if (dist_to_end <= pass_tol) {
        best_seg++;
        best_s = 0.f;
      }
    }
  }

  // 現在の区間が進んだ場合、または未保持の場合は始点と直前方向を保持する
  if (!state->has_retained || best_seg > base_seg) {
    state->has_retained = true;
    state->retained_generation = path_cmd.generation;
    std::memcpy(state->retained_vertex_raw, path_cmd.vertex_raw[best_seg], 4);
    state->current_segment = best_seg;
    if (best_seg > 0) {
      const float dx = path_cmd.vertices[best_seg][0] - path_cmd.vertices[best_seg - 1][0];
      const float dy = path_cmd.vertices[best_seg][1] - path_cmd.vertices[best_seg - 1][1];
      const float len = std::hypot(dx, dy);
      if (len > 1e-4f) {
        state->has_prev_dir = true;
        state->prev_dir[0] = dx / len;
        state->prev_dir[1] = dy / len;
      }
    }
  }
  state->last_path_used_ms = now_ms;

  // 3. 速度の上限
  bool corner_limited = false;
  const float vel_limit = computeBrakingLimitFromArc(
    path_cmd, best_seg, best_s, base_linear_vel_limit, *state, config, &corner_limited);

  // 4. 目標点（射影点から lookahead_distance 先、ただし現在区間の終端を超えない）
  const float seg_dx = path_cmd.vertices[best_seg + 1][0] - path_cmd.vertices[best_seg][0];
  const float seg_dy = path_cmd.vertices[best_seg + 1][1] - path_cmd.vertices[best_seg][1];
  const float seg_len = std::hypot(seg_dx, seg_dy);
  const float ux = (seg_len > 1e-6f) ? (seg_dx / seg_len) : 0.f;
  const float uy = (seg_len > 1e-6f) ? (seg_dy / seg_len) : 0.f;
  const float target_s = std::min(seg_len, best_s + std::max(0.05f, config.lookahead_distance));

  out.target_pos[0] = path_cmd.vertices[best_seg][0] + ux * target_s;
  out.target_pos[1] = path_cmd.vertices[best_seg][1] + uy * target_s;

  // 5. 通過速度（目標点での制動上限）
  bool dummy = false;
  const float target_speed = computeBrakingLimitFromArc(
    path_cmd, best_seg, target_s, base_linear_vel_limit, *state, config, &dummy);

  out.terminal_velocity = target_speed;
  out.terminal_velocity_xy[0] = ux * target_speed;
  out.terminal_velocity_xy[1] = uy * target_speed;
  out.linear_velocity_limit = vel_limit;
  out.active = true;
  out.corner_limited = corner_limited;
  out.path_header = static_cast<uint8_t>((path_cmd.vertex_count & 0x07u) | ((path_cmd.generation & 0x1Fu) << 3));
  return out;
}

}  // namespace orion
