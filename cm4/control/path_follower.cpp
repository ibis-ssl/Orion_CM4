// このファイルは経路追従の計算を実装する。責務と制約は
// cm4/control/path_follower.h の冒頭コメントを参照。
//
// transport 非依存を保つため、ここで include してよいのは標準の数値ヘッダだけ。

#include "path_follower.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace orion
{
namespace
{

constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kEps = 1e-6f;
// 区間長がこれ未満のとき、その区間の向きは定義しない（次の区間の向きを借りる）。
constexpr float kDegenerateSegment = 1e-3f;
// 頂点 1 の進入方向を保持した向きで更新してよい、区間 0 の最小の長さ [m]。
constexpr float kDirHoldRefreshLength = 0.15f;

struct Vec2
{
  float x = 0.f;
  float y = 0.f;
};

Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
Vec2 operator*(Vec2 a, float k) { return {a.x * k, a.y * k}; }
float dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
float cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
float norm(Vec2 a) { return std::hypot(a.x, a.y); }

Vec2 vertexPos(const PathVertex & v) { return {v.x, v.y}; }

uint64_t elapsedMs(uint64_t now, uint64_t since) { return (now >= since) ? (now - since) : 0; }

bool plausible(float v) { return std::fabs(v) < kImplausibleMagnitude; }

// 点 p を線分 a-b へ射影する。t は [0, 1] にクランプする（頂点 0 より手前は頂点 0 になる）。
struct Projection
{
  Vec2 point;
  float t = 0.f;
  float distance = 0.f;
};

Projection projectToSegment(Vec2 p, Vec2 a, Vec2 b)
{
  const Vec2 ab = b - a;
  const float len2 = dot(ab, ab);
  float t = 0.f;
  if (len2 > kEps) {
    t = std::min(1.f, std::max(0.f, dot(p - a, ab) / len2));
  }
  Projection r;
  r.t = t;
  r.point = a + ab * t;
  r.distance = norm(p - r.point);
  return r;
}

bool sameCode(const PathVertex & v, uint16_t x_code, uint16_t y_code)
{
  return v.x_code == x_code && v.y_code == y_code;
}

}  // namespace

void resetPathFollowState(PathFollowState * state)
{
  if (state == nullptr) return;
  *state = PathFollowState();
}

const char * toString(PathRejectReason reason)
{
  switch (reason) {
    case PathRejectReason::None:
      return "None";
    case PathRejectReason::BadVertexCount:
      return "BadVertexCount";
    case PathRejectReason::BadCoordinate:
      return "BadCoordinate";
    case PathRejectReason::ShortSegment:
      return "ShortSegment";
    case PathRejectReason::BadEndSpeed:
      return "BadEndSpeed";
    case PathRejectReason::TooFarFromPath:
      return "TooFarFromPath";
    case PathRejectReason::BadTolerance:
      return "BadTolerance";
  }
  return "Unknown";
}

void notifyPathFollowControlResult(PathFollowState * state, PositionControllerReason reason)
{
  if (state == nullptr) return;
  state->last_reason = reason;
  state->has_last_reason = true;
}

PathFollowResult computePathFollow(
  const PathCommand & path, const PathFollowInput & input, const PositionControllerConfig & config,
  PathFollowState * state)
{
  PathFollowResult result;
  if (!path.valid) {
    return result;  // NotRequested。保持は kPathHoldClearMs の経過で消す。
  }

  // --- 保持の消去: 経路を使わなかった期間が長い、または世代番号が変わった ---
  if (state->has_last_use && elapsedMs(input.now_ms, state->last_use_ms) > kPathHoldClearMs) {
    resetPathFollowState(state);
  }
  if (state->has_hold && state->hold_generation != path.generation) {
    // 世代が変わったら区間・向き・通過済みの停止点の保持を捨てる。速度の推定は残す。
    state->has_hold = false;
    state->has_dir_hold = false;
    state->has_passed_stop = false;
    state->awaiting_stop = false;
    state->stop_near = false;
  }

  // --- 検査 ---
  const int n = path.count;
  auto reject = [&](PathRejectReason why) {
    result.status = PathStatus::Rejected;
    result.reject_reason = why;
    return result;
  };
  if (n < 2 || n > kMaxPathVertices) return reject(PathRejectReason::BadVertexCount);
  for (int i = 0; i < n; ++i) {
    if (!plausible(path.vertex[i].x) || !plausible(path.vertex[i].y)) {
      return reject(PathRejectReason::BadCoordinate);
    }
  }
  if (!plausible(input.current_pos[0]) || !plausible(input.current_pos[1])) {
    return reject(PathRejectReason::BadCoordinate);
  }
  // 区間 1 以降の長さ（区間 0 は機体位置が始点なので課さない）。
  for (int i = 1; i + 1 < n; ++i) {
    if (norm(vertexPos(path.vertex[i + 1]) - vertexPos(path.vertex[i])) < kPathMinSegmentLength) {
      return reject(PathRejectReason::ShortSegment);
    }
  }
  if (!(path.end_speed >= 0.f) || path.end_speed > std::max(0.f, input.linear_velocity_limit)) {
    return reject(PathRejectReason::BadEndSpeed);
  }

  const Vec2 pos{input.current_pos[0], input.current_pos[1]};
  {
    float min_dist = kInf;
    for (int s = 0; s + 1 < n; ++s) {
      min_dist = std::min(
        min_dist, projectToSegment(pos, vertexPos(path.vertex[s]), vertexPos(path.vertex[s + 1])).distance);
    }
    if (min_dist > kPathMaxCrossTrack) return reject(PathRejectReason::TooFarFromPath);
  }

  // --- 実測速度の推定（停止点の判定用） ---
  if (!state->has_ref) {
    state->ref_pos[0] = pos.x;
    state->ref_pos[1] = pos.y;
    state->ref_time_ms = input.feedback_time_ms;
    state->has_ref = true;
    state->speed = 0.f;
  } else if (input.feedback_time_ms > state->ref_time_ms && input.feedback_time_ms - state->ref_time_ms >= 50) {
    const float dt = static_cast<float>(input.feedback_time_ms - state->ref_time_ms) / 1000.f;
    state->speed = std::hypot(pos.x - state->ref_pos[0], pos.y - state->ref_pos[1]) / dt;
    state->ref_pos[0] = pos.x;
    state->ref_pos[1] = pos.y;
    state->ref_time_ms = input.feedback_time_ms;
  }

  // --- 区間の長さと向き ---
  const int nseg = n - 1;
  float seg_len[kMaxPathVertices] = {};
  Vec2 seg_dir[kMaxPathVertices];
  for (int s = 0; s < nseg; ++s) {
    const Vec2 d = vertexPos(path.vertex[s + 1]) - vertexPos(path.vertex[s]);
    seg_len[s] = norm(d);
    if (seg_len[s] >= kDegenerateSegment) seg_dir[s] = d * (1.f / seg_len[s]);
  }
  // 向きが未定義の区間（機体が頂点 1 の真上）は次の区間の向きを借りる。借りられなければゼロ。
  for (int s = nseg - 1; s >= 0; --s) {
    if (seg_len[s] < kDegenerateSegment && s + 1 < nseg) seg_dir[s] = seg_dir[s + 1];
  }

  auto isStopVertex = [&](int i) { return i >= 1 && i <= n - 2 && path.vertex[i].tolerance <= kEps; };
  auto isPassedStop = [&](int i) {
    return state->has_passed_stop && sameCode(path.vertex[i], state->passed_stop_x_code, state->passed_stop_y_code);
  };
  auto markPassed = [&](int i) {
    state->has_passed_stop = true;
    state->passed_stop_x_code = path.vertex[i].x_code;
    state->passed_stop_y_code = path.vertex[i].y_code;
    state->awaiting_stop = false;
    state->stop_near = false;
  };

  // --- 手順 1: 現在の区間 ---
  int lo = 0;
  if (state->has_hold) {
    for (int i = 0; i < nseg; ++i) {
      if (sameCode(path.vertex[i], state->hold_x_code, state->hold_y_code)) {
        lo = i;
        break;
      }
    }
  }
  int s = lo;
  if (lo + 1 < nseg && !(isStopVertex(lo + 1) && !isPassedStop(lo + 1))) {
    const float d_first =
      projectToSegment(pos, vertexPos(path.vertex[lo]), vertexPos(path.vertex[lo + 1])).distance;
    const float d_second =
      projectToSegment(pos, vertexPos(path.vertex[lo + 1]), vertexPos(path.vertex[lo + 2])).distance;
    if (d_second + kPathSegmentTieDistance < d_first) s = lo + 1;
  }

  // 現在の区間の終わりの頂点（終点を除く）を通過済みにして次の区間へ進める。
  while (s < nseg - 1) {
    const int i = s + 1;
    if (isStopVertex(i)) {
      bool passed = isPassedStop(i);
      if (!passed && state->awaiting_stop && state->awaiting_stop_x_code == path.vertex[i].x_code &&
          state->awaiting_stop_y_code == path.vertex[i].y_code && state->has_last_reason &&
          state->last_reason == PositionControllerReason::AtTarget && state->speed < kPathStopSpeedThreshold) {
        passed = true;
      }
      if (!passed) {
        // タイムアウト: 停止点の近傍に留まり続けたら通過済みにする（P 制御の手前止まり対策）。
        if (norm(pos - vertexPos(path.vertex[i])) <= kPathStopNearDistance) {
          if (!state->stop_near) {
            state->stop_near = true;
            state->stop_near_since_ms = input.now_ms;
          } else if (elapsedMs(input.now_ms, state->stop_near_since_ms) > kPathStopTimeoutMs) {
            passed = true;
          }
        } else {
          state->stop_near = false;
        }
      }
      if (!passed) break;
      markPassed(i);
      ++s;
      continue;
    }
    const float tol = std::max(path.vertex[i].tolerance, config.position_tolerance);
    if (norm(pos - vertexPos(path.vertex[i])) <= tol) {
      ++s;
      continue;
    }
    break;
  }

  // 次の周期の停止点判定のために、現在の区間の終わりが未通過の停止点かを覚える。
  {
    const int end_i = s + 1;
    if (isStopVertex(end_i) && !isPassedStop(end_i)) {
      state->awaiting_stop = true;
      state->awaiting_stop_x_code = path.vertex[end_i].x_code;
      state->awaiting_stop_y_code = path.vertex[end_i].y_code;
    } else {
      state->awaiting_stop = false;
      state->stop_near = false;
    }
  }

  // 現在の区間の始点頂点と世代番号を保持する（区間は前へだけ進める）。
  state->has_hold = true;
  state->hold_x_code = path.vertex[s].x_code;
  state->hold_y_code = path.vertex[s].y_code;
  state->hold_generation = path.generation;

  const Projection proj = projectToSegment(pos, vertexPos(path.vertex[s]), vertexPos(path.vertex[s + 1]));
  const Vec2 P = proj.point;

  // --- 手順 2: 頂点の速度の上限 ---
  // 頂点 1 の進入方向は、頂点 0（機体位置）の雑音で揺れないよう保持した向きを使う。
  auto incomingDir = [&](int i) -> Vec2 {
    if (i >= 2) return seg_dir[i - 1];
    // i == 1（このとき s == 0）
    const PathVertex & v1 = path.vertex[1];
    const bool dir_matches =
      state->has_dir_hold && state->dir_hold_x_code == v1.x_code && state->dir_hold_y_code == v1.y_code;
    if (dir_matches) {
      if (seg_len[0] >= kDirHoldRefreshLength) {
        state->dir_hold[0] = seg_dir[0].x;
        state->dir_hold[1] = seg_dir[0].y;
      }
      return {state->dir_hold[0], state->dir_hold[1]};
    }
    if (seg_len[0] >= kDegenerateSegment) {
      state->has_dir_hold = true;
      state->dir_hold_x_code = v1.x_code;
      state->dir_hold_y_code = v1.y_code;
      state->dir_hold[0] = seg_dir[0].x;
      state->dir_hold[1] = seg_dir[0].y;
      return seg_dir[0];
    }
    return seg_dir[1];  // 向きが取れないときは直進扱い（φ = 0）
  };

  const float a_n = std::max(config.lateral_acceleration, kEps);
  const float a_p = std::max(config.path_deceleration, kEps);
  float vertex_limit[kMaxPathVertices];
  for (int i = 0; i < n; ++i) vertex_limit[i] = kInf;
  vertex_limit[n - 1] = path.end_speed;
  for (int i = s + 1; i <= n - 2; ++i) {
    const float delta = path.vertex[i].tolerance;
    const Vec2 din = incomingDir(i);
    const Vec2 dout = seg_dir[i];
    const float phi = std::fabs(std::atan2(cross(din, dout), dot(din, dout)));
    if (delta <= kEps || phi > kPathUturnAngle) {
      vertex_limit[i] = 0.f;
      continue;
    }
    if (phi < kPathStraightAngle) continue;  // 上限なし
    const float half = phi * 0.5f;
    const float c = std::cos(half);
    const float r_tol = delta * c / std::max(1.f - c, kEps);
    // 隣り合う区間のうち区間 1 以降の短いほう（区間 0 は機体位置が始点なので除く）。
    float adj = seg_len[i];  // 後続区間（i >= 1 なので常に区間 1 以降）
    if (i - 1 >= 1) adj = std::min(adj, seg_len[i - 1]);
    const float r_seg = adj / (2.f * std::tan(half));
    vertex_limit[i] = std::sqrt(a_n * std::min(r_tol, r_seg));
  }

  // --- 手順 3: 速度の上限（射影した点より先の各頂点と終点の制動曲線） ---
  const float lin_limit = std::max(0.f, input.linear_velocity_limit);
  float dist_to_vertex[kMaxPathVertices] = {};
  const float seg_remaining = norm(vertexPos(path.vertex[s + 1]) - P);
  dist_to_vertex[s + 1] = seg_remaining;
  for (int j = s + 2; j < n; ++j) dist_to_vertex[j] = dist_to_vertex[j - 1] + seg_len[j - 1];

  // 通過してよい頂点の上限を、その頂点の tolerance の円に入る時点で満たすときの距離の差し引き。
  auto brakeMargin = [&](int j) {
    if (!config.path_corner_brake_at_tolerance || j >= n - 1 || vertex_limit[j] <= 0.f) return 0.f;
    return path.vertex[j].tolerance;
  };
  // 頂点 j の速度 v_j へ距離 d で落とせる速度の上限。応答の遅れ τ を見込むときは、遅れの間は今の
  // 速度のまま進むとして v·τ + (v² − v_j²)/(2a) ≤ d の解（v_j は下回らない）。
  const float tau = std::clamp(config.path_brake_lag_s, 0.f, 0.5f);
  auto brakeCap = [&](float vj, float d) {
    const float base = vj * vj + 2.f * a_p * d;
    if (tau <= 0.f) return std::sqrt(base);
    const float at = a_p * tau;
    return std::max(vj, std::sqrt(at * at + base) - at);
  };
  float speed_limit = lin_limit;
  bool corner_limited = false;
  for (int j = s + 1; j < n; ++j) {
    if (vertex_limit[j] == kInf) continue;
    const float dj = std::max(0.f, dist_to_vertex[j] - brakeMargin(j));
    const float cap = brakeCap(vertex_limit[j], dj);
    if (cap < speed_limit) {
      speed_limit = cap;
      if (j < n - 1) corner_limited = true;
    }
  }

  // --- 手順 4: 目標点（射影した点から lookahead だけ先。現在の区間の終わりを越えない） ---
  const float lookahead = std::max(config.lookahead_distance, kEps);
  const float adv = std::min(lookahead, seg_remaining);
  const Vec2 dir = seg_dir[s];
  const Vec2 T = P + dir * adv;

  // --- 手順 5: 通過速度（目標点での手順 3 と同じ式。目標点から測るので常に v_i 以下） ---
  float pass_speed = lin_limit;
  for (int j = s + 1; j < n; ++j) {
    if (vertex_limit[j] == kInf) continue;
    const float d = std::max(0.f, dist_to_vertex[j] - brakeMargin(j) - adv);
    pass_speed = std::min(pass_speed, brakeCap(vertex_limit[j], d));
  }

  result.status = PathStatus::Active;
  result.target[0] = T.x;
  result.target[1] = T.y;
  result.terminal_velocity_xy[0] = dir.x * pass_speed;
  result.terminal_velocity_xy[1] = dir.y * pass_speed;
  result.terminal_velocity = pass_speed;
  result.direction[0] = dir.x;
  result.direction[1] = dir.y;
  result.linear_velocity_limit = speed_limit;
  result.path_remaining = dist_to_vertex[n - 1];
  result.corner_limited = corner_limited;
  result.segment_index = static_cast<uint8_t>(s);

  state->has_last_use = true;
  state->last_use_ms = input.now_ms;
  return result;
}

}  // namespace orion
