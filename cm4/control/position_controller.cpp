// このファイルは位置制御則の実装を担当する。責務と制約は
// cm4/control/position_controller.h の冒頭コメントを参照。
//
// transport 非依存を保つため、ここで include してよいのは標準の数値ヘッダだけ。

#include "position_controller.h"

#include <algorithm>
#include <cmath>

namespace orion
{
namespace
{

// crane の crane_geometry/geometry_operations.hpp clampNorm と同一セマンティクス。
//
// max_norm <= 0 で零ベクトルを返すのが重要。linear_velocity_limit = 0 で停止する
// 挙動はここに依存している。framework の ibis_protocol.h は同じフィールドを
// 「0 = 無制限」と定義しているが、上流であるこちらの解釈が先に勝つ。
// 詳細は doc/control_packet.md の「LINEAR_VELOCITY_LIMIT = 0 の扱い」を参照。
void clampNorm(float & x, float & y, float max_norm)
{
  if (max_norm <= 0.f) {
    x = 0.f;
    y = 0.f;
    return;
  }
  const float norm = std::hypot(x, y);
  if (norm > max_norm && norm > 1e-9f) {
    const float scale = max_norm / norm;
    x *= scale;
    y *= scale;
  }
}

// 単調時刻の差分。now < since は起動直後や時刻の巻き戻りで起こりうる。
//
// 符号なし減算をそのまま書くとアンダーフローで巨大値になる。停止側に倒れるので
// 安全ではあるが、G474 の USART2 パーサが 2026-08 に同じ形の
// unsigned underflow で不安定化した前例がある (doc/overview.md) ため明示的に潰す。
uint64_t elapsedMs(uint64_t now, uint64_t since)
{
  return (now >= since) ? (now - since) : 0;
}

// 物理的にありえない大きさ（未設定フィールドの復号結果）か。
// 否定形で書いてあるのは NaN も弾くため。
bool implausible(float v) { return !(std::fabs(v) < kImplausibleMagnitude); }

// 安全停止した周期は状態をリセットする。
PositionControllerOutput stopped(PositionControllerReason reason, bool stop_emergency, PositionControllerState * state)
{
  resetPositionControllerState(state);
  PositionControllerOutput out;
  out.polar_velocity_r = 0.f;
  out.polar_velocity_theta = 0.f;
  out.stop_emergency = stop_emergency;
  out.reason = reason;
  return out;
}

constexpr float kGainEpsilon = 1e-6f;

// 範囲外（負・NaN・大きすぎ）の設定は 0..kMaxLatencyCompS に丸める。否定形は NaN を弾くため。
float clampLatency(float tau)
{
  if (!(tau > 0.f)) return 0.f;
  return std::min(tau, kMaxLatencyCompS);
}

// 経路方向（既定の補償）の遅れ。
float effectiveLatencyComp(const PositionControllerConfig & config) { return clampLatency(config.latency_comp_s); }

// 直交方向の遅れ。未指定（負・NaN）は経路方向と同じ。
float effectiveLatencyCompCross(const PositionControllerConfig & config)
{
  if (!(config.latency_comp_cross_s >= 0.f)) return effectiveLatencyComp(config);
  return clampLatency(config.latency_comp_cross_s);
}

// 履歴のどちらかの方向で補償するか。
bool latencyCompEnabled(const PositionControllerConfig & config)
{
  if (config.latency_comp_body_enabled && (clampLatency(config.latency_comp_body_s[0]) > 0.f || clampLatency(config.latency_comp_body_s[1]) > 0.f)) return true;
  return effectiveLatencyComp(config) > 0.f || effectiveLatencyCompCross(config) > 0.f;
}

// 直交方向の P ゲイン。未指定（0 以下・NaN）は position_gain と同じ。
float effectiveCrossGain(const PositionControllerConfig & config)
{
  return (config.position_gain_cross > 0.f) ? config.position_gain_cross : config.position_gain;
}

// [now - tau, now] に出した速度指令の移動量。各点の指令は次の点の時刻まで（最後の点は now まで）保持される。
void integrateRecentCommands(const PositionControllerState & state, uint64_t now_ms, float tau, double out[2])
{
  out[0] = 0.0;
  out[1] = 0.0;
  if (tau <= 0.f || state.history_count == 0) return;
  const double window_start = static_cast<double>(now_ms) - static_cast<double>(tau) * 1000.0;
  for (int n = 0; n < state.history_count; ++n) {
    const int i = (state.history_head - state.history_count + n + 2 * kCommandHistorySize) % kCommandHistorySize;
    const double t0 = static_cast<double>(state.history_time_ms[i]);
    double t1 = static_cast<double>(now_ms);
    if (n + 1 < state.history_count) {
      t1 = static_cast<double>(state.history_time_ms[(i + 1) % kCommandHistorySize]);
    }
    const double a = std::max(t0, window_start);
    const double b = std::min(t1, static_cast<double>(now_ms));
    if (b <= a) continue;
    out[0] += static_cast<double>(state.history_vx[i]) * (b - a) * 1e-3;
    out[1] += static_cast<double>(state.history_vy[i]) * (b - a) * 1e-3;
  }
}

// 単位ベクトルとして使える方向か（NaN・ゼロ・大きく外れた長さを弾く）。
bool isUnitDirection(const float d[2])
{
  const float n = std::hypot(d[0], d[1]);
  return std::isfinite(n) && std::fabs(n - 1.f) < 0.05f;
}

void clearCommandHistory(PositionControllerState * state)
{
  state->history_head = 0;
  state->history_count = 0;
}

// 速度指令を履歴へ足す。間隔が kCommandHistoryPeriodMs 未満なら直前の点を上書きして、
// 呼び出しが 1 kHz でも履歴が τ ぶんの長さを保つ。
void recordCommand(PositionControllerState * state, uint64_t now_ms, float vx, float vy)
{
  if (state->history_count > 0) {
    const int last = (state->history_head + kCommandHistorySize - 1) % kCommandHistorySize;
    if (elapsedMs(now_ms, state->history_time_ms[last]) < kCommandHistoryPeriodMs && now_ms >= state->history_time_ms[last]) {
      state->history_vx[last] = vx;
      state->history_vy[last] = vy;
      return;
    }
  }
  const int i = state->history_head;
  state->history_time_ms[i] = now_ms;
  state->history_vx[i] = vx;
  state->history_vy[i] = vy;
  state->history_head = (i + 1) % kCommandHistorySize;
  if (state->history_count < kCommandHistorySize) state->history_count++;
}

}  // namespace

void resetPositionControllerState(PositionControllerState * state)
{
  if (state == nullptr) return;
  *state = PositionControllerState();
}

void predictPosition(
  const PositionControllerState & state, const PositionControllerConfig & config, const float current_pos[2], uint64_t now_ms,
  float predicted[2])
{
  predicted[0] = current_pos[0];
  predicted[1] = current_pos[1];
  double d[2];
  integrateRecentCommands(state, now_ms, effectiveLatencyComp(config), d);
  predicted[0] += static_cast<float>(d[0]);
  predicted[1] += static_cast<float>(d[1]);
}

namespace
{
// 方向 direction（単位ベクトル）の成分は tau_along、直交する成分は tau_cross の窓で積分した予測位置。
void predictPositionSplit(
  const PositionControllerState & state, float tau_along, float tau_cross, const float current_pos[2], uint64_t now_ms,
  const float direction[2], float predicted[2])
{
  // 経路方向の移動量は tau_along、直交方向の移動量は tau_cross の窓で積分する。
  double d_along_window[2];
  double d_cross_window[2];
  integrateRecentCommands(state, now_ms, tau_along, d_along_window);
  integrateRecentCommands(state, now_ms, tau_cross, d_cross_window);
  const double ex = direction[0];
  const double ey = direction[1];
  const double along = d_along_window[0] * ex + d_along_window[1] * ey;
  const double cross_dot = d_cross_window[0] * ex + d_cross_window[1] * ey;
  predicted[0] = current_pos[0] + static_cast<float>(along * ex + (d_cross_window[0] - cross_dot * ex));
  predicted[1] = current_pos[1] + static_cast<float>(along * ey + (d_cross_window[1] - cross_dot * ey));
}
}  // namespace

void predictPositionInPathFrame(
  const PositionControllerState & state, const PositionControllerConfig & config, const float current_pos[2], uint64_t now_ms,
  const float direction[2], float predicted[2])
{
  const float tau_along = effectiveLatencyComp(config);
  const float tau_cross = effectiveLatencyCompCross(config);
  if (tau_along == tau_cross || !isUnitDirection(direction)) {
    predictPosition(state, config, current_pos, now_ms, predicted);
    return;
  }
  predictPositionSplit(state, tau_along, tau_cross, current_pos, now_ms, direction, predicted);
}

void predictPositionInBodyFrame(
  const PositionControllerState & state, const PositionControllerConfig & config, const float current_pos[2], uint64_t now_ms,
  float heading, float predicted[2])
{
  const float dir[2] = {std::cos(heading), std::sin(heading)};
  predictPositionSplit(
    state, clampLatency(config.latency_comp_body_s[0]), clampLatency(config.latency_comp_body_s[1]), current_pos, now_ms, dir, predicted);
}

void predictPositionForPath(
  const PositionControllerState & state, const PositionControllerConfig & config, const float current_pos[2], uint64_t now_ms,
  bool has_heading, float heading, float predicted[2])
{
  if (config.path_predict_body && config.latency_comp_body_enabled && has_heading && std::isfinite(heading)) {
    predictPositionInBodyFrame(state, config, current_pos, now_ms, heading, predicted);
  } else {
    predictPosition(state, config, current_pos, now_ms, predicted);
  }
}

bool isCommandStale(bool has_command, uint64_t command_time_ms, uint64_t now_ms, const PositionControllerConfig & config)
{
  return !has_command || elapsedMs(now_ms, command_time_ms) > config.command_timeout_ms;
}

PositionControllerOutput computePositionControl(
  const PositionControllerInput & input, const PositionControllerConfig & config, PositionControllerState * state)
{
  // --- 安全停止の判定 ---
  if (input.stop_emergency) {
    return stopped(PositionControllerReason::StopEmergency, true, state);
  }
  if (isCommandStale(input.has_command, input.command_time_ms, input.now_ms, config)) {
    return stopped(PositionControllerReason::CommandStale, true, state);
  }
  if (!input.has_feedback || elapsedMs(input.now_ms, input.feedback_time_ms) > config.feedback_timeout_ms) {
    return stopped(PositionControllerReason::FeedbackStale, true, state);
  }
  if (!input.vision_available) {
    return stopped(PositionControllerReason::VisionUnavailable, true, state);
  }
  if (input.elapsed_time_ms_since_last_vision > config.vision_age_limit_ms) {
    return stopped(PositionControllerReason::VisionStale, true, state);
  }

  // --- 未設定フィールドの防御 ---
  if (implausible(input.target_global_pos[0]) || implausible(input.target_global_pos[1]) || implausible(input.current_pos[0]) ||
      implausible(input.current_pos[1])) {
    return stopped(PositionControllerReason::InvalidCommand, true, state);
  }

  // --- 制御則 (PID) ---
  const float error_x = input.target_global_pos[0] - input.current_pos[0];
  const float error_y = input.target_global_pos[1] - input.current_pos[1];
  const float error_norm = std::hypot(error_x, error_y);

  // 遅延補償: P 項と制動エンベロープは予測位置からの誤差で計算する。到達判定と積分は実位置のまま。
  // （予測位置で到達判定すると、走行中に予測が目標へ入った時点で速度 0 になり手前で止まる。）
  float predicted_pos[2];
  if (config.latency_comp_body_enabled && input.has_heading && std::isfinite(input.heading)) {
    predictPositionInBodyFrame(*state, config, input.current_pos, input.now_ms, input.heading, predicted_pos);
  } else if (input.has_path_direction) {
    predictPositionInPathFrame(*state, config, input.current_pos, input.now_ms, input.path_direction, predicted_pos);
  } else {
    predictPosition(*state, config, input.current_pos, input.now_ms, predicted_pos);
  }
  const float p_error_x = input.target_global_pos[0] - predicted_pos[0];
  const float p_error_y = input.target_global_pos[1] - predicted_pos[1];
  const float p_error_norm = std::hypot(p_error_x, p_error_y);

  // 実測速度の更新 (feedback 更新周期のみ。目標変化によるキックを防ぐため微分先行形)
  const float dt = state->has_last_feedback ? (elapsedMs(input.feedback_time_ms, state->last_feedback_time_ms) / 1000.f) : 0.f;
  if (!state->has_last_feedback) {
    state->last_pos[0] = input.current_pos[0];
    state->last_pos[1] = input.current_pos[1];
    state->last_feedback_time_ms = input.feedback_time_ms;
    state->has_last_feedback = true;
  } else if (dt > 0.f) {
    const float raw_vx = (input.current_pos[0] - state->last_pos[0]) / dt;
    const float raw_vy = (input.current_pos[1] - state->last_pos[1]) / dt;
    const float alpha = dt / (kDerivativeFilterTimeConstantS + dt);
    state->measured_velocity[0] += alpha * (raw_vx - state->measured_velocity[0]);
    state->measured_velocity[1] += alpha * (raw_vy - state->measured_velocity[1]);
    state->last_pos[0] = input.current_pos[0];
    state->last_pos[1] = input.current_pos[1];
    state->last_feedback_time_ms = input.feedback_time_ms;
  }

  float ff_x = input.terminal_velocity_xy[0];
  float ff_y = input.terminal_velocity_xy[1];
  bool feedforward_rejected = false;
  if (implausible(ff_x) || implausible(ff_y)) {
    ff_x = 0.f;
    ff_y = 0.f;
    feedforward_rejected = true;
  }
  const float terminal_limit = std::max(0.f, input.terminal_velocity);
  if (terminal_limit > 0.f) {
    clampNorm(ff_x, ff_y, terminal_limit);
  }
  const float ff_norm = std::hypot(ff_x, ff_y);

  if (error_norm <= config.position_tolerance && ff_norm < 1e-4f) {
    // 許容誤差内: 速度はゼロ。定常偏差解消のため積分は保持し、微分の基準のみ取り直す。
    state->measured_velocity[0] = 0.f;
    state->measured_velocity[1] = 0.f;
    state->has_last_feedback = false;
    state->has_prev_cmd = false;
    clearCommandHistory(state);
    PositionControllerOutput at_target;
    at_target.polar_velocity_r = 0.f;
    at_target.polar_velocity_theta = 0.f;
    at_target.stop_emergency = false;
    at_target.reason = PositionControllerReason::AtTarget;
    at_target.feedforward_rejected = feedforward_rejected;
    return at_target;
  }

  // PID + FF 出力計算
  const float i_term_x = config.integral_gain * state->integral[0];
  const float i_term_y = config.integral_gain * state->integral[1];
  const float d_term_x = -config.derivative_gain * state->measured_velocity[0];
  const float d_term_y = -config.derivative_gain * state->measured_velocity[1];

  float p_term_x = config.position_gain * p_error_x;
  float p_term_y = config.position_gain * p_error_y;
  const float cross_gain = effectiveCrossGain(config);
  if (input.has_path_direction && cross_gain != config.position_gain && isUnitDirection(input.path_direction)) {
    // 経路方向は position_gain、直交方向は position_gain_cross で P 項を作る。
    const float ex = input.path_direction[0];
    const float ey = input.path_direction[1];
    const float along = p_error_x * ex + p_error_y * ey;
    const float cross_x = p_error_x - along * ex;
    const float cross_y = p_error_y - along * ey;
    p_term_x = config.position_gain * along * ex + cross_gain * cross_x;
    p_term_y = config.position_gain * along * ey + cross_gain * cross_y;
  }
  float vx = p_term_x + i_term_x + d_term_x + ff_x;
  float vy = p_term_y + i_term_y + d_term_y + ff_y;

  const float max_velocity = std::max(0.f, input.linear_velocity_limit);
  const float braking_limit = std::sqrt(ff_norm * ff_norm + 2.f * std::max(0.f, config.deceleration) * p_error_norm);
  const float speed_limit = std::min(max_velocity, braking_limit);
  const bool saturated = std::hypot(vx, vy) > speed_limit;
  clampNorm(vx, vy, speed_limit);

  // 積分更新 (飽和時はワインドアップ防止のため積分停止)
  if (config.integral_gain <= kGainEpsilon) {
    state->integral[0] = 0.f;
    state->integral[1] = 0.f;
  } else if (!saturated && dt > 0.f) {
    state->integral[0] += error_x * dt;
    state->integral[1] += error_y * dt;
    const float max_integral = config.integral_velocity_limit / config.integral_gain;
    clampNorm(state->integral[0], state->integral[1], max_integral);
  }

  // 方向別の加速度制限（機体座標の楕円）。遅延補償の履歴には制限後の速度（実際に出す指令）を残す。
  if (config.accel_limit_enabled && input.has_heading && std::isfinite(input.heading)) {
    const float c = std::cos(input.heading);
    const float s = std::sin(input.heading);
    // 起動直後は静止から立ち上げる（前回の指令が無いので 0 とみなし、最初の 1 周期は 1 ms 分だけ進める）。
    const float px = state->has_prev_cmd ? state->prev_cmd[0] : 0.f;
    const float py = state->has_prev_cmd ? state->prev_cmd[1] : 0.f;
    float dt_cmd = 0.001f;
    if (state->has_prev_cmd) {
      dt_cmd = std::min(0.1f, std::max(0.f, static_cast<float>(elapsedMs(input.now_ms, state->prev_cmd_ms)) * 1e-3f));
    }
    const float dbx = (c * (vx - px) + s * (vy - py));      // 機体座標の指令の変化
    const float dby = (-s * (vx - px) + c * (vy - py));
    const float lim_x = config.accel_limit[dbx >= 0.f ? 0 : 1] * dt_cmd;
    const float lim_y = config.accel_limit[dby >= 0.f ? 2 : 3] * dt_cmd;
    const float e = std::hypot(dbx / std::max(lim_x, 1e-9f), dby / std::max(lim_y, 1e-9f));
    if (e > 1.f) {
      const float k = 1.f / e;
      const float lbx = dbx * k;
      const float lby = dby * k;
      vx = px + c * lbx - s * lby;
      vy = py + s * lbx + c * lby;
    }
  }
  state->has_prev_cmd = true;
  state->prev_cmd_ms = input.now_ms;
  state->prev_cmd[0] = vx;
  state->prev_cmd[1] = vy;

  if (latencyCompEnabled(config)) {
    recordCommand(state, input.now_ms, vx, vy);
  } else {
    clearCommandHistory(state);
  }

  // 機体座標の写像の補正（出力する指令だけを事前に歪ませる。遅延補償の履歴は意図した速度のまま）
  if (config.body_map_enabled && input.has_heading && std::isfinite(input.heading)) {
    const float c = std::cos(input.heading);
    const float s = std::sin(input.heading);
    const float bx = c * vx + s * vy;    // グローバル → 機体
    const float by = -s * vx + c * vy;
    const float* m = config.body_map_inv;
    const float cx = m[0] * bx + m[1] * by;
    const float cy = m[2] * bx + m[3] * by;
    vx = c * cx - s * cy;                // 機体 → グローバル
    vy = s * cx + c * cy;
    clampNorm(vx, vy, std::max(max_velocity, 0.f));  // 補正で上限を超えないようにする
  }

  PositionControllerOutput out;
  out.polar_velocity_r = std::hypot(vx, vy);
  out.polar_velocity_theta = std::atan2(vy, vx);
  out.stop_emergency = false;
  out.reason = PositionControllerReason::Ok;
  out.feedforward_rejected = feedforward_rejected;
  return out;
}

bool setBodyVelocityMap(PositionControllerConfig * config, float m00, float m01, float m10, float m11)
{
  if (!std::isfinite(m00) || !std::isfinite(m01) || !std::isfinite(m10) || !std::isfinite(m11)) return false;
  if (std::fabs(m00 - 1.f) >= 0.5f || std::fabs(m11 - 1.f) >= 0.5f || std::fabs(m01) >= 0.5f || std::fabs(m10) >= 0.5f) return false;
  const float det = m00 * m11 - m01 * m10;
  if (!(det > 0.3f)) return false;
  config->body_map_inv[0] = m11 / det;
  config->body_map_inv[1] = -m01 / det;
  config->body_map_inv[2] = -m10 / det;
  config->body_map_inv[3] = m00 / det;
  config->body_map_enabled = true;
  return true;
}

bool setBodyLatencyComp(PositionControllerConfig * config, float front_ms, float lateral_ms)
{
  if (!(front_ms >= 0.f && front_ms <= kMaxLatencyCompS * 1000.f && lateral_ms >= 0.f && lateral_ms <= kMaxLatencyCompS * 1000.f)) return false;
  config->latency_comp_body_s[0] = front_ms * 0.001f;
  config->latency_comp_body_s[1] = lateral_ms * 0.001f;
  config->latency_comp_body_enabled = true;
  return true;
}

bool setBodyAccelLimit(PositionControllerConfig * config, float x_plus, float x_minus, float y_plus, float y_minus)
{
  const float v[4] = {x_plus, x_minus, y_plus, y_minus};
  for (float a : v) {
    if (!(a >= 0.5f && a <= 20.f)) return false;
  }
  for (int i = 0; i < 4; ++i) config->accel_limit[i] = v[i];
  config->accel_limit_enabled = true;
  return true;
}

const char * toString(PositionControllerReason reason)
{
  switch (reason) {
    case PositionControllerReason::Ok:
      return "Ok";
    case PositionControllerReason::AtTarget:
      return "AtTarget";
    case PositionControllerReason::StopEmergency:
      return "StopEmergency";
    case PositionControllerReason::CommandStale:
      return "CommandStale";
    case PositionControllerReason::FeedbackStale:
      return "FeedbackStale";
    case PositionControllerReason::VisionUnavailable:
      return "VisionUnavailable";
    case PositionControllerReason::VisionStale:
      return "VisionStale";
    case PositionControllerReason::InvalidCommand:
      return "InvalidCommand";
  }
  return "Unknown";
}

}  // namespace orion
