// このファイルは CM4 側で経路パケット（最大4頂点）を追従し、position_controller へ渡す
// 目標点・通過速度・速度上限を決定するモジュールを定義する責務を持つ。
//
// transport 非依存を保ち、cm4_sim と実機バイナリ (forward_ai_cmd_v2) が同一翻訳単位を使う。

#ifndef ORION_CM4__CONTROL__PATH_FOLLOWER_H_
#define ORION_CM4__CONTROL__PATH_FOLLOWER_H_

#include <stdint.h>

#include "position_controller.h"

namespace orion
{

struct PathCommand
{
  bool valid = false;
  uint8_t generation = 0;
  uint8_t vertex_count = 0;
  float end_speed = 0.f;
  float vertices[4][2] = {};
  float vertex_tol[4] = {};
  // 符号化された元の 4 バイト (X_H, X_L, Y_H, Y_L)。世代同一時の頂点照合に使う。
  uint8_t vertex_raw[4][4] = {};
};

struct PathFollowerState
{
  bool has_retained = false;
  uint8_t retained_generation = 0;
  uint8_t retained_vertex_raw[4] = {};
  uint8_t current_segment = 0;
  bool has_prev_dir = false;
  float prev_dir[2] = {1.f, 0.f};
  uint64_t last_path_used_ms = 0;
  uint64_t stop_point_entered_ms = 0;
  bool waiting_at_stop_point = false;
};

struct PathFollowerOutput
{
  bool active = false;
  bool rejected = false;
  bool corner_limited = false;
  uint8_t path_header = 0;
  float target_pos[2] = {0.f, 0.f};
  float terminal_velocity_xy[2] = {0.f, 0.f};
  float terminal_velocity = 0.f;
  float linear_velocity_limit = 0.f;
};

void resetPathFollowerState(PathFollowerState * state);

PathFollowerOutput evaluatePathFollower(
  const PathCommand & path_cmd,
  const float current_pos[2],
  float base_linear_vel_limit,
  const PositionControllerConfig & config,
  uint64_t now_ms,
  bool is_mode4,
  bool last_at_target,
  const float measured_velocity[2],
  PathFollowerState * state);

}  // namespace orion

#endif  // ORION_CM4__CONTROL__PATH_FOLLOWER_H_
