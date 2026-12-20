// このファイルは、mode 4 の経路 (PATH_*) から position_controller への入力
// （目標点・通過速度・速度上限）を決める経路追従の計算を定義する責務を持つ。
//
// 仕様の正本は specs/common/motion_control_packets.md の「経路追従」
// （手順 1〜5、区間の選択、停止点）。
//
// 【最重要の制約】position_controller.h と同じく transport 非依存であること。
// パケットのバイト列・UDP・ROS を知ってはならない。経路は bridge/path_packet.h が
// デコードして PathCommand として渡す。実機 (forward_ai_cmd_v2) と cm4_sim が同じ
// 翻訳単位を使うことが、実機とシミュレータの挙動一致の保証になる。
//
// position_controller の制御則は変えない。ここは computePositionControl() の
// 「前」に呼び、入力の目標位置・終端速度・速度上限だけを差し替える。停止点の通過判定に
// 使う制御結果は、呼び出し側が「後」に notifyPathFollowControlResult() で戻す。

#ifndef ORION_CM4__CONTROL__PATH_FOLLOWER_H_
#define ORION_CM4__CONTROL__PATH_FOLLOWER_H_

#include <stdint.h>

#include "position_controller.h"

namespace orion
{

constexpr int kMaxPathVertices = 4;
// 連続する 2 頂点の距離の下限 [m]。区間 1 以降にだけ課す（区間 0 は機体位置が始点）。
constexpr float kPathMinSegmentLength = 0.05f;
// 機体から折れ線までの距離の上限 [m]。これを超えたら経路を使わない。
constexpr float kPathMaxCrossTrack = 0.5f;
// 経路を使わなかった期間がこれを超えたら保持を消す [ms]（制御ループの周期で判定する）。
constexpr uint64_t kPathHoldClearMs = 30;
// 区間の距離が同等とみなす差 [m]。同等なら前の区間を優先する。
constexpr float kPathSegmentTieDistance = 0.02f;
// 停止点を通過済みとみなす実測速度の上限 [m/s]。
constexpr float kPathStopSpeedThreshold = 0.05f;
// 停止点の近傍（この距離以内）に留まったまま経過したら通過済みとみなす [m] / [ms]。
constexpr float kPathStopNearDistance = 0.05f;
constexpr uint64_t kPathStopTimeoutMs = 500;
// φ がこれ未満なら角の上限を設けない [rad]（1°）、これを超えたら v = 0 [rad]（170°）。
constexpr float kPathStraightAngle = 0.017453293f;
constexpr float kPathUturnAngle = 2.9670597f;

struct PathVertex
{
  float x = 0.f;
  float y = 0.f;
  // 符号化した 2 バイトの値（区間の保持の一致判定に使う。float の比較はしない）。
  uint16_t x_code = 0;
  uint16_t y_code = 0;
  // 許容誤差 [m]。頂点 0 と終点では使わない。0 は停止点（途中の頂点のみ）。
  float tolerance = 0.f;
};

// デコード済みの経路。
struct PathCommand
{
  bool valid = false;  // mode 4 かつ PATH_VALID=1
  uint8_t count = 0;   // PATH_HEADER bit0..2
  uint8_t generation = 0;
  float end_speed = 0.f;
  PathVertex vertex[kMaxPathVertices];
};

enum class PathStatus : uint8_t {
  NotRequested,  // PATH_VALID が 0、または経路追従が無効。基本指令のサブゴールを使う
  Rejected,      // PATH_VALID=1 だが検査で使わなかった。基本指令のサブゴールを使う
  Active,        // 経路で制御している
};

enum class PathRejectReason : uint8_t {
  None,
  BadVertexCount,
  BadCoordinate,
  ShortSegment,
  BadEndSpeed,
  TooFarFromPath,
  BadTolerance,
};

// 経路追従の状態。呼び出し側がロボットごとに持つ（control_state の隣）。
struct PathFollowState
{
  // 現在の区間の始点頂点の符号化値と世代番号（区間は前へだけ進める）。
  bool has_hold = false;
  uint16_t hold_x_code = 0;
  uint16_t hold_y_code = 0;
  uint8_t hold_generation = 0;
  // 頂点 1 の進入方向（頂点 0 の位置雑音で φ_1 が揺れるのを防ぐ）。頂点 1 の符号化値で対応づける。
  bool has_dir_hold = false;
  uint16_t dir_hold_x_code = 0;
  uint16_t dir_hold_y_code = 0;
  float dir_hold[2] = {0.f, 0.f};
  // 通過済みの停止点（符号化値）。crane が頂点を除いて配列がずれても追従できる。
  bool has_passed_stop = false;
  uint16_t passed_stop_x_code = 0;
  uint16_t passed_stop_y_code = 0;
  // 直前の周期で現在の区間の終わりが未通過の停止点だったか。
  bool awaiting_stop = false;
  uint16_t awaiting_stop_x_code = 0;
  uint16_t awaiting_stop_y_code = 0;
  PositionControllerReason last_reason = PositionControllerReason::Ok;
  bool has_last_reason = false;
  uint64_t stop_near_since_ms = 0;
  bool stop_near = false;
  // 速度の推定（停止点の判定用。位置の差分）。
  float ref_pos[2] = {0.f, 0.f};
  uint64_t ref_time_ms = 0;
  bool has_ref = false;
  float speed = 0.f;
  // 経路を最後に使った時刻。
  bool has_last_use = false;
  uint64_t last_use_ms = 0;
};

void resetPathFollowState(PathFollowState * state);

struct PathFollowInput
{
  float current_pos[2] = {0.f, 0.f};  // feedback の vision_based_position
  float linear_velocity_limit = 0.f;  // 受けた指令の LINEAR_VELOCITY_LIMIT
  uint64_t feedback_time_ms = 0;
  uint64_t now_ms = 0;
};

struct PathFollowResult
{
  PathStatus status = PathStatus::NotRequested;
  PathRejectReason reject_reason = PathRejectReason::None;
  // status == Active のときだけ有効。position_controller の入力へ差し替える。
  float target[2] = {0.f, 0.f};
  float terminal_velocity_xy[2] = {0.f, 0.f};
  float terminal_velocity = 0.f;
  float linear_velocity_limit = 0.f;
  // 射影した点がある区間の進行方向（単位ベクトル）。経路方向と直交方向を分ける制御に使う。
  float direction[2] = {0.f, 0.f};
  // 射影した点から経路の終点までの長さ [m]。
  float path_remaining = 0.f;
  // 角（または停止点・終点）の上限が速度の上限を `linear_velocity_limit` より下げている。
  bool corner_limited = false;
  uint8_t segment_index = 0;
};

// 経路から position_controller の入力を決める。path.valid が false なら状態を維持し
// NotRequested を返す（保持の消去は kPathHoldClearMs の経過で行う）。
PathFollowResult computePathFollow(
  const PathCommand & path, const PathFollowInput & input, const PositionControllerConfig & config,
  PathFollowState * state);

// computePositionControl() の結果を戻す。停止点の通過判定に使う。
void notifyPathFollowControlResult(PathFollowState * state, PositionControllerReason reason);

const char * toString(PathRejectReason reason);

}  // namespace orion

#endif  // ORION_CM4__CONTROL__PATH_FOLLOWER_H_
