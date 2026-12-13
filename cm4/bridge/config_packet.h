// このファイルは crane から位置制御の調整値を稼働中に変更するための
// 設定パケット (UDP 28 バイト v2 / 40 バイト v3) の形式・検証・適用を定義する責務を持つ。
//
// 追従性能の調整パラメータ (kp, ki, kd, deceleration, position_tolerance,
// lateral_acceleration, path_deceleration, lookahead_distance) のみを載せ、
// 安全停止のタイムアウト等の閾値は含めない。実機 (forward_ai_cmd_v2.cpp) と
// シミュレータ (cm4_sim.cpp) の双方が本ヘッダを介してパケットを受信する。

#ifndef ORION_CM4__BRIDGE__CONFIG_PACKET_H_
#define ORION_CM4__BRIDGE__CONFIG_PACKET_H_

#include <arpa/inet.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cmath>
#include <cstddef>

#include "position_controller.h"

namespace orion
{

// v2: 28 バイト固定、v3: 40 バイト固定。crane 側の送信実装と揃えること (specs/common/motion_control_packets.md)。
//
//   0..3   magic 'O','C','4','C'
//   4      version (2 または 3)
//   5      robot_id (0xFF = 全機に適用、UDP宛先は機体ごとに指定)
//   6..7   予約 (0)
//   8..11  position_gain        float32 little endian
//   12..15 deceleration         float32 little endian
//   16..19 position_tolerance   float32 little endian
//   20..23 integral_gain        float32 little endian
//   24..27 derivative_gain      float32 little endian
//   --- 以下 version 3 のみ ---
//   28..31 lateral_acceleration float32 little endian
//   32..35 path_deceleration    float32 little endian
//   36..39 lookahead_distance   float32 little endian
constexpr size_t kConfigPacketSize = 28;
constexpr uint8_t kConfigPacketVersion = 2;
constexpr size_t kConfigPacketSizeV3 = 40;
constexpr uint8_t kConfigPacketVersionV3 = 3;
constexpr uint8_t kConfigPacketBroadcastId = 0xFF;
constexpr int kDefaultConfigPort = 12350;

// 受理する範囲。「効くかどうか」ではなく「危険でないこと」だけを見る。
// 範囲外は黙ってクランプせずデータグラムごと捨てて理由をログに出す。
// クランプすると crane 側の表示と実機の実効値が食い違ったまま気付けない。
constexpr float kConfigPositionGainMax = 20.0f;
constexpr float kConfigDecelerationMax = 20.0f;      // [m/s^2]
constexpr float kConfigPositionToleranceMax = 1.0f;  // [m]
// 積分ゲイン [1/s^2]。P ゲインと同じ桁まで許す。
constexpr float kConfigIntegralGainMax = 20.0f;
// 微分ゲイン [無次元]。実測速度にそのまま掛かるので 1.0 を超えると
// 「自分の速度以上に打ち消す」ことになり発振側へ倒れる。余裕を見て 5.0 まで。
constexpr float kConfigDerivativeGainMax = 5.0f;
// version 3 追加項目の範囲
constexpr float kConfigLateralAccelerationMin = 0.1f;   // [m/s^2]
constexpr float kConfigLateralAccelerationMax = 10.0f;  // [m/s^2]
constexpr float kConfigPathDecelerationMin = 0.1f;      // [m/s^2]
constexpr float kConfigPathDecelerationMax = 20.0f;     // [m/s^2]
constexpr float kConfigLookaheadDistanceMin = 0.05f;    // [m]
constexpr float kConfigLookaheadDistanceMax = 1.0f;     // [m]

enum class ConfigPacketStatus {
  Applied,
  NotForThisRobot,
  WrongSize,
  BadMagic,
  UnsupportedVersion,
  OutOfRange,
};

inline const char * toString(ConfigPacketStatus status)
{
  switch (status) {
    case ConfigPacketStatus::Applied: return "Applied";
    case ConfigPacketStatus::NotForThisRobot: return "NotForThisRobot";
    case ConfigPacketStatus::WrongSize: return "WrongSize";
    case ConfigPacketStatus::BadMagic: return "BadMagic";
    case ConfigPacketStatus::UnsupportedVersion: return "UnsupportedVersion";
    case ConfigPacketStatus::OutOfRange: return "OutOfRange";
  }
  return "Unknown";
}

inline float readFloatLe(const uint8_t * p)
{
  float v = 0.f;
  memcpy(&v, p, sizeof(v));
  return v;
}

// 負値も弾く。kp < 0 は目標から遠ざかる向きへ加速し、decel < 0 は制動エンベロープの
// 平方根の中身を負にする。tolerance < 0 は停止判定が永久に成立しなくなる。
inline bool configValueInRange(float v, float max_value) { return std::isfinite(v) && v >= 0.f && v <= max_value; }

inline bool configValueInClosedRange(float v, float min_value, float max_value)
{
  return std::isfinite(v) && v >= min_value && v <= max_value;
}

inline bool configIsForMe(uint8_t dst_id, const int * robot_ids, size_t robot_count)
{
  if (dst_id == kConfigPacketBroadcastId) return true;
  for (size_t i = 0; i < robot_count; ++i) {
    if (robot_ids[i] == static_cast<int>(dst_id)) return true;
  }
  return false;
}

// 成功したときだけ config の調整値を書き換える。失敗時は config を触らない。
// version 2 (28B) と version 3 (40B) の両方を受ける。version 2 を受けたときは
// 追加 3 項目 (lateral_acceleration, path_deceleration, lookahead_distance) を変えない。
inline ConfigPacketStatus decodeConfigPacket(
  const uint8_t * buf, size_t len, const int * robot_ids, size_t robot_count, PositionControllerConfig * config,
  uint8_t * out_dst_id = nullptr)
{
  if (len != kConfigPacketSize && len != kConfigPacketSizeV3) return ConfigPacketStatus::WrongSize;
  if (buf[0] != 'O' || buf[1] != 'C' || buf[2] != '4' || buf[3] != 'C') return ConfigPacketStatus::BadMagic;
  const uint8_t version = buf[4];
  if (version != kConfigPacketVersion && version != kConfigPacketVersionV3) return ConfigPacketStatus::UnsupportedVersion;
  if ((version == kConfigPacketVersion && len != kConfigPacketSize) ||
      (version == kConfigPacketVersionV3 && len != kConfigPacketSizeV3)) {
    return ConfigPacketStatus::WrongSize;
  }
  if (out_dst_id) *out_dst_id = buf[5];
  if (!configIsForMe(buf[5], robot_ids, robot_count)) return ConfigPacketStatus::NotForThisRobot;

  const float position_gain = readFloatLe(&buf[8]);
  const float deceleration = readFloatLe(&buf[12]);
  const float position_tolerance = readFloatLe(&buf[16]);
  const float integral_gain = readFloatLe(&buf[20]);
  const float derivative_gain = readFloatLe(&buf[24]);
  if (!configValueInRange(position_gain, kConfigPositionGainMax) || !configValueInRange(deceleration, kConfigDecelerationMax) ||
    !configValueInRange(position_tolerance, kConfigPositionToleranceMax) || !configValueInRange(integral_gain, kConfigIntegralGainMax) ||
    !configValueInRange(derivative_gain, kConfigDerivativeGainMax)) {
    return ConfigPacketStatus::OutOfRange;
  }

  float lateral_acceleration = config->lateral_acceleration;
  float path_deceleration = config->path_deceleration;
  float lookahead_distance = config->lookahead_distance;
  if (version == kConfigPacketVersionV3) {
    lateral_acceleration = readFloatLe(&buf[28]);
    path_deceleration = readFloatLe(&buf[32]);
    lookahead_distance = readFloatLe(&buf[36]);
    if (!configValueInClosedRange(lateral_acceleration, kConfigLateralAccelerationMin, kConfigLateralAccelerationMax) ||
        !configValueInClosedRange(path_deceleration, kConfigPathDecelerationMin, kConfigPathDecelerationMax) ||
        !configValueInClosedRange(lookahead_distance, kConfigLookaheadDistanceMin, kConfigLookaheadDistanceMax)) {
      return ConfigPacketStatus::OutOfRange;
    }
  }

  config->position_gain = position_gain;
  config->deceleration = deceleration;
  config->position_tolerance = position_tolerance;
  config->integral_gain = integral_gain;
  config->derivative_gain = derivative_gain;
  config->lateral_acceleration = lateral_acceleration;
  config->path_deceleration = path_deceleration;
  config->lookahead_distance = lookahead_distance;
  return ConfigPacketStatus::Applied;
}

// 「変わったか」だけを見るので誤差許容は入れない。イプシロン比較にすると、
// 現地で 0.001 刻みに詰めたときにログが出なくなり、設定が届いたのか
// 落ちたのかが分からなくなる。
inline bool sameConfigTunables(const PositionControllerConfig & a, const PositionControllerConfig & b)
{
  return a.position_gain == b.position_gain && a.integral_gain == b.integral_gain && a.derivative_gain == b.derivative_gain &&
    a.deceleration == b.deceleration && a.position_tolerance == b.position_tolerance &&
    a.lateral_acceleration == b.lateral_acceleration && a.path_deceleration == b.path_deceleration &&
    a.lookahead_distance == b.lookahead_distance;
}

struct ConfigReceiver
{
  uint64_t applied_count = 0;
  uint64_t rejected_count = 0;
  // 直近に出した拒否ログの理由。同じ理由の連続はログを抑制する。
  ConfigPacketStatus last_rejected = ConfigPacketStatus::Applied;
};

// 設定ポートを bind した非ブロッキング UDP ソケットを返す。失敗なら -1。
//
// 各CM4のIP宛てユニキャストと診断用loopbackの双方を受けるためINADDR_ANYにbindする。
// SO_REUSEADDR は付けない。同じポートを 2 プロセスが bind できてしまうと、
// 設定パケットが両者に振り分けられて「たまに効かない」状態になる。
inline int openConfigSocket(int port)
{
  const int sock = socket(AF_INET, SOCK_DGRAM, 0);
  if (sock < 0) {
    perror("socket(config)");
    return -1;
  }
  struct sockaddr_in addr;
  memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<uint16_t>(port));
  addr.sin_addr.s_addr = INADDR_ANY;
  if (bind(sock, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) != 0) {
    fprintf(stderr, "bind(config 0.0.0.0:%d) に失敗しました\n", port);
    close(sock);
    return -1;
  }
  int nonblock = 1;
  ioctl(sock, FIONBIO, &nonblock);
  return sock;
}

// 設定ソケットを空になるまで読み、有効なパケットを順に適用する。
//
// ログは「値が変わったとき」と「拒否理由が変わったとき」だけ出す。crane は
// 同じ値を定期送信するので、毎回出すと現地で本当に読みたいログが流れてしまう。
template <typename OnResultFn>
inline void drainConfigSocketWithCallback(
  int sock, const int * robot_ids, size_t robot_count, PositionControllerConfig * config, ConfigReceiver * state,
  OnResultFn on_result)
{
  // 40バイト以外のデータグラムもWrongSizeとして数えるために余裕を持たせる。
  uint8_t buf[64];
  while (true) {
    const ssize_t n = recv(sock, buf, sizeof(buf), MSG_DONTWAIT | MSG_TRUNC);
    if (n < 0) break;  // EAGAIN: 受信キューが空

    PositionControllerConfig candidate = *config;
    uint8_t dst_id = kConfigPacketBroadcastId;
    const ConfigPacketStatus status =
      decodeConfigPacket(buf, static_cast<size_t>(n), robot_ids, robot_count, &candidate, &dst_id);
    // 他機宛は異常ではないので数えもログもしない。
    if (status == ConfigPacketStatus::NotForThisRobot) continue;

    if (status != ConfigPacketStatus::Applied) {
      state->rejected_count++;
      on_result(false, dst_id);
      if (state->last_rejected != status) {
        state->last_rejected = status;
        fprintf(stderr, "位置制御の設定パケットを拒否しました: %s\n", toString(status));
      }
      continue;
    }

    state->applied_count++;
    on_result(true, dst_id);
    if (!sameConfigTunables(candidate, *config)) {
      printf(
        "位置制御の設定を更新: kp %.3f -> %.3f / ki %.3f -> %.3f / kd %.3f -> %.3f / decel %.3f -> %.3f / tol %.4f -> %.4f"
        " / lat_acc %.3f -> %.3f / path_decel %.3f -> %.3f / lookahead %.3f -> %.3f\n",
        static_cast<double>(config->position_gain), static_cast<double>(candidate.position_gain), static_cast<double>(config->integral_gain),
        static_cast<double>(candidate.integral_gain), static_cast<double>(config->derivative_gain),
        static_cast<double>(candidate.derivative_gain), static_cast<double>(config->deceleration),
        static_cast<double>(candidate.deceleration), static_cast<double>(config->position_tolerance),
        static_cast<double>(candidate.position_tolerance), static_cast<double>(config->lateral_acceleration),
        static_cast<double>(candidate.lateral_acceleration), static_cast<double>(config->path_deceleration),
        static_cast<double>(candidate.path_deceleration), static_cast<double>(config->lookahead_distance),
        static_cast<double>(candidate.lookahead_distance));
    }
    *config = candidate;
    // 次に拒否が起きたら 1 行出す。
    state->last_rejected = ConfigPacketStatus::Applied;
  }
}

inline void drainConfigSocket(int sock, const int * robot_ids, size_t robot_count, PositionControllerConfig * config, ConfigReceiver * state)
{
  drainConfigSocketWithCallback(sock, robot_ids, robot_count, config, state, [](bool, uint8_t) {});
}

}  // namespace orion

#endif  // ORION_CM4__BRIDGE__CONFIG_PACKET_H_
