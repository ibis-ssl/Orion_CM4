// このファイルは 64 バイトのロボット指令バッファに対する共有操作を定義する責務を持つ。
//
// 【なぜブリッジ層に置くか】
// robot_packet.h は crane / G474_Orion_main / framework の 3 者と「4 者一致」を
// 保つことが不変条件で、ヘッダ自身が crane 版との意図的な差分を 2 点だけと
// 宣言している。CM4 専用のヘルパをそちらへ足すとその差分リストが育ち、
// robot_packet_layout_test.cpp が守っているドリフト検査の前提が緩む。
// また position_controller.h は transport 非依存を HARD CONSTRAINT にしており、
// パケットのバイト列を知ってはならない。両者の「あいだ」がここである。
//
// 【なぜ共有するか】
// 安全停止の副作用 (STOP_EMERGENCY を立てる / kick・dribble・chip を落とす) は
// 実機経路・sim の位置制御経路・sim の素通し経路の 3 箇所で必要になる。
// 実際、素通し経路だけ ENABLE_CHIP のクリアが漏れていた。制御則は共有ソースに
// したのに「制御則の結論をパケットへ書き戻す部分」が共有されていなかったのが
// 原因なので、そこを閉じる。
//
// mode 3 / mode 4 の送信フローを統合するものではない。あれは A/B 比較のために
// 意図的に分けてある (doc/control_packet.md の「2 つの経路」)。ここで共有するのは
// フローではなくバイト操作だけである。

#ifndef ORION_CM4__BRIDGE__ROBOT_COMMAND_OPS_H_
#define ORION_CM4__BRIDGE__ROBOT_COMMAND_OPS_H_

#include <stdint.h>
#include <string.h>

#include "position_controller.h"
#include "robot_packet.h"

// 制御パケット拡張 (specs/common/control_packet.md, motion_control_packets.md)。
// 4 者一致の robot_packet.h には足さず、ブリッジ層の操作として閉じる。
constexpr uint8_t kFlagPathValidBit = 6;
constexpr uint8_t kFlagSequenceValidBit = 7;
constexpr int kPathHeaderOffset = 38;
constexpr int kPathDataEndOffset = 61;  // byte 38..60 が経路領域 (23 バイト)
constexpr int kTxSequenceOffset = 61;   // byte 61..62 が TX_SEQUENCE (uint16 big endian)
constexpr int kCommandReservedOffset = 63;
constexpr uint16_t kSequenceForwardWindow = 1000;
constexpr uint16_t kSequenceBackwardThreshold = 64536;  // 65536 - 1000

// 2 バイト固定小数をオフセット指定で書く。
inline void writeTwoByte(uint8_t * cmd, int offset, float value, float range)
{
  forward(&cmd[offset], &cmd[offset + 1], value, range);
}

// mode 3 (極座標速度) を書き込む。CONTROL_MODE_ARGS は union なので、
// CONTROL_MODE を 3 にしたうえで対応する args を書くこと。
inline void applyPolarVelocity(uint8_t * cmd, float r, float theta)
{
  // 位置制御の周期出力に4WSの校正・手動許可を引き継がない。
  constexpr uint8_t pad_flags = (1u << 4) | (1u << 5);
  cmd[FLAGS] &= (uint8_t)~pad_flags;
  cmd[CONTROL_MODE] = (uint8_t)POLAR_VELOCITY_TARGET_MODE;
  writeTwoByte(cmd, CONTROL_MODE_ARGS + 0, r, 32.767f);
  writeTwoByte(cmd, CONTROL_MODE_ARGS + 2, theta, 32.767f);
}

// 安全停止の副作用。速度をゼロにするのは呼び出し側 (経路ごとに書き方が違う)。
//
// 古いキック/ドリブル指令を撃ち続けないために kick・dribble・chip も落とす。
// crane 断で止めたのにコンデンサが溜まっていてキックだけ飛ぶ、という事故を防ぐ。
inline void applySafetyStop(uint8_t * cmd)
{
  cmd[FLAGS] = (uint8_t)(cmd[FLAGS] | (uint8_t)(1u << STOP_EMERGENCY));
  cmd[KICK_POWER] = 0;
  cmd[DRIBBLE_POWER] = 0;
  cmd[FLAGS] = (uint8_t)(cmd[FLAGS] & (uint8_t)~(1u << ENABLE_CHIP));
}

// 指令が CM4 に留まっていた時間を、Vision の経過時間（byte 20..21）へ足す。
//
// G474 は「LATENCY + ELAPSED + check_counter が最後に変わってからの時間」だけ、受けた Vision 座標を
// odom で進める。位置制御では CM4 が check_counter を採番して古い指令の座標を送り直すので、
// 最後の項が毎回 0 に戻り、指令が届いてからの時間が抜ける（指令が 90 ms 空くと 2 m/s で 18 cm）。
// 停止判定（500 ms 超）が G474 とずれないように、CM4 の位置制御にも同じ値を渡すこと。
inline uint16_t visionElapsedWithCommandAge(uint16_t elapsed_ms, uint64_t command_age_ms)
{
  const uint64_t room = 65535u - elapsed_ms;
  return (uint16_t)(elapsed_ms + (command_age_ms > room ? room : command_age_ms));
}

// 指令の途絶で CM4 が停止を送っているときに、G474 へ送る経過時間。
//
// G474 はこの値が 500 ms 以上だと Vision 途絶とみなしてブザーを鳴らす。crane を止めただけで鳴らないように、
// 滞留時間を足した値は 499 ms で止める。減速中も位置の補償は要るので、加算そのものはやめない。
// 受けた値が元から 500 ms 以上（本当の Vision 途絶）なら、そのまま伝える。
inline uint16_t visionElapsedForStaleCommand(uint16_t received_ms, uint16_t with_age_ms)
{
  constexpr uint16_t kBelowVisionLostMs = 499;
  if (received_ms > kBelowVisionLostMs) return received_ms;
  return with_age_ms < kBelowVisionLostMs ? with_age_ms : kBelowVisionLostMs;
}

inline void writeVisionElapsed(uint8_t * cmd, uint16_t elapsed_ms)
{
  cmd[ELAPSED_TIME_MS_SINCE_LAST_VISION_HIGH] = (uint8_t)(elapsed_ms >> 8);
  cmd[ELAPSED_TIME_MS_SINCE_LAST_VISION_LOW] = (uint8_t)(elapsed_ms & 0xFF);
}

// CM4 が採番する check_counter の次の値。
//
// G474 の checkConnect2AI() も simulator-cli も「前回と同じ値」を無視するので、
// 送信ごとに必ず変えなければならない。crane と同じ 0..200 の巡回にしてある。
inline uint8_t nextCheckCounter(uint8_t current) { return (current >= 200) ? 0 : (uint8_t)(current + 1); }

// 空スロット (コマンド 64 バイトが全ゼロ) か。
//
// crane は担当しないスロットをゼロ埋めする。framework の ibisSlotIsEmpty() と
// 同じ判定で、実機経路と cm4_sim が同じ扱いをし続ける必要がある。
inline bool commandSlotIsEmpty(const uint8_t * cmd)
{
  for (int i = 0; i < (int)sizeof(RobotCommandSerializedV2); i++) {
    if (cmd[i] != 0) return false;
  }
  return true;
}

// デコード済みの mode 4 指令から、位置制御器の入力のうち
// 「パケット由来のフィールドだけ」を埋める。
//
// 時刻と feedback は transport ごとに持ち方が違うので呼び出し側が埋める。
// パケット → 制御器入力の対応をここに 1 本化するのが重要で、実機と sim で
// 別々に書くと、crane が mode 4 にフィールドを足したときに片方だけ直されて
// 挙動が静かに分岐する。この変更が防ごうとしている失敗様式そのものである。
inline void fillCommandFields(orion::PositionControllerInput * in, const RobotCommandV2 & cmd)
{
  in->target_global_pos[0] = cmd.target_global_pos[0];
  in->target_global_pos[1] = cmd.target_global_pos[1];
  in->terminal_velocity_xy[0] = cmd.mode_args.position_target.terminal_velocity_x;
  in->terminal_velocity_xy[1] = cmd.mode_args.position_target.terminal_velocity_y;
  in->terminal_velocity = cmd.terminal_velocity;
  in->linear_velocity_limit = cmd.linear_velocity_limit;
  in->stop_emergency = cmd.stop_emergency;
  in->vision_available = cmd.is_vision_available;
  in->elapsed_time_ms_since_last_vision = cmd.elapsed_time_ms_since_last_vision;
  // 機体の向き。機体座標の遅延補償と速度の写像の補正にだけ使う（向きは保持される前提で、Vision の遅れは問題にならない）。
  in->has_heading = cmd.is_vision_available;
  in->heading = cmd.vision_global_theta;
}

// 機体ごとの送信連番 (TX_SEQUENCE) を追跡し、欠落数を数える。
struct SequenceTracker
{
  bool has_base = false;
  uint16_t last_seq = 0;
  uint16_t last_valid_seq = 0;
  uint16_t lost_count = 0;
};

// 長さと CHECK_COUNTER の検査を通ったデータグラムに対し、全ゼロ判定より前に呼ぶ。
inline void updateSequenceTracker(SequenceTracker * tracker, const uint8_t * cmd)
{
  const bool seq_valid = (cmd[FLAGS] & (1u << kFlagSequenceValidBit)) != 0;
  if (!seq_valid) {
    tracker->has_base = false;
    tracker->last_valid_seq = 0;
    return;
  }

  const uint16_t seq = convertTwoByteToUInt16(cmd[kTxSequenceOffset], cmd[kTxSequenceOffset + 1]);
  tracker->last_valid_seq = seq;
  if (!tracker->has_base) {
    tracker->last_seq = seq;
    tracker->has_base = true;
    return;
  }

  const uint16_t diff = static_cast<uint16_t>(seq - tracker->last_seq);
  if (diff >= 1 && diff <= kSequenceForwardWindow) {
    tracker->lost_count = static_cast<uint16_t>(tracker->lost_count + (diff - 1));
    tracker->last_seq = seq;
  } else if (diff == 0 || diff >= kSequenceBackwardThreshold) {
    // 重複または 1000 個以内の順序入れ替わり。数えず、基準も変えない。
  } else {
    // crane 再起動とみなして基準を取り直す。数えない。
    tracker->last_seq = seq;
  }
}

// Main / simulator-cli へ渡す前に FLAGS bit 6・7 と対応領域をクリアする。
// mode 4 で PATH_VALID=1 のときだけ経路領域 (38..60) をゼロにし、他モードの値を消さない。
inline void sanitizeOutgoingCommand(uint8_t * tx_cmd, uint8_t rx_control_mode, uint8_t rx_flags)
{
  const uint8_t mask = static_cast<uint8_t>((1u << kFlagPathValidBit) | (1u << kFlagSequenceValidBit));
  tx_cmd[FLAGS] = static_cast<uint8_t>(tx_cmd[FLAGS] & static_cast<uint8_t>(~mask));
  if (rx_control_mode == POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE &&
      (rx_flags & (1u << kFlagPathValidBit)) != 0) {
    memset(&tx_cmd[kPathHeaderOffset], 0, static_cast<size_t>(kPathDataEndOffset - kPathHeaderOffset));
  }
  if ((rx_flags & (1u << kFlagSequenceValidBit)) != 0) {
    tx_cmd[kTxSequenceOffset] = 0;
    tx_cmd[kTxSequenceOffset + 1] = 0;
  }
}

#endif  // ORION_CM4__BRIDGE__ROBOT_COMMAND_OPS_H_
