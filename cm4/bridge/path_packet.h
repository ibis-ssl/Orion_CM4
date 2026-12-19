// このファイルは mode 4 指令の経路領域 (byte 38..60) のデコードを担当する。
//
// 仕様の正本は specs/common/motion_control_packets.md（経路の領域）。
// robot_packet.h は 4 者一致の不変条件があるので経路を足さず、ブリッジ層に閉じる
// （robot_command_ops.h と同じ理由）。2 バイトの値は big endian、range 32.767 の固定小数。

#ifndef ORION_CM4__BRIDGE__PATH_PACKET_H_
#define ORION_CM4__BRIDGE__PATH_PACKET_H_

#include <stdint.h>

#include "path_follower.h"
#include "robot_command_ops.h"
#include "robot_packet.h"

constexpr int kPathEndSpeedOffset = 39;    // byte 39..40
constexpr int kPathVertexOffset = 41;      // 頂点 i は 41 + 5 * i
constexpr int kPathVertexStride = 5;       // x(2) y(2) tolerance(1)
constexpr float kPathToleranceStep = 0.005f;  // 5 mm/LSB

// 64 バイトの受信指令から経路をデコードする。mode 4 かつ PATH_VALID=1 のときだけ
// path->valid を true にする。それ以外は path->valid=false（他モードの値を読まない）。
inline void decodePathCommand(const uint8_t * cmd, orion::PathCommand * path)
{
  *path = orion::PathCommand();
  if (cmd[CONTROL_MODE] != POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE) return;
  if ((cmd[FLAGS] & (1u << kFlagPathValidBit)) == 0) return;

  path->valid = true;
  const uint8_t header = cmd[kPathHeaderOffset];
  path->count = header & 0x07;
  path->generation = (header >> 3) & 0x1F;
  path->end_speed = convertTwoByteToFloat(cmd[kPathEndSpeedOffset], cmd[kPathEndSpeedOffset + 1], 32.767f);
  const int n = path->count > orion::kMaxPathVertices ? orion::kMaxPathVertices : path->count;
  for (int i = 0; i < n; ++i) {
    const uint8_t * v = &cmd[kPathVertexOffset + kPathVertexStride * i];
    orion::PathVertex & out = path->vertex[i];
    out.x_code = convertTwoByteToUInt16(v[0], v[1]);
    out.y_code = convertTwoByteToUInt16(v[2], v[3]);
    out.x = convertTwoByteToFloat(v[0], v[1], 32.767f);
    out.y = convertTwoByteToFloat(v[2], v[3], 32.767f);
    out.tolerance = static_cast<float>(v[4]) * kPathToleranceStep;
  }
}

#endif  // ORION_CM4__BRIDGE__PATH_PACKET_H_
