// このファイルは CM4 診断パケット (UDP multicast 100 バイト固定) の
// レイアウト、エンコード、送信周期判定、ソケット送信を定義する責務を持つ。
//
// 仕様の正本は specs/common/motion_control_packets.md (CM4 診断パケット)。
// 実機 (forward_ai_cmd_v2.cpp) とシミュレータ (cm4_sim.cpp) が共有する。

#ifndef ORION_CM4__BRIDGE__DIAG_PACKET_H_
#define ORION_CM4__BRIDGE__DIAG_PACKET_H_

#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>

#include <string>

#include "config_packet.h"
#include "position_controller.h"

namespace orion
{

constexpr size_t kDiagPacketSize = 100;
constexpr uint8_t kDiagPacketVersion = 1;
constexpr int kDiagPortBase = 50300;
constexpr uint64_t kDiagPeriodicIntervalMs = 50;    // 20 Hz
constexpr uint64_t kDiagMinChangeIntervalMs = 20;   // 変化送信の最小間隔

// flags ビット位置 (byte 2)
constexpr uint8_t kDiagFlagStopEmergencyOut = 0;
constexpr uint8_t kDiagFlagPathActive = 1;
constexpr uint8_t kDiagFlagPathRejected = 2;
constexpr uint8_t kDiagFlagFeedforwardRejected = 3;
constexpr uint8_t kDiagFlagCornerLimited = 4;
constexpr uint8_t kDiagFlagPassthrough = 5;
constexpr uint8_t kDiagFlagBuildDirty = 6;

inline uint8_t hexNibble(char c)
{
  if (c >= '0' && c <= '9') return static_cast<uint8_t>(c - '0');
  if (c >= 'a' && c <= 'f') return static_cast<uint8_t>(c - 'a' + 10);
  if (c >= 'A' && c <= 'F') return static_cast<uint8_t>(c - 'A' + 10);
  return 0;
}

inline void getBuildId(uint8_t out[4])
{
#ifdef ORION_BUILD_ID_HEX
  const char * hex = ORION_BUILD_ID_HEX;
  const size_t len = strlen(hex);
  for (size_t i = 0; i < 4; ++i) {
    if (i * 2 + 1 < len) {
      out[i] = static_cast<uint8_t>((hexNibble(hex[i * 2]) << 4) | hexNibble(hex[i * 2 + 1]));
    } else {
      out[i] = 0;
    }
  }
#else
  memset(out, 0, 4);
#endif
}

inline bool isBuildDirty()
{
#ifdef ORION_BUILD_DIRTY
  return (ORION_BUILD_DIRTY) != 0;
#else
  return false;
#endif
}

inline uint64_t monotonicNowMs()
{
  timespec ts = {};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1000ULL + static_cast<uint64_t>(ts.tv_nsec / 1000000ULL);
}

inline uint16_t saturatingAgeMs(bool has_event, uint64_t event_ms, uint64_t now_ms)
{
  if (!has_event) return 65535;
  if (now_ms <= event_ms) return 0;
  const uint64_t diff = now_ms - event_ms;
  return diff >= 65535ULL ? 65535 : static_cast<uint16_t>(diff);
}

inline void writeU16Le(uint8_t * dst, uint16_t v)
{
  dst[0] = static_cast<uint8_t>(v & 0xFFu);
  dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

inline void writeU32Le(uint8_t * dst, uint32_t v)
{
  dst[0] = static_cast<uint8_t>(v & 0xFFu);
  dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
  dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
  dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

inline void writeF32Le(uint8_t * dst, float v)
{
  uint32_t bits = 0;
  memcpy(&bits, &v, sizeof(bits));
  writeU32Le(dst, bits);
}

struct DiagSnapshot
{
  uint8_t reason = 0;
  uint8_t flags = 0;
  uint8_t control_mode = 0;
  uint32_t uptime_ms = 0;
  uint8_t build_id[4] = {0, 0, 0, 0};
  uint8_t command_check_counter = 0;
  uint8_t tx_check_counter = 0;
  uint8_t feedback_check_counter = 0;
  uint8_t path_header = 0;
  uint16_t command_sequence = 0;
  uint16_t command_age_ms = 65535;
  uint16_t command_interval_max_ms = 0;
  uint16_t feedback_age_ms = 65535;
  uint16_t command_count = 0;
  uint16_t command_lost_count = 0;
  uint16_t command_discard_count = 0;
  uint16_t feedback_discard_count = 0;
  uint16_t config_accept_count = 0;
  uint16_t config_reject_count = 0;
  float output_velocity_r = 0.f;
  float output_velocity_theta = 0.f;
  float position_x = 0.f;
  float position_y = 0.f;
  float target_x = 0.f;
  float target_y = 0.f;
  float target_speed = 0.f;
  float path_remaining = 0.f;
  PositionControllerConfig config;
};

inline void encodeDiagPacket(const DiagSnapshot & s, uint8_t out[kDiagPacketSize])
{
  memset(out, 0, kDiagPacketSize);
  out[0] = kDiagPacketVersion;
  out[1] = s.reason;
  out[2] = s.flags;
  out[3] = s.control_mode;
  writeU32Le(&out[4], s.uptime_ms);
  memcpy(&out[8], s.build_id, 4);
  out[12] = s.command_check_counter;
  out[13] = s.tx_check_counter;
  out[14] = s.feedback_check_counter;
  out[15] = s.path_header;
  writeU16Le(&out[16], s.command_sequence);
  writeU16Le(&out[18], s.command_age_ms);
  writeU16Le(&out[20], s.command_interval_max_ms);
  writeU16Le(&out[22], s.feedback_age_ms);
  writeU16Le(&out[24], s.command_count);
  writeU16Le(&out[26], s.command_lost_count);
  writeU16Le(&out[28], s.command_discard_count);
  writeU16Le(&out[30], s.feedback_discard_count);
  writeU16Le(&out[32], s.config_accept_count);
  writeU16Le(&out[34], s.config_reject_count);
  writeF32Le(&out[36], s.output_velocity_r);
  writeF32Le(&out[40], s.output_velocity_theta);
  writeF32Le(&out[44], s.position_x);
  writeF32Le(&out[48], s.position_y);
  writeF32Le(&out[52], s.target_x);
  writeF32Le(&out[56], s.target_y);
  writeF32Le(&out[60], s.target_speed);
  writeF32Le(&out[64], s.path_remaining);
  writeF32Le(&out[68], s.config.position_gain);
  writeF32Le(&out[72], s.config.integral_gain);
  writeF32Le(&out[76], s.config.derivative_gain);
  writeF32Le(&out[80], s.config.deceleration);
  writeF32Le(&out[84], s.config.position_tolerance);
  writeF32Le(&out[88], s.config.lateral_acceleration);
  writeF32Le(&out[92], s.config.path_deceleration);
  writeF32Le(&out[96], s.config.lookahead_distance);
}

// 20 Hz 定期送信と、reason または実効設定の変化時送信（最小間隔 20 ms）を判定する。
struct DiagEmitter
{
  bool has_sent = false;
  uint64_t last_periodic_ms = 0;
  uint64_t last_tx_ms = 0;
  uint8_t last_reason = 0;
  PositionControllerConfig last_config;

  bool shouldSend(uint64_t now_ms, uint8_t reason, const PositionControllerConfig & config, bool * is_periodic)
  {
    if (!has_sent) {
      has_sent = true;
      last_periodic_ms = now_ms;
      last_tx_ms = now_ms;
      last_reason = reason;
      last_config = config;
      *is_periodic = true;
      return true;
    }

    const bool periodic_due = (now_ms >= last_periodic_ms) && (now_ms - last_periodic_ms >= kDiagPeriodicIntervalMs);
    const bool changed = (reason != last_reason) || !sameConfigTunables(config, last_config);
    const bool change_due =
      changed && (now_ms >= last_tx_ms) && (now_ms - last_tx_ms >= kDiagMinChangeIntervalMs);

    if (!periodic_due && !change_due) {
      *is_periodic = false;
      return false;
    }

    last_tx_ms = now_ms;
    last_reason = reason;
    last_config = config;
    if (periodic_due) {
      last_periodic_ms = now_ms;
      *is_periodic = true;
    } else {
      *is_periodic = false;
    }
    return true;
  }
};

inline int openDiagMulticastSocket(const std::string & multicast_if)
{
  const int sock = socket(AF_INET, SOCK_DGRAM, 0);
  if (sock < 0) {
    perror("socket(diag)");
    return -1;
  }
  const int loop = 1;
  setsockopt(sock, IPPROTO_IP, IP_MULTICAST_LOOP, &loop, sizeof(loop));
  if (!multicast_if.empty()) {
    const in_addr_t ifaddr = inet_addr(multicast_if.c_str());
    if (setsockopt(sock, IPPROTO_IP, IP_MULTICAST_IF, &ifaddr, sizeof(ifaddr)) != 0) {
      fprintf(stderr, "diag setsockopt(IP_MULTICAST_IF, %s) に失敗しました: %s\n", multicast_if.c_str(), strerror(errno));
    }
  }
  return sock;
}

inline sockaddr_in makeDiagDestAddr(int robot_id, int port_base = kDiagPortBase)
{
  sockaddr_in addr = {};
  char group[32];
  snprintf(group, sizeof(group), "224.5.20.%d", 100 + robot_id);
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<uint16_t>(port_base + robot_id));
  addr.sin_addr.s_addr = inet_addr(group);
  return addr;
}

}  // namespace orion

#endif  // ORION_CM4__BRIDGE__DIAG_PACKET_H_
