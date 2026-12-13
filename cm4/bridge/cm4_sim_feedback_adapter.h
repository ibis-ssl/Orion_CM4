// Convert only Simulator feedback consumed by cm4_sim into the shared Crane
// feedback layout. This adapter is intentionally not used by real-device paths.
#ifndef ORION_CM4__BRIDGE__CM4_SIM_FEEDBACK_ADAPTER_H_
#define ORION_CM4__BRIDGE__CM4_SIM_FEEDBACK_ADAPTER_H_

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <cmath>

#include "robot_feedback_packet.h"

namespace orion
{
namespace sim_feedback
{

constexpr size_t kCommonPositionX = 112;
constexpr size_t kCommonPositionY = 116;

enum class FeedbackFormat
{
  LegacySimulator,
  Common,
};

inline uint8_t crc8Atm(const uint8_t * data, size_t size)
{
  uint8_t crc = 0;
  for (size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07) : static_cast<uint8_t>(crc << 1);
    }
  }
  return crc;
}

inline float readFloat(const uint8_t * data, size_t offset)
{
  float value = 0.0f;
  memcpy(&value, data + offset, sizeof(value));
  return value;
}

inline void copyFloat(uint8_t * destination, size_t destination_offset, const uint8_t * source, size_t source_offset)
{
  memcpy(destination + destination_offset, source + source_offset, sizeof(float));
}

// Input layout is selected explicitly by --simulator-feedback-format. No
// checksum-based format guessing is permitted: legacy byte 2 is a dummy 10,
// while common packets use byte 2 as CRC-8/ATM over bytes 3..127.
// Input and output are distinct buffers.
inline bool adaptSimulatorFeedback(
  const uint8_t * source, size_t input_size, FeedbackFormat format, uint8_t * destination,
  float out_position[2])
{
  if (input_size != FEEDBACK_PACKET_SIZE || source[0] != FEEDBACK_SYNC0 || source[1] != FEEDBACK_SYNC1) return false;
  const bool common = format == FeedbackFormat::Common;
  if (common ? source[2] != crc8Atm(source + 3, FEEDBACK_PACKET_SIZE - 3) : source[2] != 10) return false;
  const float x = readFloat(source, common ? kCommonPositionX : FEEDBACK_POS_X_OFFSET);
  const float y = readFloat(source, common ? kCommonPositionY : FEEDBACK_POS_Y_OFFSET);
  if (!std::isfinite(x) || !std::isfinite(y)) return false;

  if (common) {
    memcpy(destination, source, FEEDBACK_PACKET_SIZE);
    out_position[0] = x;
    out_position[1] = y;
    return true;
  }

  memset(destination, 0, FEEDBACK_PACKET_SIZE);
  destination[0] = FEEDBACK_SYNC0;
  destination[1] = FEEDBACK_SYNC1;
  destination[3] = source[3];             // simulator-owned, self-running counter
  destination[4] = source[14];            // tx_cycle_count
  copyFloat(destination, 13, source, 4);  // imu yaw [deg]
  memcpy(destination + 5, source + 16, 8); // current error id/info/value
  destination[17] = source[12];
  destination[18] = source[13];
  destination[19] = source[28];
  copyFloat(destination, 24, source, 8);  // BLDC battery voltage
  // Legacy Simulator kick type is not the common kick_state_div10.
  // Simulator does not track kick state, so leave it zero.
  destination[29] = source[33];
  memcpy(destination + 30, source + 34, 2);
  copyFloat(destination, 20, source, 36); // differential angle
  copyFloat(destination, 32, source, 40); // capacitor voltage
  copyFloat(destination, kCommonPositionX, source, FEEDBACK_POS_X_OFFSET);
  copyFloat(destination, kCommonPositionY, source, FEEDBACK_POS_Y_OFFSET);
  copyFloat(destination, 120, source, 52); // global odometry velocity
  copyFloat(destination, 124, source, 56);
  memcpy(destination + 56, source + 24, 4); // motor current
  memcpy(destination + 60, source + 29, 4); // motor temperature

  // Legacy float array [64..119] has the same signals in a different order.
  // Reorder by meaning rather than dropping currently-zero simulated fields.
  copyFloat(destination, 36, source, 64); // mouse odometry x/y
  copyFloat(destination, 40, source, 68);
  copyFloat(destination, 44, source, 72); // mouse global velocity x/y
  copyFloat(destination, 48, source, 76);
  copyFloat(destination, 64, source, 80); // output velocity x/y
  copyFloat(destination, 68, source, 84);
  for (size_t i = 0; i < 4; ++i) copyFloat(destination, 72 + i * 4, source, 88 + i * 4);
  for (size_t i = 0; i < 3; ++i) copyFloat(destination, 88 + i * 4, source, 104 + i * 4);
  copyFloat(destination, 52, source, 116); // mouse quality

  // CM4's simulator source does not supply steering data; the common protocol
  // specifies this encoded value as zero radians.
  for (size_t i = 0; i < 4; ++i) {
    destination[100 + i * 2] = 0x7F;
    destination[101 + i * 2] = 0xFF;
  }

  destination[2] = crc8Atm(destination + 3, FEEDBACK_PACKET_SIZE - 3);
  out_position[0] = x;
  out_position[1] = y;
  return true;
}

}  // namespace sim_feedback
}  // namespace orion

#endif  // ORION_CM4__BRIDGE__CM4_SIM_FEEDBACK_ADAPTER_H_
