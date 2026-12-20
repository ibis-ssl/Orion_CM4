// feedback の購読テーブル（unicast 配信先の管理）。
//
// 仕様: specs/common/feedback_subscription.md
// 受信者が 6B の購読パケットを送ると、送信元 ip:port が TTL 付きで登録される。
// 実機の robot_feedback.out と cm4_sim.out が同じ実装を共有する。
// 時刻は呼び出し側が単調時計の秒で渡す（単体テストで時間を進められるように）。
#pragma once

#include <netinet/in.h>
#include <stddef.h>
#include <stdint.h>

#include <vector>

#include "robot_feedback_packet.h"  // feedbackCrc8

namespace orion
{

constexpr size_t kFeedbackSubPacketSize = 6;
constexpr uint8_t kFeedbackSubSync0 = 0xAB;
constexpr uint8_t kFeedbackSubSync1 = 0x5B;
constexpr uint8_t kFeedbackSubVersion = 1;
constexpr uint8_t kFeedbackSubMaxTtlS = 60;
constexpr size_t kFeedbackSubMaxSubscribers = 8;
constexpr int kFeedbackSubDefaultPort = 12360;

enum class SubResult {
  Added,
  Renewed,
  Removed,
  Ignored,   // 解除要求だが未登録
  Rejected,  // 長さ・同期値・CRC・version・ttl の不正
  Full,      // 上限超過
};

// テストと送信側ツールが共有するエンコーダ。
inline void encodeFeedbackSubscribe(uint8_t out[kFeedbackSubPacketSize], uint8_t ttl_s)
{
  out[0] = kFeedbackSubSync0;
  out[1] = kFeedbackSubSync1;
  out[3] = kFeedbackSubVersion;
  out[4] = ttl_s;
  out[5] = 0;
  out[2] = feedbackCrc8(out + 3, 3);
}

class FeedbackSubscribers
{
public:
  struct Entry
  {
    uint32_t addr_be;  // network byte order
    uint16_t port_be;  // network byte order
    double expires_s;
  };

  SubResult handle(const void * data, size_t size, uint32_t addr_be, uint16_t port_be, double now_s)
  {
    const uint8_t * p = static_cast<const uint8_t *>(data);
    if (size != kFeedbackSubPacketSize || p[0] != kFeedbackSubSync0 || p[1] != kFeedbackSubSync1 ||
        p[2] != feedbackCrc8(p + 3, 3) || p[3] != kFeedbackSubVersion || p[4] > kFeedbackSubMaxTtlS) {
      ++rejected_count_;
      return SubResult::Rejected;
    }
    expire(now_s);
    for (size_t i = 0; i < entries_.size(); ++i) {
      if (entries_[i].addr_be == addr_be && entries_[i].port_be == port_be) {
        if (p[4] == 0) {
          entries_.erase(entries_.begin() + static_cast<long>(i));
          return SubResult::Removed;
        }
        entries_[i].expires_s = now_s + p[4];
        return SubResult::Renewed;
      }
    }
    if (p[4] == 0) return SubResult::Ignored;
    if (entries_.size() >= kFeedbackSubMaxSubscribers) {
      ++full_count_;
      return SubResult::Full;
    }
    entries_.push_back({addr_be, port_be, now_s + p[4]});
    return SubResult::Added;
  }

  // 期限切れを削除する。毎フレーム呼んでも軽い（最大 8 件）。
  void expire(double now_s)
  {
    for (size_t i = 0; i < entries_.size();) {
      if (entries_[i].expires_s <= now_s) {
        entries_.erase(entries_.begin() + static_cast<long>(i));
      } else {
        ++i;
      }
    }
  }

  const std::vector<Entry> & entries() const { return entries_; }
  uint32_t rejectedCount() const { return rejected_count_; }
  uint32_t fullCount() const { return full_count_; }

private:
  std::vector<Entry> entries_;
  uint32_t rejected_count_ = 0;
  uint32_t full_count_ = 0;
};

}  // namespace orion
