// feedback_subscribers.h の単体テスト（TTL・更新・解除・上限・不正パケット）
#include <stdio.h>
#include <string.h>

#include "feedback_subscribers.h"

using orion::FeedbackSubscribers;
using orion::SubResult;

static int g_fail = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static SubResult sub(FeedbackSubscribers & s, uint8_t ttl, uint32_t ip, uint16_t port, double now)
{
  uint8_t pkt[orion::kFeedbackSubPacketSize];
  orion::encodeFeedbackSubscribe(pkt, ttl);
  return s.handle(pkt, sizeof(pkt), ip, port, now);
}

int main()
{
  {  // 登録 → 更新 → 期限切れ
    FeedbackSubscribers s;
    CHECK(sub(s, 5, 1, 100, 0.0) == SubResult::Added);
    CHECK(s.entries().size() == 1);
    CHECK(sub(s, 5, 1, 100, 3.0) == SubResult::Renewed);
    s.expire(7.9);
    CHECK(s.entries().size() == 1);  // 3.0 + 5 = 8.0 まで有効
    s.expire(8.0);
    CHECK(s.entries().empty());
  }
  {  // 同一 IP でもポートが違えば別の購読者
    FeedbackSubscribers s;
    sub(s, 5, 1, 100, 0.0);
    sub(s, 5, 1, 101, 0.0);
    CHECK(s.entries().size() == 2);
  }
  {  // ttl 0 は解除。未登録なら Ignored
    FeedbackSubscribers s;
    sub(s, 5, 1, 100, 0.0);
    CHECK(sub(s, 0, 1, 100, 1.0) == SubResult::Removed);
    CHECK(s.entries().empty());
    CHECK(sub(s, 0, 1, 100, 1.0) == SubResult::Ignored);
  }
  {  // 上限 8。9 件目は Full、既存の更新は通る。期限切れ後は空きができる
    FeedbackSubscribers s;
    for (uint16_t i = 0; i < orion::kFeedbackSubMaxSubscribers; ++i) CHECK(sub(s, 5, 1, i, 0.0) == SubResult::Added);
    CHECK(sub(s, 5, 2, 999, 0.0) == SubResult::Full);
    CHECK(s.fullCount() == 1);
    CHECK(sub(s, 5, 1, 0, 1.0) == SubResult::Renewed);
    CHECK(sub(s, 5, 2, 999, 5.5) == SubResult::Added);  // 他の 7 件は 5.0 で失効、1件目だけ残る
    CHECK(s.entries().size() == 2);
  }
  {  // 不正パケット
    FeedbackSubscribers s;
    uint8_t pkt[orion::kFeedbackSubPacketSize];
    orion::encodeFeedbackSubscribe(pkt, 5);
    CHECK(s.handle(pkt, 5, 1, 1, 0.0) == SubResult::Rejected);   // 短い
    uint8_t bad[orion::kFeedbackSubPacketSize];
    memcpy(bad, pkt, sizeof(bad)); bad[2] ^= 1;
    CHECK(s.handle(bad, sizeof(bad), 1, 1, 0.0) == SubResult::Rejected);  // CRC
    memcpy(bad, pkt, sizeof(bad)); bad[0] = 0;
    CHECK(s.handle(bad, sizeof(bad), 1, 1, 0.0) == SubResult::Rejected);  // sync
    orion::encodeFeedbackSubscribe(bad, 61);
    CHECK(s.handle(bad, sizeof(bad), 1, 1, 0.0) == SubResult::Rejected);  // ttl 過大
    memcpy(bad, pkt, sizeof(bad)); bad[3] = 2; bad[2] = feedbackCrc8(bad + 3, 3);
    CHECK(s.handle(bad, sizeof(bad), 1, 1, 0.0) == SubResult::Rejected);  // version
    CHECK(s.rejectedCount() == 5);
    CHECK(s.entries().empty());
  }
  {  // 仕様の固定値（specs と食い違わないこと）
    uint8_t pkt[orion::kFeedbackSubPacketSize];
    orion::encodeFeedbackSubscribe(pkt, 5);
    CHECK(pkt[0] == 0xAB && pkt[1] == 0x5B && pkt[3] == 1 && pkt[4] == 5 && pkt[5] == 0);
    CHECK(pkt[2] == feedbackCrc8(pkt + 3, 3));
  }
  if (g_fail == 0) printf("test_feedback_subscribers: OK\n");
  return g_fail ? 1 : 0;
}
