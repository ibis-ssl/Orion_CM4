// 共通帰還の透過転送、状態の組み合わせ、破損・欠落からの再同期を検証する。
#include "feedback_stream.h"
#include <cassert>

int main()
{
  FeedbackStream parser;
  uint8_t raw[128] = {0xab, 0xeb, 0, 42, 255};
  raw[2] = feedbackCrc8(raw + 3, 125);
  uint8_t state[8] = {0xab, 0xec, 0, 1, 0xeb, 255, 6, 42};
  int rx = 0, statuses = 0;
  auto send = [&](const uint8_t * p, size_t size) {
    for (size_t i = 0; i < size; ++i) {
      parser.feed(p[i], [&](const uint8_t * f) { assert(!memcmp(f, raw, 128)); ++rx; },
                         [&](const uint8_t * f) { assert(!memcmp(f, state, 8)); ++statuses; });
    }
  };
  state[2] = feedbackCrc8(state + 3, 5);
  send(state, 8);
  send(raw, 128);
  send(state, 8);
  send(state, 8);
  assert(rx == 1 && statuses == 1);
  send(raw, 128);
  state[2] ^= 1;
  send(state, 8);
  send(raw, 128);
  state[5] = 0;
  state[2] = feedbackCrc8(state + 3, 5);
  send(state, 8);
  send(raw, 39);
  send(raw, 128);
  raw[1] = 0xea;
  send(raw, 128);
  state[5] = 255;
  state[2] = feedbackCrc8(state + 3, 5);
  send(state, 8);
  assert(rx == 5 && statuses == 1);
}
