// 共通帰還の透過転送、状態の組み合わせ、破損・欠落からの再同期を検証する。
#include "feedback_stream.h"
#include <cassert>

int main()
{
  FeedbackStream parser;
  uint8_t raw[128] = {0xab, 0xeb, 0, 42, 255};
  raw[2] = feedbackCrc8(raw + 3, 125);
  uint8_t state[8] = {0xab, 0xec, 0, 1, 0xeb, 255, 6, 42};
  int rx = 0, statuses = 0, diagnostics = 0, ranges = 0;
  auto send = [&](const uint8_t * p, size_t size) {
    for (size_t i = 0; i < size; ++i) {
      parser.feed(p[i], [&](const uint8_t * f) { assert(!memcmp(f, raw, 128)); ++rx; },
                         [&](const uint8_t * f) { if (f[1] == 0xee) { ++ranges; } else if (f[1] == 0xed) { ++diagnostics; }
                           else { assert(!memcmp(f, state, 8)); ++statuses; } });
    }
  };
  state[2] = feedbackCrc8(state + 3, 5);
  send(state, 8);
  send(raw, 128);
  send(state, 8);
  uint8_t diag[48] = {0xab,0xed,0,1,255,42};
  diag[2] = feedbackCrc8(diag+3,45);
  send(diag,48);
  uint8_t limits[24] = {0xab,0xee,0,1,255,42};
  limits[2] = feedbackCrc8(limits+3,21);
  send(limits,24);
  send(limits,24);
  assert(ranges==1);
  send(diag,48);
  assert(diagnostics == 1);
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
  raw[1] = 0xeb;
  for (int i=0; i<2; ++i) {
    send(raw,128);
    send(state,8);
    diag[5] = 42+i;
    diag[2] = feedbackCrc8(diag+3,45) ^ (i==0);
    send(diag,48);
  }
  assert(diagnostics == 1 && statuses == 3);
}
