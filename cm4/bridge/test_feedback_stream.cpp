// 共通帰還の透過転送、状態の組み合わせ、破損・欠落からの再同期を検証する。
#include "feedback_stream.h"
#include "atlas_odometry.h"
#include <cassert>

// 1 m/s直進、操舵不整合、欠測、時刻とカウントの折り返しを実際のパーサ経由で検証する。
static void test_odometry()
{
  FeedbackStream stream;
  AtlasOdometry odom;
  uint8_t pre[40]={0xab,0xef,0,1,0,7,63}, raw[128]={0xab,0xeb,0,7};
  uint8_t local[128], wire[128], diag[12];
  float relative=22, diff=-5;
  std::memcpy(raw+20,&relative,4);
  std::memcpy(pre+36,&diff,4);
  pre[28]=232; pre[29]=3; pre[32]=8;
  for (int i=0; i<4; ++i) { raw[100+2*i]=127; raw[101+2*i]=255; }
  unsigned received=0;
  auto sample=[&](uint32_t ms, uint32_t ticks, bool corrupt=false) {
    pre[4]=++raw[4];
    std::memcpy(pre+8,&ms,4);
    for (int i=0; i<4; ++i) std::memcpy(pre+12+4*i,&ticks,4);
    pre[2]=feedbackCrc8(pre+3,37)^corrupt;
    raw[2]=feedbackCrc8(raw+3,125);
    auto feed=[&](uint8_t byte) {
      stream.feed(byte,[&](const uint8_t *p){ ++received; odom.update(p,local,wire,diag); },
                       [&](const uint8_t *p){ assert(p[1]==0xef); odom.prefix(p); });
    };
    for (auto c:pre) feed(c);
    for (auto c:raw) feed(c);
    assert(received==raw[4] && isFeedbackPacketValid(local,128) && isFeedbackPacketValid(wire,128));
    assert(diag[2]==feedbackCrc8(diag+3,9) && !std::memcmp(diag+8,raw+20,4));
    assert(!std::memcmp(local+20,raw+20,4));
    RobotFeedbackPacket packet;
    std::memcpy(&packet,wire,sizeof packet);
    return packet;
  };
  assert(std::isnan(sample(-4,-2000).global_odom_speed_x));
  auto p=sample(4,1824);
  assert(std::abs(p.global_odom_speed_x-1)<.001 && std::abs(p.vision_based_position_x-1.008)<.0001);
  assert(p.diff_angle_deg==-5 && diag[6]==0 && diag[7]==0);
  assert(std::isnan(sample(12,5648,true).global_odom_speed_x));
  assert(std::abs(sample(20,9472).global_odom_speed_x-1)<.001);
  raw[100]=0x86; raw[101]=0x65;
  sample(28,13296);
  assert(diag[6]+256*diag[7]>200);
  ++pre[7];
  assert(std::isnan(sample(36,17120).global_odom_speed_x));
  raw[100]=raw[101]=255;
  assert(std::isnan(sample(44,20944).vision_based_position_x));
  assert(diag[6]==255 && diag[7]==255);
}

int main()
{
  test_odometry();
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
