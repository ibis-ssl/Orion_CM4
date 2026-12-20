// Atlasの軸別可動端、低速の候補選択、静止中の巻き戻しと失効を検証する。
#include "atlas_strategy.h"
#include <cassert>

int main() {
  AtlasStrategy group;
  for (int i=0;i<4;++i) {
    group.angle[i]=445*M_PI/180;
    group.lower[i]=-8000;
    group.upper[i]=8000;
  }
  group.select_neutral();
  for (int i=0;i<4;++i) {
    int t=group.neutral[i];
    assert(t==1484 || t==-1658);
    assert(t*group.neutral[(i+1)%4]<0);
  }
  group.lower[0]=-1500;
  group.angle[2]=2*M_PI;
  group.select_neutral();
  assert(group.neutral[0]==1484 && group.neutral[2]==0);

  AtlasStrategy s;
  uint8_t f[128]{}, r[24]={0xab,0xee,0,1,4,2,15,0}, p[64]{};
  f[4]=4; f[3]=2; p[28]='A'; p[29]='1'; p[40]=1; p[22]=32;
  auto word=[](uint8_t *q,int n) {q[0]=n>>8; q[1]=n;};
  word(p+8,32767); word(p+26,32767); word(p+24,33067);
  for (int i=0;i<4;++i) {
    word(f+100+2*i,32767+(i<2? 6553:-6553));
    int16_t lo=i==3?-5800:-8300, hi=i==1?5800:8300;
    memcpy(r+8+4*i,&lo,2); memcpy(r+10+4*i,&hi,2);
  }
  r[2]=feedbackCrc8(r+3,21);
  auto update=[&](int ms) {++p[1]; s.observe((char*)f,ms); s.bounds(r,ms); return s.plan(p,ms);};
  auto angle=[&](int i){return s.raw(p+32+2*i)-32767;};
  // 相対0°、絶対90°でフィールド+Yは前方。Vision欠測でも基準は不変。
  float absolute=90;
  memcpy(f+13,&absolute,4);
  word(p+26,34338);
  p[22]=37;
  assert(update(0) && std::abs(angle(0)-6283)<2);
  p[22]=36;
  assert(update(2) && std::abs(angle(0)-6283)<2);
  absolute=NAN; memcpy(f+13,&absolute,4);
  assert(!update(4));
  p[22]=32;
  word(p+26,32767);
  s=AtlasStrategy{};
  assert(!s.plan(p,0));
  assert(update(0) && angle(0)==6283 && angle(1)==3142 && angle(2)==-6283 && angle(3)==-3142);
  word(p+24,32807);
  assert(update(10) && angle(0)==3142 && angle(2)==-3142);
  word(p+24,32767);
  for (int t=20;t<=260;t+=20) {assert(update(t) && !p[44]);}
  assert(update(280) && p[44] && std::abs(angle(0))<2);
  word(f+100,32767+3000);
  assert(update(300) && p[44] && std::abs(angle(0))<2);
  // 操舵の反力で384 rpm・1.3度に達しても保持する。方位指令の変更は即時解除。
  float rate=6.4f, yaw=1.3f;
  memcpy(f+72,&rate,4); memcpy(f+20,&yaw,4);
  assert(update(302) && p[44] && std::abs(angle(0))<2);
  word(p+8,32768);
  assert(update(304) && !p[44]);
  word(p+8,32767);
  memset(f+72,0,4); memset(f+20,0,4);
  p[22]=40;
  assert(update(320) && !p[44]);
  p[22]=32;
  assert(update(340) && !p[44]);
  s.observe((char*)f,381);
  assert(!s.plan(p,381));
  r[2]^=1;
  assert(!update(400));
  r[6]=7; r[2]=feedbackCrc8(r+3,21);
  assert(!update(420));

  // 1軸だけ15度を超えると保持時間がリセットされる。14.9度で80 ms続けば完了。
  r[6]=15; r[2]=feedbackCrc8(r+3,21);
  s.reset();
  for (int i=0;i<4;++i) word(f+100+2*i,32767+6553);
  for (int ms=0;ms<=260;ms+=20) assert(update(ms));
  assert(p[44]);
  auto residual=[&](double deg) {
    for (int i=0;i<4;++i)
      word(f+100+2*i,32767+std::lround((s.neutral[i]*.001+(i==3?deg:0)*M_PI/180)*32767/(10*M_PI)));
  };
  residual(14.9);
  assert(update(280) && p[44]);
  residual(15.1);
  assert(update(360) && p[44]);
  residual(14.9);
  assert(update(380) && p[44]);
  assert(update(459) && p[44]);
  assert(update(460) && !p[44] && s.finished);

  // 固着時は同じ停止中に再試行しない。新しい操作、停止、帰還失効も確認。
  for (int i=0;i<4;++i) word(f+100+2*i,32767+6553);
  s.reset();
  for (int ms=0; ms<=2600; ms+=20) {
    assert(update(ms));
    assert(bool(p[44])==(ms>=260 && ms<2260));
  }
  word(p+24,32768); assert(update(2620) && !p[44]);
  word(p+24,32767);
  for (int ms=2640;ms<=2900;ms+=20) assert(update(ms));
  assert(p[44]);
  word(p+24,32768); assert(update(2902) && !p[44]);
  word(p+24,32767);
  for (int ms=2904;ms<=3164;ms+=20) assert(update(ms));
  assert(p[44]);
  p[22]=40;
  assert(update(3166) && !p[44]);
  p[22]=32;
  for (int ms=3168;ms<=3428;ms+=20) assert(update(ms));
  assert(p[44] && !s.plan(p,3600) && !s.winding);
  s.reset();

  // 明示要求だけが±135°を∓45°に戻す。受信ごとに方針を指定する。
  for (int i=0;i<4;++i) word(f+100+2*i,32767+(i<2?2458:-2458));
  auto policy=[&](int ms,int value) {
    p[49]=value;
    bool ok=update(ms);
    assert(!p[49]);
    return ok;
  };
  assert(policy(0,0) && policy(300,0) && !p[44]);
  assert(policy(302,2) && p[44] && std::abs(angle(0)+785)<2 && std::abs(angle(3)-785)<2);
  assert(policy(304,1) && !p[44]);
  assert(policy(700,1) && !p[44]);
  assert(policy(702,2) && policy(951,2) && !p[44]);
  assert(policy(952,2) && p[44]);
  assert(!policy(954,3) && !p[44] && !s.winding);
  assert(!policy(956,255));
  word(p+24,33067);
  assert(policy(960,2) && !p[44]);
  word(p+24,32767);
  assert(policy(980,0) && policy(1300,0) && !p[44]);
  for (int i=0;i<4;++i) word(f+100+2*i,32767);
  assert(policy(1302,2) && !p[44] && s.finished);
  s.reset();
  for (int i=0;i<4;++i) word(f+100+2*i,32767+6553);
  assert(policy(0,1) && policy(300,1) && !p[44]);
  s.reset();

  // ±πの折り返しを通る連続旋回。指令の重複で予測角速度を変えない。
  r[6]=15; r[2]=feedbackCrc8(r+3,21);
  word(p+24,35767);
  for (int n=0;n<30;++n) {
    double theta=2.6+0.05*n;
    word(p+26,32767+std::lround(1000*std::remainder(theta,2*M_PI)));
    word(f+100,32767-std::lround(theta*32767/(10*M_PI)));
    int ms=500+n*20;
    assert(update(ms) && std::abs(angle(0)+theta*1000)<2);
    double rate=s.turn;
    assert(s.plan(p,ms+1) && s.turn==rate);
  }
  assert(s.turn>2 && s.turn<3);
  // 正側の端へ近づく低速輪では、到達前に内側の候補へ移る。
  s.reset();
  for (int n=0;n<14;++n) {
    double theta=7.4+0.05*n;
    word(p+26,32767-std::lround(1000*std::remainder(theta,2*M_PI)));
    word(f+100,32767+std::lround(theta*32767/(10*M_PI)));
    assert(update(1200+n*20));
  }
  assert(angle(0)<6000);
  // 実舵を外側に残したまま予測方向を変えても直ちに反転し直さない。
  word(p+26,32767-std::lround(1000*std::remainder(7.90,2*M_PI)));
  assert(update(1480) && angle(0)<6000);
  p[22]=40;
  assert(update(1500) && s.turn==0 && s.planned_at<0);
  p[22]=32;
  word(p+12,37767);
  word(p+26,32767);
  auto request=[&](int profile) {
    word(p+24,35767);
    p[29]='2'; p[45]=profile; word(p+46,80);
  };
  request(2);
  assert(update(1520) && s.raw(p+24)==33267 && p[30]==255 && p[29]=='1');
  assert(!p[45] && !p[46] && !p[47] && !p[48]);
  request(2);
  assert(s.plan(p,1522) && s.raw(p+24)==33267);
  request(4);
  assert(update(1540) && s.raw(p+24)==34467 && p[30]==158);
  request(7);
  assert(!update(1560));
  request(3);
  assert(!s.plan(p,1601));
}
