// Atlasの軸別可動端、低速の候補選択、静止中の巻き戻しと失効を検証する。
#include "atlas_strategy.h"
#include <cassert>

int main() {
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
  auto update=[&](int ms) {s.observe((char*)f,ms); s.bounds(r,ms); return s.plan(p,ms);};
  auto angle=[&](int i){return s.raw(p+32+2*i)-32767;};
  assert(!s.plan(p,0));
  assert(update(0) && angle(0)==6283 && angle(1)==3142 && angle(2)==-6283 && angle(3)==-3142);
  word(p+24,32807);
  assert(update(10) && angle(0)==3142 && angle(2)==-3142);
  word(p+24,32767);
  for (int t=20;t<=260;t+=20) {assert(update(t) && !p[44]);}
  assert(update(280) && p[44] && std::abs(angle(0))<2);
  word(f+100,32767+3000);
  assert(update(300) && p[44] && std::abs(angle(0))<2);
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
}
