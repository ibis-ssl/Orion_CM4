// AtlasのA2移動設定を処理し、Mainに渡すA1の機動性と速度上限を決める。
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

struct AtlasMotion {
  enum Profile { Fast=1, FastCorner, Arc, Precise, PreciseCorner, Auto };
  int counter=-1;
  long long last=-1, last_feedback=-1;
  double travelled=0, approach=0, previous=0, turn=0, agility=1;
  bool moving=false, passed=false, started=false;
  int cap=0;

  bool apply(uint8_t *p, long long now, long long stamp, const float *angle, const float *rps) {
    const int profile=p[45], distance=256*p[46]+p[47];
    const bool corner=profile==FastCorner || profile==PreciseCorner;
    if (profile<Fast || profile>Auto || p[40]!=1 || p[48]>1 ||
        (p[48] && (!corner || distance<100 || distance==65535))) return false;
    const int speed=256*p[24]+p[25]-32767;
    const double direction=(256*p[26]+p[27]-32767)*.001;
    if (speed<0 || speed>5000 || std::abs(direction)>3.1421) return false;
    if (p[22]&8) {
      *this=AtlasMotion{};
      cap=0;
    } else if (counter!=p[1]) {
      // ブリッジの再評価では走行距離や方向変化の履歴を進めない。
      const double dt=last<0 ? 0 : (now-last)*.001;
      double x=0, y=0;
      for (int i=0;i<4;++i) {
        double v=rps[i]*60.0/3501.4;
        x+=v*std::cos(angle[i])/4;
        y-=v*std::sin(angle[i])/4;
      }
      const double measured=std::hypot(x,y);
      if (!std::isfinite(measured) || measured>10) return false;
      cap=speed;
      agility=1;
      if (profile==Arc) agility=.80;
      if (profile==Precise) {
        agility=.62;
        cap=std::min(cap,1700);
      }
      if (profile==PreciseCorner) agility=.70;
      if (profile==Auto) {
        // 進路情報がない手動操作では、連続した緩い方向変更だけを円弧と判定する。
        const double delta=std::remainder(direction-previous,2*M_PI);
        if (moving && speed>=100 && dt>=.005 && dt<.1 && std::abs(delta)<.4) {
          turn+=dt/(.08+dt)*(std::clamp(delta/dt,-7.,7.)-turn);
        } else turn=0;
        agility=1-.2*std::clamp((std::abs(turn)-.4)/1.1,0.,1.)
                     *std::clamp((2.-speed*.001)/.5,0.,1.);
      }
      if (corner && distance!=65535) {
        double remaining=distance*.001;
        if (p[48]) {
          // 手動ではR1を押した後の最初の進行方向を基準に1回だけ減速する。
          if (!moving && speed>=100 && !started) {
            started=true;
            approach=direction;
          }
          if (started && last_feedback>=0 && stamp>last_feedback)
            travelled+=measured*(stamp-last_feedback)*.001;
          remaining-=travelled;
          if (remaining<=.1 && speed>=100 && measured<=1.1 &&
              std::abs(std::remainder(direction-approach,2*M_PI))>=M_PI/4) passed=true;
        }
        if (!p[48] || !passed) {
          const double exit=profile==FastCorner ? .50 : .75;
          const double decel=std::clamp((256*p[12]+p[13]-32767)*.001,0.,3.5);
          double bound=std::sqrt(exit*exit+2*decel*std::max(0.,remaining-.08));
          cap=std::min(cap,int(std::lround(1000*bound)));
        }
      }
      moving=speed>=100;
      previous=direction;
      counter=p[1];
      last=now;
      last_feedback=stamp;
    }
    int raw=32767+std::min(speed,cap);
    p[24]=raw>>8;
    p[25]=raw&255;
    p[30]=profile==PreciseCorner ? 178 : uint8_t(std::lround(agility*255));
    p[29]='1';
    std::fill(p+45,p+49,0);
    return true;
  }
};
