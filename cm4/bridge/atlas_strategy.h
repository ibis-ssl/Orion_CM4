// Atlasの相対方位・実舵角・軸回転数から、次の操舵候補の基準角を決める。
#pragma once
#include "robot_feedback_packet.h"
#include "atlas_motion.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

struct AtlasStrategy {
  AtlasMotion motion;
  long long stamp = -1;
  float angle[4]{}, rps[4]{}, yaw = 0, field_yaw = 0;
  bool valid = false, ranged = false, winding = false;
  long long range_stamp = -1, quiet = -1;
  long long started = -1, aligned = -1;
  int winding_heading = -1;
  bool finished = false;
  int lower[4]{}, upper[4]{}, neutral[4]{};
  uint8_t cycle = 0, echo = 0;

  long long planned_at = -1;
  int counter = -1;
  long long switched[4]{};
  double previous[4]{}, last_direction = 0, turn = 0;
  bool was_slow = false;

  void reset() {
    motion = AtlasMotion{};
    winding = finished = false;
    winding_heading = -1;
    quiet = planned_at = counter = -1;
    turn = 0;
    for (auto &at : switched) at = -1000;
  }

  void bounds(const uint8_t *p, long long now) {
    ranged = false;
    if (p[0]!=0xab || p[1]!=0xee || p[3]!=1 || p[4]!=cycle || p[5]!=echo ||
        p[6]!=15 || p[7]!=0 || p[2]!=feedbackCrc8(p+3,21) || stamp<0 || now-stamp>40) return;
    for (int i=0;i<4;++i) {
      const auto q = p+8+4*i;
      lower[i] = int16_t(q[0]+256*q[1]);
      upper[i] = int16_t(q[2]+256*q[3]);
      if (lower[i]>=0 || upper[i]<=0 || lower[i]<-31415 || upper[i]>31415) return;
    }
    ranged = true;
    range_stamp = now;
  }

  static int raw(const uint8_t *p) { return 256*p[0] + p[1]; }

  // 各輪の等価角2候補を最大16通り評価する。0度に近い候補を優先し、
  // 隣接輪が同じ側の端に同時に到達しそうなら対角の組に分散する。
  void select_neutral(bool requested=false) {
    double best = INFINITY;
    for (unsigned mask=0; mask<16; ++mask) {
      double choice[4], cost = 0;
      bool allowed = true;
      for (int i=0; i<4; ++i) {
        // 明示要求では180°未満でも、等価角の方が中立に近い軸を対象にする。
        bool wound = std::abs(angle[i]) > (requested ? M_PI/2 : M_PI);
        double t = wound ? std::remainder(double(angle[i]),M_PI) : angle[i];
        if (mask & (1U<<i)) {
          t -= std::copysign(M_PI,t);
          if (!wound || std::abs(t)>110*M_PI/180) { allowed=false; break; }
        }
        int mrad = std::lround(t*1000);
        if (wound && (mrad<lower[i] || mrad>upper[i])) { allowed=false; break; }
        choice[i] = t;
        cost += std::abs(t) + .03*std::abs(t-angle[i]);
        for (int j=0; j<i; ++j) {
          if (t*choice[j]<=0) continue;
          double end_i = (t>0 ? upper[i] : lower[i])*.001;
          double end_j = (t>0 ? upper[j] : lower[j])*.001;
          double gap = std::abs((end_i-t)-(end_j-choice[j]));
          cost += (i-j==2 ? .10 : .50)*std::max(0.,1-gap/(M_PI/3));
        }
      }
      if (allowed && cost<best) {
        best=cost;
        for (int i=0; i<4; ++i) neutral[i]=std::lround(1000*choice[i]);
      }
    }
    if (!std::isfinite(best))
      for (int i=0;i<4;++i) neutral[i]=std::lround(angle[i]*1000);
  }

  void observe(const char *frame, long long now) {
    auto p = reinterpret_cast<const uint8_t *>(frame);
    cycle = p[4]; echo = p[3];
    stamp = now;
    std::memcpy(&field_yaw, p+13, 4);
    std::memcpy(&yaw, p+20, 4);
    std::memcpy(rps, p+72, sizeof rps);
    valid = true;
    for (int i=0; i<4; ++i) {
      int code = raw(p+100+2*i);
      valid &= code != 65535 && std::isfinite(rps[i]);
      angle[i] = (code-32767)*(10*M_PI/32767);
    }
  }

  bool at_neutral() const {
    for (int i=0;i<4;++i)
      if (std::abs(angle[i]*1000-neutral[i]) > 1000*M_PI/12) return false;
    return true;
  }

  bool plan(uint8_t *p, long long now) {
    enum { Auto=0, Inhibit=1, Request=2 };
    const auto policy = p[49];
    p[49] = 0;  // 上位専用。異常・停止時もMainへ転送しない。
    p[44] = 0;
    if (p[40]==1 && policy>Request) { reset(); return false; }
    // Mainの帰還を使用する。Visionの有効bitで座標系を切り替えない。
    const float reference = (p[22]&4) ? field_yaw : yaw;
    if (!(p[22]&8) && (!std::isfinite(reference) || std::abs(reference)>181)) {
      reset(); return false;
    }
    const bool moving_command = raw(p+24)!=32767;
    if (p[28]=='A' && p[29]=='2') {
      if (!(p[22]&8) && (!valid || now-stamp>40 || !ranged || now-range_stamp>40)) {
        reset(); return false;
      }
      if (!motion.apply(p,now,stamp,angle,rps)) { reset(); return false; }
    } else motion = AtlasMotion{};
    if (p[28]!='A' || p[29]!='1' || p[40]>3 || raw(p+41)>500) { reset(); return false; }
    if (p[22]&8) { reset(); return true; }
    if (!valid || now-stamp>40 || (p[40]==1 && (!ranged || now-range_stamp>40))) {
      reset(); return false;
    }
    if (p[40]!=1) { reset(); return true; }
    double speed = std::abs(raw(p+24)-32767)*0.001;
    bool outside = false;
    for (int i=0;i<4;++i) {
      speed = std::max(speed, std::abs(rps[i])*60.0/3501.4);
      outside |= std::abs(angle[i]) > M_PI;
    }
    // 静止中は同じ車輪軸方向で中立に近い角度を固定する。
    double heading = (raw(p+8)-32767)*M_PI/32767 - reference*M_PI/180;
    // 操舵で生じる受動回転・方位変化と、新しい操作を区別する。
    if (moving_command || raw(p+24)!=32767 || winding_heading!=raw(p+8)) {
      winding = finished = false;
      winding_heading = raw(p+8);
      quiet = -1;
    }
    if (policy==Inhibit || moving_command) {
      winding = false;
      quiet = -1;
    } else if (winding) {
      if (!at_neutral()) aligned = -1;
      else if (aligned<0) aligned = now;
      // 同じ停止中に反復させない。固着時も通常の方位制御へ戻す。
      if ((aligned>=0 && now-aligned>=80) || now-started>=2000) {
        winding = false;
        finished = true;
      }
    } else if (finished || raw(p+24)!=32767 || speed>0.05 ||
               std::abs(std::remainder(heading,2*M_PI))>0.01745) {
      quiet = -1;
    } else if (quiet<0) {
      quiet = now;
    } else if (now-quiet>=250 && (outside || policy==Request)) {
      select_neutral(policy==Request);
      finished = at_neutral();
      winding = !finished;
      started = now;
      aligned = -1;
    }
    p[44] = winding;
    double slow = std::clamp((0.15-speed)/0.10,0.0,1.0);
    double direction = (raw(p+26)-32767)*0.001 - reference*M_PI/180;
    // 1 kHzの再評価で同じ指令の履歴を進めない。
    bool moving = raw(p+24)>32777;
    bool fresh = counter != p[1];
    double elapsed = (now-planned_at)*0.001;
    double delta = std::remainder(direction-last_direction,2*M_PI);
    bool continuous = moving && planned_at>=0 && elapsed>=0 && elapsed<0.1 &&
                      std::abs(delta)<0.5 && !(slow>0 && !was_slow);
    if (fresh && continuous && elapsed>=0.005) {
      double rate = std::clamp(delta/elapsed,-7.0,7.0);
      turn += elapsed/(0.06+elapsed)*(rate-turn);
    } else if (!continuous) {
      turn = 0;
    }
    for (int i=0; i<4; ++i) {
      double anchor = angle[i];
      if (moving) {
        double wheel = std::abs(rps[i])*60.0/3501.4;
        double horizon = 0.10+0.20/(1+wheel);
        double predicted = std::clamp(turn*horizon,-1.5,1.5);
        double follow = previous[i]-delta;
        double best = 1e9;
        for (int k=-12; k<=12; ++k) {
          double t = -direction + k*M_PI;
          if (t*1000<lower[i] || t*1000>upper[i]) continue;
          bool reverse = (k%2 ? -1 : 1)*rps[i] < 0;
          // 低速時は端に近い候補のコストを上げる。
          double span = (t<0 ? -lower[i] : upper[i])*0.001;
          double cost = std::abs(t-angle[i]) + slow*1.25*std::max(0.0,std::abs(t)-0.45*span);
          // 同じ候補を保ち、可動端を越える予測が出たら低速の輪から切り替える。
          if (continuous) {
            double future = t-predicted;
            double margin = std::min(future-lower[i]*0.001,upper[i]*0.001-future);
            double switching = std::abs(t-follow)>M_PI/2 ? 1.0+std::min(wheel,1.0) : 0.0;
            // 実舵が追いつく前に予測が変化しても、範囲内なら短時間は選択を維持する。
            if (switching && switched[i]>0 && now-switched[i]<180) switching += 12.0;
            double travel_time = std::abs(t-angle[i])/12.0;
            cost += switching + travel_time*std::min(wheel,1.0);
            if (std::abs(turn)>0.25 && margin<0.10) {
              cost += std::min(6.0,10*(0.10-margin))/(1+wheel);
            }
          }
          if (reverse && std::abs(rps[i]) > raw(p+41)*0.05836)
            cost += std::min(2.0, std::abs(rps[i])*0.025);
          if (cost<best) { best=cost; anchor=t; }
        }
        if (best==1e9) return false;
        if (fresh && continuous && std::abs(anchor-follow)>M_PI/2) switched[i]=now;
        if (fresh && !continuous) switched[i]=0;
      }
      int mrad = winding ? neutral[i] : int(std::lround(anchor*1000));
      if (fresh) previous[i] = anchor;
      int code = 32767 + std::clamp(mrad,lower[i],upper[i]);
      p[32+2*i] = code>>8;
      p[33+2*i] = code&255;
    }
    if (fresh) {
      counter = p[1];
      planned_at = moving ? now : -1;
      last_direction = direction;
      was_slow = slow>0;
    }
    return true;
  }
};
