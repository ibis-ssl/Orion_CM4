// Atlasの相対方位・実舵角・軸回転数から、次の操舵候補の基準角を決める。
#pragma once
#include "robot_feedback_packet.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

struct AtlasStrategy {
  long long stamp = -1;
  float angle[4]{}, rps[4]{}, yaw = 0;
  bool valid = false, ranged = false, winding = false;
  long long range_stamp = -1, quiet = -1;
  int lower[4]{}, upper[4]{}, neutral[4]{};
  uint8_t cycle = 0, echo = 0;

  void reset() { winding = false; quiet = -1; }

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

  void observe(const char *frame, long long now) {
    auto p = reinterpret_cast<const uint8_t *>(frame);
    cycle = p[4]; echo = p[3];
    stamp = now;
    std::memcpy(&yaw, p+20, 4);
    std::memcpy(rps, p+72, sizeof rps);
    valid = std::isfinite(yaw) && std::abs(yaw) <= 181;
    for (int i=0; i<4; ++i) {
      int code = raw(p+100+2*i);
      valid &= code != 65535 && std::isfinite(rps[i]);
      angle[i] = (code-32767)*(10*M_PI/32767);
    }
  }

  bool plan(uint8_t *p, long long now) {
    p[44] = 0;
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
    double heading = (raw(p+8)-32767)*M_PI/32767 - yaw*M_PI/180;
    if (raw(p+24)!=32767 || speed>0.05 || std::abs(std::remainder(heading,2*M_PI))>0.01745) {
      reset();
    } else if (quiet<0) {
      quiet = now;
    } else if (now-quiet>=250 && outside && !winding) {
      for (int i=0;i<4;++i) {
        neutral[i] = std::lround(1000*(std::abs(angle[i])>M_PI ?
            std::remainder(double(angle[i]),M_PI) : double(angle[i])));
      }
      winding = true;
    }
    p[44] = winding;
    double slow = std::clamp((0.15-speed)/0.10,0.0,1.0);
    float direction = (raw(p+26)-32767)*0.001f - yaw*M_PI/180;
    for (int i=0; i<4; ++i) {
      double anchor = angle[i];
      if (raw(p+24)>32777) {
        double best = 1e9;
        for (int k=-12; k<=12; ++k) {
          double t = -direction + k*M_PI;
          if (t*1000<lower[i] || t*1000>upper[i]) continue;
          bool reverse = (k%2 ? -1 : 1)*rps[i] < 0;
          // 低速時は端に近い候補のコストを上げる。
          double span = (t<0 ? -lower[i] : upper[i])*0.001;
          double cost = std::abs(t-angle[i]) + slow*1.25*std::max(0.0,std::abs(t)-0.45*span);
          if (reverse && std::abs(rps[i]) > raw(p+41)*0.05836)
            cost += std::min(2.0, std::abs(rps[i])*0.025);
          if (cost<best) { best=cost; anchor=t; }
        }
        if (best==1e9) return false;
      }
      int mrad = winding ? neutral[i] : int(std::lround(anchor*1000));
      int code = 32767 + std::clamp(mrad,lower[i],upper[i]);
      p[32+2*i] = code>>8;
      p[33+2*i] = code&255;
    }
    return true;
  }
};
