// Atlasの相対方位・実舵角・軸回転数から、次の操舵候補の基準角を決める。
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

struct AtlasStrategy {
  long long stamp = -1;
  float angle[4]{}, rps[4]{}, yaw = 0;
  bool valid = false;

  static int raw(const uint8_t *p) { return 256*p[0] + p[1]; }

  void observe(const char *frame, long long now) {
    auto p = reinterpret_cast<const uint8_t *>(frame);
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

  bool plan(uint8_t *p, long long now) const {
    if (p[28]!='A' || p[29]!='1' || p[40]>3 || raw(p+41)>500) return false;
    if (p[22]&8) return true;
    if (!valid || now-stamp>40) return false;
    if (p[40]!=1) return true;
    float direction = (raw(p+26)-32767)*0.001f - yaw*M_PI/180;
    for (int i=0; i<4; ++i) {
      double anchor = angle[i];
      if (raw(p+24)>32777) {
        double best = 1e9;
        for (int k=-12; k<=12; ++k) {
          double t = -direction + k*M_PI;
          if (std::abs(t)>10*M_PI) continue;
          bool reverse = (k%2 ? -1 : 1)*rps[i] < 0;
          double cost = std::abs(t-angle[i]);
          if (reverse && std::abs(rps[i]) > raw(p+41)*0.05836)
            cost += std::min(2.0, std::abs(rps[i])*0.025);
          if (cost<best) { best=cost; anchor=t; }
        }
      }
      int code = 32767 + std::lround(anchor*1000);
      p[32+2*i] = code>>8;
      p[33+2*i] = code&255;
    }
    return true;
  }
};
