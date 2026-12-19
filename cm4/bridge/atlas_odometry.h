// Atlasの車輪積算値とMainの姿勢から共通帰還の速度・位置と車輪間の矛盾度を求める。
#pragma once

#include "robot_feedback_packet.h"
#include <algorithm>
#include <cstring>
#include <cmath>
#include <deque>

class AtlasOdometry
{
  struct Sample {
    uint32_t stamp, ticks[4];
    uint8_t epoch;
    double angle[4], yaw, rate;
  } last_{};
  struct Step {
    unsigned ms;
    double x, y, w, gx, gy;
  };
  std::deque<Step> history_;
  bool have_ = false;
  uint8_t prefix_[40]{};
  bool pending_ = false;

  template<class T> static T read(const uint8_t *p)
  {
    T result;
    std::memcpy(&result, p, sizeof result);
    return result;
  }

  // 車輪の速度から旋回による速度を除く。横滑りがなければ4本とも同じ中心速度になる。
  double integrate(const Sample &s, unsigned ms, RobotFeedbackPacket &out)
  {
    constexpr double x[4] = {.042, -.050, -.050, .042}, y[4] = {-.052, -.044, .044, .052};
    constexpr double metres = 2*M_PI*.009/(3.3*8192);
    double vx[4], vy[4];
    Step d{ms, 0, 0, (s.rate+last_.rate)*.5, 0, 0};
    for (int i=0; i<4; ++i) {
      uint32_t raw = s.ticks[i]-last_.ticks[i];
      int64_t ticks = raw <= INT32_MAX ? int64_t(raw) : int64_t(raw)-4294967296LL;
      double speed = ticks*metres*1000/ms;
      if (std::abs(speed)>8) { history_.clear(); return NAN; }
      double a = (s.angle[i]+last_.angle[i])*.5;
      vx[i] = speed*std::cos(a) + d.w*y[i];
      vy[i] = speed*std::sin(a) - d.w*x[i];
      d.x += vx[i]*.25;
      d.y += vy[i]*.25;
    }
    double variance = 0;
    for (int i=0; i<4; ++i) {
      double dx=vx[i]-d.x, dy=vy[i]-d.y;
      variance += .25*(dx*dx+dy*dy);
    }
    const double yaw = last_.yaw + .5*std::remainder(s.yaw-last_.yaw, 2*M_PI);
    d.gx = d.x*std::cos(yaw)-d.y*std::sin(yaw);
    d.gy = d.x*std::sin(yaw)+d.y*std::cos(yaw);
    history_.push_front(d);
    if (history_.size()>500) history_.pop_back();
    out.global_odom_speed_x = d.gx;
    out.global_odom_speed_y = d.gy;
    double lx=0, ly=0, w=0;
    size_t n=std::min<size_t>(3, history_.size());
    for (size_t i=0; i<n; ++i) {
      lx+=history_[i].x; ly+=history_[i].y; w+=history_[i].w;
    }
    out.local_odom_speed_mvf[0]=lx/n;
    out.local_odom_speed_mvf[1]=ly/n;
    out.local_odom_speed_mvf[2]=w/n;
    return std::sqrt(variance);
  }

  void compensate(RobotFeedbackPacket &out) const
  {
    unsigned age = read<uint16_t>(prefix_+32);
    if (!(prefix_[6]&16) || age>500) return;
    double x=read<int16_t>(prefix_+28)*.001, y=read<int16_t>(prefix_+30)*.001;
    for (const auto &d : history_) {
      if (!age) break;
      unsigned ms=std::min(age,d.ms);
      x+=d.gx*ms*.001; y+=d.gy*ms*.001;
      age-=ms;
    }
    if (!age) {
      out.vision_based_position_x=x;
      out.vision_based_position_y=y;
    }
  }

public:
  void prefix(const uint8_t *data)
  {
    std::memcpy(prefix_,data,sizeof prefix_);
    pending_=true;
  }

  // 入力はCRC検証済み。手動相対角を使うSBC内の経路と、Visionとの差を使う無線を分ける。
  void update(const uint8_t *frame, uint8_t *local, uint8_t *wire, uint8_t *diag)
  {
    RobotFeedbackPacket out;
    std::memcpy(&out,frame,sizeof out);
    out.vision_based_position_x=out.vision_based_position_y=NAN;
    out.global_odom_speed_x=out.global_odom_speed_y=NAN;
    for (int i=0; i<3; ++i) out.local_odom_speed_mvf[i]=NAN;
    bool paired=pending_ && prefix_[4]==frame[4] && prefix_[5]==frame[3];
    pending_=false;
    double rms=NAN;
    if (paired) {
      Sample s{};
      s.stamp=read<uint32_t>(prefix_+8);
      s.epoch=prefix_[7];
      s.yaw=out.imu_yaw_deg*M_PI/180;
      s.rate=read<int16_t>(prefix_+34)*.001;
      bool valid=(prefix_[6]&47)==47 && std::isfinite(s.yaw) && std::abs(s.rate)<20;
      for (int i=0; i<4; ++i) {
        s.ticks[i]=read<uint32_t>(prefix_+12+4*i);
        int a=256*frame[100+2*i]+frame[101+2*i];
        valid &= a!=65535;
        s.angle[i]=-(a-32767)*(10*M_PI/32767);
      }
      unsigned ms=s.stamp-last_.stamp;
      if (valid && have_ && ms && ms<=40 && last_.epoch==s.epoch) {
        rms=integrate(s,ms,out);
      } else history_.clear();
      last_=s;
      have_=valid;
      if (valid) compensate(out);
    }
    std::memcpy(local,&out,sizeof out);
    local[2]=feedbackCrc8(local+3,125);
    out.diff_angle_deg=paired ? read<float>(prefix_+36) : NAN;
    std::memcpy(wire,&out,sizeof out);
    wire[2]=feedbackCrc8(wire+3,125);
    diag[0]=0xab; diag[1]=0xf0; diag[3]=1; diag[4]=frame[4]; diag[5]=frame[3];
    uint16_t value=std::isfinite(rms) ? std::min(65534L,std::lround(1000*rms)) : 65535;
    std::memcpy(diag+6,&value,2);
    std::memcpy(diag+8,frame+20,4);
    diag[2]=feedbackCrc8(diag+3,9);
  }
};
