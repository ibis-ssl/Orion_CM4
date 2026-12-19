// UARTの共通帰還と直後の駆動状態を分離し、破損時は次の同期位置から読み直す。
#pragma once

#include "robot_feedback_packet.h"

constexpr size_t CONTROL_DIAG_SIZE = 48;
constexpr size_t DRIVE_STATUS_SIZE = 8;
constexpr uint8_t DRIVE_STATUS_SYNC = 0xec;

class FeedbackStream
{
public:
  template<class SendFeedback, class SendStatus>
  void feed(uint8_t byte, SendFeedback feedback, SendStatus status)
  {
    data_[used_++] = byte;
    while (used_) {
      if (data_[0] == FEEDBACK_SYNC0) {
        if (used_ == 1) return;
        if (isFeedbackSync1(data_[1])) {
          if (used_ < FEEDBACK_PACKET_SIZE) return;
          if (isFeedbackPacketValid(data_, FEEDBACK_PACKET_SIZE)) {
            range_ = diag_ = false;
            paired_ = data_[1] == FEEDBACK_SYNC1_4WS;
            cycle_ = data_[4];
            echo_ = data_[3];
            feedback(data_);
            used_ = 0;
            return;
          }
        } else if (data_[1] == 0xef) {
          if (used_ < 40) return;
          if (data_[3] == 1 && data_[2] == feedbackCrc8(data_+3,37)) {
            range_ = paired_ = diag_ = false;
            status(data_);
            used_ = 0;
            return;
          }
        } else if (range_ && data_[1] == 0xee) {
          if (used_ < 24) return;
          if (data_[2] == feedbackCrc8(data_+3,21) && data_[3] == 1 &&
              data_[4] == cycle_ && data_[5] == echo_) {
            status(data_);
            used_ = 0;
            range_ = false;
            return;
          }
        } else if (diag_ && data_[1] == 0xed) {
          if (used_ < CONTROL_DIAG_SIZE) return;
          if (data_[2] == feedbackCrc8(data_+3, CONTROL_DIAG_SIZE-3) &&
              data_[3] == 1 && data_[4] == cycle_ && data_[5] == echo_) {
            status(data_);
            used_ = 0;
            diag_ = false;
            range_ = true;
            return;
          }
        } else if (paired_ && data_[1] == DRIVE_STATUS_SYNC) {
          if (used_ < DRIVE_STATUS_SIZE) return;
          if (data_[2] == feedbackCrc8(data_ + 3, 5) && data_[3] == 1 &&
              data_[4] == FEEDBACK_SYNC1_4WS && data_[5] == cycle_ &&
              (data_[6] <= 7 || data_[6] == 0x80) && data_[7] == echo_) {
            status(data_);
            used_ = 0;
            diag_ = true;
            paired_ = false;
            return;
          }
        }
      }
      range_ = paired_ = diag_ = false;
      --used_;
      memmove(data_, data_ + 1, used_);
    }
  }

private:
  uint8_t data_[FEEDBACK_PACKET_SIZE]{};
  size_t used_ = 0;
  bool paired_ = false, diag_ = false, range_ = false;
  uint8_t cycle_ = 0, echo_ = 0;
};
