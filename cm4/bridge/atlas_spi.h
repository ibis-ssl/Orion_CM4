// Atlasの指令をプロセス間で渡し、帰還側だけでSPI2の全二重転送を実行する。
#pragma once
#include <chrono>
#include <string>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <stdexcept>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include "robot_feedback_packet.h"

namespace atlas_spi {
constexpr size_t batch = 248;
struct Command {
  int64_t stamp;
  char bytes[72];
};
inline int64_t micros() {
  using namespace std::chrono;
  return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
}
inline int channel() {
  const char *val = std::getenv("ATLAS_SPI_FD");
  if (!val) return -1;
  int fd = std::stoi(val);
  if (fd < 3) throw std::runtime_error("invalid ATLAS_SPI_FD");
  return fd;
}
inline size_t submit(int fd, const char (&data)[72]) {
  Command cmd{micros(), {}};
  memcpy(cmd.bytes, data, sizeof(cmd.bytes));
  if (send(fd, &cmd, sizeof(cmd), MSG_DONTWAIT | MSG_NOSIGNAL) != sizeof(cmd))
    throw std::runtime_error("SPI command channel failed");
  return sizeof(cmd.bytes);
}

class Link {
  int fd = -1;
  int64_t last = 0;
public:
  void openDevice() {
    fd = open("/dev/spidev2.0", O_RDWR | O_CLOEXEC);
    uint8_t mode = SPI_MODE_0;
    if (fd < 0 || flock(fd, LOCK_EX | LOCK_NB) || ioctl(fd, SPI_IOC_WR_MODE, &mode))
      throw std::runtime_error("cannot claim SPI2");
  }
  ~Link() { if (fd >= 0) close(fd); }

  size_t exchange(int channel, char (&rx)[batch]) {
    // 転送停止後に残った応答は使わない。起動時も2回空読みする。
    uint8_t tx[batch]{};
    const bool gap = micros() - last > 12000;
    if (gap) discard = 2;
    Command cmd{};
    for (;;) {
      ssize_t n = recv(channel, &cmd, sizeof(cmd), MSG_DONTWAIT);
      if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
      if (n != sizeof(cmd)) throw std::runtime_error("SPI command channel closed");
      if (!discard && micros() - cmd.stamp < 8000) memcpy(tx, cmd.bytes, sizeof(cmd.bytes));
    }
    spi_ioc_transfer t{};
    t.tx_buf = reinterpret_cast<uintptr_t>(tx);
    t.rx_buf = reinterpret_cast<uintptr_t>(rx);
    t.len = batch;
    t.bits_per_word = 8;
    t.speed_hz = 5000000;
    if (ioctl(fd, SPI_IOC_MESSAGE(1), &t) != int(batch))
      throw std::runtime_error("SPI transfer failed");
    last = micros();
    if (discard) { --discard; return 0; }
    const auto *p = reinterpret_cast<uint8_t *>(rx);
    if (p[40] != FEEDBACK_SYNC0 || p[41] != FEEDBACK_SYNC1_4WS ||
        !isFeedbackPacketValid(p + 40, FEEDBACK_PACKET_SIZE)) return 0;
    return batch;
  }
private:
  unsigned discard = 2;
};
} // namespace atlas_spi
