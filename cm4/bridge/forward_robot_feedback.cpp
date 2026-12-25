// STM32の帰還にAtlasの移動推定を加え、無線と同一SBCの指令プロセスへ
// loopback unicast で渡すブリッジを担当する。
// 外部 (crane・ツール) へは、購読パケットを送った相手にだけ unicast で配る。
//
// UART の読み手はこのプロセスだけにする。ai_cmd_v2.out が位置制御ループを
// 閉じるために feedback を必要とするが、/dev/serial0 の読み手を 2 プロセスに
// 割ると取り合いになるため、ここから loopback で配る。
// これにより ai_cmd_v2.out の feedback 受信コードとポート番号が、実機と
// シミュレータ (cm4_sim) で完全に同一になる。
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <termios.h>  //ttyパラメータの構造体
#include <unistd.h>

#include <boost/array.hpp>
#include "atlas_spi.h"
#include <boost/asio.hpp>
#include <cstdlib>
#include <cstring>

#include <time.h>

#include "feedback_stream.h"
#include "feedback_subscribers.h"
#include "atlas_odometry.h"

// CM4のprimary UARTを示す安定名。現在はPL011 (/dev/ttyAMA0) に割り当てる。
#define SERIAL_PORT "/dev/serial0"
// パケットのレイアウトは robot_feedback_packet.h が正本。
// ai_cmd_v2.out と cm4_sim.out も同じ定義を使う (消費者が 3 つに増えたため)。
constexpr int PACKET_SIZE = FEEDBACK_PACKET_SIZE;

union Data {
  float f;
  char b[4];
};

/// @brief Different ways a serial port may be flushed.
enum flush_type { flush_receive = TCIFLUSH, flush_send = TCOFLUSH, flush_both = TCIOFLUSH };

void flush_serial_port(boost::asio::serial_port & serial, flush_type what, boost::system::error_code & error)
{
  if (0 == ::tcflush(serial.lowest_layer().native_handle(), what)) {
    error = boost::system::error_code();
  } else {
    error = boost::system::error_code(errno, boost::asio::error::get_system_category());
  }
}

int getMachineNumber(int argc, char * argv[])
{
  int number = 100;

  // Parse command line arguments
  for (int i = 1; i < argc; ++i) {
    if (strcmp(argv[i], "-n") == 0) {
      if (i + 1 < argc) {
        number = std::stoi(argv[++i]);
      } else {
        printf("Error: -n option requires an integer argument.");
      }
    }
  }
  return number;
}

int getUartBaudrate(int argc, char * argv[])
{
  int speed = 1000000;

  // Parse command line arguments
  for (int i = 1; i < argc; ++i) {
    if (strcmp(argv[i], "-s") == 0) {
      if (i + 1 < argc) {
        speed = std::stoi(argv[++i]);
      } else {
        printf("Error: -s option requires an integer argument.");
      }
    }
  }
  return speed;
}

int main(int argc, char * argv[])
{
  printf("start");

  int machine_number = getMachineNumber(argc, argv);
  int uart_baudrate = getUartBaudrate(argc, argv);

  char multicast_ip[100];
  sprintf(multicast_ip, "224.5.20.%d", machine_number);
  char machine_ip[100];
  sprintf(machine_ip, "192.168.20.%d", machine_number);

  printf("target_ip : %s", multicast_ip);
  printf("machine_ip : %s", machine_ip);

  const int spi_fd = atlas_spi::channel();
  if (spi_fd >= 0) printf("Atlas SPI2 Mode 0 5 MHz\n");
  else printf("UART %d bps\n", uart_baudrate);

  char buf[atlas_spi::batch];

  /**
   * シリアル通信の設定
   */

  boost::asio::io_service io;
  const char *configured_port = std::getenv("ORION_CM4_SERIAL_PORT");
  const char *serial_port = (configured_port && *configured_port) ? configured_port : SERIAL_PORT;
  atlas_spi::Link spi;
  boost::asio::serial_port serial(io);
  if (spi_fd < 0) {
    serial.open(serial_port);
    serial.set_option(boost::asio::serial_port_base::baud_rate(uart_baudrate));
    serial.set_option(boost::asio::serial_port_base::character_size(8 /* data bits */));
    serial.set_option(boost::asio::serial_port_base::parity(boost::asio::serial_port_base::parity::none));
    serial.set_option(boost::asio::serial_port_base::stop_bits(boost::asio::serial_port_base::stop_bits::one));
    boost::system::error_code error;

    flush_serial_port(serial, flush_receive, error);
  } else { spi.openDevice(); }

  /**
   * UDP通信の設定
   */
  int sock;
  struct sockaddr_in addr;
  in_addr_t ipaddr;

  sock = socket(AF_INET, SOCK_DGRAM, 0);

  addr.sin_family = AF_INET;
  addr.sin_port = htons(50000 + machine_number);  // 診断/駆動状態 (status_addr) の multicast 宛先の元
  addr.sin_addr.s_addr = inet_addr(multicast_ip);

  ipaddr = inet_addr(machine_ip);
  if (setsockopt(sock, IPPROTO_IP, IP_MULTICAST_IF, (char *)&ipaddr, sizeof(ipaddr)) != 0) {
    perror("setsockopt");
    return 1;
  }

  // 同一 CM4 上の ai_cmd_v2.out へ渡す loopback unicast。
  // ポート番号は multicast と同じ (50000 + machine_number = 50100 + id)。
  // unicast は unicast ソケットへ、multicast は multicast ソケットへしか
  // 配送されないので、同じポート番号でも取り違えは起きない。
  struct sockaddr_in loopback_addr;
  memset(&loopback_addr, 0, sizeof(loopback_addr));
  loopback_addr.sin_family = AF_INET;
  loopback_addr.sin_port = htons(50000 + machine_number);
  loopback_addr.sin_addr.s_addr = inet_addr("127.0.0.1");
  printf("loopback : 127.0.0.1:%d (ai_cmd_v2.out の位置制御ループ用)\n", 50000 + machine_number);

  // feedback は購読者への unicast で配る (specs/common/feedback_subscription.md)。
  // 購読パケット (6B) を受けるポートは全機体共通で、受信者が自分の送信元 ip:port を登録する。
  // multicast は診断・駆動状態 (status_addr) にだけ使う。
  const int sub_port = orion::kFeedbackSubDefaultPort;
  int sub_sock = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
  {
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons(sub_port);
    sa.sin_addr.s_addr = htonl(INADDR_ANY);
    if (sub_sock < 0 || bind(sub_sock, (struct sockaddr *)&sa, sizeof(sa)) != 0) {
      perror("subscribe socket");
      return 1;
    }
  }
  printf("subscribe : 0.0.0.0:%d (feedback は購読者へ unicast)\n", sub_port);
  orion::FeedbackSubscribers subscribers;
  auto mono_s = []() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
  };
  // 購読パケットを吸い出して購読者を更新し、期限切れを落とす。
  auto poll_subscribers = [&]() {
    uint8_t sbuf[64];
    const double now = mono_s();
    while (true) {
      struct sockaddr_in from;
      socklen_t flen = sizeof(from);
      const ssize_t n = recvfrom(sub_sock, sbuf, sizeof(sbuf), MSG_DONTWAIT, (struct sockaddr *)&from, &flen);
      if (n < 0) break;
      subscribers.handle(sbuf, static_cast<size_t>(n), from.sin_addr.s_addr, from.sin_port, now);
    }
    subscribers.expire(now);
  };
  auto send_subscribers = [&](const void * data, size_t len) {
    for (const auto & e : subscribers.entries()) {
      struct sockaddr_in dst;
      memset(&dst, 0, sizeof(dst));
      dst.sin_family = AF_INET;
      dst.sin_addr.s_addr = e.addr_be;
      dst.sin_port = e.port_be;
      sendto(sock, data, len, 0, (struct sockaddr *)&dst, sizeof(dst));
    }
  };

  sockaddr_in status_addr = addr;
  status_addr.sin_port = htons(50300 + machine_number);  // 50400 + 機体番号
  FeedbackStream stream;
  AtlasOdometry odometry;
  while (true) {
    if (spi_fd >= 0) { stream = FeedbackStream{}; usleep(2000); }
    size_t n = spi_fd >= 0 ? spi.exchange(spi_fd, buf) :
      serial.read_some(boost::asio::buffer(buf, PACKET_SIZE));
    poll_subscribers();
    for (size_t i = 0; i < n; ++i) {
      stream.feed(static_cast<uint8_t>(buf[i]), [&](const uint8_t * frame) {
        if (frame[1] == FEEDBACK_SYNC1_4WS) {
          uint8_t local[128], wire[128], diag[12];
          odometry.update(frame,local,wire,diag);
          sendto(sock, local, sizeof local, 0, (struct sockaddr *)&loopback_addr, sizeof(loopback_addr));
          send_subscribers(wire, sizeof wire);
          sendto(sock, diag, sizeof diag, 0, (struct sockaddr *)&status_addr, sizeof(status_addr));
          return;
        }
        send_subscribers(frame, PACKET_SIZE);
        sendto(sock, frame, PACKET_SIZE, 0, (struct sockaddr *)&loopback_addr, sizeof(loopback_addr));
      }, [&](const uint8_t * frame) {
        if (frame[1] == 0xef) { odometry.prefix(frame); return; }
        if (frame[1] == 0xee) {
          sendto(sock, frame, 24, 0, (struct sockaddr *)&loopback_addr, sizeof(loopback_addr));
        }
        sendto(sock, frame, frame[1] == 0xee ? 24 : frame[1] == 0xed ? CONTROL_DIAG_SIZE : DRIVE_STATUS_SIZE, 0, (struct sockaddr *)&status_addr, sizeof(status_addr));
      });
    }
  }

  return 0;
}
