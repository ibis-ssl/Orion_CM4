// STM32の帰還にAtlasの移動推定を加え、無線と同一SBCの指令プロセスへ
// loopback unicast で渡すブリッジを担当する。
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
#include <time.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <termios.h>  //ttyパラメータの構造体
#include <unistd.h>

#include <boost/array.hpp>
#include <boost/asio.hpp>
#include <cstdlib>
#include <cstring>

#include "feedback_stream.h"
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
  printf("UART baud : 1000000 bps");

  int machine_number = getMachineNumber(argc, argv);
  int uart_baudrate = getUartBaudrate(argc, argv);

  char multicast_ip[100];
  sprintf(multicast_ip, "224.5.20.%d", machine_number);
  char machine_ip[100];
  sprintf(machine_ip, "192.168.20.%d", machine_number);

  printf("target_ip : %s", multicast_ip);
  printf("machine_ip : %s", machine_ip);

  printf("UART %d bps\n", uart_baudrate);

  char buf[PACKET_SIZE];

  /**
   * シリアル通信の設定
   */

  boost::asio::io_service io;
  const char *configured_port = std::getenv("ORION_CM4_SERIAL_PORT");
  const char *serial_port = (configured_port && *configured_port) ? configured_port : SERIAL_PORT;
  boost::asio::serial_port serial(io, serial_port);
  serial.set_option(boost::asio::serial_port_base::baud_rate(uart_baudrate));
  serial.set_option(boost::asio::serial_port_base::character_size(8 /* data bits */));
  serial.set_option(boost::asio::serial_port_base::parity(boost::asio::serial_port_base::parity::none));
  serial.set_option(boost::asio::serial_port_base::stop_bits(boost::asio::serial_port_base::stop_bits::one));
  boost::system::error_code error;

  flush_serial_port(serial, flush_receive, error);

  /**
   * UDP通信の設定
   */
  int sock;
  struct sockaddr_in addr;
  in_addr_t ipaddr;

  sock = socket(AF_INET, SOCK_DGRAM, 0);

  addr.sin_family = AF_INET;
  addr.sin_port = htons(50000 + machine_number);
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

  // 【計測専用ブランチ】multicast 配信と同じ 128B を、直後に PC へ unicast でも送る。
  // 同一パケットを PC で突き合わせ、multicast と unicast の遅延・ジッタ・欠落を比較する。
  // 宛先は FEEDBACK_UNICAST_TO（"off" で無効）。既定は開発 PC。ポートは 51000 + machine_number。
  struct sockaddr_in uni_addr;
  memset(&uni_addr, 0, sizeof(uni_addr));
  bool uni_enabled = false;
  {
    const char * env = std::getenv("FEEDBACK_UNICAST_TO");
    const char * target = (env && *env) ? env : "192.168.20.41";
    if (strcmp(target, "off") != 0) {
      uni_addr.sin_family = AF_INET;
      uni_addr.sin_port = htons(51000 + machine_number);
      uni_enabled = inet_pton(AF_INET, target, &uni_addr.sin_addr) == 1;
      printf("measure unicast : %s:%d enabled=%d\n", target, 51000 + machine_number, uni_enabled);
    }
  }
  // FEEDBACK_MC=off で、feedback 128B の multicast 送信だけを止める（unicast 単独運用の比較用）。
  // 診断・駆動状態など別ポートの multicast は止めない。
  const char * mc_env = std::getenv("FEEDBACK_MC");
  const bool mc_enabled = !(mc_env && strcmp(mc_env, "off") == 0);
  printf("feedback multicast enabled=%d\n", mc_enabled);

  // 送信直前の CLOCK_MONOTONIC と 128B を FEEDBACK_TS_LOG のファイルへ記す。
  // PC 側の受信時刻と同一ペイロードで突き合わせ、停滞が CM4 内（UART/G474）か無線区間かを切り分ける。
  FILE * ts_log = nullptr;
  if (const char * path = std::getenv("FEEDBACK_TS_LOG")) {
    if (*path) ts_log = fopen(path, "w");
  }
  unsigned ts_count = 0;
  auto send_uni = [&](const void * data, size_t len) {
    if (ts_log && len == 128) {
      struct timespec ts;
      clock_gettime(CLOCK_MONOTONIC, &ts);
      fprintf(ts_log, "%lld,", (long long)ts.tv_sec * 1000000000LL + ts.tv_nsec);
      const uint8_t * b = static_cast<const uint8_t *>(data);
      for (size_t i = 0; i < len; ++i) fprintf(ts_log, "%02x", b[i]);
      fputc('\n', ts_log);
      if (++ts_count % 64 == 0) fflush(ts_log);
    }
    if (uni_enabled) sendto(sock, data, len, 0, (struct sockaddr *)&uni_addr, sizeof(uni_addr));
  };

  sockaddr_in status_addr = addr;
  status_addr.sin_port = htons(50300 + machine_number);  // 50400 + 機体番号
  FeedbackStream stream;
  AtlasOdometry odometry;
  while (true) {
    size_t n = serial.read_some(boost::asio::buffer(buf, sizeof(buf)));
    for (size_t i = 0; i < n; ++i) {
      stream.feed(static_cast<uint8_t>(buf[i]), [&](const uint8_t * frame) {
        if (frame[1] == FEEDBACK_SYNC1_4WS) {
          uint8_t local[128], wire[128], diag[12];
          odometry.update(frame,local,wire,diag);
          sendto(sock, local, sizeof local, 0, (struct sockaddr *)&loopback_addr, sizeof(loopback_addr));
          if (mc_enabled) sendto(sock, wire, sizeof wire, 0, (struct sockaddr *)&addr, sizeof(addr));
          send_uni(wire, sizeof wire);
          sendto(sock, diag, sizeof diag, 0, (struct sockaddr *)&status_addr, sizeof(status_addr));
          return;
        }
        if (mc_enabled) sendto(sock, frame, PACKET_SIZE, 0, (struct sockaddr *)&addr, sizeof(addr));
        send_uni(frame, PACKET_SIZE);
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
