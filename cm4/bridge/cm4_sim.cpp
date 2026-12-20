// このファイルはシミュレータ用の CM4 相当プロセスを担当する。
//
// crane から機体別ポート (12400+id) で65バイト指令をUDPで受け、実機と同一の
// position_controller で位置制御ループを閉じ、mode 3 (速度指令) の 715 バイトを
// simulator-cli へ UDP で送る。simulator-cli は G474 とロボット物理を担当し、
// 位置制御は行わない。
//
//   実機:  crane --UDP:12345 mode4--> ai_cmd_v2.out --UART mode3--> G474
//   sim :  crane --UDP:(12400+id) mode4--> cm4_sim --UDP:12346 mode3--> simulator-cli
//
// feedback は simulator-cli から 127.0.0.1:(50100+id) へ届き、実機の
// robot_feedback.out と同じく、購読パケット (specs/common/feedback_subscription.md) を
// 送った相手へ unicast で再配信する。購読は機体別ポート (12360+id) で受ける。
// 共通形式を検証し、位置制御にはその位置欄を使う。旧 Simulator 形式は明示指定で受ける。
//
// 【制約】制御則は cm4/control/position_controller.cpp を実機バイナリと
// 同一ソースとしてリンクする。ここに制御則を書いてはならない。
// このファイルの責務は transport (ソケット・ペーシング・劣化注入) だけ。
//
// 依存は POSIX ソケットのみ。boost は使わない (ホスト PC でそのままビルドするため)。
//
// 詳細な統合仕様: framework/docs/robot-side-position-control.md

#include <arpa/inet.h>
#include <errno.h>
#include <math.h>
#include <netinet/in.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <deque>
#include <random>
#include <string>
#include <vector>

#include "../control/position_controller.h"
#include "cm4_sim_feedback_adapter.h"
#include "config_packet.h"
#include "diag_packet.h"
#include "feedback_subscribers.h"
#include "path_follower.h"
#include "path_packet.h"
#include "robot_command_ops.h"
#include "robot_feedback_packet.h"
#include "robot_packet.h"

namespace
{

constexpr int kRobotSlots = 11;
constexpr int kCmdSize = 64;
constexpr int kSlotSize = kCmdSize + 1;
constexpr int kInputPacketSize = kSlotSize;  // craneからの自機宛てユニキャスト: 65B
constexpr int kPacketSize = kSlotSize * kRobotSlots;  // simulator-cliへの出力: 715B
constexpr int kFeedbackSize = FEEDBACK_PACKET_SIZE;

constexpr uint8_t kEmptySlotRobotId = 0xFF;  // 担当しないスロットの印

// ---------------------------------------------------------------------------
// オプション
// ---------------------------------------------------------------------------

struct Options
{
  std::vector<int> robot_ids;
  int in_port_base = 12400;
  std::string out_addr = "127.0.0.1";
  int out_port = 12346;
  int feedback_port_base = 50100;
  // crane からの位置制御設定パケット (config_packet.h) を受けるポート。
  int config_port = orion::kDefaultConfigPort;
  // 購読パケットを受けるポート基準 (機体別に +id)。実機は 1 台 1 CM4 なので
  // 12360 固定だが、sim は 1 プロセスで複数機を担当するので機体別にする。
  int subscribe_port_base = orion::kFeedbackSubDefaultPort;
  int diag_port_base = orion::kDiagPortBase;
  // 入力形式は構成で指定し、チェックサムから推測しない。
  orion::sim_feedback::FeedbackFormat simulator_feedback_format = orion::sim_feedback::FeedbackFormat::Common;
  // 診断パケット multicast の送出インタフェース。既定でループバックに固定する。
  //
  // 省略して IP_MULTICAST_IF を設定しないと、OS は既定ルートのインタフェース
  // (開発 PC では Wi-Fi になりうる) を選ぶ。crane 側には multicast が Wi-Fi へ
  // 漏れて AP が過負荷になる問題があり、対策 (PR #1425) の iptables DROP は
  // 224.5.23.0/24 (vision/referee) だけで 224.5.20.0/24 (feedback) は対象外である。
  // 従来この帯域には何も流れていなかったが、cm4_sim の再配信で実際に流れるように
  // なったので、発生元のソケットで閉じ込める。
  //
  // cm4_sim はホスト専用のシミュレータ用バイナリなので、この既定が実機の
  // forward_robot_feedback.out に影響することはない。実ネットワークへ出したい
  // ときは --multicast-if <ip> で明示する。
  std::string multicast_if = "127.0.0.1";
  bool feedback_relay = true;

  int rate_hz = 1000;

  double rx_delay_ms = 0.0;
  double rx_jitter_ms = 0.0;
  double rx_loss_rate = 0.0;
  uint32_t seed = 0;

  bool vision_echo_feedback = true;  // --vision-echo crane で false
  bool path_follow = false;          // --path-follow で mode 4 の経路を使う（既定は無効）

  orion::PositionControllerConfig control;
};

void printUsage(const char * argv0)
{
  printf(
    "使い方: %s [オプション]\n"
    "\n"
    "  --robot-ids 0,1,2         担当するスロット (既定: 0..10 の全 11 台)\n"
    "  --in-port-base 12400      crane からの65B指令を受ける UDP ポート基準 (12400+id)\n"
    "  --out-addr 127.0.0.1      simulator-cli の待つアドレス\n"
    "  --out-port 12346          simulator-cli の --ibis-port と揃える\n"
    "  --feedback-port-base 50100 simulator-cli の --ibis-feedback-port-base と揃える\n"
    "  --simulator-feedback-format legacy|common\n"
    "                            Simulator feedback 入力形式 (既定: common)、自動判定なし\n"
    "  --subscribe-port-base 12360\n"
    "                            feedback 購読パケットを受けるポート基準 (12360+id)。\n"
    "                            購読者 (crane・ツール) は購読パケットの送信元 ip:port へ unicast で届く\n"
    "  --diag-port-base 50300    CM4 診断パケット multicast の宛先ポート基準 (50300+id)\n"
    "  --multicast-if <ip>       診断パケット multicast の送出インタフェース (既定 127.0.0.1)\n"
    "                            既定はループバック固定。multicast を Wi-Fi へ漏らさないため。\n"
    "                            実ネットワークへ出すときだけ明示する ('' で OS 任せ)\n"
    "  --no-feedback-relay       購読者への feedback 再配信を行わない\n"
    "  --rate-hz 1000            制御レート\n"
    "  --path-follow             mode 4 の経路 (PATH_*) で目標点と通過速度を決める (既定は無効)\n"
    "  --path-predict-body       経路追従の射影と制動にも機体座標の遅延補償を使う (既定は無効)\n"
    "  --path-corner-brake       経路追従で、通過してよい頂点の速度の上限を tolerance の円に入る時点で満たす (既定は無効)\n"
    "  --path-brake-lag-ms <ms>  経路追従の制動曲線に入れる応答の遅れ (既定 0 = 無効、上限 500)\n"
    "  --rx-delay-ms 0           crane -> CM4 経路への固定遅延\n"
    "  --rx-jitter-ms 0          同 ジッタ (一様分布 +-)\n"
    "  --rx-loss-rate 0.0        同 パケットロス率 0.0..1.0\n"
    "  --seed 0                  劣化注入の乱数シード (再現性のため)\n"
    "  --config-port %d          crane からの位置制御設定パケット (28B) を受けるポート\n"
    "  --vision-echo feedback|crane\n"
    "                            出力パケットの VISION_GLOBAL_X/Y に何を入れるか\n"
    "  --kp / --decel / --tolerance / --command-timeout-ms / --feedback-timeout-ms\n"
    "  -h, --help\n",
    argv0, orion::kDefaultConfigPort);
}

bool parseIntList(const char * s, std::vector<int> * out)
{
  out->clear();
  const char * p = s;
  while (*p) {
    char * end = nullptr;
    const long v = strtol(p, &end, 10);
    if (end == p) return false;
    if (v < 0 || v >= kRobotSlots) {
      fprintf(stderr, "robot id %ld は 0..%d の範囲外です\n", v, kRobotSlots - 1);
      return false;
    }
    out->push_back(static_cast<int>(v));
    p = end;
    while (*p == ',' || *p == ' ') p++;
  }
  return !out->empty();
}

bool parseOptions(int argc, char * argv[], Options * o)
{
  for (int i = 0; i < kRobotSlots; ++i) o->robot_ids.push_back(i);

  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&](const char ** v) {
      if (i + 1 >= argc) {
        fprintf(stderr, "%s には引数が必要です\n", a.c_str());
        return false;
      }
      *v = argv[++i];
      return true;
    };
    const char * v = nullptr;

    if (a == "-h" || a == "--help") {
      printUsage(argv[0]);
      exit(0);
    } else if (a == "--robot-ids") {
      if (!next(&v)) return false;
      if (!parseIntList(v, &o->robot_ids)) return false;
    } else if (a == "--in-port-base") {
      if (!next(&v)) return false;
      o->in_port_base = atoi(v);
    } else if (a == "--out-addr") {
      if (!next(&v)) return false;
      o->out_addr = v;
    } else if (a == "--out-port") {
      if (!next(&v)) return false;
      o->out_port = atoi(v);
    } else if (a == "--feedback-port-base") {
      if (!next(&v)) return false;
      o->feedback_port_base = atoi(v);
    } else if (a == "--simulator-feedback-format") {
      if (!next(&v)) return false;
      const std::string format = v;
      if (format == "legacy") {
        o->simulator_feedback_format = orion::sim_feedback::FeedbackFormat::LegacySimulator;
      } else if (format == "common") {
        o->simulator_feedback_format = orion::sim_feedback::FeedbackFormat::Common;
      } else {
        fprintf(stderr, "--simulator-feedback-format は legacy か common です\n");
        return false;
      }
    } else if (a == "--config-port") {
      if (!next(&v)) return false;
      o->config_port = atoi(v);
    } else if (a == "--subscribe-port-base") {
      if (!next(&v)) return false;
      o->subscribe_port_base = atoi(v);
    } else if (a == "--diag-port-base") {
      if (!next(&v)) return false;
      o->diag_port_base = atoi(v);
    } else if (a == "--multicast-if") {
      if (!next(&v)) return false;
      o->multicast_if = v;
    } else if (a == "--path-follow") {
      o->path_follow = true;
    } else if (a == "--no-feedback-relay") {
      o->feedback_relay = false;
    } else if (a == "--rate-hz") {
      if (!next(&v)) return false;
      o->rate_hz = atoi(v);
    } else if (a == "--rx-delay-ms") {
      if (!next(&v)) return false;
      o->rx_delay_ms = atof(v);
    } else if (a == "--rx-jitter-ms") {
      if (!next(&v)) return false;
      o->rx_jitter_ms = atof(v);
    } else if (a == "--rx-loss-rate") {
      if (!next(&v)) return false;
      o->rx_loss_rate = atof(v);
    } else if (a == "--seed") {
      if (!next(&v)) return false;
      o->seed = static_cast<uint32_t>(strtoul(v, nullptr, 10));
    } else if (a == "--vision-echo") {
      if (!next(&v)) return false;
      const std::string mode = v;
      if (mode == "feedback") {
        o->vision_echo_feedback = true;
      } else if (mode == "crane") {
        o->vision_echo_feedback = false;
      } else {
        fprintf(stderr, "--vision-echo は feedback か crane です\n");
        return false;
      }
    } else if (a == "--kp") {
      if (!next(&v)) return false;
      o->control.position_gain = atof(v);
    } else if (a == "--decel") {
      if (!next(&v)) return false;
      o->control.deceleration = atof(v);
    } else if (a == "--latency-comp-ms") {
      if (!next(&v)) return false;
      o->control.latency_comp_s = atof(v) * 0.001f;
    } else if (a == "--latency-comp-cross-ms") {
      if (!next(&v)) return false;
      o->control.latency_comp_cross_s = atof(v) * 0.001f;
    } else if (a == "--latency-comp-body-ms") {
      if (!next(&v)) return false;
      float m[2];
      if (sscanf(v, "%f,%f", &m[0], &m[1]) != 2 || !orion::setBodyLatencyComp(&o->control, m[0], m[1])) return false;
    } else if (a == "--body-accel-limit") {
      if (!next(&v)) return false;
      float m[4];
      if (sscanf(v, "%f,%f,%f,%f", &m[0], &m[1], &m[2], &m[3]) != 4 || !orion::setBodyAccelLimit(&o->control, m[0], m[1], m[2], m[3])) return false;
    } else if (a == "--body-map") {
      if (!next(&v)) return false;
      float m[4];
      if (sscanf(v, "%f,%f,%f,%f", &m[0], &m[1], &m[2], &m[3]) != 4 || !orion::setBodyVelocityMap(&o->control, m[0], m[1], m[2], m[3])) return false;
    } else if (a == "--path-predict-body") {
      o->control.path_predict_body = true;
    } else if (a == "--path-corner-brake") {
      o->control.path_corner_brake_at_tolerance = true;
    } else if (a == "--path-brake-lag-ms") {
      if (!next(&v)) return false;
      o->control.path_brake_lag_s = atof(v) * 0.001f;
    } else if (a == "--kp-cross") {
      if (!next(&v)) return false;
      o->control.position_gain_cross = atof(v);
    } else if (a == "--tolerance") {
      if (!next(&v)) return false;
      o->control.position_tolerance = atof(v);
    } else if (a == "--command-timeout-ms") {
      if (!next(&v)) return false;
      o->control.command_timeout_ms = atoi(v);
    } else if (a == "--feedback-timeout-ms") {
      if (!next(&v)) return false;
      o->control.feedback_timeout_ms = atoi(v);
    } else {
      fprintf(stderr, "不明なオプション: %s\n", a.c_str());
      printUsage(argv[0]);
      return false;
    }
  }

  if (o->rate_hz <= 0) o->rate_hz = 1000;
  // --feedback-port-base だけを動かしたときに再配信先が一緒に動くと、
  // crane の crane_robot_receiver (50100+id 固定) から外れて
  // 「再配信が来ない」という誤診を招く。既定のまま据え置く。
  if (o->rx_loss_rate < 0.0) o->rx_loss_rate = 0.0;
  if (o->rx_loss_rate > 1.0) o->rx_loss_rate = 1.0;
  return true;
}

// ---------------------------------------------------------------------------
// 時計
//
// 起動時からの経過ミリ秒。劣化注入の遅延も制御器のタイムアウトも同じ時計を使う。
// ---------------------------------------------------------------------------

class Clock
{
public:
  Clock()
  {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    origin_ms_ = static_cast<uint64_t>(ts.tv_sec) * 1000ULL + ts.tv_nsec / 1000000ULL;
  }

  uint64_t nowMs() const
  {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000ULL + ts.tv_nsec / 1000000ULL - origin_ms_;
  }

private:
  uint64_t origin_ms_ = 0;
};

// ---------------------------------------------------------------------------
// 無線劣化の注入 (crane -> CM4 の入力側にのみ実装する)
//
// 受信したデータグラムを配送予定時刻付きでキューに積み、制御ループ側で期限到来分を
// 取り出す。ロスは受信時に確率で捨てる。--seed で完全に再現する。
// ---------------------------------------------------------------------------

class RxDegrader
{
public:
  RxDegrader(const Options & o) : rng_(o.seed), delay_ms_(o.rx_delay_ms), jitter_ms_(o.rx_jitter_ms), loss_rate_(o.rx_loss_rate) {}

  bool enabled() const { return delay_ms_ > 0.0 || jitter_ms_ > 0.0 || loss_rate_ > 0.0; }

  // 受信したパケットを取り込む。捨てた場合は false。
  bool push(uint8_t robot_id, const uint8_t * data, uint64_t now_ms)
  {
    if (loss_rate_ > 0.0) {
      std::uniform_real_distribution<double> coin(0.0, 1.0);
      if (coin(rng_) < loss_rate_) {
        dropped_++;
        pushed_++;
        mixHash(0xD120D120D120D120ULL);
        return false;
      }
    }
    double delay = delay_ms_;
    if (jitter_ms_ > 0.0) {
      std::uniform_real_distribution<double> j(-jitter_ms_, jitter_ms_);
      delay += j(rng_);
    }
    if (delay < 0.0) delay = 0.0;
    pushed_++;
    mixHash(static_cast<uint64_t>(delay * 1000.0 + 0.5));
    Entry e;
    e.deliver_ms = now_ms + static_cast<uint64_t>(delay + 0.5);
    e.robot_id = robot_id;
    memcpy(e.data, data, kInputPacketSize);
    queue_.push_back(e);
    // ジッタで順序が入れ替わりうるので配送時刻順に保つ
    std::stable_sort(queue_.begin(), queue_.end(), [](const Entry & a, const Entry & b) { return a.deliver_ms < b.deliver_ms; });
    return true;
  }

  // 期限の到来したパケットを 1 つ取り出す。無ければ false。
  bool pop(uint64_t now_ms, uint8_t * out_robot_id, uint8_t * out)
  {
    if (queue_.empty() || queue_.front().deliver_ms > now_ms) return false;
    *out_robot_id = queue_.front().robot_id;
    memcpy(out, queue_.front().data, kInputPacketSize);
    queue_.pop_front();
    return true;
  }

  uint64_t dropped() const { return dropped_; }
  uint64_t pushed() const { return pushed_; }
  // 割り当てた遅延の列のローリングハッシュ。
  // 同じ seed と同じパケット数なら必ず同じ値になるので、--seed の再現性を
  // 実時間のサンプリングに依存せず決定論的に検証できる。
  uint64_t decisionHash() const { return hash_; }

private:
  void mixHash(uint64_t v)
  {
    hash_ ^= v + 0x9e3779b97f4a7c15ULL + (hash_ << 6) + (hash_ >> 2);
  }

  struct Entry
  {
    uint64_t deliver_ms;
    uint8_t robot_id;
    uint8_t data[kInputPacketSize];
  };
  std::mt19937 rng_;
  double delay_ms_, jitter_ms_, loss_rate_;
  std::deque<Entry> queue_;
  uint64_t dropped_ = 0;
  uint64_t pushed_ = 0;
  uint64_t hash_ = 1469598103934665603ULL;
};

// ---------------------------------------------------------------------------
// ロボットごとの状態
// ---------------------------------------------------------------------------

struct RobotState
{
  bool handled = false;
  int in_sock = -1;
  int feedback_sock = -1;

  // crane から最後に届いたコマンド (64 バイトの生バイト列)。
  // 出力はこれをコピーして 4 箇所だけ差し替えて作る。ゼロから組み立てると
  // target_global_theta / angular_velocity_limit / kick / dribble / flags を
  // 取りこぼす (simulator-cli と G474 はこれらをすべて使う)。
  uint8_t command[kCmdSize] = {};
  bool has_command = false;
  uint64_t command_time_ms = 0;

  float feedback_pos[2] = {0.f, 0.f};
  bool has_feedback = false;
  uint64_t feedback_time_ms = 0;

  // 位置制御の積分・微分の状態。ロボットごとに 1 つ持つ。
  // 共有制御器の翻訳単位に static で置いてはならない (最大 11 台を 1 プロセスで
  // 回すので、置いた瞬間に全機の積分が 1 つの器に混ざる)。
  orion::PositionControllerState control_state;
  // 経路追従の状態。control_state と同じ条件でリセットする。
  orion::PathFollowState path_state;
  orion::PathFollowResult path_result;

  // 最後に表示した停止理由。共有制御器が reason を返すのは、実機と sim の
  // どちらでも「なぜ止まっているか」を言えるようにするため。実機側
  // (forward_ai_cmd_v2.cpp) と同じく、変わった周期にだけ 1 行出す。
  orion::PositionControllerReason logged_reason = orion::PositionControllerReason::Ok;
  bool logged_reason_valid = false;

  // feedback の購読 (機体別ポートで受ける) と購読者テーブル。
  int subscribe_sock = -1;
  orion::FeedbackSubscribers subscribers;

  // 診断パケットと送信連番追跡の状態 (機体ごと)
  uint8_t feedback_check_counter = 0;
  uint8_t tx_check_counter = 0;
  SequenceTracker seq_tracker;
  uint16_t command_count = 0;
  uint16_t command_discard_count = 0;
  uint16_t feedback_discard_count = 0;
  uint16_t config_accept_count = 0;
  uint16_t config_reject_count = 0;
  uint16_t command_interval_max_ms = 0;
  uint64_t command_rx_mono_ms = 0;
  bool has_prev_cmd_mono = false;
  uint64_t prev_cmd_mono_ms = 0;
  uint64_t feedback_rx_mono_ms = 0;
  orion::DiagEmitter diag_emitter;
  struct sockaddr_in diag_dst = {};

  bool last_pos_ctrl_active = false;
  uint8_t last_diag_reason = 0;
  bool last_stop_emergency_out = false;
  bool last_ff_rejected = false;
  float last_output_r = 0.f;
  float last_output_theta = 0.f;
  float last_target_x = 0.f;
  float last_target_y = 0.f;
  float last_target_speed = 0.f;
  float last_path_remaining = 0.f;
};

// ---------------------------------------------------------------------------
// ソケット
// ---------------------------------------------------------------------------

int makeUdpSocket(bool reuse_addr)
{
  const int s = socket(AF_INET, SOCK_DGRAM, 0);
  if (s < 0) {
    perror("socket");
    return -1;
  }
  if (reuse_addr) {
    int on = 1;
    // feedback ポートにのみ設定する (simulator-cli からの unicast bind 127.0.0.1:50100+id)。
    if (setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on)) != 0) {
      perror("setsockopt(SO_REUSEADDR)");
    }
  }
  return s;
}

// crane 入力ポートには SO_REUSEADDR を付けない。
// UDP で SO_REUSEADDR を両方に付けると二重 bind が成立してしまい、
// cm4_sim を二重起動したときにデータグラムが片方にしか届かず、
// 「起動しているのに半分しか動かない」無言の故障になる。二重起動は失敗させる。
int bindUdp(const char * addr, int port, bool reuse_addr)
{
  const int s = makeUdpSocket(reuse_addr);
  if (s < 0) return -1;
  struct sockaddr_in sa;
  memset(&sa, 0, sizeof(sa));
  sa.sin_family = AF_INET;
  sa.sin_port = htons(static_cast<uint16_t>(port));
  sa.sin_addr.s_addr = addr ? inet_addr(addr) : INADDR_ANY;
  if (bind(s, reinterpret_cast<struct sockaddr *>(&sa), sizeof(sa)) != 0) {
    fprintf(stderr, "bind(%s:%d) に失敗しました: %s\n", addr ? addr : "0.0.0.0", port, strerror(errno));
    if (errno == EADDRINUSE) {
      fprintf(stderr, "  cm4_sim が既に起動していないか確認してください (pgrep -x cm4_sim.out)\n");
    }
    close(s);
    return -1;
  }
  return s;
}

// ---------------------------------------------------------------------------
// 出力パケットの組み立て
// ---------------------------------------------------------------------------

// 担当スロットは受信した 64 バイトをコピーして必要な箇所だけ差し替える。
//
// passthrough は受信 mode 3 をそのまま転送する経路 (旧構成の A/B 基準)。
// check_counter は crane 由来のまま触らない。simulator-cli は同じ check_counter を
// 無視するので、結果として「crane のレートでコマンドが適用される」という
// 旧構成そのものの挙動になる。
void buildPassthroughSlot(uint8_t * slot_cmd, const RobotState & st, bool stale, bool vision_echo_feedback)
{
  memcpy(slot_cmd, st.command, kCmdSize);

  if (vision_echo_feedback && st.has_feedback) {
    writeTwoByte(slot_cmd, VISION_GLOBAL_X_HIGH, st.feedback_pos[0], 32.767f);
    writeTwoByte(slot_cmd, VISION_GLOBAL_Y_HIGH, st.feedback_pos[1], 32.767f);
  }

  if (stale) {
    // 旧構成では crane 断を G474 の connected_ai タイムアウトが拾って止める。
    // simulator-cli はそれを模擬しないので、ここで代行する。代行しないと
    // A/B 比較の基準側だけが crane 断で走り続けてしまう。
    // check_counter を変えないと simulator-cli に無視されるので、ここだけ変える。
    slot_cmd[CHECK_COUNTER] = static_cast<uint8_t>(slot_cmd[CHECK_COUNTER] + 1);
    writeTwoByte(slot_cmd, CONTROL_MODE_ARGS + 0, 0.f, 32.767f);
    writeTwoByte(slot_cmd, CONTROL_MODE_ARGS + 2, 0.f, 32.767f);
    applySafetyStop(slot_cmd);
  }
  sanitizeOutgoingCommand(slot_cmd, st.command[CONTROL_MODE], st.command[FLAGS]);
}

// mode 4 を受けた担当スロットは位置制御ループの出力で 4 箇所を差し替える。
void buildSlot(uint8_t * slot_cmd, const RobotState & st, const orion::PositionControllerOutput & out, uint8_t check_counter, bool vision_echo_feedback)
{
  memcpy(slot_cmd, st.command, kCmdSize);

  // CM4 が採番する。simulator-cli も G474 も「前回と同じ check_counter」を
  // 無視するので、制御周期ごとに必ず変えなければならない。
  slot_cmd[CHECK_COUNTER] = check_counter;

  // simulator-cli はコマンドの vision_global_pos を実位置と 0.5m 以内で照合して
  // チーム判定する。一致しないとコマンドを無言で捨てる。
  // crane 由来の値は劣化注入で古くなるため、feedback 由来の実位置を詰める。
  // feedback 未受信の間は crane 由来の値をそのまま流す (ブートストラップ)。
  if (vision_echo_feedback && st.has_feedback) {
    writeTwoByte(slot_cmd, VISION_GLOBAL_X_HIGH, st.feedback_pos[0], 32.767f);
    writeTwoByte(slot_cmd, VISION_GLOBAL_Y_HIGH, st.feedback_pos[1], 32.767f);
  }

  applyPolarVelocity(slot_cmd, out.polar_velocity_r, out.polar_velocity_theta);

  if (out.stop_emergency) {
    applySafetyStop(slot_cmd);
  }
  sanitizeOutgoingCommand(slot_cmd, st.command[CONTROL_MODE], st.command[FLAGS]);
}

volatile sig_atomic_t g_stop = 0;
void onSignal(int) { g_stop = 1; }

}  // namespace

// ---------------------------------------------------------------------------

int main(int argc, char * argv[])
{
  // stdout が端末でないとき (docker のログ、systemd の journal、テストのパイプ)
  // 既定はブロックバッファリングになる。異常時に SIGTERM で落とされると、その
  // 直前の数十行がバッファごと消える。現地で一番読みたいログが一番消えやすい
  // ので、行バッファへ固定する。呼び出し側の stdbuf -oL に頼らない。
  //
  // stderr は触らない。glibc の既定が「バッファ無し」で、行バッファより強い。
  setvbuf(stdout, nullptr, _IOLBF, 0);

  Options opt;
  if (!parseOptions(argc, argv, &opt)) return 1;

  signal(SIGINT, onSignal);
  signal(SIGTERM, onSignal);

  Clock clock;
  RxDegrader degrader(opt);

  RobotState robots[kRobotSlots];
  for (int id : opt.robot_ids) robots[id].handled = true;

  // crane からの入力 (id ごとに機体別ポートで受ける)
  for (int id : opt.robot_ids) {
    robots[id].in_sock = bindUdp(nullptr, opt.in_port_base + id, /*reuse_addr=*/false);
    if (robots[id].in_sock < 0) return 1;
  }

  // 設定入力はユニキャストとloopbackの双方を受けるためINADDR_ANYにbindする。
  const int config_sock = orion::openConfigSocket(opt.config_port);
  if (config_sock < 0) return 1;

  // simulator-cli への出力
  const int out_sock = makeUdpSocket(/*reuse_addr=*/false);
  if (out_sock < 0) return 1;
  struct sockaddr_in out_addr;
  memset(&out_addr, 0, sizeof(out_addr));
  out_addr.sin_family = AF_INET;
  out_addr.sin_port = htons(static_cast<uint16_t>(opt.out_port));
  out_addr.sin_addr.s_addr = inet_addr(opt.out_addr.c_str());

  // simulator-cli からの feedback (id ごとに別ポートへ届く)
  for (int id : opt.robot_ids) {
    robots[id].feedback_sock = bindUdp("127.0.0.1", opt.feedback_port_base + id, /*reuse_addr=*/true);
    if (robots[id].feedback_sock < 0) return 1;
  }

  // feedback の購読受付と unicast 再配信 (実機の robot_feedback.out と同じ契約)。
  // 実機は 1 CM4 = 1 機体で 12360 固定。sim は 1 プロセスで複数機を担当するので +id にする。
  int relay_sock = -1;
  if (opt.feedback_relay) {
    relay_sock = makeUdpSocket(/*reuse_addr=*/false);
    if (relay_sock < 0) return 1;
    for (int id : opt.robot_ids) {
      robots[id].subscribe_sock = bindUdp("0.0.0.0", opt.subscribe_port_base + id, /*reuse_addr=*/false);
      if (robots[id].subscribe_sock < 0) return 1;
    }
  }

  const int diag_sock = orion::openDiagMulticastSocket(opt.multicast_if);
  if (diag_sock < 0) return 1;
  for (int id : opt.robot_ids) {
    robots[id].diag_dst = orion::makeDiagDestAddr(id, opt.diag_port_base);
  }
  uint8_t build_id[4] = {};
  orion::getBuildId(build_id);
  const uint64_t start_mono_ms = orion::monotonicNowMs();

  printf("cm4_sim 開始\n");
  printf("  crane 入力      : 0.0.0.0:%d+id (機体別65B)\n", opt.in_port_base);
  printf("  simulator 出力  : %s:%d (mode 3, 715B)\n", opt.out_addr.c_str(), opt.out_port);
  printf("  feedback 入力   : 127.0.0.1:%d+id\n", opt.feedback_port_base);
  printf("  feedback 入力形式: %s\n", opt.simulator_feedback_format == orion::sim_feedback::FeedbackFormat::Common ? "common" : "legacy");
  printf("  設定入力        : 0.0.0.0:%d (28B)\n", opt.config_port);
  if (opt.feedback_relay) printf("  feedback 購読   : 0.0.0.0:%d+id (購読者へ unicast 再配信)\n", opt.subscribe_port_base);
  printf("  担当スロット    :");
  for (int id : opt.robot_ids) printf(" %d", id);
  printf("\n");
  printf("  ペーシング      : 自走 %d Hz (feedback 待ちでブロックしない。実機と同じ構造)\n", opt.rate_hz);
  if (degrader.enabled()) {
    printf("  劣化注入 (入力) : delay %.1fms jitter %.1fms loss %.3f seed %u\n", opt.rx_delay_ms, opt.rx_jitter_ms, opt.rx_loss_rate, opt.seed);
  }
  printf("  制御            : kp %.2f decel %.2f tol %.3f cmd_timeout %ums fb_timeout %ums\n", static_cast<double>(opt.control.position_gain),
    static_cast<double>(opt.control.deceleration), static_cast<double>(opt.control.position_tolerance), opt.control.command_timeout_ms,
    opt.control.feedback_timeout_ms);
  printf("  feedback を 1 度も受けるまでは r=0 を出し続ける (simulator の vision キャッシュを埋めるため)\n");
  fflush(stdout);

  uint8_t rx[kInputPacketSize + 64];
  uint8_t tx[kPacketSize];
  uint8_t fb[kFeedbackSize];
  uint8_t crane_feedback[kFeedbackSize];
  uint8_t check_counter = 0;
  uint64_t ff_rejected_count = 0;
  bool ff_rejected_warned = false;

  // --- crane からの受信を劣化キューへ積む（ノンブロッキング） ---
  auto drainCraneInput = [&]() {
    for (int id : opt.robot_ids) {
      while (true) {
        // MSG_TRUNCで実長を得て、65バイトを超えるデータグラムを拒否する。
        const ssize_t n = recv(robots[id].in_sock, rx, sizeof(rx), MSG_DONTWAIT | MSG_TRUNC);
        if (n < 0) break;
        if (n != kInputPacketSize) {
          robots[id].command_discard_count = static_cast<uint16_t>(robots[id].command_discard_count + 1);
          continue;
        }
        // 先頭バイトは本体の CHECK_COUNTER と一致しなければならない。
        if (rx[0] != rx[1 + CHECK_COUNTER]) {
          robots[id].command_discard_count = static_cast<uint16_t>(robots[id].command_discard_count + 1);
          continue;
        }
        degrader.push(static_cast<uint8_t>(id), rx, clock.nowMs());
      }
    }
  };

  // --- 劣化キューから期限到来分を取り出してロボット状態へ反映 ---
  auto applyDeliveredCommands = [&]() {
    uint8_t pkt[kInputPacketSize];
    uint8_t robot_id = 0;
    while (degrader.pop(clock.nowMs(), &robot_id, pkt)) {
      if (robot_id >= kRobotSlots || !robots[robot_id].handled) continue;
      RobotState & st = robots[robot_id];
      const uint8_t * cmd = pkt + 1;
      // 送信連番の評価は全ゼロの指令の判定より前に行う。
      updateSequenceTracker(&st.seq_tracker, cmd);
      if (commandSlotIsEmpty(cmd)) continue;
      memcpy(st.command, cmd, kCmdSize);
      st.has_command = true;
      st.command_time_ms = clock.nowMs();
      const uint64_t rx_mono = orion::monotonicNowMs();
      st.command_rx_mono_ms = rx_mono;
      if (st.has_prev_cmd_mono) {
        const uint16_t interval = orion::saturatingAgeMs(true, st.prev_cmd_mono_ms, rx_mono);
        if (interval > st.command_interval_max_ms) st.command_interval_max_ms = interval;
      }
      st.prev_cmd_mono_ms = rx_mono;
      st.has_prev_cmd_mono = true;
      st.command_count = static_cast<uint16_t>(st.command_count + 1);
    }
  };

  // --- feedback をノンブロッキングで全部吸い出し、購読者へ unicast 再配信 ---
  auto drainFeedback = [&]() {
    for (int id : opt.robot_ids) {
      if (robots[id].subscribe_sock >= 0) {
        uint8_t sbuf[64];
        const double now_s = static_cast<double>(orion::monotonicNowMs()) * 1e-3;
        while (true) {
          struct sockaddr_in from = {};
          socklen_t flen = sizeof(from);
          const ssize_t sn = recvfrom(robots[id].subscribe_sock, sbuf, sizeof(sbuf), MSG_DONTWAIT, reinterpret_cast<struct sockaddr *>(&from), &flen);
          if (sn < 0) break;
          robots[id].subscribers.handle(sbuf, static_cast<size_t>(sn), from.sin_addr.s_addr, from.sin_port, now_s);
        }
        robots[id].subscribers.expire(now_s);
      }
      while (true) {
        const ssize_t n = recv(robots[id].feedback_sock, fb, sizeof(fb), MSG_DONTWAIT | MSG_TRUNC);
        if (n < 0) break;
        if (!orion::sim_feedback::adaptSimulatorFeedback(
              fb, static_cast<size_t>(n), opt.simulator_feedback_format, crane_feedback,
              robots[id].feedback_pos)) {
          robots[id].feedback_discard_count = static_cast<uint16_t>(robots[id].feedback_discard_count + 1);
          continue;
        }
        robots[id].feedback_check_counter = decodeFeedbackCheckCounter(crane_feedback);
        robots[id].has_feedback = true;
        robots[id].feedback_time_ms = clock.nowMs();
        robots[id].feedback_rx_mono_ms = orion::monotonicNowMs();

        if (relay_sock >= 0) {
          for (const auto & e : robots[id].subscribers.entries()) {
            struct sockaddr_in dst = {};
            dst.sin_family = AF_INET;
            dst.sin_addr.s_addr = e.addr_be;
            dst.sin_port = e.port_be;
            sendto(relay_sock, crane_feedback, kFeedbackSize, 0, reinterpret_cast<struct sockaddr *>(&dst), sizeof(dst));
          }
        }
      }
    }
  };

  // --- 1 制御周期ぶんの出力データグラムを作って送る ---
  auto sendControlDatagram = [&]() {
    // 11 スロットは 1 つのデータグラムで出るので、タイムスタンプも 1 つにする。
    // スロットごとに取り直すと、スロット 10 の stale 判定だけが後の時刻を見る。
    const uint64_t now_ms = clock.nowMs();
    memset(tx, 0, sizeof(tx));
    check_counter = (check_counter >= 200) ? 0 : static_cast<uint8_t>(check_counter + 1);

    for (int slot = 0; slot < kRobotSlots; ++slot) {
      uint8_t * out_slot = tx + slot * kSlotSize;
      RobotState & st = robots[slot];
      if (!st.handled || !st.has_command) {
        // 担当外・未受信は robot_id を範囲外にしてコマンドをゼロ埋め。
        // simulator-cli は robot_id >= 11 と「64 バイト全ゼロ」の二重で弾く。
        out_slot[0] = kEmptySlotRobotId;
        orion::resetPositionControllerState(&st.control_state);
        orion::resetPathFollowState(&st.path_state);
        st.path_result = orion::PathFollowResult();
        continue;
      }

      const RobotCommandSerializedV2 * serialized = reinterpret_cast<const RobotCommandSerializedV2 *>(st.command);
      const RobotCommandV2 cmd = RobotCommandSerializedV2_deserialize(serialized);

      // 受信 mode で分岐する。実機の forward_ai_cmd_v2.cpp と同じ扱い。
      //   mode 3 -> 位置制御せずそのまま転送 (旧構成。A/B 比較の基準側)
      //   mode 4 -> 位置制御ループを回して mode 3 を生成 (新構成)
      // 劣化注入は mode によらず入力側で常に適用されるので、転送経路・注入点・
      // 注入実装が両構成で完全に一致し、独立変数が「位置ループをどこで閉じるか」
      // だけになる。
      if (cmd.control_mode != POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE) {
        // 判定は位置制御側と共有する。素通し経路でも crane 断の扱いを揃えるため。
        const bool stale = orion::isCommandStale(st.has_command, st.command_time_ms, now_ms, opt.control);
        out_slot[0] = static_cast<uint8_t>(slot);
        buildPassthroughSlot(out_slot + 1, st, stale, opt.vision_echo_feedback);
        st.last_pos_ctrl_active = false;
        st.last_diag_reason = 0;
        st.last_stop_emergency_out = (out_slot[1 + FLAGS] & (1u << STOP_EMERGENCY)) != 0;
        st.last_ff_rejected = false;
        st.tx_check_counter = out_slot[1 + CHECK_COUNTER];
        if (!stale && cmd.control_mode == POLAR_VELOCITY_TARGET_MODE) {
          st.last_output_r = cmd.mode_args.polar_velocity.target_global_velocity_r;
          st.last_output_theta = cmd.mode_args.polar_velocity.target_global_velocity_theta;
        } else {
          st.last_output_r = 0.f;
          st.last_output_theta = 0.f;
        }
        st.last_target_x = 0.f;
        st.last_target_y = 0.f;
        st.last_target_speed = 0.f;
        st.last_path_remaining = 0.f;
        // 素通し中は制御器が呼ばれないので、ここで状態を捨てる。残したまま mode 4 へ
        // 戻ると、素通しだった間の古い積分と古い位置が 1 周期目に効いてしまう。
        orion::resetPositionControllerState(&st.control_state);
        orion::resetPathFollowState(&st.path_state);
        st.path_result = orion::PathFollowResult();
        continue;
      }

      orion::PositionControllerInput in;
      fillCommandFields(&in, cmd);
      in.has_command = st.has_command;
      in.command_time_ms = st.command_time_ms;
      in.current_pos[0] = st.feedback_pos[0];
      in.current_pos[1] = st.feedback_pos[1];
      in.has_feedback = st.has_feedback;
      in.feedback_time_ms = st.feedback_time_ms;
      in.now_ms = now_ms;

      // 経路追従: computePositionControl の前に目標点・終端速度・速度上限を差し替える。
      st.path_result = orion::PathFollowResult();
      if (opt.path_follow) {
        orion::PathCommand path_cmd;
        decodePathCommand(st.command, &path_cmd);
        orion::PathFollowInput path_in;
        orion::predictPositionForPath(
          st.control_state, opt.control, st.feedback_pos, now_ms, in.has_heading, in.heading, path_in.current_pos);
        path_in.linear_velocity_limit = cmd.linear_velocity_limit;
        path_in.feedback_time_ms = st.feedback_time_ms;
        path_in.now_ms = now_ms;
        st.path_result = computePathFollow(path_cmd, path_in, opt.control, &st.path_state);
        if (st.path_result.status == orion::PathStatus::Active) {
          in.target_global_pos[0] = st.path_result.target[0];
          in.target_global_pos[1] = st.path_result.target[1];
          in.terminal_velocity_xy[0] = st.path_result.terminal_velocity_xy[0];
          in.terminal_velocity_xy[1] = st.path_result.terminal_velocity_xy[1];
          in.terminal_velocity = st.path_result.terminal_velocity;
          in.linear_velocity_limit = st.path_result.linear_velocity_limit;
          in.has_path_direction = true;
          in.path_direction[0] = st.path_result.direction[0];
          in.path_direction[1] = st.path_result.direction[1];
        }
      }

      const orion::PositionControllerOutput out = computePositionControl(in, opt.control, &st.control_state);
      if (opt.path_follow) orion::notifyPathFollowControlResult(&st.path_state, out.reason);

      // 共有制御器が reason を返すのは両バイナリがログに出すため。実機側と同じく
      // 「変わった周期だけ」出す (毎周期出すと 1 kHz でログが埋まる)。
      if (!st.logged_reason_valid || out.reason != st.logged_reason) {
        printf("cm4_sim: robot %d %s (r %.3f m/s, fbXY %+6.2f %+6.2f)\n", slot, orion::toString(out.reason),
          static_cast<double>(out.polar_velocity_r), static_cast<double>(st.feedback_pos[0]), static_cast<double>(st.feedback_pos[1]));
        fflush(stdout);
        st.logged_reason = out.reason;
        st.logged_reason_valid = true;
      }

      if (out.feedforward_rejected) {
        // 2 バイト固定小数の未設定フィールドは 0.0 ではなく -32.767 として復号される。
        // 黙って無視すると crane 側のフィールド書き忘れに誰も気付かない。
        ff_rejected_count++;
        if (!ff_rejected_warned) {
          ff_rejected_warned = true;
          fprintf(stderr,
            "cm4_sim: robot %d の terminal_velocity_x/y が未設定です (-32.767 として復号されました)。"
            "0 とみなして P 制御を継続します。crane 側が mode 4 の ARGS 24..27 を書いているか確認してください\n",
            slot);
        }
      }

      out_slot[0] = static_cast<uint8_t>(slot);
      buildSlot(out_slot + 1, st, out, check_counter, opt.vision_echo_feedback);
      st.last_pos_ctrl_active = true;
      st.last_diag_reason = static_cast<uint8_t>(out.reason);
      st.last_stop_emergency_out = (out_slot[1 + FLAGS] & (1u << STOP_EMERGENCY)) != 0;
      st.last_ff_rejected = out.feedforward_rejected;
      st.tx_check_counter = out_slot[1 + CHECK_COUNTER];
      st.last_output_r = out.polar_velocity_r;
      st.last_output_theta = out.polar_velocity_theta;
      const bool path_active = st.path_result.status == orion::PathStatus::Active;
      st.last_target_x = path_active ? st.path_result.target[0] : cmd.target_global_pos[0];
      st.last_target_y = path_active ? st.path_result.target[1] : cmd.target_global_pos[1];
      st.last_target_speed = path_active ? st.path_result.terminal_velocity
                             : out.feedforward_rejected
                               ? 0.f
                               : hypotf(cmd.mode_args.position_target.terminal_velocity_x,
                                        cmd.mode_args.position_target.terminal_velocity_y);
      st.last_path_remaining = path_active ? st.path_result.path_remaining
                               : st.has_feedback
                                 ? hypotf(st.last_target_x - st.feedback_pos[0], st.last_target_y - st.feedback_pos[1])
                                 : 0.f;
    }

    sendto(out_sock, tx, kPacketSize, 0, reinterpret_cast<struct sockaddr *>(&out_addr), sizeof(out_addr));
  };

  auto sendDiagPackets = [&]() {
    const uint64_t now_mono = orion::monotonicNowMs();
    for (int id : opt.robot_ids) {
      RobotState & st = robots[id];
      bool is_periodic = false;
      if (!st.diag_emitter.shouldSend(now_mono, st.last_diag_reason, opt.control, &is_periodic)) continue;

      orion::DiagSnapshot snap;
      snap.reason = st.last_diag_reason;
      uint8_t flags = 0;
      if (st.last_stop_emergency_out) flags |= (1u << orion::kDiagFlagStopEmergencyOut);
      // PATH_VALID=1 の指令を、経路追従が無効、または検査で使わなかった場合だけ rejected にする。
      if (st.last_pos_ctrl_active && (st.command[FLAGS] & (1u << kFlagPathValidBit)) != 0 &&
          st.path_result.status != orion::PathStatus::Active) {
        flags |= (1u << orion::kDiagFlagPathRejected);
      }
      if (st.last_pos_ctrl_active && st.path_result.status == orion::PathStatus::Active) {
        flags |= (1u << orion::kDiagFlagPathActive);
        if (st.path_result.corner_limited) flags |= (1u << orion::kDiagFlagCornerLimited);
      }
      if (st.last_ff_rejected) flags |= (1u << orion::kDiagFlagFeedforwardRejected);
      if (!st.last_pos_ctrl_active) flags |= (1u << orion::kDiagFlagPassthrough);
      if (orion::isBuildDirty()) flags |= (1u << orion::kDiagFlagBuildDirty);
      snap.flags = flags;
      snap.control_mode = st.has_command ? st.command[CONTROL_MODE] : 0;
      snap.uptime_ms = static_cast<uint32_t>(now_mono - start_mono_ms);
      memcpy(snap.build_id, build_id, 4);
      snap.command_check_counter = st.has_command ? st.command[CHECK_COUNTER] : 0;
      snap.tx_check_counter = st.tx_check_counter;
      snap.feedback_check_counter = st.has_feedback ? st.feedback_check_counter : 0;
      snap.path_header = (st.has_command && (st.command[FLAGS] & (1u << kFlagPathValidBit)) != 0)
                           ? st.command[kPathHeaderOffset]
                           : 0;
      snap.command_sequence = st.seq_tracker.last_valid_seq;
      snap.command_age_ms = orion::saturatingAgeMs(st.has_command, st.command_rx_mono_ms, now_mono);
      snap.command_interval_max_ms = st.command_interval_max_ms;
      snap.feedback_age_ms = orion::saturatingAgeMs(st.has_feedback, st.feedback_rx_mono_ms, now_mono);
      snap.command_count = st.command_count;
      snap.command_lost_count = st.seq_tracker.lost_count;
      snap.command_discard_count = st.command_discard_count;
      snap.feedback_discard_count = st.feedback_discard_count;
      snap.config_accept_count = st.config_accept_count;
      snap.config_reject_count = st.config_reject_count;
      snap.output_velocity_r = st.last_output_r;
      snap.output_velocity_theta = st.last_output_theta;
      if (st.has_feedback) {
        snap.position_x = st.feedback_pos[0];
        snap.position_y = st.feedback_pos[1];
      }
      snap.target_x = st.last_target_x;
      snap.target_y = st.last_target_y;
      snap.target_speed = st.last_target_speed;
      snap.path_remaining = st.last_path_remaining;
      snap.config = opt.control;

      uint8_t diag_buf[orion::kDiagPacketSize];
      orion::encodeDiagPacket(snap, diag_buf);
      sendto(diag_sock, diag_buf, sizeof(diag_buf), 0, reinterpret_cast<const sockaddr *>(&st.diag_dst), sizeof(st.diag_dst));
      if (is_periodic) {
        st.command_interval_max_ms = 0;
      }
    }
  };

  uint64_t loop_count = 0;

  // 自走のみ。最後に受信した feedback を使い、feedback 待ちでブロックしない。
  // 実機の forward_ai_cmd_v2.cpp の usleep(1000) ポーリングと同じ構造にしてある。
  // (simulator-cli の ibis ブランチに lockstep は存在しないので、同期モードは持たない)
  const useconds_t period_us = static_cast<useconds_t>(1000000 / opt.rate_hz);
  orion::ConfigReceiver config_receiver;
  while (!g_stop) {
    // 受信・検証・適用・ログは実機の forward_ai_cmd_v2 と共有する (config_packet.h)。
    // cm4_sim は 11 台を 1 プロセスで代行するので、設定はプロセス全体へ適用される。
    // 台ごとに別のゲインを試すときは --robot-ids と --config-port を分けて起動する。
    orion::drainConfigSocketWithCallback(
      config_sock, opt.robot_ids.data(), opt.robot_ids.size(), &opt.control, &config_receiver,
      [&](bool accepted, uint8_t dst_id) {
        for (int id : opt.robot_ids) {
          if (dst_id == orion::kConfigPacketBroadcastId || static_cast<int>(dst_id) == id) {
            if (accepted) {
              robots[id].config_accept_count = static_cast<uint16_t>(robots[id].config_accept_count + 1);
            } else {
              robots[id].config_reject_count = static_cast<uint16_t>(robots[id].config_reject_count + 1);
            }
          }
        }
      });
    drainCraneInput();
    applyDeliveredCommands();
    drainFeedback();
    sendControlDatagram();
    sendDiagPackets();
    loop_count++;
    usleep(period_us);
  }

  printf("\ncm4_sim 終了: %llu 周期送出\n", static_cast<unsigned long long>(loop_count));
  if (ff_rejected_count > 0) {
    printf("terminal_velocity 未設定として無視した回数: %llu\n", static_cast<unsigned long long>(ff_rejected_count));
  }
  // robot_packet.h の 2 バイト固定小数クランプ回数。劣化注入して A/B の数値を
  // 取るのはこちら側なので、範囲外を黙って丸めた事実がここで消えては困る。
  if (*robotPacketClampCount() > 0) {
    printf("2 バイト固定小数で範囲外クランプした回数: %u\n", *robotPacketClampCount());
  }
  if (degrader.enabled()) {
    // seed と受信パケット数が同じなら必ず同じ行になる。--seed の再現性検証に使う。
    printf("rx-degrader: seed=%u pushed=%llu dropped=%llu decision-hash=0x%016llx\n", opt.seed,
      static_cast<unsigned long long>(degrader.pushed()), static_cast<unsigned long long>(degrader.dropped()),
      static_cast<unsigned long long>(degrader.decisionHash()));
  }
  fflush(stdout);

  close(diag_sock);
  close(config_sock);
  close(out_sock);
  if (relay_sock >= 0) close(relay_sock);
  for (int id : opt.robot_ids) {
    if (robots[id].subscribe_sock >= 0) close(robots[id].subscribe_sock);
  }
  for (int id : opt.robot_ids) {
    close(robots[id].in_sock);
    close(robots[id].feedback_sock);
  }
  return 0;
}
