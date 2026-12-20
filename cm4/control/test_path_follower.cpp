// このファイルは path_follower（経路追従）の単体テストを担当する。
//
// 仕様の合格条件（specs/common/motion_control_packets.md「経路追従」。正式仕様にする前に確かめた条件）:
//   (1) 内側への切り込みが許容誤差 δ 以内
//   (2) 停止点を飛ばさない
//   (3) 区間の選択が後戻りしない
// を、合成した経路と簡単なロボットモデル（加速度制限 + 無駄時間）の閉ループで定量判定する。
// 経路は実際のパケットのバイト列へ符号化して decodePathCommand() で読み戻すので、
// 符号化（big endian・range 32.767・0.0 → 0x7FFF）の往復も同時に検証する。
//
// 失敗時は非ゼロ終了する。cm4/build.sh と CI から実行される。

#include <math.h>
#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <functional>
#include <memory>
#include <vector>

#include "path_follower.h"
#include "path_packet.h"
#include "position_controller.h"

using orion::PathCommand;
using orion::PathFollowInput;
using orion::PathFollowResult;
using orion::PathFollowState;
using orion::PathStatus;
using orion::PositionControllerConfig;
using orion::PositionControllerInput;
using orion::PositionControllerReason;
using orion::PositionControllerState;

static int g_failures = 0;

static void check(bool ok, const char * name)
{
  printf(ok ? "[ok]   %s\n" : "[FAIL] %s\n", name);
  if (!ok) g_failures++;
}

static void checkLe(float actual, float limit, const char * name)
{
  const bool ok = actual <= limit;
  printf(ok ? "[ok]   %s (%.4f <= %.4f)\n" : "[FAIL] %s (%.4f > %.4f)\n", name, actual, limit);
  if (!ok) g_failures++;
}

static void checkClose(float actual, float expected, float tol, const char * name)
{
  const bool ok = fabsf(actual - expected) <= tol;
  printf(ok ? "[ok]   %s (%.4f)\n" : "[FAIL] %s (actual %.4f expected %.4f)\n", name, actual, expected);
  if (!ok) g_failures++;
}

struct Pt
{
  float x;
  float y;
};

// 経路の頂点（crane が送る値）。tol は許容誤差 [m]、0 は停止点。
struct SendVertex
{
  Pt p;
  float tol;
};

// crane の送信処理と同じ符号化でパケットを作り、CM4 のデコードで読み戻す。
static PathCommand encodeDecode(
  const std::vector<SendVertex> & v, float end_speed, uint8_t generation, bool valid = true, uint8_t mode = 4)
{
  uint8_t cmd[64];
  memset(cmd, 0, sizeof(cmd));
  cmd[CONTROL_MODE] = mode;
  if (valid) cmd[FLAGS] |= (1u << kFlagPathValidBit);
  cmd[kPathHeaderOffset] = static_cast<uint8_t>((v.size() & 0x07) | ((generation & 0x1F) << 3));
  writeTwoByte(cmd, kPathEndSpeedOffset, end_speed, 32.767f);
  for (size_t i = 0; i < v.size() && i < 4; ++i) {
    uint8_t * b = &cmd[kPathVertexOffset + kPathVertexStride * i];
    forward(&b[0], &b[1], v[i].p.x, 32.767f);
    forward(&b[2], &b[3], v[i].p.y, 32.767f);
    b[4] = static_cast<uint8_t>(lroundf(v[i].tol / kPathToleranceStep));
  }
  PathCommand path;
  decodePathCommand(cmd, &path);
  return path;
}

static PositionControllerConfig defaultConfig() { return PositionControllerConfig(); }

// ---------------------------------------------------------------------------
// デコード・検査・基本の計算
// ---------------------------------------------------------------------------

static void testDecodeRoundTrip()
{
  const auto p = encodeDecode({{{0.5f, -1.0f}, 0.f}, {{1.25f, 0.0f}, 0.05f}, {{-2.0f, 3.0f}, 0.f}}, 0.4f, 17);
  check(p.valid && p.count == 3 && p.generation == 17, "デコード: ヘッダ（頂点数・世代番号）");
  checkClose(p.vertex[0].x, 0.5f, 0.002f, "デコード: 頂点 0 の x");
  checkClose(p.vertex[1].x, 1.25f, 0.002f, "デコード: 頂点 1 の x");
  checkClose(p.vertex[1].tolerance, 0.05f, 1e-4f, "デコード: 許容誤差は 5 mm/LSB");
  checkClose(p.vertex[2].y, 3.0f, 0.002f, "デコード: 頂点 2 の y");
  checkClose(p.end_speed, 0.4f, 0.002f, "デコード: PATH_END_SPEED");
  // 0.0 は 0x7FFF に写る（ゼロ埋めの -32.767 と区別できること）。
  const auto z = encodeDecode({{{0.f, 0.f}, 0.f}, {{1.f, 0.f}, 0.f}}, 0.f, 0);
  check(z.vertex[0].x_code == 0x7FFF, "デコード: 0.0 の符号化値は 0x7FFF");
  check(!encodeDecode({{{0.f, 0.f}, 0.f}, {{1.f, 0.f}, 0.f}}, 0.f, 0, false).valid, "デコード: PATH_VALID=0 は無効");
  check(!encodeDecode({{{0.f, 0.f}, 0.f}, {{1.f, 0.f}, 0.f}}, 0.f, 0, true, 3).valid, "デコード: mode 3 は経路を読まない");
}

static PathFollowResult runOnce(const PathCommand & path, Pt pos, float limit, PathFollowState * st, uint64_t now = 0)
{
  PathFollowInput in;
  in.current_pos[0] = pos.x;
  in.current_pos[1] = pos.y;
  in.linear_velocity_limit = limit;
  in.feedback_time_ms = now;
  in.now_ms = now;
  return orion::computePathFollow(path, in, defaultConfig(), st);
}

static void testRejection()
{
  PathFollowState st;
  const std::vector<SendVertex> ok = {{{0.f, 0.f}, 0.f}, {{1.f, 0.f}, 0.f}};
  check(runOnce(encodeDecode(ok, 0.f, 0), {0.f, 0.f}, 2.f, &st).status == PathStatus::Active, "検査: 正常な 2 頂点経路は採用");
  check(runOnce(encodeDecode({{{0.f, 0.f}, 0.f}}, 0.f, 0), {0.f, 0.f}, 2.f, &st).status == PathStatus::Rejected, "検査: 頂点 1 個は不採用");
  check(runOnce(encodeDecode(ok, 3.0f, 0), {0.f, 0.f}, 2.f, &st).status == PathStatus::Rejected, "検査: PATH_END_SPEED が速度上限超過は不採用");
  check(runOnce(encodeDecode(ok, 0.f, 0), {0.f, 0.7f}, 2.f, &st).status == PathStatus::Rejected, "検査: 折れ線から 0.5 m 超は不採用");
  check(runOnce(encodeDecode(ok, 0.f, 0), {0.f, 0.45f}, 2.f, &st).status == PathStatus::Active, "検査: 折れ線から 0.45 m は採用");
  // 区間 1 以降が 5 cm 未満は不採用。区間 0 は短くてもよい。
  check(
    runOnce(encodeDecode({{{0.f, 0.f}, 0.f}, {{1.f, 0.f}, 0.05f}, {{1.f, 0.03f}, 0.f}}, 0.f, 0), {0.f, 0.f}, 2.f, &st).status ==
      PathStatus::Rejected,
    "検査: 区間 1 が 5 cm 未満は不採用");
  check(
    runOnce(encodeDecode({{{0.99f, 0.f}, 0.f}, {{1.f, 0.f}, 0.05f}, {{1.f, 0.5f}, 0.f}}, 0.f, 0), {0.99f, 0.f}, 2.f, &st).status ==
      PathStatus::Active,
    "検査: 区間 0 が 1 cm でも採用（頂点間距離の下限は区間 1 以降のみ）");
  check(runOnce(PathCommand(), {0.f, 0.f}, 2.f, &st).status == PathStatus::NotRequested, "経路なしは NotRequested");
}

static void testStraightTargetAndSpeed()
{
  PathFollowState st;
  // 直線 2 m、終点で停止。lookahead 0.3 m 先が目標、速度上限は制動曲線。
  const auto path = encodeDecode({{{0.f, 0.f}, 0.f}, {{2.f, 0.f}, 0.f}}, 0.f, 0);
  const auto r = runOnce(path, {0.5f, 0.f}, 2.f, &st);
  checkClose(r.target[0], 0.8f, 0.01f, "直線: 目標点は射影点から lookahead 先");
  checkClose(r.target[1], 0.f, 1e-3f, "直線: 目標点は経路上");
  // 目標点から終点まで 1.2 m。sqrt(2 * 1.2 * 1.2) = 1.697 m/s。
  checkClose(r.terminal_velocity, sqrtf(2.f * 1.2f * 1.2f), 0.01f, "直線: 通過速度は目標点からの制動曲線");
  checkClose(r.terminal_velocity_xy[0], r.terminal_velocity, 1e-3f, "直線: 通過速度の向きは区間の進行方向");
  checkClose(r.path_remaining, 1.5f, 0.01f, "直線: path_remaining は終点までの経路長");
  // 終点の手前では目標点が終点を越えず、通過速度は PATH_END_SPEED。
  const auto e = runOnce(path, {1.9f, 0.f}, 2.f, &st);
  checkClose(e.target[0], 2.0f, 0.01f, "直線: 目標点は終点を越えない");
  checkClose(e.terminal_velocity, 0.f, 0.01f, "直線: 終点の通過速度は PATH_END_SPEED");
}

static void testCornerSpeedLimit()
{
  PathFollowState st;
  // 90° の角（δ = 0.05, 区間 1 の長さ 1.0）。R = δcos45/(1-cos45) = 0.1207、v = sqrt(1.3 * 0.1207) = 0.396。
  const auto path = encodeDecode({{{0.f, 0.f}, 0.f}, {{1.f, 0.f}, 0.05f}, {{1.f, 1.f}, 0.f}}, 0.f, 0);
  const auto r = runOnce(path, {0.0f, 0.f}, 3.f, &st);
  // 角の手前では制動曲線で上限が決まる。角までの距離 1.0 m。
  const float expected_limit = sqrtf(0.396f * 0.396f + 2.f * 1.2f * 1.0f);
  checkClose(r.linear_velocity_limit, expected_limit, 0.02f, "角: 速度上限は頂点の上限からの制動曲線");
  check(r.corner_limited, "角: corner_limited が立つ");
  // 頂点の近傍の目標点は頂点を越えず、通過速度は頂点の上限以下。
  const auto near = runOnce(path, {0.93f, 0.f}, 3.f, &st);
  checkClose(near.target[0], 1.0f, 0.01f, "角: 目標点は頂点を越えない");
  checkLe(near.terminal_velocity, 0.4f, "角: 頂点での通過速度は角の上限以下");
}

static void testVertexOneDirectionIsHeld()
{
  // 頂点 0（機体位置）の雑音で φ_1 が揺れないこと。頂点 1 の約 0.5 m 手前で向きを保持し、
  // 頂点 1 の 3 cm 手前で頂点 0 の位置雑音（横 ±2 cm）が入っても上限が変わらない。
  PathFollowState st;
  const std::vector<SendVertex> base = {{{0.f, 0.f}, 0.f}, {{1.f, 0.f}, 0.05f}, {{1.f, 1.f}, 0.f}};
  auto p0 = encodeDecode(base, 0.f, 0);
  runOnce(p0, {0.5f, 0.f}, 3.f, &st, 0);  // 向きを保持
  auto noisy = encodeDecode({{{0.97f, 0.02f}, 0.f}, {{1.f, 0.f}, 0.05f}, {{1.f, 1.f}, 0.f}}, 0.f, 0);
  auto clean = encodeDecode({{{0.97f, 0.f}, 0.f}, {{1.f, 0.f}, 0.05f}, {{1.f, 1.f}, 0.f}}, 0.f, 0);
  const auto rn = runOnce(noisy, {0.97f, 0.02f}, 3.f, &st, 10);
  PathFollowState st2 = st;
  const auto rc = runOnce(clean, {0.97f, 0.f}, 3.f, &st2, 10);
  checkClose(rn.terminal_velocity, rc.terminal_velocity, 0.02f, "頂点 1 の進入方向: 頂点 0 の雑音で上限が揺れない");
}

static void testStopVertexIsZero()
{
  PathFollowState st;
  const auto path = encodeDecode({{{0.f, 0.f}, 0.f}, {{1.f, 0.f}, 0.f}, {{1.f, 1.f}, 0.f}}, 0.f, 0);
  const auto r = runOnce(path, {0.97f, 0.f}, 3.f, &st);
  checkClose(r.terminal_velocity, 0.f, 0.01f, "停止点: 手前の通過速度は 0");
  checkClose(r.target[0], 1.0f, 0.01f, "停止点: 目標点は停止点にとどまる");
}

// ---------------------------------------------------------------------------
// 閉ループ（crane の送信と同じ形式で経路を毎周期送るロボットモデル）
// ---------------------------------------------------------------------------

struct Robot
{
  Pt pos{0.f, 0.f};
  Pt vel{0.f, 0.f};
  // 指令の無駄時間 [ms] と加速度制限 [m/s^2]。既定は実機の応答遅れの代わりの保守的な値。
  int delay_ms = 20;
  float accel_limit = 4.0f;
  float decel_limit = 4.0f;  // 速度の大きさを下げる向きの変化の上限
  std::vector<Pt> cmd_queue;

  void step(Pt cmd_vel, float dt)
  {
    cmd_queue.push_back(cmd_vel);
    Pt applied{0.f, 0.f};
    if (static_cast<int>(cmd_queue.size()) > delay_ms) {
      applied = cmd_queue[cmd_queue.size() - 1 - delay_ms];
    }
    float dvx = applied.x - vel.x;
    float dvy = applied.y - vel.y;
    const float dv = hypotf(dvx, dvy);
    // 速度を下げる向き（現在の速度と逆向き）の変化は減速の上限を使う。
    const bool decelerating = dvx * vel.x + dvy * vel.y < 0.f;
    const float max_dv = (decelerating ? decel_limit : accel_limit) * dt;
    if (dv > max_dv && dv > 1e-9f) {
      dvx *= max_dv / dv;
      dvy *= max_dv / dv;
    }
    vel.x += dvx;
    vel.y += dvy;
    pos.x += vel.x * dt;
    pos.y += vel.y * dt;
  }
};

struct RunResult
{
  std::vector<Pt> trace;
  std::vector<float> speed;
  std::vector<int> abs_segment;  // 現在の区間の始点頂点の通し番号（後戻りの検査用）
  bool reached = false;
  int rejected_cycles = 0;
  int active_cycles = 0;
  float finish_time_s = 0.f;
};

// path_provider(robot_pos, abs_start_index_out) -> crane が送る経路。毎周期（10 ms）呼ぶ。
// absolute_ids[i] は送った頂点 i の通し番号（後戻り検査用）。
struct Sent
{
  std::vector<SendVertex> vertices;
  float end_speed = 0.f;
  uint8_t generation = 0;
  std::vector<int> ids;
};

// 機体モデルの応答（無駄時間 [ms] と加速度制限 [m/s^2]）。
struct Plant
{
  int delay_ms = 20;
  float accel_limit = 4.0f;
  float decel_limit = 4.0f;
};

static RunResult runClosedLoop(
  Pt start, const std::function<Sent(Pt)> & provider, Pt final_goal, float final_tol, float limit_v, float max_time_s,
  PositionControllerConfig config = defaultConfig(), Plant plant = Plant())
{
  Robot robot;
  robot.pos = start;
  robot.delay_ms = plant.delay_ms;
  robot.accel_limit = plant.accel_limit;
  robot.decel_limit = plant.decel_limit;
  PositionControllerState cs;
  PathFollowState ps;
  RunResult res;
  PathCommand path;
  Sent sent;
  uint64_t command_time = 0;
  uint64_t feedback_time = 0;
  Pt feedback_pos = start;
  const int total_ms = static_cast<int>(max_time_s * 1000);
  int hold_ms = 0;
  for (int ms = 0; ms < total_ms; ++ms) {
    const uint64_t now = static_cast<uint64_t>(ms) + 1000;
    if (ms % 10 == 0) {
      // crane は頂点 0 に外挿しない機体位置（ここでは feedback と同じ位置）を入れて毎周期送る。
      sent = provider(feedback_pos);
      path = encodeDecode(sent.vertices, sent.end_speed, sent.generation);
      command_time = now;
      feedback_time = now;
      feedback_pos = robot.pos;
    }
    PathFollowInput pin;
    // 実機（forward_ai_cmd_v2）と同じく、経路の射影は遅延補償の予測位置で行う（遅延補償が無効なら実位置）。
    const float fb[2] = {feedback_pos.x, feedback_pos.y};
    orion::predictPositionForPath(cs, config, fb, now, false, 0.f, pin.current_pos);
    pin.linear_velocity_limit = limit_v;
    pin.feedback_time_ms = feedback_time;
    pin.now_ms = now;
    const PathFollowResult pr = orion::computePathFollow(path, pin, config, &ps);

    PositionControllerInput in;
    in.target_global_pos[0] = final_goal.x;
    in.target_global_pos[1] = final_goal.y;
    in.linear_velocity_limit = limit_v;
    in.vision_available = true;
    in.has_command = true;
    in.command_time_ms = command_time;
    in.current_pos[0] = feedback_pos.x;
    in.current_pos[1] = feedback_pos.y;
    in.has_feedback = true;
    in.feedback_time_ms = feedback_time;
    in.now_ms = now;
    if (pr.status == PathStatus::Active) {
      in.target_global_pos[0] = pr.target[0];
      in.target_global_pos[1] = pr.target[1];
      in.terminal_velocity_xy[0] = pr.terminal_velocity_xy[0];
      in.terminal_velocity_xy[1] = pr.terminal_velocity_xy[1];
      in.terminal_velocity = pr.terminal_velocity;
      in.linear_velocity_limit = pr.linear_velocity_limit;
      res.active_cycles++;
      const int seg = pr.segment_index;
      res.abs_segment.push_back(seg < static_cast<int>(sent.ids.size()) ? sent.ids[seg] : -1);
    } else if (pr.status == PathStatus::Rejected) {
      res.rejected_cycles++;
    }
    const auto out = orion::computePositionControl(in, config, &cs);
    orion::notifyPathFollowControlResult(&ps, out.reason);

    const Pt cmd{out.polar_velocity_r * cosf(out.polar_velocity_theta), out.polar_velocity_r * sinf(out.polar_velocity_theta)};
    robot.step(cmd, 0.001f);
    res.trace.push_back(robot.pos);
    res.speed.push_back(hypotf(robot.vel.x, robot.vel.y));
    if (hypotf(robot.pos.x - final_goal.x, robot.pos.y - final_goal.y) < final_tol && hypotf(robot.vel.x, robot.vel.y) < 0.05f) {
      if (++hold_ms > 100) {
        res.reached = true;
        res.finish_time_s = ms / 1000.f;
        break;
      }
    } else {
      hold_ms = 0;
    }
  }
  return res;
}

static float minDistanceTo(const RunResult & r, Pt q)
{
  float d = 1e9f;
  for (const Pt & p : r.trace) d = std::min(d, hypotf(p.x - q.x, p.y - q.y));
  return d;
}

// 全頂点が固定の折れ線を、通過済みの先頭頂点を落としながら送る crane の模擬。
// 頂点 0 は機体位置（外挿しない値）。頂点は、機体が許容誤差（停止点は 2 cm）以内に
// 近づいたら落とす。窓は頂点 0 を含めて最大 4 頂点で、打ち切った終点の通過速度は 0.5 m/s。
static std::function<Sent(Pt)> makeCrane(const std::vector<Pt> & poly, const std::vector<float> & tol, float end_goal_speed)
{
  auto next_index = std::make_shared<int>(1);  // 次に向かう頂点（poly の添字）
  return [=](Pt pos) {
    int & k = *next_index;
    while (k < static_cast<int>(poly.size()) - 1) {
      const float thr = tol[k] > 0.f ? tol[k] : 0.02f;
      if (hypotf(pos.x - poly[k].x, pos.y - poly[k].y) < thr) {
        ++k;
      } else {
        break;
      }
    }
    Sent s;
    s.vertices.push_back({pos, 0.f});
    s.ids.push_back(k - 1);
    const int last = std::min(k + 2, static_cast<int>(poly.size()) - 1);
    for (int i = k; i <= last; ++i) {
      s.vertices.push_back({poly[i], i == last ? 0.f : tol[i]});
      s.ids.push_back(i);
    }
    s.end_speed = (last == static_cast<int>(poly.size()) - 1) ? end_goal_speed : 0.5f;
    s.generation = 0;
    return s;
  };
}

static void testLShapeCornerCut()
{
  const std::vector<Pt> poly = {{0.f, 0.f}, {1.5f, 0.f}, {1.5f, 1.5f}};
  const std::vector<float> tol = {0.f, 0.05f, 0.f};
  const auto r = runClosedLoop({0.f, 0.f}, makeCrane(poly, tol, 0.f), poly.back(), 0.03f, 2.0f, 15.f);
  check(r.reached, "L 字: 終点に到達して停止する");
  check(r.rejected_cycles == 0, "L 字: 経路が一度も不採用にならない");
  // 内側への切り込み = 角頂点への最接近距離（外側に膨らむ分は含まない）。許容誤差 δ = 0.05。
  const float closest = minDistanceTo(r, poly[1]);
  checkLe(closest, 0.05f + 0.02f, "L 字: 角への最接近が δ（+ 追従誤差 2 cm）以内（内側への切り込みを δ に抑える）");
  float max_speed = 0.f;
  for (float v : r.speed) max_speed = std::max(max_speed, v);
  check(max_speed > 1.0f, "L 字: 直線区間では十分に加速する（上限に張り付いていない）");
}

static void testStopPointNotSkipped()
{
  // 停止点（δ = 0）を経由する経路。停止点に止まってから次へ進むこと。
  const std::vector<Pt> poly = {{0.f, 0.f}, {1.0f, 0.f}, {1.0f, 1.0f}};
  const std::vector<float> tol = {0.f, 0.f, 0.f};
  const auto r = runClosedLoop({0.f, 0.f}, makeCrane(poly, tol, 0.f), poly.back(), 0.03f, 2.0f, 20.f);
  check(r.reached, "停止点: 終点に到達する");
  const float closest = minDistanceTo(r, poly[1]);
  checkLe(closest, 0.03f, "停止点: 停止点の 3 cm 以内まで到達する（飛ばさない）");
  // 停止点の近傍（5 cm 以内）での最小速度。止まってから進む。
  float min_speed_near = 1e9f;
  for (size_t i = 0; i < r.trace.size(); ++i) {
    if (hypotf(r.trace[i].x - poly[1].x, r.trace[i].y - poly[1].y) < 0.05f) min_speed_near = std::min(min_speed_near, r.speed[i]);
  }
  checkLe(min_speed_near, 0.1f, "停止点: 停止点で速度がほぼ 0 になる");
}

static void testUTurnNoEarlyReversal()
{
  // 折り返し（φ ≈ 175°）。頂点の約 23 cm 手前で反転してはならない。
  const std::vector<Pt> poly = {{0.f, 0.f}, {1.5f, 0.f}, {0.f, 0.13f}};
  const std::vector<float> tol = {0.f, 0.05f, 0.f};
  const auto r = runClosedLoop({0.f, 0.f}, makeCrane(poly, tol, 0.f), poly.back(), 0.03f, 2.0f, 20.f);
  check(r.reached, "折り返し: 終点に到達する");
  float max_x_before_return = 0.f;
  for (const Pt & p : r.trace) max_x_before_return = std::max(max_x_before_return, p.x);
  checkLe(1.5f - max_x_before_return, 0.07f, "折り返し: 折り返し頂点の 7 cm 手前までは進む（早すぎる反転をしない）");
}

static void testPolygonProgressMonotonic()
{
  // 半径 0.26 m の円を 12 角形で近似した経路（辺 0.135 m, φ = 30°）。4 頂点窓で送る。
  std::vector<Pt> poly;
  const float radius = 0.26f;
  for (int i = 0; i <= 12; ++i) {
    const float a = static_cast<float>(i) * 2.f * static_cast<float>(M_PI) / 12.f;
    poly.push_back({radius * cosf(a) - radius, radius * sinf(a)});
  }
  std::vector<float> tol(poly.size(), 0.03f);
  tol.front() = 0.f;
  tol.back() = 0.f;
  const auto r = runClosedLoop(poly.front(), makeCrane(poly, tol, 0.f), poly.back(), 0.04f, 1.5f, 30.f);
  check(r.reached, "12 角形: 終点に到達する");
  check(r.rejected_cycles == 0, "12 角形: 経路が一度も不採用にならない");
  bool monotonic = true;
  int prev = -1;
  for (int id : r.abs_segment) {
    if (id < 0) continue;
    if (id < prev) monotonic = false;
    prev = std::max(prev, id);
  }
  check(monotonic, "12 角形: 区間の選択が後戻りしない");
  checkLe(r.finish_time_s, 20.f, "12 角形: 時間内に完走する");
}

static void testSelfCrossingNoSkip()
{
  // 自己交差する経路で途中の頂点を飛ばさない。区間 2 が区間 0 を横切る。
  const std::vector<Pt> poly = {{0.f, 0.f}, {1.0f, 0.f}, {1.0f, 1.0f}, {0.5f, -0.5f}};
  const std::vector<float> tol = {0.f, 0.05f, 0.05f, 0.f};
  const auto r = runClosedLoop({0.f, 0.f}, makeCrane(poly, tol, 0.f), poly.back(), 0.04f, 1.5f, 30.f);
  check(r.reached, "自己交差: 終点に到達する");
  checkLe(minDistanceTo(r, poly[1]), 0.12f, "自己交差: 頂点 1 の近くを通る（飛ばさない）");
  checkLe(minDistanceTo(r, poly[2]), 0.12f, "自己交差: 頂点 2 の近くを通る（飛ばさない）");
}

static void testHoldClearedAfterGap()
{
  // 経路を使わなかった期間が 30 ms を超えると保持を消し、区間 0 と 1 から選び直す。
  PathFollowState st;
  const auto path = encodeDecode({{{0.f, 0.f}, 0.f}, {{1.f, 0.f}, 0.05f}, {{1.f, 1.f}, 0.f}}, 0.f, 3);
  runOnce(path, {1.02f, 0.f}, 2.f, &st, 0);  // 頂点 1 を通過して区間 1 を保持する
  const auto adv = runOnce(path, {1.0f, 0.1f}, 2.f, &st, 5);
  check(adv.segment_index == 1, "保持: 頂点を通過すると次の区間へ進む");
  const auto after = runOnce(path, {1.0f, 0.1f}, 2.f, &st, 200);
  check(after.segment_index == 1, "保持: 途絶後も区間 0/1 から選び直して同じ区間（機体は区間 1 上）");
  // 世代が変わったら保持を消す。
  PathFollowState st2;
  runOnce(path, {1.0f, 0.1f}, 2.f, &st2, 0);
  const auto gen = encodeDecode({{{0.f, 0.f}, 0.f}, {{1.f, 0.f}, 0.05f}, {{1.f, 1.f}, 0.f}}, 0.f, 4);
  runOnce(gen, {1.0f, 0.1f}, 2.f, &st2, 5);
  check(!st2.has_hold || st2.hold_generation == 4, "保持: 世代番号が変わると保持を更新する");
}


// ---------------------------------------------------------------------------
// 頂点の制動を tolerance の円で満たす（path_corner_brake_at_tolerance）
// ---------------------------------------------------------------------------

static float distToPolyline(Pt p, const std::vector<Pt> & poly)
{
  float best = 1e9f;
  for (size_t i = 0; i + 1 < poly.size(); ++i) {
    const Pt a = poly[i];
    const Pt b = poly[i + 1];
    const float abx = b.x - a.x;
    const float aby = b.y - a.y;
    const float l2 = abx * abx + aby * aby;
    float t = l2 > 1e-9f ? ((p.x - a.x) * abx + (p.y - a.y) * aby) / l2 : 0.f;
    t = std::min(1.f, std::max(0.f, t));
    best = std::min(best, hypotf(p.x - (a.x + abx * t), p.y - (a.y + aby * t)));
  }
  return best;
}

struct InertiaMetrics
{
  bool reached = false;
  float max_dev = 0.f;  // 折れ線からの最大距離 [m]（終点の行き過ぎを含む）
  float time_s = 0.f;
};

// 8番機に近い応答（無駄時間 120 ms・加速 4・減速 5 m/s^2）と、実機の運用値（kp 12、遅延補償 100 ms、
// 制動 6.5、経路の減速 4.0、横加速度 1.3、先読み 0.3 m、角の許容誤差 0.1 m）。
static InertiaMetrics runInertia(const std::vector<Pt> & poly, bool brake_at_tolerance, float limit_v)
{
  PositionControllerConfig cfg;
  cfg.position_gain = 12.f;
  cfg.deceleration = 6.5f;
  cfg.latency_comp_s = 0.1f;
  cfg.path_deceleration = 4.0f;
  cfg.lateral_acceleration = 1.3f;
  cfg.lookahead_distance = 0.3f;
  cfg.path_corner_brake_at_tolerance = brake_at_tolerance;
  Plant plant;
  plant.delay_ms = 120;
  plant.accel_limit = 4.0f;
  plant.decel_limit = 5.0f;
  std::vector<float> tol(poly.size(), 0.1f);
  tol.front() = 0.f;
  tol.back() = 0.f;
  const auto r = runClosedLoop(poly.front(), makeCrane(poly, tol, 0.f), poly.back(), 0.03f, limit_v, 15.f, cfg, plant);
  InertiaMetrics m;
  m.reached = r.reached;
  m.time_s = r.finish_time_s;
  for (const Pt & q : r.trace) m.max_dev = std::max(m.max_dev, distToPolyline(q, poly));
  return m;
}

static void testCornerBrakeAtToleranceSpeed()
{
  // 90° の角（δ = 0.1）の v_i = sqrt(1.3 · 0.1·cos45/(1-cos45)) ≈ 0.56 m/s。
  const auto path = encodeDecode({{{0.f, 0.f}, 0.f}, {{1.f, 0.f}, 0.1f}, {{1.f, 1.f}, 0.f}}, 0.f, 0);
  PositionControllerConfig cfg = defaultConfig();
  cfg.lateral_acceleration = 1.3f;
  cfg.path_deceleration = 4.0f;
  const float c = cosf(0.25f * 3.14159265f);
  const float v_i = sqrtf(1.3f * 0.1f * c / (1.f - c));
  PathFollowState st_off;
  PathFollowInput in;
  in.current_pos[0] = 0.89f;  // 頂点の tolerance の円の 1 cm 外（円の中では次の区間へ進む）
  in.linear_velocity_limit = 3.f;
  const auto off = orion::computePathFollow(path, in, cfg, &st_off);
  checkClose(off.linear_velocity_limit, sqrtf(v_i * v_i + 2.f * 4.0f * 0.11f), 0.01f, "角の制動（無効）: 頂点の 11 cm 手前で sqrt(v_i^2 + 2·a_p·0.11)");
  cfg.path_corner_brake_at_tolerance = true;
  PathFollowState st_on;
  const auto on = orion::computePathFollow(path, in, cfg, &st_on);
  checkClose(on.linear_velocity_limit, sqrtf(v_i * v_i + 2.f * 4.0f * 0.01f), 0.01f, "角の制動（有効）: tolerance の円の 1 cm 外で sqrt(v_i^2 + 2·a_p·0.01)（円で v_i）");
  // 停止点・終点には差し引きを入れない。
  const auto stop = encodeDecode({{{0.f, 0.f}, 0.f}, {{1.f, 0.f}, 0.f}, {{1.f, 1.f}, 0.f}}, 0.f, 0);
  PathFollowState st_stop;
  PathFollowInput in2 = in;
  in2.current_pos[0] = 0.5f;
  const auto rs = orion::computePathFollow(stop, in2, cfg, &st_stop);
  checkClose(rs.linear_velocity_limit, sqrtf(2.f * 4.0f * 0.5f), 0.01f, "角の制動（有効）: 停止点の制動曲線は変えない");
}

static void testCornerBrakeAtToleranceClosedLoop()
{
  struct Case
  {
    const char * name;
    std::vector<Pt> poly;
    float limit_v;
  };
  const float c90 = 0.f;
  const float s90 = 1.f;
  const float c120 = -0.5f;
  const float s120 = 0.8660254f;
  const std::vector<Case> cases = {
    {"角 90°", {{0.f, 0.f}, {1.2f, 0.f}, {1.2f + 0.8f * c90, 0.8f * s90}}, 2.5f},
    {"角 120°", {{0.f, 0.f}, {1.2f, 0.f}, {1.2f + 0.8f * c120, 0.8f * s120}}, 2.5f},
    // bench_figure8 の頂点（最後に頂点 1 へ戻して終点を始点と分ける）
    {"8の字",
     {{0.25f, 0.f}, {0.495f, 0.385f}, {0.656f, 0.f}, {0.495f, -0.385f}, {0.25f, 0.f}, {0.005f, 0.385f}, {-0.156f, 0.f},
      {0.005f, -0.385f}, {0.25f, 0.f}, {0.495f, 0.385f}},
     1.5f},
  };
  char name[160];
  for (const auto & cs : cases) {
    const auto off = runInertia(cs.poly, false, cs.limit_v);
    const auto on = runInertia(cs.poly, true, cs.limit_v);
    printf("       %s: 逸脱 %.3f → %.3f m、所要 %.2f → %.2f s\n", cs.name, off.max_dev, on.max_dev, off.time_s, on.time_s);
    snprintf(name, sizeof(name), "%s（遅れ 120 ms）: 角の制動ありで終点に到達する", cs.name);
    check(on.reached, name);
    snprintf(name, sizeof(name), "%s（遅れ 120 ms）: 角の制動で経路からの逸脱が 6 割以下になる", cs.name);
    checkLe(on.max_dev, 0.6f * off.max_dev, name);
    snprintf(name, sizeof(name), "%s（遅れ 120 ms）: 所要時間が 5 %% より長くならない", cs.name);
    checkLe(on.time_s, 1.05f * off.time_s, name);
  }
}


static void testBrakeLagSpeed()
{
  // 停止点まで 0.5 m、a_p = 4、遅れ τ = 0.2 s: v·τ + v²/(2a) = d の解 = sqrt((aτ)² + 2ad) − aτ。
  const auto stop = encodeDecode({{{0.f, 0.f}, 0.f}, {{1.f, 0.f}, 0.f}}, 0.f, 0);
  PositionControllerConfig cfg = defaultConfig();
  cfg.path_deceleration = 4.0f;
  PathFollowInput in;
  in.current_pos[0] = 0.5f;
  in.linear_velocity_limit = 3.f;
  PathFollowState st0;
  const auto off = orion::computePathFollow(stop, in, cfg, &st0);
  checkClose(off.linear_velocity_limit, sqrtf(2.f * 4.f * 0.5f), 0.01f, "制動の遅れ（無効）: 終点の 0.5 m 手前で sqrt(2·a·d)");
  cfg.path_brake_lag_s = 0.2f;
  PathFollowState st1;
  const auto on = orion::computePathFollow(stop, in, cfg, &st1);
  const float at = 4.f * 0.2f;
  checkClose(on.linear_velocity_limit, sqrtf(at * at + 2.f * 4.f * 0.5f) - at, 0.01f, "制動の遅れ（0.2 s）: 遅れの間の移動を差し引いた上限");
  // 通過してよい頂点の上限 v_i は下回らない（頂点のすぐ手前で必要以上に遅くしない）。
  const auto corner = encodeDecode({{{0.f, 0.f}, 0.f}, {{1.f, 0.f}, 0.1f}, {{1.f, 1.f}, 0.f}}, 0.f, 0);
  cfg.lateral_acceleration = 1.3f;
  const float c = cosf(0.25f * 3.14159265f);
  const float v_i = sqrtf(1.3f * 0.1f * c / (1.f - c));
  PathFollowInput in2 = in;
  in2.current_pos[0] = 0.895f;
  PathFollowState st2;
  const auto rc = orion::computePathFollow(corner, in2, cfg, &st2);
  check(rc.linear_velocity_limit >= v_i - 1e-3f, "制動の遅れ（0.2 s）: 頂点の手前でも頂点の上限 v_i を下回らない");
}

struct StopMetrics
{
  bool reached = false;
  float overshoot = 0.f;  // 停止点を進行方向へ越えた最大距離 [m]
  float time_s = 0.f;
};

static StopMetrics runStopWithLag(float brake_lag_s, int plant_delay_ms)
{
  // 1.2 m の直線を上限 1.6 m/s で走り、終点（速度 0）で止まる。途中に 18° の浅い角を入れて、
  // 通過してよい頂点を含む経路にする（bench_mixed の停止点の手前と同じ形）。
  const std::vector<Pt> poly = {{0.f, 0.f}, {0.75f, 0.f}, {0.75f + 0.45f * cosf(0.314f), 0.45f * sinf(0.314f)}};
  PositionControllerConfig cfg;
  cfg.position_gain = 12.f;
  cfg.deceleration = 6.5f;
  cfg.latency_comp_s = 0.1f;
  cfg.path_deceleration = 4.0f;
  cfg.lateral_acceleration = 1.3f;
  cfg.lookahead_distance = 0.3f;
  cfg.path_brake_lag_s = brake_lag_s;
  Plant plant;
  plant.delay_ms = plant_delay_ms;
  plant.accel_limit = 4.0f;
  plant.decel_limit = 5.0f;
  std::vector<float> tol(poly.size(), 0.1f);
  tol.front() = 0.f;
  tol.back() = 0.f;
  const auto r = runClosedLoop(poly.front(), makeCrane(poly, tol, 0.f), poly.back(), 0.03f, 1.6f, 15.f, cfg, plant);
  StopMetrics m;
  m.reached = r.reached;
  m.time_s = r.finish_time_s;
  const Pt e = poly.back();
  const Pt b = poly[poly.size() - 2];
  const float L = hypotf(e.x - b.x, e.y - b.y);
  const float ux = (e.x - b.x) / L;
  const float uy = (e.y - b.y) / L;
  for (const Pt & q : r.trace) m.overshoot = std::max(m.overshoot, (q.x - e.x) * ux + (q.y - e.y) * uy);
  return m;
}

static void testBrakeLagClosedLoop()
{
  // 指令の減速から実際の減速まで 250 ms 遅れる機体（予測位置の 100 ms では補いきれない）。
  const auto off = runStopWithLag(0.f, 250);
  const auto on = runStopWithLag(0.15f, 250);
  printf("       停止点（遅れ 250 ms）: 行き過ぎ %.3f → %.3f m、所要 %.2f → %.2f s\n", off.overshoot, on.overshoot, off.time_s, on.time_s);
  check(on.reached, "制動の遅れ 150 ms: 終点に到達して停止する");
  checkLe(on.overshoot, 0.5f * off.overshoot, "制動の遅れ 150 ms: 停止点の行き過ぎが半分以下になる");
  checkLe(on.time_s, 1.15f * off.time_s, "制動の遅れ 150 ms: 所要時間が 15 % より長くならない");
}

int main()
{
  printf("-- デコード・検査 --\n");
  testDecodeRoundTrip();
  testRejection();

  printf("\n-- 目標点・速度（手順 2〜5） --\n");
  testStraightTargetAndSpeed();
  testCornerSpeedLimit();
  testVertexOneDirectionIsHeld();
  testStopVertexIsZero();

  printf("\n-- 保持 --\n");
  testHoldClearedAfterGap();

  printf("\n-- 閉ループ（仕様の合格条件） --\n");
  testLShapeCornerCut();
  testStopPointNotSkipped();
  testUTurnNoEarlyReversal();
  testPolygonProgressMonotonic();
  testSelfCrossingNoSkip();

  printf("\n-- 角の制動を tolerance の円で満たす（応答の遅れが大きい機体） --\n");
  testCornerBrakeAtToleranceSpeed();
  testCornerBrakeAtToleranceClosedLoop();

  printf("\n-- 制動曲線に応答の遅れを見込む --\n");
  testBrakeLagSpeed();
  testBrakeLagClosedLoop();

  printf("\n%s (%d failure%s)\n", g_failures == 0 ? "PASS" : "FAIL", g_failures, g_failures == 1 ? "" : "s");
  return g_failures == 0 ? 0 : 1;
}
