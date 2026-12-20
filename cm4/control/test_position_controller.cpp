// このファイルは position_controller の単体テストを担当する。
//
// 前半 5 ケースは crane の
//   crane/crane_sender/test/test_sim_position_controller.cpp
// から数値ごと移植したもの。「同じ入力で同じ出力になる」ことが、実機 CM4 と
// crane の位置制御が同じ挙動をすることの根拠になる。
// (crane 版の field_coordinate_theta_offset 関連ケースは除外した。crane の
//  createRobotPacket は回転を一切適用しないので実機経路は offset = 0 運用であり、
//  CM4 はパケットの座標系でそのまま閉じる。)
//
// 後半は本構成に固有の要件 (収束・オーバーシュート・速度制限・安全停止)。
//
// 失敗時は非ゼロ終了する。cm4/build.sh と CI から実行される。

#include <math.h>
#include <stdio.h>

#include <initializer_list>

#include "position_controller.h"

using orion::PositionControllerConfig;
using orion::PositionControllerInput;
using orion::PositionControllerOutput;
using orion::PositionControllerReason;
using orion::PositionControllerState;

static int g_failures = 0;

static void check(bool ok, const char * name)
{
  printf(ok ? "[ok]   %s\n" : "[FAIL] %s\n", name);
  if (!ok) g_failures++;
}

static void checkClose(float actual, float expected, float tol, const char * name)
{
  const bool ok = fabsf(actual - expected) <= tol;
  if (ok) {
    printf("[ok]   %s (%.6f)\n", name, actual);
  } else {
    printf("[FAIL] %s: actual %.6f expected %.6f (tol %.6f)\n", name, actual, expected, tol);
    g_failures++;
  }
}

static void checkReason(PositionControllerReason actual, PositionControllerReason expected, const char * name)
{
  const bool ok = actual == expected;
  if (ok) {
    printf("[ok]   %s (%s)\n", name, orion::toString(actual));
  } else {
    printf("[FAIL] %s: actual %s expected %s\n", name, orion::toString(actual), orion::toString(expected));
    g_failures++;
  }
}

// 出力は極座標 (r, theta) なので直交成分に戻して比較する。
static float vx(const PositionControllerOutput & o) { return o.polar_velocity_r * cosf(o.polar_velocity_theta); }
static float vy(const PositionControllerOutput & o) { return o.polar_velocity_r * sinf(o.polar_velocity_theta); }

// 既定ゲイン (ki = kd = 0) では PID が P 制御へ縮退し、状態は出力に一切影響しない。
// そのため P 制御の数値ケースは毎回まっさらな状態を渡して 1 周期だけを見る。
// 状態を持ち回る必要があるのは PID のケースだけで、そちらは明示的に State を宣言する。
static PositionControllerOutput computeOnce(const PositionControllerInput & in, const PositionControllerConfig & cfg)
{
  PositionControllerState state;
  return computePositionControl(in, cfg, &state);
}

// 指令も feedback も新鮮な、制御則だけを見るための入力。
static PositionControllerInput freshInput(void)
{
  PositionControllerInput in;
  in.has_command = true;
  in.command_time_ms = 1000;
  in.has_feedback = true;
  in.feedback_time_ms = 1000;
  in.vision_available = true;
  in.now_ms = 1000;
  in.current_pos[0] = 0.f;
  in.current_pos[1] = 0.f;
  return in;
}

// ---------------------------------------------------------------------------
// crane 版テストからの移植
// ---------------------------------------------------------------------------

static void testAppliesPositionGain(void)
{
  PositionControllerConfig cfg;
  cfg.position_gain = 2.0f;
  cfg.deceleration = 100.0f;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 0.1f;
  in.linear_velocity_limit = 5.0f;

  const PositionControllerOutput out = computeOnce(in, cfg);
  checkClose(vx(out), 0.2f, 1e-4f, "AppliesPositionGain: vx");
  checkClose(vy(out), 0.0f, 1e-4f, "AppliesPositionGain: vy");
  checkReason(out.reason, PositionControllerReason::Ok, "AppliesPositionGain: reason");
}

static void testAddsTerminalVelocityFeedforward(void)
{
  PositionControllerConfig cfg;
  cfg.position_gain = 2.0f;
  cfg.deceleration = 100.0f;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 0.1f;
  in.linear_velocity_limit = 5.0f;
  in.terminal_velocity_xy[0] = 0.4f;
  in.terminal_velocity = 0.4f;  // speed_limit_at_target

  const PositionControllerOutput out = computeOnce(in, cfg);
  checkClose(vx(out), 0.6f, 1e-4f, "AddsTerminalVelocityFeedforward: vx = kp*e + ff");
}

static void testClampsToMaximumVelocity(void)
{
  PositionControllerConfig cfg;
  cfg.position_gain = 2.0f;
  cfg.deceleration = 100.0f;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 10.0f;
  in.linear_velocity_limit = 1.5f;

  const PositionControllerOutput out = computeOnce(in, cfg);
  checkClose(out.polar_velocity_r, 1.5f, 1e-4f, "ClampsToMaximumVelocity: |v|");
}

static void testClampsToBrakingEnvelope(void)
{
  PositionControllerConfig cfg;
  cfg.position_gain = 10.0f;
  cfg.deceleration = 0.5f;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 1.0f;
  in.linear_velocity_limit = 10.0f;

  // sqrt(2 * 0.5 * 1.0) = 1.0
  const PositionControllerOutput out = computeOnce(in, cfg);
  checkClose(out.polar_velocity_r, 1.0f, 1e-4f, "ClampsToBrakingEnvelope: |v| = sqrt(2*decel*|e|)");
}

static void testStopsInsideToleranceWithoutFeedforward(void)
{
  PositionControllerConfig cfg;
  cfg.position_tolerance = 0.01f;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 0.005f;
  in.linear_velocity_limit = 5.0f;

  const PositionControllerOutput out = computeOnce(in, cfg);
  checkClose(out.polar_velocity_r, 0.0f, 1e-6f, "StopsInsideTolerance: |v|");
  checkReason(out.reason, PositionControllerReason::AtTarget, "StopsInsideTolerance: reason");
}

// ---------------------------------------------------------------------------
// 本構成に固有の要件
// ---------------------------------------------------------------------------

// 目標へ 1 kHz で反復適用すると速度がゼロへ収束し、オーバーシュートしないこと。
// 速度指令を単純積分するモデルで回す (G474 の加速度制限は入れない。
// 制御則そのものが減速エンベロープでオーバーシュートを防いでいることの検査)。
static void testConvergesWithoutOvershoot(void)
{
  PositionControllerConfig cfg;  // 既定値: kp=2.0, decel=3.0, tol=0.01
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 2.0f;
  in.target_global_pos[1] = 1.0f;
  in.linear_velocity_limit = 3.0f;

  const float dt = 0.001f;  // 1 kHz
  float px = 0.f, py = 0.f;
  float max_r = 0.f;
  bool overshot = false;
  float last_error = hypotf(in.target_global_pos[0] - px, in.target_global_pos[1] - py);
  bool error_increased = false;

  for (int step = 0; step < 20000; ++step) {  // 20 秒ぶん
    in.current_pos[0] = px;
    in.current_pos[1] = py;
    in.now_ms = 1000 + static_cast<uint64_t>(step);
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;

    const PositionControllerOutput out = computeOnce(in, cfg);
    if (out.polar_velocity_r > max_r) max_r = out.polar_velocity_r;

    const float dx_before = in.target_global_pos[0] - px;
    const float dy_before = in.target_global_pos[1] - py;
    px += vx(out) * dt;
    py += vy(out) * dt;
    const float dx_after = in.target_global_pos[0] - px;
    const float dy_after = in.target_global_pos[1] - py;

    // 目標を跨いだら符号が反転する = オーバーシュート
    if (dx_before * dx_after < 0.f || dy_before * dy_after < 0.f) overshot = true;

    const float error = hypotf(dx_after, dy_after);
    if (error > last_error + 1e-6f) error_increased = true;
    last_error = error;
  }

  const float final_error = hypotf(in.target_global_pos[0] - px, in.target_global_pos[1] - py);
  checkClose(final_error, 0.0f, 0.011f, "Converges: 20 秒後の残差が許容誤差内");
  check(!overshot, "Converges: 目標を跨がない (オーバーシュートしない)");
  check(!error_increased, "Converges: 誤差が単調に減少する");
  check(max_r <= 3.0f + 1e-4f, "Converges: 全ステップで linear_velocity_limit を超えない");

  // 収束後は AtTarget で完全停止していること
  in.current_pos[0] = px;
  in.current_pos[1] = py;
  const PositionControllerOutput settled = computeOnce(in, cfg);
  checkClose(settled.polar_velocity_r, 0.0f, 1e-6f, "Converges: 収束後の速度がゼロ");
}

static void testRespectsVelocityLimitEveryStep(void)
{
  PositionControllerConfig cfg;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 5.0f;
  in.linear_velocity_limit = 1.25f;

  bool exceeded = false;
  for (int i = 0; i <= 500; ++i) {
    in.current_pos[0] = 5.0f * static_cast<float>(i) / 500.0f;
    const PositionControllerOutput out = computeOnce(in, cfg);
    if (out.polar_velocity_r > 1.25f + 1e-5f) exceeded = true;
  }
  check(!exceeded, "VelocityLimit: 経路上のどの位置でも上限を超えない");
}

// フィードフォワードがどれだけ大きくても出力は linear_velocity_limit を超えないこと。
//
// 未設定シグネチャ (|v| >= 32) は InvalidCommand / feedforward_rejected で弾くが、
// 「もっともらしいが間違っている」終端速度はどんな検査でも見分けられない。
// その場合でも出力の大きさは linear_velocity_limit で頭打ちになる、というのが
// この制御則の最後の砦なので、明示的に固定しておく。
static void testFeedforwardCannotExceedVelocityLimit(void)
{
  PositionControllerConfig cfg;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 0.05f;  // ほぼ到達済み。速度は ff が支配する
  in.linear_velocity_limit = 1.25f;
  // 終端速度スカラを 0 (= クランプしない) にしたうえで、もっともらしい範囲で
  // 目標と無関係な向きの巨大な ff を入れる。
  in.terminal_velocity = 0.0f;
  in.terminal_velocity_xy[0] = -20.0f;
  in.terminal_velocity_xy[1] = -20.0f;

  const PositionControllerOutput out = computeOnce(in, cfg);
  check(!out.feedforward_rejected, "FeedforwardLimit: もっともらしい値は未設定扱いしない");
  check(out.polar_velocity_r <= 1.25f + 1e-5f, "FeedforwardLimit: ff が巨大でも上限を超えない");
}

// linear_velocity_limit = 0 の解釈を固定する。
// crane の clampNorm は max_norm <= 0 で零ベクトルを返す = 「停止」。
// framework の ibis_protocol.h は同じフィールドを「0 = 無制限」と定義しているが、
// 上流であるこちらの解釈が先に勝つ。詳細は doc/control_packet.md を参照。
static void testZeroVelocityLimitMeansStop(void)
{
  PositionControllerConfig cfg;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 5.0f;
  in.linear_velocity_limit = 0.0f;

  const PositionControllerOutput out = computeOnce(in, cfg);
  checkClose(out.polar_velocity_r, 0.0f, 1e-6f, "ZeroVelocityLimit: 0 は「無制限」ではなく「停止」");
}

static void testStopEmergency(void)
{
  PositionControllerConfig cfg;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 5.0f;
  in.linear_velocity_limit = 3.0f;
  in.stop_emergency = true;

  const PositionControllerOutput out = computeOnce(in, cfg);
  checkClose(out.polar_velocity_r, 0.0f, 1e-6f, "StopEmergency: |v|");
  check(out.stop_emergency, "StopEmergency: 出力にも stop_emergency が立つ");
  checkReason(out.reason, PositionControllerReason::StopEmergency, "StopEmergency: reason");
}

// crane 無通信に対する安全停止。検収条件 4 の単体側。
static void testCommandTimeout(void)
{
  PositionControllerConfig cfg;
  cfg.command_timeout_ms = 100;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 5.0f;
  in.linear_velocity_limit = 3.0f;

  in.command_time_ms = 1000;
  in.feedback_time_ms = 1100;

  in.now_ms = 1100;  // 100ms 経過 = 境界。まだ動く
  checkReason(computeOnce(in, cfg).reason, PositionControllerReason::Ok, "CommandTimeout: 100ms ちょうどはまだ動く");

  in.now_ms = 1101;  // 101ms 経過 = タイムアウト
  const PositionControllerOutput out = computeOnce(in, cfg);
  checkClose(out.polar_velocity_r, 0.0f, 1e-6f, "CommandTimeout: 101ms で速度ゼロ");
  checkReason(out.reason, PositionControllerReason::CommandStale, "CommandTimeout: reason");
  check(out.stop_emergency, "CommandTimeout: STOP_EMERGENCY を立てる");

  // 一度も受けていない場合も停止
  PositionControllerInput never = freshInput();
  never.has_command = false;
  never.target_global_pos[0] = 5.0f;
  never.linear_velocity_limit = 3.0f;
  checkReason(computeOnce(never, cfg).reason, PositionControllerReason::CommandStale, "CommandTimeout: 未受信も CommandStale");
}

// G474 feedback 途絶。起動直後の未受信 (cm4_sim のブートストラップ) もここ。
static void testFeedbackTimeout(void)
{
  PositionControllerConfig cfg;
  cfg.feedback_timeout_ms = 100;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 5.0f;
  in.linear_velocity_limit = 3.0f;
  in.command_time_ms = 1200;
  in.feedback_time_ms = 1000;
  in.now_ms = 1200;  // feedback から 200ms

  const PositionControllerOutput out = computeOnce(in, cfg);
  checkClose(out.polar_velocity_r, 0.0f, 1e-6f, "FeedbackTimeout: 速度ゼロ");
  checkReason(out.reason, PositionControllerReason::FeedbackStale, "FeedbackTimeout: reason");

  PositionControllerInput never = freshInput();
  never.has_feedback = false;
  never.target_global_pos[0] = 5.0f;
  never.linear_velocity_limit = 3.0f;
  checkReason(computeOnce(never, cfg).reason, PositionControllerReason::FeedbackStale, "FeedbackTimeout: 未受信 (起動直後) も FeedbackStale");
}

// crane が vision でロボットを捉えていないときは止めること。
//
// 実機 G474 は state_func.c:314 の同じ条件でホイールを止めるが、simulator-cli は
// このビットを復号するだけで何もしない。CM4 で止めることで実機と sim が揃う。
static void testVisionUnavailableStops(void)
{
  PositionControllerConfig cfg;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 5.0f;
  in.linear_velocity_limit = 3.0f;
  in.vision_available = false;

  const PositionControllerOutput out = computeOnce(in, cfg);
  checkClose(out.polar_velocity_r, 0.0f, 1e-6f, "VisionUnavailable: 速度ゼロ");
  checkReason(out.reason, PositionControllerReason::VisionUnavailable, "VisionUnavailable: reason");
  check(out.stop_emergency, "VisionUnavailable: STOP_EMERGENCY を立てる");

  // 途絶判定のほうが優先されること（止まる理由として先に来る）。
  PositionControllerInput stale = in;
  stale.now_ms = 2000;  // crane から 1000ms
  checkReason(computeOnce(stale, cfg).reason, PositionControllerReason::CommandStale, "VisionUnavailable: crane 断のほうが優先");
}

// crane の vision が古すぎるときは止めること。
//
// 実機 G474 は state_func.c:314 で `elapsed_time_ms_since_last_vision > 500` を
// 停止条件に入れている。境界 (500 は動く / 501 は止まる) まで実機と揃える。
// 無線劣化を注入すると真っ先に発火する条件なので、A/B 比較の前提として重要。
static void testStaleVisionStops(void)
{
  PositionControllerConfig cfg;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 5.0f;
  in.linear_velocity_limit = 3.0f;

  in.elapsed_time_ms_since_last_vision = 501;
  const PositionControllerOutput out = computeOnce(in, cfg);
  checkClose(out.polar_velocity_r, 0.0f, 1e-6f, "VisionStale: 速度ゼロ");
  checkReason(out.reason, PositionControllerReason::VisionStale, "VisionStale: reason");
  check(out.stop_emergency, "VisionStale: STOP_EMERGENCY を立てる");

  // 実機の `> 500` と同じ境界。500 はまだ動く。
  in.elapsed_time_ms_since_last_vision = 500;
  checkReason(computeOnce(in, cfg).reason, PositionControllerReason::Ok, "VisionStale: 境界 500 は動く");

  // 素の uint16 なのでゼロ埋めは正しく「最新」になる
  // (2 バイト固定小数のフィールドと違って -32.767 に化けない)。
  in.elapsed_time_ms_since_last_vision = 0;
  checkReason(computeOnce(in, cfg).reason, PositionControllerReason::Ok, "VisionStale: 0 は最新として扱う");
}

// 時刻が巻き戻っても unsigned underflow で誤判定しないこと。
// G474 の USART2 パーサが 2026-08 に同じ形のバグで不安定化した前例がある。
static void testNoUnsignedUnderflow(void)
{
  PositionControllerConfig cfg;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 1.0f;
  in.linear_velocity_limit = 3.0f;
  in.command_time_ms = 2000;
  in.feedback_time_ms = 2000;
  in.now_ms = 1000;  // 時刻が巻き戻っている

  checkReason(computeOnce(in, cfg).reason, PositionControllerReason::Ok, "NoUnderflow: now < since でも停止扱いにしない");
}

// 出力方向がグローバル座標であること。
static void testOutputDirectionIsGlobal(void)
{
  PositionControllerConfig cfg;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = -1.0f;
  in.target_global_pos[1] = 1.0f;
  in.linear_velocity_limit = 3.0f;

  const PositionControllerOutput out = computeOnce(in, cfg);
  checkClose(out.polar_velocity_theta, 3.0f * static_cast<float>(M_PI) / 4.0f, 1e-4f, "Direction: theta = atan2(dy, dx) = 3pi/4");
}

// 終端速度ベクトルが terminal_velocity (スカラー上限) でクランプされること。
static void testTerminalVelocityClamp(void)
{
  PositionControllerConfig cfg;
  cfg.position_gain = 0.0f;   // フィードフォワードだけを見る
  cfg.deceleration = 100.0f;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 1.0f;
  in.linear_velocity_limit = 10.0f;
  in.terminal_velocity_xy[0] = 3.0f;
  in.terminal_velocity_xy[1] = 4.0f;  // |ff| = 5.0
  in.terminal_velocity = 2.0f;        // 上限 2.0 へ縮む

  const PositionControllerOutput out = computeOnce(in, cfg);
  checkClose(out.polar_velocity_r, 2.0f, 1e-4f, "TerminalVelocityClamp: |ff| が terminal_velocity へクランプされる");
}

// --- 未設定フィールドの防御 ---------------------------------------------
//
// 2 バイト固定小数 (range 32.767) の未設定フィールドは 0.0 ではなく -32.767 として
// 復号される。encode が 0.0 を 0x7FFF へ写すためで、memset でゼロ埋めしたフィールドは
// 最大級の負値になる。実チェーンで crane 役が terminal_velocity_x/y を書き忘れた結果、
// feedforward が (-32.767, -32.767) になってロボットが場外まで走った実績がある。

// 未設定の終端速度は 0 とみなして制御を続ける。素の P 制御で目標へ向かうのが正しい。
static void testUnsetFeedforwardIsIgnored(void)
{
  PositionControllerConfig cfg;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 2.8f;
  in.target_global_pos[1] = -1.8f;
  in.current_pos[0] = 4.3f;
  in.current_pos[1] = -2.8f;
  in.linear_velocity_limit = 2.0f;
  // crane 役が書き忘れたときに実際に復号される値
  in.terminal_velocity_xy[0] = -32.767f;
  in.terminal_velocity_xy[1] = -32.767f;
  in.terminal_velocity = -32.767f;

  const PositionControllerOutput out = computeOnce(in, cfg);
  checkReason(out.reason, PositionControllerReason::Ok, "UnsetFeedforward: 停止せず制御を続ける");
  check(out.feedforward_rejected, "UnsetFeedforward: 呼び出し側へ印を返す");
  // 素の P 制御なので方向は誤差方向 atan2(1.0, -1.5) = 2.5536 rad と一致する。
  checkClose(out.polar_velocity_theta, atan2f(1.0f, -1.5f), 1e-4f, "UnsetFeedforward: 目標方向を向く");
  checkClose(out.polar_velocity_r, 2.0f, 1e-4f, "UnsetFeedforward: linear_velocity_limit で頭打ち");
}

// 未設定の目標位置は安全な代替値が無いので止める。
static void testUnsetTargetStops(void)
{
  PositionControllerConfig cfg;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = -32.767f;
  in.target_global_pos[1] = -32.767f;
  in.linear_velocity_limit = 3.0f;

  const PositionControllerOutput out = computeOnce(in, cfg);
  checkReason(out.reason, PositionControllerReason::InvalidCommand, "UnsetTarget: InvalidCommand で止まる");
  checkClose(out.polar_velocity_r, 0.0f, 1e-6f, "UnsetTarget: r = 0");
  check(out.stop_emergency, "UnsetTarget: STOP_EMERGENCY を立てる");
}

// feedback が NaN でも走り出さない。
static void testNanFeedbackStops(void)
{
  PositionControllerConfig cfg;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 1.0f;
  in.current_pos[0] = NAN;
  in.linear_velocity_limit = 3.0f;

  const PositionControllerOutput out = computeOnce(in, cfg);
  checkReason(out.reason, PositionControllerReason::InvalidCommand, "NanFeedback: InvalidCommand で止まる");
  checkClose(out.polar_velocity_r, 0.0f, 1e-6f, "NanFeedback: r = 0");
}

// 正常なフィールドは防御に引っかからない（crane 版との一致を壊していないこと）。
static void testPlausibleValuesAreNotRejected(void)
{
  PositionControllerConfig cfg;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 6.0f;   // フィールド端でも 6m 程度
  in.target_global_pos[1] = -4.5f;
  in.current_pos[0] = -6.0f;
  in.current_pos[1] = 4.5f;
  in.linear_velocity_limit = 4.0f;
  in.terminal_velocity_xy[0] = 3.0f;  // ありうる最大級の終端速度
  in.terminal_velocity_xy[1] = -3.0f;
  in.terminal_velocity = 5.0f;

  const PositionControllerOutput out = computeOnce(in, cfg);
  checkReason(out.reason, PositionControllerReason::Ok, "PlausibleValues: 正常値は弾かれない");
  check(!out.feedforward_rejected, "PlausibleValues: feedforward も弾かれない");
}

// ---------------------------------------------------------------------------
// PID (積分・微分) 固有の要件
// ---------------------------------------------------------------------------

// 既定値 (ki = kd = 0) では PID が P 制御へ完全に縮退すること。
static void testDefaultGainsAreIdenticalToProportional(void)
{
  PositionControllerConfig cfg;
  check(cfg.integral_gain == 0.0f, "Defaults: ki の既定は 0");
  check(cfg.derivative_gain == 0.0f, "Defaults: kd の既定は 0");

  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 1.0f;
  in.linear_velocity_limit = 3.0f;
  float first = 0.f;
  bool same = true;
  for (int step = 0; step < 100; ++step) {
    in.now_ms = 1000 + static_cast<uint64_t>(step);
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;
    const PositionControllerOutput out = computePositionControl(in, cfg, &state);
    if (step == 0) first = out.polar_velocity_r;
    else if (fabsf(out.polar_velocity_r - first) > 1e-6f) same = false;
  }
  check(same, "Defaults: ki = kd = 0 なら状態を持ち回っても出力が変わらない");
  checkClose(first, 2.0f, 1e-4f, "Defaults: 出力は kp * error のまま");
}

// ki > 0 のとき誤差積分により速度が増加すること
static void testIntegralAccumulates(void)
{
  PositionControllerConfig cfg;
  cfg.position_gain = 0.f;
  cfg.integral_gain = 2.0f;
  cfg.position_tolerance = 0.f;

  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 1.0f;
  in.linear_velocity_limit = 3.0f;
  in.now_ms = 1000;
  in.command_time_ms = 1000;
  in.feedback_time_ms = 1000;

  // 1ステップ目 (初期化)
  computePositionControl(in, cfg, &state);

  // 2ステップ目 (積分蓄積: dt = 0.1s, error = 1.0m -> integral = 0.1 m*s)
  in.now_ms = 1100;
  in.command_time_ms = 1100;
  in.feedback_time_ms = 1100;
  computePositionControl(in, cfg, &state);

  // 3ステップ目 (出力に反映: ki * 0.1 = 0.2 m/s)
  in.now_ms = 1200;
  in.command_time_ms = 1200;
  in.feedback_time_ms = 1200;
  const PositionControllerOutput out = computePositionControl(in, cfg, &state);
  checkClose(out.polar_velocity_r, 0.2f, 1e-3f, "Integral: 誤差積分により速度が出力される");
}

// 速度上限に達している間はアンチワインドアップにより積分が進まないこと
static void testAntiWindupDuringSaturation(void)
{
  PositionControllerConfig cfg;
  cfg.position_gain = 0.f;
  cfg.integral_gain = 10.0f;
  cfg.integral_velocity_limit = 0.5f;
  cfg.position_tolerance = 0.f;

  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 1.0f;
  in.linear_velocity_limit = 0.2f;  // 0.2 m/s で飽和させる

  for (int step = 0; step < 50; ++step) {
    in.now_ms = 1000 + step * 20;
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;
    const PositionControllerOutput out = computePositionControl(in, cfg, &state);
    check(out.polar_velocity_r <= 0.2f + 1e-4f, "AntiWindup: 速度上限を超えない");
  }
  check(state.integral[0] < 0.05f, "AntiWindup: 飽和中は積分が増加しない");
}

// I 項単独の速度は integral_velocity_limit で頭打ちになること
static void testIntegralVelocityLimit(void)
{
  PositionControllerConfig cfg;
  cfg.position_gain = 0.f;
  cfg.integral_gain = 10.0f;
  cfg.integral_velocity_limit = 0.3f;
  cfg.position_tolerance = 0.f;

  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 1.0f;
  in.linear_velocity_limit = 3.0f;

  for (int step = 0; step < 200; ++step) {
    in.now_ms = 1000 + step * 10;
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;
    computePositionControl(in, cfg, &state);
  }
  checkClose(state.integral[0] * cfg.integral_gain, 0.3f, 1e-3f, "IntegralLimit: I項速度上限でクランプされる");
}

// AtTarget では積分を捨てないこと
static void testAtTargetKeepsIntegral(void)
{
  PositionControllerConfig cfg;
  cfg.position_gain = 0.f;
  cfg.integral_gain = 2.0f;
  cfg.position_tolerance = 0.05f;

  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 1.0f;
  in.linear_velocity_limit = 3.0f;

  in.now_ms = 1000;
  in.command_time_ms = 1000;
  in.feedback_time_ms = 1000;
  computePositionControl(in, cfg, &state);

  in.now_ms = 1100;
  in.command_time_ms = 1100;
  in.feedback_time_ms = 1100;
  computePositionControl(in, cfg, &state);
  const float accumulated = state.integral[0];
  check(accumulated > 0.f, "AtTargetKeepsIntegral: 積分が蓄積されている");

  // 許容誤差内に入る
  in.current_pos[0] = 0.98f;
  in.now_ms = 1200;
  in.command_time_ms = 1200;
  in.feedback_time_ms = 1200;
  const PositionControllerOutput out = computePositionControl(in, cfg, &state);
  checkReason(out.reason, PositionControllerReason::AtTarget, "AtTargetKeepsIntegral: AtTarget になる");
  checkClose(out.polar_velocity_r, 0.f, 1e-6f, "AtTargetKeepsIntegral: 速度はゼロ");
  checkClose(state.integral[0], accumulated, 1e-6f, "AtTargetKeepsIntegral: 積分は捨てない");
}

// 安全停止に入った周期で状態が捨てられること。
// 積分が残ると、crane 断から復帰した瞬間に溜まったぶんが一気に出る。
static void testStateResetOnStop(void)
{
  PositionControllerConfig cfg;
  cfg.position_gain = 0.f;
  cfg.integral_gain = 10.0f;
  cfg.position_tolerance = 0.f;

  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 1.0f;
  in.linear_velocity_limit = 3.0f;

  // まず積分を溜める
  for (int step = 0; step < 500; ++step) {
    in.now_ms = 1000 + static_cast<uint64_t>(step);
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;
    computePositionControl(in, cfg, &state);
  }
  check(state.integral[0] > 0.f, "StateReset: 前提として積分が溜まっている");

  // crane 断で停止
  PositionControllerInput stale = in;
  stale.now_ms = in.now_ms + 1000;
  stale.feedback_time_ms = stale.now_ms;
  const PositionControllerOutput stopped_out = computePositionControl(stale, cfg, &state);
  checkReason(stopped_out.reason, PositionControllerReason::CommandStale, "StateReset: crane 断で停止する");
  checkClose(state.integral[0], 0.f, 1e-9f, "StateReset: 停止時に積分が捨てられる");

  // 復帰の 1 周期目に溜まっていたぶんが出ないこと
  PositionControllerInput resumed = in;
  resumed.now_ms = stale.now_ms + 1;
  resumed.command_time_ms = resumed.now_ms;
  resumed.feedback_time_ms = resumed.now_ms;
  const PositionControllerOutput resumed_out = computePositionControl(resumed, cfg, &state);
  checkClose(resumed_out.polar_velocity_r, 0.f, 1e-6f, "StateReset: 復帰直後に積分が吐き出されない");
}

// 微分は feedback が更新された周期だけ計算し、間はその値を保持すること。
// 零次ホールドの current_pos を 1 kHz の毎周期で微分すると、サンプルが来た周期だけ
// 巨大なスパイクが立ち、他の周期はゼロになる。出力がそう暴れないことを固定する。
static void testDerivativeIsNotComputedOnHeldFeedback(void)
{
  PositionControllerConfig cfg;
  cfg.position_gain = 0.f;  // D 項だけを見る
  cfg.derivative_gain = 1.0f;
  cfg.position_tolerance = 0.f;

  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 10.0f;  // 遠方 = 減速エンベロープで頭打ちにならない
  in.linear_velocity_limit = 5.0f;

  // 100 Hz の feedback で等速 1.0 m/s に相当する位置更新を与える
  float r_values[300];
  int n = 0;
  float pos = 0.f;
  uint64_t feedback_time = 1000;
  for (int step = 0; step < 300; ++step) {
    const uint64_t now = 1000 + static_cast<uint64_t>(step);
    if (step % 10 == 0) {
      pos = 1.0f * static_cast<float>(step) * 0.001f;
      feedback_time = now;
    }
    in.current_pos[0] = pos;
    in.now_ms = now;
    in.command_time_ms = now;
    in.feedback_time_ms = feedback_time;
    r_values[n++] = computePositionControl(in, cfg, &state).polar_velocity_r;
  }

  // 後半 (フィルタが落ち着いた後) は「実測速度 1.0 m/s を打ち消す向きに 1.0 m/s」で
  // ほぼ一定になるはず。サンプル間で 0 に落ちたりスパイクが立ったりしないこと。
  float min_r = r_values[200], max_r = r_values[200];
  for (int i = 200; i < n; ++i) {
    if (r_values[i] < min_r) min_r = r_values[i];
    if (r_values[i] > max_r) max_r = r_values[i];
  }
  check(max_r - min_r < 0.05f, "Derivative: feedback 保持中も出力が跳ねない");
  checkClose(min_r, 1.0f, 0.1f, "Derivative: 実測速度ぶんの D 項が出ている");
}

// 目標が跳んでも微分キックが出ないこと (微分先行形であることの検査)。
// crane からの目標は約 55 Hz で階段状に更新されるので、誤差微分だと毎回跳ねる。
static void testDerivativeDoesNotKickOnTargetStep(void)
{
  PositionControllerConfig cfg;
  cfg.position_gain = 1.0f;
  cfg.derivative_gain = 1.0f;

  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 0.5f;
  in.linear_velocity_limit = 5.0f;
  in.current_pos[0] = 0.f;

  // 静止したまま目標だけを跳ばす
  for (int step = 0; step < 50; ++step) {
    in.now_ms = 1000 + static_cast<uint64_t>(step);
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;
    computePositionControl(in, cfg, &state);
  }
  in.target_global_pos[0] = 2.0f;  // 目標が 1.5 m 跳ぶ
  in.now_ms += 1;
  in.command_time_ms = in.now_ms;
  in.feedback_time_ms = in.now_ms;
  const PositionControllerOutput out = computePositionControl(in, cfg, &state);
  // 実測速度は 0 のままなので D 項は 0。出力は kp * error だけ (減速エンベロープ内)。
  checkClose(out.polar_velocity_r, 2.0f, 1e-3f, "DerivativeKick: 目標が跳んでも D 項は出ない");
}

// ms 分解能のタイムスタンプが同一でも NaN/inf を出さないこと。
// 同じ ms に 2 サンプル届くと dt = 0 になり、素朴に割ると inf が clampNorm を
// 素通りして UART へ出る。
static void testZeroDtDoesNotProduceNaN(void)
{
  PositionControllerConfig cfg;
  cfg.integral_gain = 2.0f;
  cfg.derivative_gain = 0.5f;

  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 1.0f;
  in.linear_velocity_limit = 3.0f;

  bool finite = true;
  for (int step = 0; step < 100; ++step) {
    // now_ms は進むが feedback のタイムスタンプは固定 (= 同一 ms の連続サンプル)
    in.now_ms = 1000 + static_cast<uint64_t>(step);
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = 1000;
    in.current_pos[0] += 0.001f;  // 位置だけは動く
    const PositionControllerOutput out = computePositionControl(in, cfg, &state);
    if (!(isfinite(out.polar_velocity_r) && isfinite(out.polar_velocity_theta))) finite = false;
  }
  check(finite, "ZeroDt: dt = 0 でも NaN/inf を出さない");
}


// ---------------------------------------------------------------------------
// 遅延補償 (latency_comp_s)
// ---------------------------------------------------------------------------

struct DelayedRun
{
  float overshoot = 0.f;      // 目標を超えた最大距離 [m]
  float settle_s = 1e9f;      // 目標から 5 cm 以内に入り続けた最初の時刻 [s]
  float max_backtrack = 0.f;  // 目標方向と逆へ戻った最大距離 [m]（手前停止→再発進の検出用）
  float final_error = 0.f;
  bool finite = true;
};

// 速度指令を delay_s 遅らせ、加速度上限 a_max で追従する 1 次元ロボットの閉ループ。
// 制御器へ渡す位置は実位置（実機では Vision + odom の外挿値で、指令への応答は速い）。
static DelayedRun runDelayedPlant(const PositionControllerConfig & cfg, float delay_s, float a_max, float target, float vlim)
{
  const float dt = 0.001f;
  const int delay_steps = static_cast<int>(delay_s / dt + 0.5f);
  float queue[2048] = {};
  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = target;
  in.linear_velocity_limit = vlim;

  float px = 0.f, v = 0.f, peak = 0.f, lowest = 0.f;
  DelayedRun run;
  int inside = 0;
  for (int step = 0; step < 8000; ++step) {
    in.current_pos[0] = px;
    in.now_ms = 1000 + static_cast<uint64_t>(step);
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;
    const PositionControllerOutput out = computePositionControl(in, cfg, &state);
    const float cmd = out.polar_velocity_r * cosf(out.polar_velocity_theta);
    if (!isfinite(cmd)) run.finite = false;
    queue[step % 2048] = cmd;
    const float applied = (step >= delay_steps) ? queue[(step - delay_steps) % 2048] : 0.f;
    const float dv = applied - v;
    const float limit = a_max * dt;
    v += (dv > limit) ? limit : (dv < -limit) ? -limit : dv;
    px += v * dt;
    if (px > peak) peak = px;
    if (px < lowest || step == 0) lowest = px;
    // 到達（5 cm 以内）してからの戻り量
    if (fabsf(target - px) <= 0.05f) {
      if (++inside == 1 && run.settle_s > 1e8f) run.settle_s = step * dt;
    } else {
      inside = 0;
      if (run.settle_s < 1e8f && step * dt > run.settle_s + 0.2f) run.settle_s = 1e9f;  // 出てしまったら未収束扱い
    }
    if (v < -0.02f) run.max_backtrack = fmaxf(run.max_backtrack, -v);
  }
  (void)lowest;
  run.overshoot = fmaxf(0.f, peak - target);
  run.final_error = fabsf(target - px);
  return run;
}

static void testLatencyCompDefaultIsIdentical(void)
{
  // 既定 (0)、明示的な 0、範囲外の値（負・NaN）は、補償なしと完全に同じ軌道になる。
  // kp を高くして制動エンベロープが支配的になる条件（経路追従の終端と同じ。余裕がなく、遅れがそのまま行き過ぎになる）で見る。
  PositionControllerConfig base;
  base.position_gain = 8.0f;
  base.deceleration = 4.5f;
  const DelayedRun a = runDelayedPlant(base, 0.1f, 4.5f, 1.3f, 2.0f);
  PositionControllerConfig zero = base;
  zero.latency_comp_s = 0.f;
  PositionControllerConfig neg = base;
  neg.latency_comp_s = -0.1f;
  PositionControllerConfig nan_cfg = base;
  nan_cfg.latency_comp_s = NAN;
  const DelayedRun b = runDelayedPlant(zero, 0.1f, 4.5f, 1.3f, 2.0f);
  const DelayedRun c = runDelayedPlant(neg, 0.1f, 4.5f, 1.3f, 2.0f);
  const DelayedRun d = runDelayedPlant(nan_cfg, 0.1f, 4.5f, 1.3f, 2.0f);
  check(a.overshoot == b.overshoot && a.overshoot == c.overshoot && a.overshoot == d.overshoot, "LatencyComp: 0・負・NaN は補償なしと同じ軌道");
  check(a.overshoot > 0.1f, "LatencyComp: 遅れ 0.1 s のプラントでは補償なしだと 10 cm 超えて行き過ぎる（テストの前提）");
}

static void testLatencyCompReducesOvershoot(void)
{
  PositionControllerConfig base;
  base.position_gain = 8.0f;
  base.deceleration = 4.5f;
  const DelayedRun none = runDelayedPlant(base, 0.1f, 4.5f, 1.3f, 2.0f);

  PositionControllerConfig comp = base;
  comp.latency_comp_s = 0.1f;
  const DelayedRun with = runDelayedPlant(comp, 0.1f, 4.5f, 1.3f, 2.0f);
  check(with.finite, "LatencyComp: 出力が有限");
  check(with.overshoot < none.overshoot * 0.5f, "LatencyComp: 行き過ぎが半分未満になる");
  check(with.overshoot < 0.03f, "LatencyComp: 行き過ぎが 3 cm 未満");
  check(with.settle_s <= none.settle_s + 1e-3f, "LatencyComp: 収束時間が悪化しない");
  check(with.max_backtrack < 0.3f, "LatencyComp: 手前停止から大きく戻らない");
  checkClose(with.final_error, 0.f, 0.011f, "LatencyComp: 最終的に許容誤差内で止まる");

  // τ が実際の遅れから ±30 % ずれても不安定にならない
  for (float scale : {0.7f, 1.3f}) {
    PositionControllerConfig off = base;
    off.latency_comp_s = 0.1f * scale;
    const DelayedRun r = runDelayedPlant(off, 0.1f, 4.5f, 1.3f, 2.0f);
    check(r.finite && r.overshoot < none.overshoot * 0.5f, "LatencyComp: τ が ±30 % ずれても補償なしの半分未満の行き過ぎ");
    check(r.settle_s < 1e8f, "LatencyComp: τ が ±30 % ずれても収束する");
    checkClose(r.final_error, 0.f, 0.011f, "LatencyComp: τ が ±30 % ずれても許容誤差内で止まる");
  }
}

static void testLatencyCompAtTargetUsesRealPosition(void)
{
  // 到達判定は実位置。予測位置が目標に入っても、実位置が許容外なら止まらない。
  PositionControllerConfig cfg;
  cfg.latency_comp_s = 0.2f;
  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 1.0f;
  in.linear_velocity_limit = 2.0f;
  PositionControllerOutput out;
  for (int step = 0; step < 200; ++step) {  // 実位置は動かさず、指令だけ積み上げる
    in.now_ms = 1000 + static_cast<uint64_t>(step);
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;
    out = computePositionControl(in, cfg, &state);
  }
  checkReason(out.reason, PositionControllerReason::Ok, "LatencyComp: 実位置が目標から遠い間は AtTarget にならない");

  // AtTarget に入ったら履歴を捨てる（再発進時に古い指令が効かない）
  in.current_pos[0] = 1.0f;
  in.now_ms += 1;
  in.command_time_ms = in.now_ms;
  in.feedback_time_ms = in.now_ms;
  out = computePositionControl(in, cfg, &state);
  checkReason(out.reason, PositionControllerReason::AtTarget, "LatencyComp: 実位置が許容内なら AtTarget");
  float predicted[2];
  const float pos[2] = {1.0f, 0.f};
  orion::predictPosition(state, cfg, pos, in.now_ms, predicted);
  checkClose(predicted[0], 1.0f, 1e-6f, "LatencyComp: AtTarget で履歴が消える");
}

static void testLatencyCompStopClearsHistory(void)
{
  PositionControllerConfig cfg;
  cfg.latency_comp_s = 0.2f;
  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 1.0f;
  in.linear_velocity_limit = 2.0f;
  for (int step = 0; step < 100; ++step) {
    in.now_ms = 1000 + static_cast<uint64_t>(step);
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;
    computePositionControl(in, cfg, &state);
  }
  in.stop_emergency = true;
  const PositionControllerOutput out = computePositionControl(in, cfg, &state);
  checkReason(out.reason, PositionControllerReason::StopEmergency, "LatencyComp: 非常停止");
  float predicted[2];
  const float pos[2] = {0.f, 0.f};
  orion::predictPosition(state, cfg, pos, in.now_ms, predicted);
  checkClose(predicted[0], 0.f, 1e-6f, "LatencyComp: 安全停止で履歴が消える");
}

static void testPredictPositionIntegratesWindow(void)
{
  // 0.1 s 間 1.0 m/s、続く 0.1 s 間 2.0 m/s を出した後の τ=0.15 s の予測移動量は
  // 0.05 s × 1.0 + 0.1 s × 2.0 = 0.25 m。
  PositionControllerConfig cfg;
  cfg.latency_comp_s = 0.15f;
  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 30.f;
  in.linear_velocity_limit = 1.0f;
  for (int step = 0; step < 100; ++step) {
    in.now_ms = 1000 + static_cast<uint64_t>(step);
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;
    computePositionControl(in, cfg, &state);
  }
  in.linear_velocity_limit = 2.0f;
  for (int step = 100; step < 200; ++step) {
    in.now_ms = 1000 + static_cast<uint64_t>(step);
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;
    computePositionControl(in, cfg, &state);
  }
  float predicted[2];
  const float pos[2] = {0.f, 0.f};
  orion::predictPosition(state, cfg, pos, 1000 + 200, predicted);
  checkClose(predicted[0], 0.25f, 0.02f, "PredictPosition: 窓の重なりだけを積分する");
}


// ---------------------------------------------------------------------------
// 経路座標での分離（経路方向と直交方向で遅れとゲインを分ける）
// ---------------------------------------------------------------------------

static void testPathFramePredictionSplitsDelays(void)
{
  // (1, 1) m/s を 0.3 s 出した後、経路方向 (1, 0) の遅れ 0.1 s・直交方向の遅れ 0.3 s で予測すると
  // 経路方向は 0.1 m、直交方向は 0.3 m 進んだ位置になる。
  PositionControllerConfig cfg;
  cfg.latency_comp_s = 0.1f;
  cfg.latency_comp_cross_s = 0.3f;
  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 30.f;
  in.target_global_pos[1] = 30.f;
  in.linear_velocity_limit = 1.4142135f;
  for (int step = 0; step < 300; ++step) {
    in.now_ms = 1000 + static_cast<uint64_t>(step);
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;
    computePositionControl(in, cfg, &state);
  }
  const float pos[2] = {0.f, 0.f};
  const float dir[2] = {1.f, 0.f};
  float predicted[2];
  orion::predictPositionInPathFrame(state, cfg, pos, 1000 + 300, dir, predicted);
  checkClose(predicted[0], 0.1f, 0.01f, "PathFrame: 経路方向は latency_comp_s の窓");
  checkClose(predicted[1], 0.3f, 0.01f, "PathFrame: 直交方向は latency_comp_cross_s の窓");

  // 方向が単位ベクトルでなければ分けず、等方の予測と同じ
  const float bad[2] = {0.f, 0.f};
  float iso[2], fallback[2];
  orion::predictPosition(state, cfg, pos, 1000 + 300, iso);
  orion::predictPositionInPathFrame(state, cfg, pos, 1000 + 300, bad, fallback);
  check(iso[0] == fallback[0] && iso[1] == fallback[1], "PathFrame: 方向が不正なら分けずに等方の予測と同じ");
}

static void testCrossGainOnlyAffectsCrossComponent(void)
{
  PositionControllerConfig cfg;
  cfg.position_gain = 2.0f;
  cfg.position_gain_cross = 6.0f;
  cfg.deceleration = 100.0f;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 0.3f;
  in.target_global_pos[1] = 0.1f;
  in.linear_velocity_limit = 10.0f;
  in.has_path_direction = true;
  in.path_direction[0] = 1.f;
  in.path_direction[1] = 0.f;
  const PositionControllerOutput out = computeOnce(in, cfg);
  checkClose(vx(out), 0.6f, 1e-4f, "CrossGain: 経路方向は position_gain (2.0 x 0.3)");
  checkClose(vy(out), 0.6f, 1e-4f, "CrossGain: 直交方向は position_gain_cross (6.0 x 0.1)");

  // 経路方向が無いとき（経路を使わないとき）は従来どおり position_gain だけ
  in.has_path_direction = false;
  const PositionControllerOutput plain = computeOnce(in, cfg);
  checkClose(vy(plain), 0.2f, 1e-4f, "CrossGain: 経路方向が無ければ position_gain のまま");
}

static void testPathFrameDefaultsAreIdentical(void)
{
  // 直交方向の設定が既定（未指定）なら、経路方向を渡しても出力は変わらない。
  PositionControllerConfig cfg;
  cfg.position_gain = 8.0f;
  cfg.latency_comp_s = 0.1f;
  PositionControllerState a, b;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 1.3f;
  in.target_global_pos[1] = 0.05f;
  in.linear_velocity_limit = 2.0f;
  bool same = true;
  for (int step = 0; step < 400; ++step) {
    in.now_ms = 1000 + static_cast<uint64_t>(step);
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;
    in.current_pos[0] = 0.003f * static_cast<float>(step);
    in.current_pos[1] = 0.0001f * static_cast<float>(step);
    in.has_path_direction = false;
    const PositionControllerOutput x = computePositionControl(in, cfg, &a);
    in.has_path_direction = true;
    in.path_direction[0] = 1.f;
    in.path_direction[1] = 0.f;
    const PositionControllerOutput y = computePositionControl(in, cfg, &b);
    if (x.polar_velocity_r != y.polar_velocity_r || x.polar_velocity_theta != y.polar_velocity_theta) same = false;
  }
  check(same, "PathFrame: 直交方向の設定が既定なら経路方向を渡しても同じ出力");
}

// 経路方向 x、直交方向 y のロボット。経路方向の指令は along_delay、直交方向の指令は cross_delay だけ遅れ、
// 加速度上限 a_max で追従する。経路は y=0 の直線（x=2 が終点）、制御器へは実位置を渡す。
struct CrossRun
{
  float max_abs_y = 0.f;      // 走行中の経路からの最大のずれ [m]
  float settle_s = 1e9f;      // 経路からのずれが 2 cm 以内に入り続ける最初の時刻 [s]
  int y_zero_crossings = 0;   // y の符号反転の回数（振動の目安）
  float final_y = 0.f;
  bool finite = true;
};

static CrossRun runCrossTrack(const PositionControllerConfig & cfg, float along_delay, float cross_delay, float a_max, float y0)
{
  const float dt = 0.001f;
  const int da = static_cast<int>(along_delay / dt + 0.5f);
  const int dc = static_cast<int>(cross_delay / dt + 0.5f);
  float qx[2048] = {}, qy[2048] = {};
  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.linear_velocity_limit = 2.0f;
  in.has_path_direction = true;
  in.path_direction[0] = 1.f;
  in.path_direction[1] = 0.f;
  float px = 0.f, py = y0, vxa = 0.f, vya = 0.f;
  CrossRun run;
  int inside = 0;
  float prev_y = py;
  for (int step = 0; step < 6000; ++step) {
    // 経路追従と同じく、射影点（x, 0）から 0.3 m 先（終点 x=2 を越えない）を目標にする
    const float tx = fminf(px + 0.3f, 2.0f);
    in.target_global_pos[0] = tx;
    in.target_global_pos[1] = 0.f;
    in.terminal_velocity_xy[0] = 0.f;
    in.terminal_velocity_xy[1] = 0.f;
    in.current_pos[0] = px;
    in.current_pos[1] = py;
    in.now_ms = 1000 + static_cast<uint64_t>(step);
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;
    const PositionControllerOutput out = computePositionControl(in, cfg, &state);
    const float cx = out.polar_velocity_r * cosf(out.polar_velocity_theta);
    const float cy = out.polar_velocity_r * sinf(out.polar_velocity_theta);
    if (!isfinite(cx) || !isfinite(cy)) run.finite = false;
    qx[step % 2048] = cx;
    qy[step % 2048] = cy;
    const float ax = (step >= da) ? qx[(step - da) % 2048] : 0.f;
    const float ay = (step >= dc) ? qy[(step - dc) % 2048] : 0.f;
    const float lim = a_max * dt;
    vxa += fmaxf(-lim, fminf(lim, ax - vxa));
    vya += fmaxf(-lim, fminf(lim, ay - vya));
    px += vxa * dt;
    py += vya * dt;
    run.max_abs_y = fmaxf(run.max_abs_y, fabsf(py));
    if (prev_y * py < 0.f) run.y_zero_crossings++;
    prev_y = py;
    if (fabsf(py) <= 0.02f) {
      if (++inside == 1 && run.settle_s > 1e8f) run.settle_s = step * dt;
    } else {
      inside = 0;
      run.settle_s = 1e9f;
    }
  }
  run.final_y = py;
  return run;
}

static void testCrossLatencyReducesCrossTrackOscillation(void)
{
  // 直交方向の応答（0.25 s）が経路方向（0.1 s）より遅いロボットで、y に 10 cm ずれた状態から経路へ戻る。
  PositionControllerConfig same;
  same.position_gain = 8.0f;
  same.deceleration = 5.5f;
  same.latency_comp_s = 0.1f;  // 直交方向も 0.1 s（実際より短い）
  PositionControllerConfig split = same;
  split.latency_comp_cross_s = 0.25f;  // 直交方向の実際の遅れに合わせる

  const CrossRun a = runCrossTrack(same, 0.1f, 0.25f, 4.0f, 0.1f);
  const CrossRun b = runCrossTrack(split, 0.1f, 0.25f, 4.0f, 0.1f);
  check(a.finite && b.finite, "CrossLatency: 出力が有限");
  check(a.y_zero_crossings >= 1, "CrossLatency: 直交方向の遅れを補償しないと経路を行き過ぎる（テストの前提）");
  check(b.y_zero_crossings < a.y_zero_crossings || b.max_abs_y < 0.1f, "CrossLatency: 直交方向の遅れを補償すると行き過ぎが減る");
  check(b.settle_s < 1e8f && fabsf(b.final_y) < 0.02f, "CrossLatency: 補償ありは経路に収束する");
}

// ---------------------------------------------------------------------------
// 機体座標の速度の写像の補正（--body-map）
// ---------------------------------------------------------------------------

static void testBodyMapCompensatesDirection(void)
{
  // 実際 = M · 指令 の機体で、補正した指令を M に通すと、意図した方向に進む（向きを変えても同じ）。
  const float m00 = 0.993f, m01 = 0.089f, m10 = 0.102f, m11 = 0.88f;
  PositionControllerConfig cfg;
  cfg.position_gain = 2.0f;
  cfg.deceleration = 100.0f;
  check(setBodyVelocityMap(&cfg, m00, m01, m10, m11), "BodyMap: 妥当な行列は受理される");
  for (float heading : {0.0f, 0.7f, -2.0f, 3.0f}) {
    PositionControllerInput in = freshInput();
    in.target_global_pos[0] = 0.6f;
    in.target_global_pos[1] = 0.0f;
    in.linear_velocity_limit = 10.0f;
    in.has_heading = true;
    in.heading = heading;
    const PositionControllerOutput out = computeOnce(in, cfg);
    const float c = cosf(heading), s = sinf(heading);
    const float bx = c * vx(out) + s * vy(out), by = -s * vx(out) + c * vy(out);
    const float ax = m00 * bx + m01 * by, ay = m10 * bx + m11 * by;  // 機体が実際に進む速度（機体座標）
    const float gx = c * ax - s * ay, gy = s * ax + c * ay;           // グローバル
    checkClose(gx, 1.2f, 1e-3f, "BodyMap: 補正後の実際の速度 x は意図どおり (kp x 0.6)");
    checkClose(gy, 0.0f, 1e-3f, "BodyMap: 補正後の実際の速度 y は意図どおり (0)");
  }
}

static void testBodyMapDisabledOrNoHeadingIsIdentical(void)
{
  PositionControllerConfig plain;
  PositionControllerConfig mapped;
  setBodyVelocityMap(&mapped, 0.993f, 0.089f, 0.102f, 0.88f);
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 0.5f;
  in.target_global_pos[1] = 0.3f;
  in.has_heading = false;  // 向きが無ければ補正しない
  const PositionControllerOutput a = computeOnce(in, plain);
  const PositionControllerOutput b = computeOnce(in, mapped);
  check(a.polar_velocity_r == b.polar_velocity_r && a.polar_velocity_theta == b.polar_velocity_theta, "BodyMap: 向きが無ければ出力は変わらない");
  in.has_heading = true;
  in.heading = 0.4f;
  const PositionControllerOutput c = computeOnce(in, plain);
  check(a.polar_velocity_r == c.polar_velocity_r && a.polar_velocity_theta == c.polar_velocity_theta, "BodyMap: 無効（既定）なら向きがあっても変わらない");
}

static void testBodyMapRejectsBadMatrix(void)
{
  PositionControllerConfig cfg;
  check(!setBodyVelocityMap(&cfg, 0.2f, 0.f, 0.f, 1.f), "BodyMap: 単位行列から大きく外れた行列は拒否");
  check(!setBodyVelocityMap(&cfg, NAN, 0.f, 0.f, 1.f), "BodyMap: 非有限値は拒否");
  check(!setBodyVelocityMap(&cfg, 0.6f, 0.45f, 0.45f, 0.6f), "BodyMap: 行列式が小さい行列は拒否");
  check(!cfg.body_map_enabled, "BodyMap: 拒否したら有効にならない");
}

static void testBodyMapKeepsSpeedLimit(void)
{
  PositionControllerConfig cfg;
  cfg.position_gain = 8.0f;
  cfg.deceleration = 100.0f;
  setBodyVelocityMap(&cfg, 0.993f, 0.089f, 0.102f, 0.88f);
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 0.0f;
  in.target_global_pos[1] = 5.0f;  // 機体の左右方向（拡大率が小さい側）へ上限いっぱい
  in.linear_velocity_limit = 1.5f;
  in.has_heading = true;
  in.heading = 0.0f;
  const PositionControllerOutput out = computeOnce(in, cfg);
  check(out.polar_velocity_r <= 1.5f + 1e-4f, "BodyMap: 補正しても速度の上限を超えない");
}

// ---------------------------------------------------------------------------
// 機体座標の方向別の加速度制限（--body-accel-limit）
// ---------------------------------------------------------------------------

// 同じ指令（遠い目標）を 1 ms ごとに出し続け、n ステップ後の出力速度（グローバル）を返す。
static void runAccelLimited(const PositionControllerConfig & cfg, float heading, float tx, float ty, int steps, float * ox, float * oy)
{
  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = tx;
  in.target_global_pos[1] = ty;
  in.linear_velocity_limit = 3.0f;
  in.has_heading = true;
  in.heading = heading;
  PositionControllerOutput out;
  for (int step = 0; step < steps; ++step) {
    in.now_ms = 1000 + static_cast<uint64_t>(step);
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;
    out = computePositionControl(in, cfg, &state);
  }
  *ox = vx(out);
  *oy = vy(out);
}

static void testBodyAccelLimitRampsPerDirection(void)
{
  PositionControllerConfig cfg;
  cfg.position_gain = 8.0f;
  cfg.deceleration = 100.0f;
  check(setBodyAccelLimit(&cfg, 4.0f, 5.0f, 2.0f, 2.0f), "AccelLimit: 妥当な値は受理される");
  float x, y;
  // 向き 0°、前（+x）へ 0.3 s: 加速度 4.0 → 約 1.2 m/s
  runAccelLimited(cfg, 0.f, 20.f, 0.f, 300, &x, &y);
  checkClose(x, 1.2f, 0.02f, "AccelLimit: 前方向は 4.0 m/s² で立ち上がる");
  // 向き 0°、左（+y）へ 0.3 s: 加速度 2.0 → 約 0.6 m/s
  runAccelLimited(cfg, 0.f, 0.f, 20.f, 300, &x, &y);
  checkClose(y, 0.6f, 0.02f, "AccelLimit: 左方向は 2.0 m/s² で立ち上がる");
  // 向き 90°（機体の前がグローバル +y）: グローバル +x は機体の右（y−）へ 2.0 m/s²
  runAccelLimited(cfg, 1.5707963f, 20.f, 0.f, 300, &x, &y);
  checkClose(x, 0.6f, 0.02f, "AccelLimit: 向きを変えると、機体座標の方向で制限される");
}

static void testBodyAccelLimitKeepsDirection(void)
{
  // 斜め指令は楕円に収まり、向きは指令の向きのまま（成分の比が保たれる）。
  PositionControllerConfig cfg;
  cfg.position_gain = 8.0f;
  cfg.deceleration = 100.0f;
  setBodyAccelLimit(&cfg, 4.0f, 4.0f, 2.0f, 2.0f);
  float x, y;
  runAccelLimited(cfg, 0.f, 20.f, 20.f, 200, &x, &y);  // 45° 方向の指令（機体座標）
  // 楕円の境界: (x/(4t))² + (y/(2t))² = 1 かつ x = y のとき、t = 0.2 s で x = y = 0.2 / sqrt(1/16 + 1/4) ≈ 0.358
  checkClose(x, y, 1e-3f, "AccelLimit: 斜め指令でも成分の比（向き）が保たれる");
  checkClose(x, 0.2f / sqrtf(1.f / 16.f + 1.f / 4.f), 5e-3f, "AccelLimit: 斜め指令は楕円の境界に収まる");
}

static void testBodyAccelLimitDisabledIsIdentical(void)
{
  PositionControllerConfig plain;
  PositionControllerConfig limited;
  setBodyAccelLimit(&limited, 4.0f, 4.0f, 2.0f, 2.0f);
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 0.5f;
  in.target_global_pos[1] = 0.3f;
  in.has_heading = false;  // 向きが無ければ制限しない
  const PositionControllerOutput a = computeOnce(in, plain);
  const PositionControllerOutput b = computeOnce(in, limited);
  check(a.polar_velocity_r == b.polar_velocity_r && a.polar_velocity_theta == b.polar_velocity_theta, "AccelLimit: 向きが無ければ出力は変わらない");
  PositionControllerConfig off;
  in.has_heading = true;
  const PositionControllerOutput c = computeOnce(in, off);
  check(a.polar_velocity_r == c.polar_velocity_r && a.polar_velocity_theta == c.polar_velocity_theta, "AccelLimit: 無効（既定）なら変わらない");
}

static void testBodyAccelLimitRejectsBadValues(void)
{
  PositionControllerConfig cfg;
  check(!setBodyAccelLimit(&cfg, 0.1f, 4.f, 2.f, 2.f), "AccelLimit: 小さすぎる値は拒否");
  check(!setBodyAccelLimit(&cfg, 4.f, 40.f, 2.f, 2.f), "AccelLimit: 大きすぎる値は拒否");
  check(!setBodyAccelLimit(&cfg, 4.f, 4.f, NAN, 2.f), "AccelLimit: 非有限値は拒否");
  check(!cfg.accel_limit_enabled, "AccelLimit: 拒否したら有効にならない");
}

// ---------------------------------------------------------------------------
// 機体座標の方向別の遅延補償（--latency-comp-body-ms）
// ---------------------------------------------------------------------------

static void testBodyLatencyCompSplitsByHeading(void)
{
  // グローバル (1, 1) m/s を 0.3 s 出した後、前後 0.1 s・左右 0.3 s で予測する。
  // 向き 0° では前後 = x（0.1 m）・左右 = y（0.3 m）、向き 90° では前後 = y（0.1 m）・左右 = x（0.3 m。符号は向きに依らず窓の長さだけを見る）。
  PositionControllerConfig cfg;
  cfg.latency_comp_s = 0.1f;
  check(setBodyLatencyComp(&cfg, 100.f, 300.f), "BodyLatency: 妥当な値は受理される");
  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 30.f;
  in.target_global_pos[1] = 30.f;
  in.linear_velocity_limit = 1.4142135f;
  for (int step = 0; step < 300; ++step) {
    in.now_ms = 1000 + static_cast<uint64_t>(step);
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;
    computePositionControl(in, cfg, &state);
  }
  const float pos[2] = {0.f, 0.f};
  float p0[2], p90[2];
  predictPositionInBodyFrame(state, cfg, pos, 1000 + 300, 0.f, p0);
  checkClose(p0[0], 0.1f, 0.01f, "BodyLatency: 向き 0° の x（前後）は 0.1 s の窓");
  checkClose(p0[1], 0.3f, 0.01f, "BodyLatency: 向き 0° の y（左右）は 0.3 s の窓");
  predictPositionInBodyFrame(state, cfg, pos, 1000 + 300, 1.5707963f, p90);
  checkClose(p90[1], 0.1f, 0.01f, "BodyLatency: 向き 90° の y（前後）は 0.1 s の窓");
  checkClose(p90[0], 0.3f, 0.01f, "BodyLatency: 向き 90° の x（左右）は 0.3 s の窓");
}

static void testPredictPositionForPathFollowsBodyFrame(void)
{
  // 経路追従の予測位置は、機体座標の遅延補償が有効で向きがあれば位置制御器と同じ機体座標の窓、
  // 向きが無ければ一律の latency_comp_s の窓になる。
  PositionControllerConfig cfg;
  cfg.latency_comp_s = 0.1f;
  setBodyLatencyComp(&cfg, 100.f, 300.f);
  cfg.path_predict_body = true;
  PositionControllerState state;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 30.f;
  in.target_global_pos[1] = 30.f;
  in.linear_velocity_limit = 1.4142135f;
  for (int step = 0; step < 300; ++step) {
    in.now_ms = 1000 + static_cast<uint64_t>(step);
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;
    computePositionControl(in, cfg, &state);
  }
  const float pos[2] = {0.f, 0.f};
  float body[2], with_heading[2], without_heading[2], uniform[2];
  orion::predictPositionInBodyFrame(state, cfg, pos, 1000 + 300, 0.f, body);
  orion::predictPositionForPath(state, cfg, pos, 1000 + 300, true, 0.f, with_heading);
  checkClose(with_heading[0], body[0], 1e-6f, "PathPredict: 向きがあれば機体座標の窓（x）");
  checkClose(with_heading[1], body[1], 1e-6f, "PathPredict: 向きがあれば機体座標の窓（y、左右 0.3 s）");
  orion::predictPosition(state, cfg, pos, 1000 + 300, uniform);
  orion::predictPositionForPath(state, cfg, pos, 1000 + 300, false, 0.f, without_heading);
  checkClose(without_heading[1], uniform[1], 1e-6f, "PathPredict: 向きが無ければ一律の窓");
  cfg.path_predict_body = false;
  float disabled[2];
  orion::predictPositionForPath(state, cfg, pos, 1000 + 300, true, 0.f, disabled);
  checkClose(disabled[1], uniform[1], 1e-6f, "PathPredict: path_predict_body が無効なら向きがあっても一律の窓");
}

static void testBodyLatencyCompDisabledIsIdentical(void)
{
  PositionControllerConfig plain;
  plain.position_gain = 8.f;
  plain.latency_comp_s = 0.1f;
  PositionControllerConfig same = plain;
  setBodyLatencyComp(&same, 100.f, 100.f);  // 前後 = 左右 = latency_comp_s なら、分けない場合と同じ
  PositionControllerState a, b;
  PositionControllerInput in = freshInput();
  in.target_global_pos[0] = 1.3f;
  in.target_global_pos[1] = 0.2f;
  in.linear_velocity_limit = 2.f;
  in.has_heading = true;
  in.heading = 0.6f;
  bool same_out = true;
  for (int step = 0; step < 400; ++step) {
    in.now_ms = 1000 + static_cast<uint64_t>(step);
    in.command_time_ms = in.now_ms;
    in.feedback_time_ms = in.now_ms;
    in.current_pos[0] = 0.003f * static_cast<float>(step);
    in.current_pos[1] = 0.0005f * static_cast<float>(step);
    const PositionControllerOutput x = computePositionControl(in, plain, &a);
    const PositionControllerOutput y = computePositionControl(in, same, &b);
    if (fabsf(x.polar_velocity_r - y.polar_velocity_r) > 1e-4f) same_out = false;
  }
  check(same_out, "BodyLatency: 前後 = 左右 = latency_comp_s なら、分けない場合と同じ出力");
}

static void testBodyLatencyCompRejectsBadValues(void)
{
  PositionControllerConfig cfg;
  check(!setBodyLatencyComp(&cfg, -1.f, 100.f), "BodyLatency: 負の値は拒否");
  check(!setBodyLatencyComp(&cfg, 100.f, 500.f), "BodyLatency: 400 ms を超える値は拒否");
  check(!setBodyLatencyComp(&cfg, NAN, 100.f), "BodyLatency: 非有限値は拒否");
  check(!cfg.latency_comp_body_enabled, "BodyLatency: 拒否したら有効にならない");
}

int main(void)
{
  printf("position_controller unit test\n");
  printf("(参照実装: crane/crane_sender/src/sim_position_controller.cpp)\n\n");

  printf("-- crane 版テストからの移植 --\n");
  testAppliesPositionGain();
  testAddsTerminalVelocityFeedforward();
  testClampsToMaximumVelocity();
  testClampsToBrakingEnvelope();
  testStopsInsideToleranceWithoutFeedforward();

  printf("\n-- 本構成に固有の要件 --\n");
  testConvergesWithoutOvershoot();
  testRespectsVelocityLimitEveryStep();
  testFeedforwardCannotExceedVelocityLimit();
  testZeroVelocityLimitMeansStop();
  testOutputDirectionIsGlobal();
  testTerminalVelocityClamp();

  printf("\n-- 未設定フィールドの防御 --\n");
  testUnsetFeedforwardIsIgnored();
  testUnsetTargetStops();
  testNanFeedbackStops();
  testPlausibleValuesAreNotRejected();

  printf("\n-- PID (積分・微分) --\n");
  testDefaultGainsAreIdenticalToProportional();
  testIntegralAccumulates();
  testAntiWindupDuringSaturation();
  testIntegralVelocityLimit();
  testAtTargetKeepsIntegral();
  testStateResetOnStop();
  testDerivativeIsNotComputedOnHeldFeedback();
  testDerivativeDoesNotKickOnTargetStep();
  testZeroDtDoesNotProduceNaN();

  printf("\n-- 安全停止 --\n");
  testStopEmergency();
  testCommandTimeout();
  testFeedbackTimeout();
  testNoUnsignedUnderflow();
  testVisionUnavailableStops();
  testStaleVisionStops();

  printf("\n-- 遅延補償 --\n");
  testLatencyCompDefaultIsIdentical();
  testLatencyCompReducesOvershoot();
  testLatencyCompAtTargetUsesRealPosition();
  testLatencyCompStopClearsHistory();
  testPredictPositionIntegratesWindow();

  printf("\n-- 経路座標での分離 --\n");
  testPathFramePredictionSplitsDelays();
  testCrossGainOnlyAffectsCrossComponent();
  testPathFrameDefaultsAreIdentical();
  testCrossLatencyReducesCrossTrackOscillation();

  printf("\n-- 機体座標の速度の写像の補正 --\n");
  testBodyMapCompensatesDirection();
  testBodyMapDisabledOrNoHeadingIsIdentical();
  testBodyMapRejectsBadMatrix();
  testBodyMapKeepsSpeedLimit();

  printf("\n-- 機体座標の方向別の加速度制限 --\n");
  testBodyAccelLimitRampsPerDirection();
  testBodyAccelLimitKeepsDirection();
  testBodyAccelLimitDisabledIsIdentical();
  testBodyAccelLimitRejectsBadValues();

  printf("\n-- 機体座標の方向別の遅延補償 --\n");
  testBodyLatencyCompSplitsByHeading();
  testBodyLatencyCompDisabledIsIdentical();
  testBodyLatencyCompRejectsBadValues();
  testPredictPositionForPathFollowsBodyFrame();

  printf("\n%s (%d failure%s)\n", g_failures == 0 ? "PASS" : "FAIL", g_failures, g_failures == 1 ? "" : "s");
  return g_failures == 0 ? 0 : 1;
}
