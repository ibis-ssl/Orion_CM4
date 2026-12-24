// このファイルは robot_packet.h のバイトレイアウトが crane 側の正本から
// ドリフトしていないことを検査する責務を持つ。
//
// 正本: crane/crane_sender/include/crane_sender/robot_packet.h
// crane は本リポジトリの submodule ではないので CI から正本を直接読めない。
// 代わりにここへ「正本から算出した固定値」を埋め込み、機械検査する。
//
// 検査するもの:
//   1. byte 0..37 の全オフセット (static_assert)
//   2. RobotCommandSerializedV2 のサイズ (static_assert)
//   3. ControlMode / FlagAddress の数値 (static_assert)
//   4. ゴールデンベクタ: 既知のコマンドをシリアライズしたバイト列。
//      オフセットだけでなく量子化幅 (range 32.767 -> 約 1mm) と
//      「丸めず切り捨て」という crane と bit 一致すべき挙動を固定する。
//   5. mode 3 / mode 4 の CONTROL_MODE_ARGS union の往復
//   6. 範囲外クランプの挙動
//
// 失敗時は非ゼロ終了する。cm4/build.sh と CI から実行される。

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "config_packet.h"
#include "diag_packet.h"
#include "robot_command_ops.h"
#include "robot_packet.h"
#include "robot_feedback_packet.h"

// ---------------------------------------------------------------------------
// 1. バイトオフセット (crane 版 enum Address の数値)
// ---------------------------------------------------------------------------
static_assert(HEADER == 0, "HEADER");
static_assert(CHECK_COUNTER == 1, "CHECK_COUNTER");
static_assert(VISION_GLOBAL_X_HIGH == 2, "VISION_GLOBAL_X_HIGH");
static_assert(VISION_GLOBAL_X_LOW == 3, "VISION_GLOBAL_X_LOW");
static_assert(VISION_GLOBAL_Y_HIGH == 4, "VISION_GLOBAL_Y_HIGH");
static_assert(VISION_GLOBAL_Y_LOW == 5, "VISION_GLOBAL_Y_LOW");
static_assert(VISION_GLOBAL_THETA_HIGH == 6, "VISION_GLOBAL_THETA_HIGH");
static_assert(VISION_GLOBAL_THETA_LOW == 7, "VISION_GLOBAL_THETA_LOW");
static_assert(TARGET_GLOBAL_THETA_HIGH == 8, "TARGET_GLOBAL_THETA_HIGH");
static_assert(TARGET_GLOBAL_THETA_LOW == 9, "TARGET_GLOBAL_THETA_LOW");
static_assert(KICK_POWER == 10, "KICK_POWER");
static_assert(DRIBBLE_POWER == 11, "DRIBBLE_POWER");
// ここから下が 2026-09 に発覚した 2 バイトずれの発生箇所。
// 旧 CM4 版は ACCELERATION_LIMIT を持たず SPEED_LIMIT(12,13) / OMEGA_LIMIT(14,15) だった。
static_assert(ACCELERATION_LIMIT_HIGH == 12, "ACCELERATION_LIMIT_HIGH");
static_assert(ACCELERATION_LIMIT_LOW == 13, "ACCELERATION_LIMIT_LOW");
static_assert(LINEAR_VELOCITY_LIMIT_HIGH == 14, "LINEAR_VELOCITY_LIMIT_HIGH");
static_assert(LINEAR_VELOCITY_LIMIT_LOW == 15, "LINEAR_VELOCITY_LIMIT_LOW");
static_assert(ANGULAR_VELOCITY_LIMIT_HIGH == 16, "ANGULAR_VELOCITY_LIMIT_HIGH");
static_assert(ANGULAR_VELOCITY_LIMIT_LOW == 17, "ANGULAR_VELOCITY_LIMIT_LOW");
static_assert(LATENCY_TIME_MS_HIGH == 18, "LATENCY_TIME_MS_HIGH");
static_assert(LATENCY_TIME_MS_LOW == 19, "LATENCY_TIME_MS_LOW");
static_assert(ELAPSED_TIME_MS_SINCE_LAST_VISION_HIGH == 20, "ELAPSED_TIME_MS_SINCE_LAST_VISION_HIGH");
static_assert(ELAPSED_TIME_MS_SINCE_LAST_VISION_LOW == 21, "ELAPSED_TIME_MS_SINCE_LAST_VISION_LOW");
static_assert(FLAGS == 22, "FLAGS");
static_assert(CONTROL_MODE == 23, "CONTROL_MODE");
static_assert(CONTROL_MODE_ARGS == 24, "CONTROL_MODE_ARGS");
static_assert(MODE_ARGS_SIZE == 8, "MODE_ARGS_SIZE");
static_assert(TARGET_GLOBAL_POS_X_HIGH == 32, "TARGET_GLOBAL_POS_X_HIGH");
static_assert(TARGET_GLOBAL_POS_X_LOW == 33, "TARGET_GLOBAL_POS_X_LOW");
static_assert(TARGET_GLOBAL_POS_Y_HIGH == 34, "TARGET_GLOBAL_POS_Y_HIGH");
static_assert(TARGET_GLOBAL_POS_Y_LOW == 35, "TARGET_GLOBAL_POS_Y_LOW");
static_assert(TERMINAL_VELOCITY_HIGH == 36, "TERMINAL_VELOCITY_HIGH");
static_assert(TERMINAL_VELOCITY_LOW == 37, "TERMINAL_VELOCITY_LOW");

// ---------------------------------------------------------------------------
// 2. サイズ
// ---------------------------------------------------------------------------
static_assert(sizeof(RobotCommandSerializedV2) == 64, "RobotCommandSerializedV2 must be 64 bytes");

// --- Main共通feedbackパケット (robot_feedback_packet.h) ---
static_assert(sizeof(RobotFeedbackPacket) == 128, "feedback packet must be 128 bytes");
static_assert(offsetof(RobotFeedbackPacket, header) == 0, "feedback header offset");
static_assert(offsetof(RobotFeedbackPacketHeader, crc8) == 2, "feedback CRC offset");
static_assert(offsetof(RobotFeedbackPacket, tx_cycle_count) == 4, "feedback cycle offset");
static_assert(offsetof(RobotFeedbackPacket, current_error_id) == 5, "feedback error id offset");
static_assert(offsetof(RobotFeedbackPacket, current_error_info) == 7, "feedback error info offset");
static_assert(offsetof(RobotFeedbackPacket, current_error_value) == 9, "feedback error value offset");
static_assert(offsetof(RobotFeedbackPacket, imu_yaw_deg) == 13, "feedback yaw offset");
static_assert(offsetof(RobotFeedbackPacket, ball_detection) == 17, "feedback ball offset");
static_assert(offsetof(RobotFeedbackPacket, ball_detection_extra) == 19, "feedback ball extra offset");
static_assert(offsetof(RobotFeedbackPacket, diff_angle_deg) == 20, "feedback diff angle offset");
static_assert(offsetof(RobotFeedbackPacket, battery_voltage) == 24, "feedback battery offset");
static_assert(offsetof(RobotFeedbackPacket, kick_state_div10) == 28, "feedback kick offset");
static_assert(offsetof(RobotFeedbackPacket, temp_fet) == 29, "feedback FET temp offset");
static_assert(offsetof(RobotFeedbackPacket, temp_coil) == 30, "feedback coil temp offset");
static_assert(offsetof(RobotFeedbackPacket, capacitor_boost_voltage) == 32, "feedback capacitor offset");
static_assert(offsetof(RobotFeedbackPacket, mouse_odom_x) == 36, "feedback mouse odom x offset");
static_assert(offsetof(RobotFeedbackPacket, mouse_odom_y) == 40, "feedback mouse odom y offset");
static_assert(offsetof(RobotFeedbackPacket, mouse_global_vel_x) == 44, "feedback mouse vel x offset");
static_assert(offsetof(RobotFeedbackPacket, mouse_global_vel_y) == 48, "feedback mouse vel y offset");
static_assert(offsetof(RobotFeedbackPacket, mouse_quality) == 52, "feedback mouse quality offset");
static_assert(offsetof(RobotFeedbackPacket, motor_current_x10) == 56, "feedback motor current offset");
static_assert(offsetof(RobotFeedbackPacket, temp_motor) == 60, "feedback motor temp offset");
static_assert(offsetof(RobotFeedbackPacket, output_vel_x) == 64, "feedback output velocity x offset");
static_assert(offsetof(RobotFeedbackPacket, output_vel_y) == 68, "feedback output velocity y offset");
static_assert(offsetof(RobotFeedbackPacket, motor_feedback) == 72, "feedback motor offset");
static_assert(offsetof(RobotFeedbackPacket, local_odom_speed_mvf) == 88, "feedback local odom offset");
static_assert(offsetof(RobotFeedbackPacket, steering_angle) == 100, "feedback steering offset");
static_assert(offsetof(RobotFeedbackPacket, temp_steering_motor) == 108, "feedback steering temp offset");
static_assert(offsetof(RobotFeedbackPacket, vision_based_position_x) == 112, "feedback pos x offset");
static_assert(offsetof(RobotFeedbackPacket, vision_based_position_y) == 116, "feedback pos y offset");
static_assert(offsetof(RobotFeedbackPacket, global_odom_speed_x) == 120, "feedback global speed x offset");
static_assert(offsetof(RobotFeedbackPacket, global_odom_speed_y) == 124, "feedback global speed y offset");
static_assert(FEEDBACK_POS_X_OFFSET == 112, "decodeFeedbackPosition reads byte 112");
static_assert(FEEDBACK_POS_Y_OFFSET == 116, "decodeFeedbackPosition reads byte 116");
static_assert(TERMINAL_VELOCITY_LOW < 64, "packet fields must fit in 64 bytes");

static void check(bool ok, const char * name);

static void testFeedbackCrc(void)
{
  const uint8_t vector[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  check(feedbackCrc8(vector, sizeof(vector)) == 0xF4, "CRC-8/ATM check vector");
  uint8_t frame[FEEDBACK_PACKET_SIZE] = {};
  frame[0] = FEEDBACK_SYNC0;
  frame[1] = FEEDBACK_SYNC1;
  frame[3] = 0x12;
  const float x = 1.25f;
  const float y = -0.5f;
  memcpy(frame + FEEDBACK_POS_X_OFFSET, &x, sizeof(x));
  memcpy(frame + FEEDBACK_POS_Y_OFFSET, &y, sizeof(y));
  frame[2] = feedbackCrc8(frame + 3, FEEDBACK_PACKET_SIZE - 3);
  float pos[2] = {};
  check(decodeFeedbackPosition(frame, sizeof(frame), pos), "feedback CRC valid");
  check(pos[0] == x && pos[1] == y, "feedback position after CRC");
  frame[1] = 0xEC;
  check(!isFeedbackPacketValid(frame, sizeof(frame)), "unknown feedback sync rejected");
  frame[1] = 0xEB;
  check(decodeFeedbackPosition(frame, sizeof(frame), pos), "4WS feedback same CRC");
  frame[112] ^= 1;
  check(!decodeFeedbackPosition(frame, sizeof(frame), pos), "feedback payload corruption rejected");
  frame[112] ^= 1;
  frame[2] ^= 1;
  check(!isFeedbackPacketValid(frame, sizeof(frame)), "feedback CRC corruption rejected");
  frame[2] ^= 1;
}

// ---------------------------------------------------------------------------
// 3. ControlMode / FlagAddress
// ---------------------------------------------------------------------------
static_assert(POLAR_VELOCITY_TARGET_MODE == 3, "mode 3 = CM4/cm4_sim -> G474/simulator-cli");
static_assert(POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE == 4, "mode 4 = crane -> CM4/cm4_sim");
static_assert(IS_VISION_AVAILABLE == 0, "FLAGS bit0");
static_assert(ENABLE_CHIP == 1, "FLAGS bit1");
static_assert(STOP_EMERGENCY == 3, "FLAGS bit3");

// ---------------------------------------------------------------------------
// テストハーネス (リポジトリにテストフレームワークが無いので素の assert + 終了コード)
// ---------------------------------------------------------------------------
static int g_failures = 0;

static void check(bool ok, const char * name)
{
  if (!ok) {
    printf("[FAIL] %s\n", name);
    g_failures++;
  } else {
    printf("[ok]   %s\n", name);
  }
}

static void checkClose(float actual, float expected, float tol, const char * name)
{
  const bool ok = fabsf(actual - expected) <= tol;
  if (!ok) {
    printf("[FAIL] %s: actual %.6f expected %.6f (tol %.6f)\n", name, actual, expected, tol);
    g_failures++;
  } else {
    printf("[ok]   %s (%.6f)\n", name, actual);
  }
}

static void checkBytes(const uint8_t * actual, const uint8_t * expected, int n, const char * name)
{
  if (memcmp(actual, expected, n) == 0) {
    printf("[ok]   %s\n", name);
    return;
  }
  printf("[FAIL] %s\n", name);
  for (int i = 0; i < n; i++) {
    if (actual[i] != expected[i]) {
      printf("       byte %2d: actual 0x%02X expected 0x%02X\n", i, actual[i], expected[i]);
    }
  }
  g_failures++;
}

// ---------------------------------------------------------------------------
// 4. ゴールデンベクタ
//
// 期待値は crane 版 convertFloatToTwoByte の式
//   u = (uint16_t)(32767.f * (float)(val / range) + 32767.f)   ※丸めなし・切り捨て
// を float32 で厳密に評価して算出した。crane のヘッダを読んで生成したのではなく、
// 式から独立に計算した値なので、実装のコピーではなく検査になっている。
// ---------------------------------------------------------------------------
static RobotCommandV2 makeGoldenCommand(void)
{
  RobotCommandV2 c;
  memset(&c, 0, sizeof(c));
  c.header = 0xFE;
  c.check_counter = 123;
  c.vision_global_pos[0] = 1.5f;
  c.vision_global_pos[1] = -2.25f;
  c.vision_global_theta = 0.75f;
  c.is_vision_available = true;
  c.target_global_theta = -1.25f;
  c.kick_power = 0.5f;
  c.dribble_power = 0.25f;
  c.enable_chip = true;
  c.stop_emergency = false;
  c.acceleration_limit = 4.0f;
  c.linear_velocity_limit = 3.0f;
  c.angular_velocity_limit = 5.0f;
  c.latency_time_ms = 100;
  c.elapsed_time_ms_since_last_vision = 33;
  c.target_global_pos[0] = 2.0f;
  c.target_global_pos[1] = -1.0f;
  c.terminal_velocity = 0.5f;
  return c;
}

static const uint8_t kGoldenMode4[38] = {
  0xFE, 0x7B, 0x85, 0xDB, 0x77, 0x35, 0x9E, 0x8D,  // 0..7
  0x4D, 0x11, 0x0A, 0x05, 0x8F, 0x9F, 0x8B, 0xB7,  // 8..15
  0x93, 0x87, 0x00, 0x64, 0x00, 0x21, 0x03, 0x04,  // 16..23
  0x81, 0x8F, 0x7E, 0xD3, 0x00, 0x00, 0x00, 0x00,  // 24..31
  0x87, 0xCF, 0x7C, 0x17, 0x81, 0xF3,              // 32..37
};

// mode 3 は CONTROL_MODE と CONTROL_MODE_ARGS だけが mode 4 と異なる。
static const uint8_t kGoldenMode3ControlMode = 0x03;
static const uint8_t kGoldenMode3Args[4] = {0x86, 0xD5, 0x76, 0x3B};

static void testGoldenMode4(void)
{
  RobotCommandV2 c = makeGoldenCommand();
  c.control_mode = POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE;
  c.mode_args.position_target.terminal_velocity_x = 0.4f;
  c.mode_args.position_target.terminal_velocity_y = -0.3f;

  RobotCommandSerializedV2 s;
  memset(&s, 0, sizeof(s));  // serialize は 28..31 / 38..63 を書かない
  RobotCommandSerializedV2_serialize(&s, &c);
  checkBytes(s.data, kGoldenMode4, 38, "golden vector: mode 4 byte 0..37");

  RobotCommandV2 back = RobotCommandSerializedV2_deserialize(&s);
  check(back.header == 0xFE, "mode4 roundtrip: header");
  check(back.check_counter == 123, "mode4 roundtrip: check_counter");
  check(back.control_mode == POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE, "mode4 roundtrip: control_mode");
  check(back.is_vision_available && back.enable_chip && !back.stop_emergency, "mode4 roundtrip: flags");
  check(back.latency_time_ms == 100, "mode4 roundtrip: latency_time_ms");
  check(back.elapsed_time_ms_since_last_vision == 33, "mode4 roundtrip: elapsed_time_ms");
  // 量子化幅は range 32.767 で 2*32.767/65534 ≒ 1.0mm。角度は 2*PI/65534 ≒ 0.0001rad。
  checkClose(back.vision_global_pos[0], 1.5f, 1e-3f, "mode4 roundtrip: vision_global_pos[0]");
  checkClose(back.vision_global_pos[1], -2.25f, 1e-3f, "mode4 roundtrip: vision_global_pos[1]");
  checkClose(back.vision_global_theta, 0.75f, 1e-3f, "mode4 roundtrip: vision_global_theta");
  checkClose(back.target_global_theta, -1.25f, 1e-3f, "mode4 roundtrip: target_global_theta");
  checkClose(back.kick_power, 0.5f, 1e-6f, "mode4 roundtrip: kick_power");
  checkClose(back.dribble_power, 0.25f, 1e-6f, "mode4 roundtrip: dribble_power");
  checkClose(back.acceleration_limit, 4.0f, 1e-3f, "mode4 roundtrip: acceleration_limit");
  checkClose(back.linear_velocity_limit, 3.0f, 1e-3f, "mode4 roundtrip: linear_velocity_limit");
  checkClose(back.angular_velocity_limit, 5.0f, 1e-3f, "mode4 roundtrip: angular_velocity_limit");
  checkClose(back.target_global_pos[0], 2.0f, 1e-3f, "mode4 roundtrip: target_global_pos[0]");
  checkClose(back.target_global_pos[1], -1.0f, 1e-3f, "mode4 roundtrip: target_global_pos[1]");
  checkClose(back.terminal_velocity, 0.5f, 1e-3f, "mode4 roundtrip: terminal_velocity");
  checkClose(back.mode_args.position_target.terminal_velocity_x, 0.4f, 1e-3f, "mode4 roundtrip: terminal_velocity_x");
  checkClose(back.mode_args.position_target.terminal_velocity_y, -0.3f, 1e-3f, "mode4 roundtrip: terminal_velocity_y");
}

static void testGoldenMode3(void)
{
  RobotCommandV2 c = makeGoldenCommand();
  c.control_mode = POLAR_VELOCITY_TARGET_MODE;
  c.mode_args.polar_velocity.target_global_velocity_r = 1.75f;
  c.mode_args.polar_velocity.target_global_velocity_theta = -2.5f;

  RobotCommandSerializedV2 s;
  memset(&s, 0, sizeof(s));
  RobotCommandSerializedV2_serialize(&s, &c);

  // mode 3 と mode 4 の差は CONTROL_MODE と CONTROL_MODE_ARGS(24..27) だけであること。
  uint8_t expected[38];
  memcpy(expected, kGoldenMode4, sizeof(expected));
  expected[CONTROL_MODE] = kGoldenMode3ControlMode;
  memcpy(&expected[CONTROL_MODE_ARGS], kGoldenMode3Args, sizeof(kGoldenMode3Args));
  checkBytes(s.data, expected, 38, "golden vector: mode 3 byte 0..37");

  RobotCommandV2 back = RobotCommandSerializedV2_deserialize(&s);
  check(back.control_mode == POLAR_VELOCITY_TARGET_MODE, "mode3 roundtrip: control_mode");
  checkClose(back.mode_args.polar_velocity.target_global_velocity_r, 1.75f, 1e-3f, "mode3 roundtrip: velocity_r");
  checkClose(back.mode_args.polar_velocity.target_global_velocity_theta, -2.5f, 1e-3f, "mode3 roundtrip: velocity_theta");
}

// ---------------------------------------------------------------------------
// 5. union の取り違え検出
// mode 4 のパケットを mode 3 として復号すると terminal_velocity_x/y が r/theta として
// 読まれて無言で暴走する。deserialize が CONTROL_MODE を見ていることを固定する。
// ---------------------------------------------------------------------------
static void testModeArgsUnion(void)
{
  RobotCommandV2 c = makeGoldenCommand();
  c.control_mode = POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE;
  c.mode_args.position_target.terminal_velocity_x = 0.4f;
  c.mode_args.position_target.terminal_velocity_y = -0.3f;
  RobotCommandSerializedV2 s;
  memset(&s, 0, sizeof(s));
  RobotCommandSerializedV2_serialize(&s, &c);

  // CONTROL_MODE を 3 に書き換えると、同じバイトが r/theta として読まれる。
  // これは「mode を見ずに復号すると何が起きるか」の実証であり、
  // deserialize が mode 依存であることの裏返しの確認。
  s.data[CONTROL_MODE] = POLAR_VELOCITY_TARGET_MODE;
  RobotCommandV2 wrong = RobotCommandSerializedV2_deserialize(&s);
  checkClose(wrong.mode_args.polar_velocity.target_global_velocity_r, 0.4f, 1e-3f, "union: mode4 args read as mode3 r (誤復号の実証)");

  // 未知の mode では mode_args をゼロにして返すこと (crane 版との意図的差分 2)
  s.data[CONTROL_MODE] = 99;
  RobotCommandV2 unknown = RobotCommandSerializedV2_deserialize(&s);
  check(unknown.mode_args.polar_velocity.target_global_velocity_r == 0.0f, "union: unknown mode -> args zeroed (r)");
  check(unknown.mode_args.polar_velocity.target_global_velocity_theta == 0.0f, "union: unknown mode -> args zeroed (theta)");
}

// ---------------------------------------------------------------------------
// 6. クランプ挙動
// crane は範囲外で std::cout 警告を出すが CM4 はカウンタで数えるだけ。
// クランプそのものが残っていることを固定する。
// ---------------------------------------------------------------------------
static void testClamp(void)
{
  const uint32_t before = *robotPacketClampCount();

  TwoByte over = convertFloatToTwoByte(40.0f, 32.767f);
  check(over.high == 0xFF && over.low == 0xFE, "clamp: +40 -> 0xFFFE (range と同値、0xFFFF ではない)");

  TwoByte under = convertFloatToTwoByte(-40.0f, 32.767f);
  check(under.high == 0x00 && under.low == 0x00, "clamp: -40 -> 0x0000");

  TwoByte zero = convertFloatToTwoByte(0.0f, 32.767f);
  check(zero.high == 0x7F && zero.low == 0xFF, "encode: 0.0 -> 0x7FFF");

  check(*robotPacketClampCount() == before + 2, "clamp: カウンタが 2 増える");

  // 切り捨て (丸めない) こと: roundf() を入れると値が 1 ずれるケース
  checkClose(convertTwoByteToFloat(0xFF, 0xFE, 32.767f), 32.767f, 1e-3f, "decode: 0xFFFE -> +range");
  checkClose(convertTwoByteToFloat(0x00, 0x00, 32.767f), -32.767f, 1e-3f, "decode: 0x0000 -> -range");
}

// ---------------------------------------------------------------------------
// 7. uint16 生値フィールドが float 経路を通っていないこと
// ---------------------------------------------------------------------------
static void testUInt16Fields(void)
{
  RobotCommandV2 c = makeGoldenCommand();
  c.control_mode = POLAR_VELOCITY_TARGET_MODE;
  c.latency_time_ms = 0xABCD;
  c.elapsed_time_ms_since_last_vision = 0x1234;
  RobotCommandSerializedV2 s;
  memset(&s, 0, sizeof(s));
  RobotCommandSerializedV2_serialize(&s, &c);
  check(s.data[LATENCY_TIME_MS_HIGH] == 0xAB && s.data[LATENCY_TIME_MS_LOW] == 0xCD, "uint16: latency_time_ms は生値 big-endian");
  check(s.data[ELAPSED_TIME_MS_SINCE_LAST_VISION_HIGH] == 0x12 && s.data[ELAPSED_TIME_MS_SINCE_LAST_VISION_LOW] == 0x34, "uint16: elapsed_time_ms は生値 big-endian");
  RobotCommandV2 back = RobotCommandSerializedV2_deserialize(&s);
  check(back.latency_time_ms == 0xABCD, "uint16: latency_time_ms roundtrip");
  check(back.elapsed_time_ms_since_last_vision == 0x1234, "uint16: elapsed_time_ms roundtrip");
}

void testCommandAgeIsAddedToElapsed()
{
  check(visionElapsedWithCommandAge(33, 0) == 33, "command age: 届いた直後は受けた値のまま");
  check(visionElapsedWithCommandAge(200, 90) == 290, "command age: 加算する");
  check(visionElapsedWithCommandAge(65500, 1000) == 65535, "command age: 巻き戻らずに最大値で止まる");
  check(visionElapsedWithCommandAge(65535, 1) == 65535, "command age: 最大値のまま");
  check(visionElapsedForStaleCommand(14, 114, 100) == 114, "stale command: 減速中は足した値のまま");
  check(visionElapsedForStaleCommand(14, 1042, 100) == 380, "stale command: LATENCY と合わせて 500 ms の手前で止める");
  check(visionElapsedForStaleCommand(700, 1042, 100) == 700, "stale command: 元から途絶ならそのまま伝える");
  check(visionElapsedForStaleCommand(14, 1042, 65535) == 14, "stale command: LATENCY が大きすぎても壊れない");
  {
    PositionResync resync;
    resync.onFeedback(0, 0);
    check(resync.waiting, "resync: 新しい指令を送る前の feedback では解除しない");
    resync.onFreshCommandSent(198, 1000);
    resync.onFreshCommandSent(3, 1010);
    resync.onFeedback(190, 3);
    check(resync.waiting, "resync: 再開前の番号では解除しない");
    resync.onFeedback(2, 3);
    check(!resync.waiting, "resync: 番号が一巡しても再開後の番号で解除する");
    resync.onCommandStale();
    resync.onFreshCommandSent(10, 2000);
    resync.onFreshCommandSent(150, 2101);
    resync.onFeedback(20, 150);
    check(resync.waiting, "resync: 返事が無いまま古くなった起点は取り直す");
    resync.onFreshCommandSent(5, 2202);
    resync.onFeedback(20, 90);
    check(resync.waiting, "resync: 変わらない返事は、番号が一巡して範囲に入っても受け付けない");
    resync.onFeedback(30, 90);
    check(!resync.waiting, "resync: 返事が進めば解除する");
  }
  uint8_t cmd[64] = {};
  writeVisionElapsed(cmd, 290);
  check(cmd[ELAPSED_TIME_MS_SINCE_LAST_VISION_HIGH] == 1 && cmd[ELAPSED_TIME_MS_SINCE_LAST_VISION_LOW] == 34, "command age: big-endian で書く");
}

// --dump-offsets: Python テストが読むオフセット表を出力する。
//
// C++ 側は static_assert でレイアウトを固定しているが、Python テスト
// (packet_codec.py) が独自に持つ表は誰も検査していなかった。ここから出力させて
// test_packet_codec.py が突き合わせることで、Python 側も同じ保護下に入る。
void testConfigPacketV3AndV2()
{
  orion::PositionControllerConfig cfg;
  const int ids[] = {0, 3};

  // v3 (40B) 受理
  uint8_t v3[orion::kConfigPacketSizeV3] = {};
  memcpy(v3, "OC4C", 4);
  v3[4] = orion::kConfigPacketVersionV3;
  v3[5] = 3;
  auto write_f32 = [](uint8_t * dst, float f) { memcpy(dst, &f, sizeof(f)); };
  write_f32(&v3[8], 4.5f);
  write_f32(&v3[12], 5.0f);
  write_f32(&v3[16], 0.02f);
  write_f32(&v3[20], 0.1f);
  write_f32(&v3[24], 0.05f);
  write_f32(&v3[28], 2.5f);
  write_f32(&v3[32], 3.2f);
  write_f32(&v3[36], 0.45f);
  check(orion::decodeConfigPacket(v3, sizeof(v3), ids, 2, &cfg) == orion::ConfigPacketStatus::Applied, "config v3 accepted");
  check(fabsf(cfg.lateral_acceleration - 2.5f) < 1e-6f, "config v3 lateral_acceleration");
  check(fabsf(cfg.path_deceleration - 3.2f) < 1e-6f, "config v3 path_deceleration");
  check(fabsf(cfg.lookahead_distance - 0.45f) < 1e-6f, "config v3 lookahead_distance");

  // v2 (28B) を受けても追加 3 項目は変わらない
  uint8_t v2[orion::kConfigPacketSize] = {};
  memcpy(v2, "OC4C", 4);
  v2[4] = orion::kConfigPacketVersion;
  v2[5] = 0xFF;
  write_f32(&v2[8], 2.0f);
  write_f32(&v2[12], 3.0f);
  write_f32(&v2[16], 0.01f);
  write_f32(&v2[20], 0.0f);
  write_f32(&v2[24], 0.0f);
  check(orion::decodeConfigPacket(v2, sizeof(v2), ids, 2, &cfg) == orion::ConfigPacketStatus::Applied, "config v2 accepted");
  check(fabsf(cfg.lateral_acceleration - 2.5f) < 1e-6f, "config v2 keeps lateral_acceleration");
  check(fabsf(cfg.path_deceleration - 3.2f) < 1e-6f, "config v2 keeps path_deceleration");
  check(fabsf(cfg.lookahead_distance - 0.45f) < 1e-6f, "config v2 keeps lookahead_distance");

  // v3 で追加項目が範囲外なら全体が拒否され、既存値も変わらない
  write_f32(&v3[28], 0.05f);  // < 0.1
  check(orion::decodeConfigPacket(v3, sizeof(v3), ids, 2, &cfg) == orion::ConfigPacketStatus::OutOfRange, "config v3 out of range rejected");
  check(fabsf(cfg.position_gain - 2.0f) < 1e-6f, "config v3 reject keeps kp");

  // サイズとバージョンの不一致
  check(orion::decodeConfigPacket(v3, 28, ids, 2, &cfg) == orion::ConfigPacketStatus::WrongSize, "config v3 with 28B rejected");
}

void testSequenceAndSanitize()
{
  SequenceTracker tr;
  uint8_t cmd[64] = {};
  cmd[FLAGS] = (1u << kFlagSequenceValidBit);
  cmd[kTxSequenceOffset] = 0x00;
  cmd[kTxSequenceOffset + 1] = 0x0A;  // 10
  updateSequenceTracker(&tr, cmd);
  check(tr.has_base && tr.lost_count == 0, "seq initial no loss");

  // 13 -> 2 個欠落
  cmd[kTxSequenceOffset + 1] = 13;
  updateSequenceTracker(&tr, cmd);
  check(tr.lost_count == 2 && tr.last_seq == 13, "seq lost 2");

  // 12 -> 1 個後戻り (順序入れ替わり): 数えず基準不変
  cmd[kTxSequenceOffset + 1] = 12;
  updateSequenceTracker(&tr, cmd);
  check(tr.lost_count == 2 && tr.last_seq == 13, "seq out of order ignored");

  // 3000 -> 再起動扱い: 数えず基準更新
  cmd[kTxSequenceOffset] = (3000 >> 8) & 0xFF;
  cmd[kTxSequenceOffset + 1] = 3000 & 0xFF;
  updateSequenceTracker(&tr, cmd);
  check(tr.lost_count == 2 && tr.last_seq == 3000, "seq restart resets base");

  // SEQUENCE_VALID=0 -> 基準リセット、次の SEQUENCE_VALID=1 は数えない
  cmd[FLAGS] = 0;
  updateSequenceTracker(&tr, cmd);
  check(!tr.has_base && tr.last_valid_seq == 0, "seq invalid resets");

  // sanitizeOutgoingCommand: mode 4 で byte 38..60 と 61..62 がクリアされる
  uint8_t m4[64] = {};
  m4[CONTROL_MODE] = POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE;
  m4[FLAGS] = (1u << kFlagPathValidBit) | (1u << kFlagSequenceValidBit) | (1u << IS_VISION_AVAILABLE);
  m4[38] = 0x42;
  m4[60] = 0x99;
  m4[61] = 0x12;
  m4[62] = 0x34;
  sanitizeOutgoingCommand(m4, POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE, m4[FLAGS]);
  check(m4[FLAGS] == (1u << IS_VISION_AVAILABLE), "sanitize clears bit 6 and 7");
  check(m4[38] == 0 && m4[60] == 0 && m4[61] == 0 && m4[62] == 0, "sanitize zeros mode4 path and seq");

  // mode 5 で bit 6 が立っていても byte 38..39 を消さない
  uint8_t m5[64] = {};
  m5[CONTROL_MODE] = 5;
  m5[FLAGS] = (1u << kFlagPathValidBit) | (1u << kFlagSequenceValidBit);
  m5[38] = 0xAB;
  m5[39] = 0xCD;
  m5[61] = 0x12;
  m5[62] = 0x34;
  sanitizeOutgoingCommand(m5, 5, m5[FLAGS]);
  check(m5[FLAGS] == 0, "sanitize mode5 clears bit 6 and 7");
  check(m5[38] == 0xAB && m5[39] == 0xCD, "sanitize mode5 preserves byte 38..39");
  check(m5[61] == 0 && m5[62] == 0, "sanitize mode5 zeros seq");
}

void testDiagPacketLayout()
{
  orion::DiagSnapshot s;
  s.reason = 1;
  s.flags = (1u << orion::kDiagFlagBuildDirty) | (1u << orion::kDiagFlagPathRejected);
  s.control_mode = 4;
  s.uptime_ms = 0x12345678u;
  s.build_id[0] = 0xDE;
  s.build_id[1] = 0xAD;
  s.build_id[2] = 0xBE;
  s.build_id[3] = 0xEF;
  s.command_sequence = 42;
  s.config.lateral_acceleration = 2.25f;
  s.config.path_deceleration = 1.75f;
  s.config.lookahead_distance = 0.35f;

  uint8_t buf[orion::kDiagPacketSize];
  orion::encodeDiagPacket(s, buf);
  check(buf[0] == 1 && buf[1] == 1 && buf[2] == s.flags && buf[3] == 4, "diag header bytes");
  check(buf[4] == 0x78 && buf[5] == 0x56 && buf[6] == 0x34 && buf[7] == 0x12, "diag uptime_ms LE");
  check(buf[8] == 0xDE && buf[11] == 0xEF, "diag build_id order");
  check(buf[16] == 42 && buf[17] == 0, "diag command_sequence LE");
  float la = 0.f;
  memcpy(&la, &buf[88], 4);
  check(fabsf(la - 2.25f) < 1e-6f, "diag lateral_acceleration");
}

void dumpOffsets(void)
{
  printf("CMD_SIZE=%d\n", (int)sizeof(RobotCommandSerializedV2));
  printf("CHECK_COUNTER=%d\n", CHECK_COUNTER);
  printf("VISION_GLOBAL_X_HIGH=%d\n", VISION_GLOBAL_X_HIGH);
  printf("VISION_GLOBAL_Y_HIGH=%d\n", VISION_GLOBAL_Y_HIGH);
  printf("VISION_GLOBAL_THETA_HIGH=%d\n", VISION_GLOBAL_THETA_HIGH);
  printf("TARGET_GLOBAL_THETA_HIGH=%d\n", TARGET_GLOBAL_THETA_HIGH);
  printf("KICK_POWER=%d\n", KICK_POWER);
  printf("DRIBBLE_POWER=%d\n", DRIBBLE_POWER);
  printf("ACCELERATION_LIMIT_HIGH=%d\n", ACCELERATION_LIMIT_HIGH);
  printf("LINEAR_VELOCITY_LIMIT_HIGH=%d\n", LINEAR_VELOCITY_LIMIT_HIGH);
  printf("ANGULAR_VELOCITY_LIMIT_HIGH=%d\n", ANGULAR_VELOCITY_LIMIT_HIGH);
  printf("LATENCY_TIME_MS_HIGH=%d\n", LATENCY_TIME_MS_HIGH);
  printf("ELAPSED_TIME_MS_SINCE_LAST_VISION_HIGH=%d\n", ELAPSED_TIME_MS_SINCE_LAST_VISION_HIGH);
  printf("FLAGS=%d\n", FLAGS);
  printf("CONTROL_MODE=%d\n", CONTROL_MODE);
  printf("CONTROL_MODE_ARGS=%d\n", CONTROL_MODE_ARGS);
  printf("TARGET_GLOBAL_POS_X_HIGH=%d\n", TARGET_GLOBAL_POS_X_HIGH);
  printf("TARGET_GLOBAL_POS_Y_HIGH=%d\n", TARGET_GLOBAL_POS_Y_HIGH);
  printf("TERMINAL_VELOCITY_HIGH=%d\n", TERMINAL_VELOCITY_HIGH);
  printf("IS_VISION_AVAILABLE_BIT=%d\n", IS_VISION_AVAILABLE);
  printf("ENABLE_CHIP_BIT=%d\n", ENABLE_CHIP);
  printf("STOP_EMERGENCY_BIT=%d\n", STOP_EMERGENCY);
  printf("MODE_POLAR_VELOCITY=%d\n", POLAR_VELOCITY_TARGET_MODE);
  printf("MODE_POSITION_TARGET=%d\n", POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE);
  printf("FEEDBACK_SIZE=%d\n", FEEDBACK_PACKET_SIZE);
  printf("FEEDBACK_POS_X_OFFSET=%d\n", (int)FEEDBACK_POS_X_OFFSET);
  printf("FEEDBACK_POS_Y_OFFSET=%d\n", (int)FEEDBACK_POS_Y_OFFSET);
  // 位置制御の設定パケット (config_packet.h)。crane との取り決めなので、
  // Python 側の組み立てがずれたら気付けるようにここへ出す。
  printf("CONFIG_PACKET_SIZE=%d\n", (int)orion::kConfigPacketSize);
  printf("CONFIG_PACKET_VERSION=%d\n", (int)orion::kConfigPacketVersion);
  printf("CONFIG_PACKET_SIZE_V3=%d\n", (int)orion::kConfigPacketSizeV3);
  printf("CONFIG_PACKET_VERSION_V3=%d\n", (int)orion::kConfigPacketVersionV3);
  printf("CONFIG_BROADCAST_ID=%d\n", (int)orion::kConfigPacketBroadcastId);
  printf("PATH_VALID_BIT=%d\n", (int)kFlagPathValidBit);
  printf("SEQUENCE_VALID_BIT=%d\n", (int)kFlagSequenceValidBit);
  printf("DIAG_PACKET_SIZE=%d\n", (int)orion::kDiagPacketSize);
  printf("DIAG_PACKET_VERSION=%d\n", (int)orion::kDiagPacketVersion);
  printf("DIAG_PORT_BASE=%d\n", (int)orion::kDiagPortBase);
}

int main(int argc, char * argv[])
{
  if (argc > 1 && strcmp(argv[1], "--dump-offsets") == 0) {
    dumpOffsets();
    return 0;
  }
  printf("robot_packet.h layout test (SSOT: crane/crane_sender/include/crane_sender/robot_packet.h)\n\n");
  testGoldenMode4();
  testGoldenMode3();
  testModeArgsUnion();
  testClamp();
  testUInt16Fields();
  testCommandAgeIsAddedToElapsed();
  testFeedbackCrc();
  testConfigPacketV3AndV2();
  testSequenceAndSanitize();
  testDiagPacketLayout();
  printf("\n%s (%d failure%s)\n", g_failures == 0 ? "PASS" : "FAIL", g_failures, g_failures == 1 ? "" : "s");
  return g_failures == 0 ? 0 : 1;
}
