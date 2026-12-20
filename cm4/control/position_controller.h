// このファイルは位置制御ループ（位置指令 -> 速度指令）の制御則と、
// crane / G474 feedback の途絶に対する安全停止判定を定義する責務を持つ。
//
// 【最重要の制約】transport 非依存であること。
// UART・UDP・boost::asio・ROS への依存を一切持ってはならない。
// 実機バイナリ (cm4/bridge/forward_ai_cmd_v2.cpp) とシミュレータ用バイナリ
// (cm4/bridge/cm4_sim.cpp) が「同一の翻訳単位」を使うことが、実機とシミュレータの
// 挙動が一致することの唯一の保証になる。ここに socket や fd が入り込んだ瞬間、
// シミュレータ用に第二の制御経路を書く羽目になり、この設計が防ごうとしている
// 重複そのものが再発する。
//
// 制御則は PID である。既定ゲインは position_gain = 2.0, deceleration = 3.0。
// 既定値 (ki = kd = 0) では従来の P 制御へ縮退する。

#ifndef ORION_CM4__CONTROL__POSITION_CONTROLLER_H_
#define ORION_CM4__CONTROL__POSITION_CONTROLLER_H_

#include <stdint.h>

namespace orion
{

struct PositionControllerConfig
{
  // crane の position_control.kp と一致させること (crane.launch.xml)
  float position_gain = 2.0f;
  // 積分ゲイン [1/s^2]。既定 0 (P制御)。
  float integral_gain = 0.0f;
  // 微分ゲイン [無次元] (微分先行形)。既定 0 (P制御)。
  float derivative_gain = 0.0f;
  // I 項単独の速度上限 [m/s]
  float integral_velocity_limit = 0.5f;
  // crane の position_control.deceleration と一致させること [m/s^2]
  float deceleration = 3.0f;
  // 目標位置の許容誤差 [m]。crane では PositionTargetMode.position_tolerance として
  // プランナが決めるが65バイトの指令には載らないのでCM4側の設定値にする。
  float position_tolerance = 0.01f;
  // 経路追従・設定パケット v3 の拡張項目（v2 受信時は現在値を維持する）。
  float lateral_acceleration = 1.3f;  // [m/s^2] (0.1..10.0)
  float path_deceleration = 1.2f;     // [m/s^2] (0.1..20.0)
  float lookahead_distance = 0.3f;    // [m]     (0.05..1.0)
  // crane からのパケットが途絶してから速度指令をゼロにするまで [ms]。
  //
  // 新構成では check_counter を CM4 が採番するため、G474 の connected_ai は
  // crane の生存を意味しなくなる。crane 断の安全停止はここで明示的に行う。
  uint32_t command_timeout_ms = 100;
  // G474 feedback が途絶してから速度指令をゼロにするまで [ms]。
  // feedback は位置制御ループ内で唯一の位置信号なので、途絶したら止めるしかない。
  uint32_t feedback_timeout_ms = 100;
  // crane の vision がこのロボットを最後に捉えてからの許容経過時間 [ms]。
  //
  // これは実機ファームウェアの定数と一致させるための値であって、調整パラメータでは
  // ない。G474 の state_func.c:314 が `> 500` で止めるので 500 にしてある。
  // CLI オプションを生やしていないのは、実機と食い違った値を現地で設定できて
  // しまうと「CM4 は走らせているのに G474 は止めている」状態を作れるからである。
  uint32_t vision_age_limit_ms = 500;
  // 速度指令から実際の位置に反映されるまでの遅れ [s]。0 で無効（既定。従来と同じ出力になる）。
  //
  // 位置 current_pos は G474 が Vision の遅れ分の odom 移動量を足した外挿値で、指令への応答は
  // 速いが、指令から実速度が追従し終わるまでの遅れ（Main の加減速ランプ・UART・路面）は残る。
  // この遅れの間に出した速度指令の移動量を現在位置へ足した予測位置で、P 項と制動エンベロープを
  // 計算する。到達判定と積分は実位置のまま。許容範囲は 0..kMaxLatencyCompS。
  float latency_comp_s = 0.0f;
  // 経路追従中（入力に経路方向があるとき）の、経路に直交する方向の設定。
  // 直交方向は応答が遅く（8番機の実測で経路方向より約 100 ms 遅い）、同じ値では補償しきれない。
  // 直交方向の遅れ [s]。負（既定）で latency_comp_s と同じ。
  float latency_comp_cross_s = -1.0f;
  // 直交方向の P ゲイン。0 以下（既定）で position_gain と同じ。
  float position_gain_cross = 0.0f;
  // 機体座標の速度の写像 M（実際に進む速度 = M · 指令した速度、行優先 m00 m01 m10 m11）の逆行列。
  // 重心の偏りなどで、指令した方向と実際に進む方向が機体の向きに対して違う機体の補正に使う。
  // body_map_enabled が false（既定）なら何もしない。設定は setBodyVelocityMap() で行う。
  bool body_map_enabled = false;
  float body_map_inv[4] = {1.f, 0.f, 0.f, 1.f};
  // 機体座標の方向別の加速度の上限 [m/s^2]（x+（前）、x−（後）、y+（左）、y−（右））。有効なとき、
  // 出力する速度指令の変化を機体座標の楕円（成分の符号で半径が変わる）に収める。ロボットが実際に出せる
  // 加速度（8番機では前後方向より左右方向が小さい）を超える指令で、加速度が飽和して指令方向と実際の
  // 加速方向がずれるのを避けるため。機体の向きが無いときは何もしない。setBodyAccelLimit() で設定する。
  // 機体座標の方向別の遅延補償 [s]（前後方向、左右方向）。機体の左右方向は応答が前後方向より遅い
  // （8番機の実測で約 80〜90 ms）。有効で機体の向きがあるとき、予測位置の遅れの積分窓を機体座標で分ける。
  // 経路座標の分離（latency_comp_cross_s）より優先する。setBodyLatencyComp() で設定する。
  bool latency_comp_body_enabled = false;
  float latency_comp_body_s[2] = {0.f, 0.f};
  bool accel_limit_enabled = false;
  // 経路追従で、通過してよい頂点の速度の上限 v_i を、頂点の tolerance の円に入る時点で満たすように制動する
  // （制動曲線の距離から tolerance を引く）。区間の切り替えは tolerance の円に入った時点で起きるので、
  // 頂点そのものに v_i を課すと、曲がり始めの速度が sqrt(v_i^2 + 2·a_p·tolerance) まで上がり、
  // 遅れの間に角の外へ膨らむ。既定は無効（従来どおり）。
  bool path_corner_brake_at_tolerance = false;
  // 経路追従の射影と制動の予測位置にも、機体座標の遅延補償（latency_comp_body_s）を使う。無効（既定）なら
  // 一律の latency_comp_s。8番機（前後 100・左右 220 ms）の向き 90° の直線 x で、有効にすると行き過ぎは減るが
  // 5 cm 収束が 0.99 → 1.23 s に遅くなった（左右 220 ms は経路側が一律 100 ms のときに合わせた値）。
  bool path_predict_body = false;
  // 経路追従の制動曲線（頂点・終点の速度の上限）に入れる応答の遅れ [s]（0..0.5）。
  // 予測位置（latency_comp_s）では補えない、指令の減速から実際の減速までの遅れを見込む。
  // 遅れの間は今の速度のまま進むとして v·τ + (v² − v_j²)/(2a) ≤ d を満たす v を上限にする
  // （頂点の速度 v_j は下回らない）。0（既定）なら従来の sqrt(v_j² + 2·a·d)。
  float path_brake_lag_s = 0.f;
  float accel_limit[4] = {1e9f, 1e9f, 1e9f, 1e9f};
};

// 機体座標の方向別の遅延補償 [ms]（前後、左右）を設定する。各値が 0〜400 ms でなければ（NaN を含む）拒否して false。
bool setBodyLatencyComp(PositionControllerConfig * config, float front_ms, float lateral_ms);

// 機体座標の方向別の加速度上限を設定する。各値が 0.5〜20 m/s^2 でなければ（NaN を含む）拒否して false。
bool setBodyAccelLimit(PositionControllerConfig * config, float x_plus, float x_minus, float y_plus, float y_minus);

// 機体座標の速度の写像 M（実際 = M · 指令）から補正用の逆行列を作って config へ入れる。
// M が単位行列から大きく外れるとき（各要素の差が 0.5 以上、行列式が 0.3 以下）や非有限値は拒否して false。
bool setBodyVelocityMap(PositionControllerConfig * config, float m00, float m01, float m10, float m11);

struct PositionControllerInput
{
  // --- crane からの mode 4 指令（デコード済み。パケットの生バイトは渡さない） ---
  float target_global_pos[2] = {0.f, 0.f};   // byte 32..35
  // 経路追従で決めた、経路の進行方向（単位ベクトル）。経路方向と直交方向を分ける制御に使う。
  // has_path_direction が false（経路を使わないとき）は、従来どおり方向を分けない。
  // 機体の向き（グローバル座標、ラジアン）。body_map の補正にだけ使う。
  bool has_heading = false;
  float heading = 0.f;
  bool has_path_direction = false;
  float path_direction[2] = {0.f, 0.f};
  float terminal_velocity_xy[2] = {0.f, 0.f};  // byte 24..27 (mode 4 の mode_args)
  float terminal_velocity = 0.f;             // byte 36..37 (到達時の速度上限スカラー)
  float linear_velocity_limit = 0.f;         // byte 14..15
  bool stop_emergency = false;               // byte 22 bit3
  // byte 22 bit0。crane の vision がこのロボットを捉えているか。
  //
  // false のとき crane の target_global_pos は「見えていないロボット」に対する
  // 推測値なので、そこへ向かって走ってはいけない。G474 は state_func.c:314 で
  // 同じ条件でホイールを止めるが、simulator-cli はこのビットを復号するだけで
  // 何もしない (src/simulator/ibis_protocol.h:145)。ここで止めないと実機は
  // 止まり sim は走るという食い違いが生まれ、A/B 比較の数値が意味を失う。
  bool vision_available = false;
  // byte 20..21。crane の vision がこのロボットを最後に捉えてからの経過時間 [ms]。
  //
  // 素の uint16 なので、2 バイト固定小数のフィールドと違ってゼロ埋めは正しく 0
  // （= 最新）になる。同じパケットに 2 種類の符号化が同居しているので注意すること。
  uint16_t elapsed_time_ms_since_last_vision = 0;
  bool has_command = false;                  // crane パケットを 1 度でも受けたか
  uint64_t command_time_ms = 0;              // 最後に crane パケットを受けた時刻

  // --- G474 feedback（実機は UART 経由のループバック、sim は UDP。どちらもデコード済み） ---
  //
  // 位置は feedback の byte 44..51 (vision_based_position_x/y) を使うこと。
  // crane のパケットに入っている vision_global_pos で閉じてはならない。
  // それは今回ループの外へ出そうとしている無線経路そのものである。
  //
  // yaw と速度は制御則が使わないので受け取らない。feedback byte 4..7 の yaw は
  // 実機が度・シミュレータがラジアンでずれており、入力に含めると 57.3 倍の
  // 食い違いを実機と sim の間に作り込むことになる。
  float current_pos[2] = {0.f, 0.f};
  bool has_feedback = false;
  uint64_t feedback_time_ms = 0;

  uint64_t now_ms = 0;
};

// 出力が 0 のとき「なぜ止まっているのか」が分からないデバッグを避けるため、
// 理由を明示的に返す。ログと単体テストの両方が使う。
enum class PositionControllerReason {
  Ok,              // 制御則が速度を出した
  AtTarget,        // 許容誤差内かつ終端速度ゼロ
  StopEmergency,   // crane が STOP_EMERGENCY を立てた
  CommandStale,    // crane からのパケットが途絶した
  FeedbackStale,   // G474 feedback が途絶した（起動直後の未受信を含む）
  VisionUnavailable,  // crane がこのロボットを vision で捉えていない (byte 22 bit0 = 0)
  VisionStale,        // crane の vision がこのロボットを捉えてから時間が経ちすぎた
  InvalidCommand,  // 位置が物理的にありえない値（未設定フィールドの復号結果）
};

// 2 バイト固定小数 (range 32.767) の「未設定フィールド」は 0.0 ではなく -32.767 として
// 復号される。encode が 0.0 を 0x7FFF へ写すので、memset でゼロ埋めしたフィールドは
// 最大級の負値になる。座標としても速度としても物理的にありえない大きさなので、
// これを「未設定」のシグネチャとして扱う。
constexpr float kImplausibleMagnitude = 32.0f;

// 微分先行形で使う実測速度の 1 次ローパス時定数 [s]。
constexpr float kDerivativeFilterTimeConstantS = 0.02f;

// 遅延補償に使う速度指令の履歴の大きさと記録間隔。間隔 × 点数が kMaxLatencyCompS を超えること。
constexpr int kCommandHistorySize = 128;
constexpr uint64_t kCommandHistoryPeriodMs = 5;
constexpr float kMaxLatencyCompS = 0.4f;

// 積分・微分の状態。呼び出し側がロボットごとに所有する。
struct PositionControllerState
{
  // 出力した速度指令（グローバル座標 [m/s]）の履歴。latency_comp_s > 0 のときだけ記録する。
  uint64_t history_time_ms[kCommandHistorySize] = {};
  float history_vx[kCommandHistorySize] = {};
  float history_vy[kCommandHistorySize] = {};
  int history_head = 0;   // 次に書く位置
  int history_count = 0;  // 有効な点数
  // 直前に出した（加速度制限後の）速度指令。方向別の加速度制限の基準。
  bool has_prev_cmd = false;
  uint64_t prev_cmd_ms = 0;
  float prev_cmd[2] = {0.f, 0.f};
  float integral[2] = {0.f, 0.f};
  float measured_velocity[2] = {0.f, 0.f};
  float last_pos[2] = {0.f, 0.f};
  uint64_t last_feedback_time_ms = 0;
  bool has_last_feedback = false;
};

// 状態をリセットする。
void resetPositionControllerState(PositionControllerState * state);

struct PositionControllerOutput
{
  float polar_velocity_r = 0.f;      // mode 3 args: target_global_velocity_r
  float polar_velocity_theta = 0.f;  // mode 3 args: target_global_velocity_theta（グローバル方向 [rad]）
  bool stop_emergency = false;
  PositionControllerReason reason = PositionControllerReason::FeedbackStale;
  // 終端速度が未設定シグネチャだったので 0 とみなした。制御は続行している。
  // ログに出すこと。crane 側のフィールド書き忘れはこれでしか気付けない。
  bool feedforward_rejected = false;
};

// crane からのパケットが途絶したか。
bool isCommandStale(bool has_command, uint64_t command_time_ms, uint64_t now_ms, const PositionControllerConfig & config);

// 遅延補償の予測位置 = current_pos + 過去 latency_comp_s 秒に出した速度指令の移動量。
// latency_comp_s <= 0 のときは current_pos をそのまま返す。経路追従の入力にも同じ位置を使うこと。
void predictPosition(
  const PositionControllerState & state, const PositionControllerConfig & config, const float current_pos[2],
  uint64_t now_ms, float predicted[2]);

// 経路方向 direction（単位ベクトル）と直交方向で遅れを分けた予測位置。経路方向は latency_comp_s、
// 直交方向は latency_comp_cross_s を使う。direction が単位ベクトルでないときは分けずに predictPosition と同じ。
void predictPositionInPathFrame(
  const PositionControllerState & state, const PositionControllerConfig & config, const float current_pos[2],
  uint64_t now_ms, const float direction[2], float predicted[2]);

// 機体座標（向き heading）の前後方向は latency_comp_body_s[0]、左右方向は [1] で遅れを分けた予測位置。
void predictPositionInBodyFrame(
  const PositionControllerState & state, const PositionControllerConfig & config, const float current_pos[2], uint64_t now_ms,
  float heading, float predicted[2]);

// 経路追従の入力に使う予測位置。path_predict_body と機体座標の遅延補償が有効で向きがあるときは
// predictPositionInBodyFrame（位置制御器と同じ遅れの扱い）、それ以外は predictPosition（一律の latency_comp_s）。
void predictPositionForPath(
  const PositionControllerState & state, const PositionControllerConfig & config, const float current_pos[2], uint64_t now_ms,
  bool has_heading, float heading, float predicted[2]);

// 位置指令から速度指令を計算する。
PositionControllerOutput computePositionControl(
  const PositionControllerInput & input, const PositionControllerConfig & config, PositionControllerState * state);

// 理由のログ用文字列。
const char * toString(PositionControllerReason reason);

}  // namespace orion

#endif  // ORION_CM4__CONTROL__POSITION_CONTROLLER_H_
