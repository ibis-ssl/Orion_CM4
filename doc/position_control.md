# 位置制御

crane は位置指令（mode 4）を送り、CM4 が位置制御ループを閉じて速度指令（mode 3）を OrionMain へ渡す。制御則と安全停止の判定は `cm4/control/position_controller.h` / `.cpp` にある。transport に依存しない作りで、実機のブリッジ（`ai_cmd_v2.out`）とシミュレータ用の `cm4_sim.out` が**同じソースを**リンクする。制御器の複製を作らず、両経路が同じ計算と停止判定を使う。

入力と出力の通信契約は[制御パケット](../specs/common/control_packet.md)と[feedback](../specs/common/feedback_packet.md)に従う。この文書はOrionMainに接続するCM4の計算と状態管理を扱う。

```text
実機: crane --UDP 65B mode4--> ai_cmd_v2.out [位置ループ] --UART mode3--> OrionMain
                                    ^
                                    | 127.0.0.1:(50100+N) 128B feedback
                               robot_feedback.out <--UART-- OrionMain
```

シミュレータでの構成は [シミュレーション](simulation.md) を参照。

## 入力

- 目標位置：指令の `TARGET_GLOBAL_POS_X/Y`
- 終端速度（フィードフォワード）：mode 4 の `terminal_velocity_x/y`
- 速度上限：`LINEAR_VELOCITY_LIMIT` と `TERMINAL_VELOCITY`
- 現在位置：**Main feedbackの`vision_based_position_x/y`**。crane のパケットに入っている `vision_global_pos` ではループを閉じない。無線経路で受けた指令の座標と、Mainが推定した現在位置を区別するためである。
- `position_tolerance` は 65 バイトの指令に載らないので、CM4 側の設定値（既定 0.01 m、`--tolerance`）。

## 既定値

| パラメータ | 既定値 | 変え方 |
|---|---|---|
| `position_gain`（kp） | 2.0 | `--kp`（起動時の初期値）、[設定パケット](../specs/common/config_packet.md) |
| `integral_gain`（ki） | 0 | 設定パケット |
| `derivative_gain`（kd） | 0 | 設定パケット |
| `deceleration` | 3.0 m/s² | `--decel`、設定パケット |
| `position_tolerance` | 0.01 m | `--tolerance`、設定パケット |
| `latency_comp_s` | 0.1 s（0 を明示すると無効） | `--latency-comp-ms`（起動時のみ。設定パケットでは変わらない）。実機は環境変数 `ORION_CM4_LATENCY_COMP_MS` |
| `integral_velocity_limit` | 0.5 m/s | 変更不可 |

安全停止の閾値とCLI指定の扱いは[システムの停止判定](../specs/common/safety_stop.md)を参照する。

稼働中は crane からの設定パケットで kp / ki / kd / deceleration / position_tolerance を上書きできる。再起動は要らない。

## 制御則

`e` を目標位置と現在位置の偏差、`ff` を終端速度とすると、`computePositionControl()` は次のように計算する。

```text
ff を TERMINAL_VELOCITY でノルム制限（TERMINAL_VELOCITY > 0 のとき）
|e| <= position_tolerance かつ |ff| ≈ 0 なら AtTarget（速度 0）

v = kp·e + ki·∫e dt − kd·v_meas + ff
制動エンベロープ = sqrt(|ff|² + 2·deceleration·|e|)
v = clampNorm(v, min(linear_velocity_limit, 制動エンベロープ))
```

- `v_meas` は feedback の位置を時間微分し、一次遅れフィルタをかけた実測速度。
- 出力は mode 3 の極座標（`target_global_velocity_r = |v|`、`target_global_velocity_theta = atan2(vy, vx)`）にして OrionMain へ送る。

### 遅延補償

速度指令を出してから実際の位置に反映されるまでには遅れがある。この間に出した指令の移動量を現在位置へ足した予測位置 `p̂ = current_pos + Σ v_cmd·Δt`（過去 `latency_comp_s` 秒）で、**P 項と制動エンベロープ**を計算する。制動エンベロープが支配的な条件（経路追従の終端で `path_deceleration` の速度に余裕がないとき）では、遅れがそのまま「速度 × 遅れ」の行き過ぎになるためである。

- 到達判定（`AtTarget`）と積分は実位置のまま。予測位置で判定すると、走行中に予測が目標へ入った時点で速度 0 になり、手前で止まる。
- 履歴は `PositionControllerState` の固定長リングバッファ（5 ms 間隔・128 点）。安全停止と `AtTarget` で捨てる。0 を指定したときは記録もせず、補償なしの出力になる。
- 既定で 100 ms にしている。crane の既定の kp（12）は補償があることを前提にした値で、補償なしでは行き過ぎるため、設定を忘れた機体でも補償が入るようにした。`cm4_sim` も同じ既定値を使う。使っている値は起動ログに出る。
- 経路追従へも同じ予測位置を渡す（`predictPosition()`）。
- 範囲は 0〜0.4 s。範囲外（負・NaN）は 0 とみなす。
- 位置 `current_pos`（G474 の `vision_based_position`）は、Vision の遅れ分の odom 移動量が加算済み。Vision の遅れ（約 110 ms）はここで補償されており、`latency_comp_s` が打ち消すのは指令から実速度に反映されるまでの残りの遅れである。Tracker 速度で測った制動の遅れ（0.2〜0.28 s）をそのまま入れてはならない（Vision の遅れの二重補償になる）。
- 指令が途切れている間、CM4 は最後の指令の Vision 座標を送り直す。G474 は `check_counter` が変わるたびに時間を数え直すので、指令が CM4 に留まっていた時間を `ELAPSED_TIME_MS_SINCE_LAST_VISION` へ足して送る（位置制御のときだけ）。CM4 の停止判定（500 ms 超）にも同じ値を使い、G474 と同時に止まる。指令の途絶（`CommandStale`）で CM4 が停止を送っている間は、足した値を「500 − `LATENCY_TIME_MS` − 20 ms」で止める。G474 は 500 ms 以上を Vision 途絶とみなしてブザーを鳴らし、`LATENCY_TIME_MS` などを足して 500 ms を超えると向きの Vision 補正もやめるため、止めないと crane の停止中に向きがずれていく。
- 指令の途絶からの再開直後と起動直後は、G474 が新しい指令の `check_counter` を feedback で返すまで停止を続ける（理由は `FeedbackStale`）。途絶中の G474 の位置は最後に受けた Vision 座標に戻っていて、惰走した機体の実際の位置と離れているため。

### 機体座標の速度の写像の補正（`--body-map`）

重心の偏りなどで、指令した方向と実際に進む方向が機体の向きに対して違う機体がある。8番機の同定走行では、機体座標で「実際の速度 = M · 指令した速度」と当てはめたところ、M ≈ [[0.993, 0.089], [0.102, 0.880]]（反対称成分はほぼ 0）で、方向ずれの平均絶対値が 5.8° → 2.7° に下がった。`--body-map m00,m01,m10,m11`（環境変数 `ORION_CM4_BODY_MAP`）で M を与えると、出力する指令だけに M の逆行列を機体座標で掛ける。

- 機体の向きは crane パケットの `vision_global_theta`（Vision が使えるときのみ）。向きが無い、または無効（既定）なら何もしない。
- 遅延補償の履歴には、補正前（意図した）速度を残す。補正後の速度が `linear_velocity_limit` を超えるときは上限へ縮め、履歴に残す速度も同じ比率で縮める（実際に進む速度に合わせる）。
- M が単位行列から大きく外れる（各要素の差 0.5 以上、行列式 0.3 以下）値は拒否する。

### 機体座標の方向別の遅延補償（`--latency-comp-body-ms`）

8番機の応答の遅れは、機体の左右方向が前後方向より約 80〜90 ms 長い（指令 → Tracker 速度の相互相関で、前後 330〜340 ms、左右 410〜420 ms）。遅延補償を前後方向の値に合わせると、機体の左右方向に走るとき補償が足りず、行き過ぎが残る。`--latency-comp-body-ms 前後,左右`（環境変数 `ORION_CM4_LATENCY_COMP_BODY_MS`、各 0〜400 ms）を与えると、予測位置の遅れの積分窓を、機体座標の前後方向と左右方向で分ける。

- 機体の向きは `--body-map` と同じ（`vision_global_theta`）。向きが無い、または無効（既定）なら、`--latency-comp-ms`に従う。
- 前後 = 左右 = `--latency-comp-ms` なら、分けない場合と同じ出力になる。

### PID

- **既定は `ki = kd = 0`**。積分項と微分項は適用しない。
- **状態の持ち主**：積分と微分の状態（`PositionControllerState`）は、呼び出し側がロボットごとに持つ。`cm4_sim` で全機の積分が混ざるのを防ぐためである。
- **feedback を受けたときだけ計算する**：微分と積分は、零次ホールドの feedback が更新されたときだけ計算する。微分は微分先行形（`-kd × 実測速度`）にして、目標が変わったときのキックを防ぐ。
- **アンチワインドアップ**：速度上限（制動エンベロープを含む）に飽和している間は積分を止め、I 項が単独で出せる速度を `integral_velocity_limit` でクランプする。
- **状態のリセット**：安全停止のときや、制御していないとき（素通しモードなど）は状態をリセットする。`AtTarget` に到達したときは、定常偏差を消すために積分を保持する。

### フィードフォワードの上限

`terminal_velocity_x/y` はフィードフォワードとして速度に直接足される。未設定のシグネチャ（次節）は検出できるが、「もっともらしいが間違っている」終端速度は検査では見分けられない。

その場合でも**出力の大きさは `linear_velocity_limit` で頭打ちになる**。`linear_velocity_limit` 自体が未設定なら `max(0, -32.767) = 0` となり、停止側に倒れる。`test_position_controller.cpp` の `testFeedforwardCannotExceedVelocityLimit` で固定している。`linear_velocity_limit = 0` の解釈については [制御パケット](../specs/common/control_packet.md#linear_velocity_limit--0-の扱い) を参照。

### 未設定値の扱い

range 付きの 2 バイトのフィールドはゼロ埋めすると `-32.767` に化ける（[制御パケット](../specs/common/control_packet.md#ゼロ埋めはゼロ値にならない)）。`position_controller` は `|v| >= 32`（と非有限値）を「未設定のシグネチャ」として扱う。

- 終端速度が未設定なら 0 とみなし、P 制御を続ける。
- 目標位置か現在位置が未設定なら `InvalidCommand` で止まる。

## 安全停止

停止理由（`StopEmergency`、`CommandStale`、`FeedbackStale`、`VisionUnavailable`、`VisionStale`、`InvalidCommand`）とその順序、止まり方は [停止判定](../specs/common/safety_stop.md#cm4-の安全停止mode-4-の位置制御経路) にまとめている。判定は `position_controller` の中にあるので、実機と `cm4_sim` は必ず同じ判定を通る。

「位置制御が効いていない」ように見えたときは、まず `VisionStale` を疑う。`elapsed_time_ms_since_last_vision` は無線が劣化すると最初に成立する条件である。

## 経路追従

mode 4 で `PATH_VALID=1` の指令を受けたとき、`--path-follow` を付けて起動していれば、CM4 が経路から `position_controller` への入力（目標位置、`terminal_velocity(_xy)`、`linear_velocity_limit`）を決める。**既定は無効**で、無効のときは受けた指令のサブゴールを使う。実機で確かめた範囲と未確認の点は[仕様の確認事項](../specs/proposals/motion_control_packets.md#経路追従の確認事項)にある。制御則（`computePositionControl`）は変えない。

- 計算は `cm4/control/path_follower.{h,cpp}`（transport 非依存。実機と `cm4_sim` が同じ翻訳単位をリンクする）。経路のバイト列の読み出しは `cm4/bridge/path_packet.h`。
- 呼び出し順は、`computePathFollow()` → 入力の差し替え → `computePositionControl()` → `notifyPathFollowControlResult()`。停止点の通過判定に直前の制御結果（`AtTarget`）を使うため。
- 手順は[仕様](../specs/common/motion_control_packets.md#経路追従)の 1〜5 に従う。仕様に明記された解釈のうち、実装の要点は次のとおり。
  - 頂点 1 の進入方向は、機体から頂点 1 までの距離が 0.15 m 以上のときに更新した向きを保持する（頂点 0 の位置雑音で `φ_1` が揺れない）。
  - `L_i` は、頂点 `i` に隣り合う区間のうち区間 1 以降の短いほう（区間 0 は除く。後続区間は常に区間 1 以降）。
  - 停止点（途中の頂点で許容誤差 0）の通過判定は、直前の周期が `AtTarget` で実測速度（位置差分、50 ms 窓）が 0.05 m/s 未満、または停止点の 5 cm 以内に 0.5 s 留まったとき。
  - 保持（区間・向き・通過済みの停止点）は、経路を使わなかった期間が制御ループ基準で 30 ms を超えたとき、または世代番号が変わったときに消す。
- 検査に通らない経路（頂点数、座標、区間 1 以降の 5 cm 未満、`PATH_END_SPEED`、折れ線から 0.5 m 超）は使わず、サブゴールへ戻して診断の `path_rejected` を立てる。
- 診断パケットは、経路を使っている間 `path_active`（`corner_limited` は角の上限が速度上限を下げているとき）、`target_x/y` と `target_speed` は差し替えた目標点と通過速度、`path_remaining` は射影した点から終点までの経路に沿った長さになる。
- 経路の射影と制動に使う予測位置は `predictPosition()` で求める（`--latency-comp-ms` の一律の窓）。`--latency-comp-body-ms` は使わない。
- `--path-corner-brake`（環境変数 `ORION_CM4_PATH_CORNER_BRAKE=1`、既定は無効）: 通過してよい頂点（許容誤差 δ > 0、U ターンでない）の上限 `v_i` を、頂点そのものでなく **δ の円に入る時点** で満たすように、制動曲線の距離から δ を引く（手順 3 と 5）。区間の切り替えは δ の円に入った時点で起きるので、従来は曲がり始めの速度が `sqrt(v_i² + 2·a_p·δ)` まで上がり（90°・δ 0.1 m・a_p 4 で 0.56 → 1.05 m/s）、応答の遅れの間に角の外へ膨らんでいた。停止点と終点の制動曲線は変えない。
- `--path-brake-lag-ms <ms>`（環境変数 `ORION_CM4_PATH_BRAKE_LAG_MS`、既定 0 = 無効、上限 500）: 手順 3 と 5 の制動曲線に、指令の減速から実際の減速までの遅れ τ を見込む。遅れの間は今の速度のまま進むとして `v·τ + (v² − v_j²)/(2·a_p) ≤ d` を満たす `v = sqrt((a_p·τ)² + v_j² + 2·a_p·d) − a_p·τ` を上限にする（通過してよい頂点では `v_j` を下回らない）。予測位置（`--latency-comp-ms`）は位置の遅れを補うが、8番機の減速の遅れ（0.25〜0.35 s）は補いきれず、途中の頂点を速く通して停止点へ 1.5 m/s で入ると 7 cm 行き過ぎた。8番機の実機（crane `bench_mixed_auto`）では 100 ms で行き過ぎ 7 → 1.8 cm・1 周 +2 %。停止点 2 つの往復（`bench_corner`）では 5 cm 収束が 2 割遅くなる。
- 単体テスト `cm4/control/test_path_follower.cpp` は、合成経路と加速度制限・無駄時間つきのロボットモデルの閉ループで、仕様の合格条件（内側切り込み ≤ δ、停止点を飛ばさない、区間が後戻りしない）を判定する。
