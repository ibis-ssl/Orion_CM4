# ホスト PC 側ツール

ホスト側で実行する Python ツールは `host/` にまとめています。

## セットアップ

```powershell
uv sync
```

通常は `pyproject.toml` の entry point から実行します。

## 制御ツール

### `cm4-control`

CM4 側の `cm4/lancher.py` に対する HTTP クライアントです。

```powershell
uv run cm4-control status --ip 192.168.20.103
uv run cm4-control scan
uv run cm4-control start --ip 192.168.20.103
uv run cm4-control stop --ip 192.168.20.103
```

Python module として直接実行する場合:

```powershell
uv run python -m host.apps.cm4_control_cli scan
```

### `host-launcher`

`cm4-control` と同じ処理を使う Qt GUI です。

```powershell
uv run host-launcher
```

### `main-network-gui`

4WS Mainのネットワークデバッグ用デスクトップアプリです。PythonとPySide6で画面を表示し、
PCから機体へ直接UDPで通信します。DualSenseの読み取りにはpygame-ceのSDLを使います。

```powershell
uv run --extra main-gui main-network-gui
uv run --extra main-gui main-network-gui --machine-no 0 --interface-ip 192.168.20.155 --udp-port 12345
```

機体側で[指令・feedbackの両ブリッジ](bridge.md)を起動し、他の指令元を停止します。既定の0番機はRadxa ZERO（`192.168.20.100:12345`、`/dev/ttyAML1`）です。
受信状態欄には同期値から判別した機種を表示します。Orionの受信時は4WS専用の操作を許可せず、停止指令だけを送ります。通常は起動時から50 Hzで停止指令が送信されます。送信先とPC側IPは起動引数で指定でき、PC側IPの既定値 `auto` では機体への経路を使います。
受信待ち、フォーカス喪失、DualSense切断、feedback途絶（500 ms）では停止を送ります。画面更新が150 ms途絶した場合と終了時は停止を送って連続送信を終了します。画面復帰後は停止状態から再開します。

Windowsで駆動状態のmulticastポート（0番機ではUDP 50400）を開けずに WinError 10013 が発生すると、RadxaへのSSH接続を使った一時中継に切り替わります。Windowsの予約範囲は変更しません。

- 先に機体のSSHホスト鍵を照合し、`~/.ssh/known_hosts` に登録してください。ユーザー名は `radxa` です。SSH鍵または環境変数 `ORION_FLEET_PASSWORD` で認証できない場合は、画面上部にパスワードを入力し「帰還中継に接続」を押します。入力値はファイルに保存されません。
- 「Radxa中継 → UDP」に続く番号がPC側の空きポートです。帰還と診断が最大2 msずつまとめられ、UDPで届きます。指令は最初の帰還を受信してから通常と同じ宛先に直接送信されます。
- GUIを閉じるとSSH接続も閉じられます。通信断でPCからの生存通知が5秒途絶えた場合も中継は終了します。Radxaへのインストールやサービス再起動は不要です。

直接受信では、機体のUDP 12360へ1秒ごとに購読要求が送信されます。共通帰還はPCの空きポートにunicastで届きます。駆動状態と診断にはUDP 50400＋機体IDのmulticastが使われます。終了時には停止指令と購読解除が送信されます。

直接受信で有効な帰還が3秒以上届かない場合は、状態欄に「購読帰還待ち」と表示されます。状態欄にカーソルを合わせてPC側IPを確認してください。機体の停止を確認してGUIを閉じ、次の順に切り分けます。

1. 0番機では `ping 192.168.20.100` で疎通を確認します。応答があり、帰還が届かない場合は、Radxaで `systemctl is-active orion-feedback` を実行し、購読パケット（UDP 12360宛て）がRadxaに届いているかを `sudo timeout 5 tcpdump -ni orionwifi -c 5 'udp dst port 12360'` で確認します。
2. Radxaが送信中でPCの機体用NICに届かない場合は、Windowsで機体用Wi-Fiだけを切断し、同じSSIDへ再接続します。インターネット用の接続は維持します。
3. PCで `uv run robot-feedback-receiver --machine-no 0 --max-packets 1 --receive-timeout 5` を実行します。これは指令を送らず、直接受信を確認するコマンドです。受信後にGUIを開きます。

### フィードバックの見方

上部にはバッテリー電圧、昇圧コンデンサー電圧、電源基板のFET・コイル2系統とステア4軸の温度が表示されます。[Atlasの帰還](../specs/common/feedback_packet.md#atlasの帰還値)で取得できるバッテリー電圧は1系統です。未取得の駆動モーター温度や無効な値は「—」で示されます。

車輪の矛盾度は、各輪から求めた機体中心速度と4輪平均との差のRMS（m/s）で表示されます。CSVの `wheel_rms_m_s` と、機体・世界座標の速度、推定位置、Visionとの方位差、マウスの累積変位・更新ごとの差分を比較できます。マウスの差分は速度ではありません。[移動推定の条件](bridge.md#atlasの移動推定)を参照してください。

- 「走行グラフ」には直近5秒の機体速度、加速度、4軸の実舵角、駆動回転数が表示されます。速度は推定値とMainで制限された目標値の大きさを比較できます。Xは機体の前、Yは左、実舵角は時計回りが正です。
- 「オドメトリ」にはRadxaから受信した直近5秒の機体・世界座標の速度、角速度、Vision基準の推定位置、マウスの累積変位、4輪の矛盾度が表示されます。推定位置とマウスは原点が異なるため、同じ時間区間の変位を比較してください。未キャリブレーションやVision未受信などで値が得られない区間は、該当する線が途切れます。
- 「Tracker比較」には[SSL Tracker](https://github.com/RoboCup-SSL/ssl-vision)のTrackerWrapperPacketを受信し、指令に対する実際の速度・加速度を重ねて表示します。受信は任意で、Trackerが無くても他の画面と通信は変わりません。未受信の間は「Tracker 未受信」と表示され、Trackerの線は描かれません。
  - 既定の受信先は `224.5.23.2:10010` です。`--tracker-group`、`--tracker-port`、`--tracker-interface-ip`（既定 `0.0.0.0`）で変更し、`--no-tracker` で受信を止めます。対象は `--tracker-team`（既定 blue）と `--tracker-id`（既定は機体番号）で指定し、画面上部の入力でも変更できます。ソケットを開けない場合は2秒ごとに再試行し、状態を画面に表示します。
  - 速度はTrackerの世界座標の速度の大きさ、Main推定は車輪から求めた速度、指令はMainで制限された目標速度の大きさです。下段はTrackerの速度を機体の向きで機体座標に回し、MainのX・Y速度と比べます。加速度はTrackerの約50 ms間隔の速度差です。上限は画面の加速度設定です。
  - Trackerと帰還の時刻はPCの受信時刻で合わせます。ずれる場合は「Tracker遅延補正」で調整します。補間に使う2サンプルの間隔が100 msを超える区間は線が途切れます。visibilityが0.1未満のサンプルは使いません。
  - 指標は直近5秒から求めます。追従誤差RMSは指令速度とTracker速度の差、遅れは指令速度とTracker速度の二乗誤差が最小になる0～500 msのずれ（指令速度の変化が0.2 m/s未満の間は空欄）、上限比はTrackerの最大加速度を加速度設定で割った値、Tracker−Main速度RMSは車輪の空転・滑りの目安です。
- 速度はMainと同じ車輪位置・減速比を使い、4輪の回転数と実舵角から求められます。加速度は推定旋回速度で座標の回転を補正し、8周期（64 ms）の速度差から求められます。車輪の滑りや空転も含まれるため、対地速度やIMU加速度の実測値とは異なります。キャリブレーション前や1軸でも帰還が無効な間は機体の推定値が空欄になります。帰還が欠けた区間では線が途切れます。
- 「車輪・センサー」で電流指令の絶対値、IMU方位、相対方位、速度目標、ボール検出、マウス品質、電源異常を確認できます。
- 「制御診断」で各輪の目標回転数・目標角・FF電流・PID電流・指令可能な角度範囲、FF倍率、加速度採用率、基板別のキャリブレーション通知・高速操舵帰還の経過時間を確認できます。PID欄は出力制限後の電流指令とFF電流の差です。共通帰還と周期番号・指令エコーが一致する100 ms以内の最新の[診断](../specs/common/drive_status.md)が表示されます。

### 走行ログの自動保存

GUIの起動ごとに、起動したディレクトリの `runtime/main_network_gui/日時-robot機体番号/` に次の2ファイルが作成されます。Trackerを受信した場合は `tracker.csv` も作成されます。保存先の親フォルダーは `--log-dir` で指定できます。画面の「CSV 保存中」にマウスを重ねるとフルパスが表示されます。「表示を一時停止」「クリア」は画面のログにだけ作用します。

| ファイル | 記録される内容 |
|---|---|
| `feedback.csv` | 送信元とCRCの検査を通った帰還ごとに1行（Atlasは通常約125 Hz）。受信時刻、周期番号、指令エコー、駆動状態、異常コード、電圧、IMU方位、推定角速度、各輪のローターrpm・実舵角・ステア温度、照合できた送信指令 |
| `tracker.csv` | 対象ロボットのTrackerを受信するごとに1行。`rx_s`（他のCSVと同じ起点）、フレーム番号、Trackerの時刻、チーム、ID、位置、向き、速度、角速度、visibility、約50 ms間隔の加速度。Trackerを受信しない場合は作成されません |
| `commands.csv` | 実際のUDP送信ごとに1行（通常50 Hz）。送信時刻、カウンター、モード、フラグ、極座標の目標方位・速度・方向、GUIモード、フォーカス、DualSenseのスティック・ボタン・トリガー、送信パケットの16進表記 |

- `rx_s` と `tx_s` は記録開始からの経過秒です。帰還の `echo` と送信の `counter` が一致し、送信後750 ms未満なら、帰還行に対応する指令が併記されます。操作入力は同じ `tx_s` の送信行で確認できます。カウンターは循環するため、番号だけで全記録を結合しないでください。
- `drive_code` には同じ周期・エコーで照合できた[駆動状態](../specs/common/drive_status.md)が入ります。CSVでは共通帰還との受信時刻差が250 ms未満の駆動状態、制御診断、オドメトリ診断が照合されます。直接受信の終了時にも停止指令の送信後に最大250 ms、診断の到着を待ちます。欠測や未照合は空欄です。輪番号は0～3です。
- `target_heading_deg` は駆動許可時を基準にした目標角、`imu_yaw_deg` はVision補正を含み得るMainの帰還角です。基準が異なるため、直接引いた値は制御の方位誤差と一致しません。`yaw_rate_est_deg_s` はAtlasの連続する帰還角の差を±180°に折り返し、公称8 msで割った推定値です。ジャイロの生値やPD内部の値はUDPに含まれません。
- 保存処理は別スレッドで実行され、約1秒ごとと通常終了時にファイルへ書き出されます。接続をやり直しても同じフォルダーに保存されます。保存先に書き込めない場合や書込み待ちが上限を超えた場合は、画面に失敗または欠落件数が表示されます。

### DualSenseでの操作

DualSenseはPCにUSBまたはBluetoothで接続します。Windowsでの無線接続にはBluetooth ClassicのHIDが使われます。Radxaとのペアリングは不要です。

初回はUSBケーブルを抜き、DualSenseの電源を切ります。クリエイトボタンとPSボタンをライトバーが点滅するまで長押しし、Windowsの「設定」→「Bluetoothとデバイス」→「デバイスの追加」→「Bluetooth」で「DualSense Wireless Controller」または「Wireless Controller」を選びます。[PlayStationの接続手順](https://www.playstation.com/ja-jp/support/hardware/pair-dualsense-controller-bluetooth/)も参照してください。

GUIの入力確認欄には、接続方式を判別できる場合に機器名の末尾に「（Bluetooth）」または「（USB）」が表示されます。接続直後の100 msは入力が無視されます。無線の切断がOSで検出されるまで遅れる場合があります。再接続後は両スティックと十字キーを中立にし、R1を離してから押し直してください。

MainネットワークGUIは[Atlasの駆動状態](../specs/common/drive_status.md)を指令送信状況と分けて表示します。手動準備完了・手動操作中はAI駆動許可を意味しません。通知を照合できない場合や失効時は不明とし、未取得の駆動電流や温度は数値を表示しません。

1. 全輪を浮かせて固定し、SW7を0～2にします。GUIを前面にしてDualSenseを1台接続します。
2. **L1** を押すたびに「3 極座標速度」→「5 4輪速度・操舵角」→「6 入力確認」の順で循環します。起動時は3です。切り替えると操作を解除します。
3. 両スティックと十字キーを中立にし、R1を離して **Options** を押し続けると、どのタブからでも[操舵初期化キャリブレーション](../specs/common/control_packet.md#atlasの操舵初期化キャリブレーション)を要求します。離すと解除します。完了後の押し続けによる再開始はありません。「操舵角有効」は有効な帰還の軸数です。完了状態はMain側で確認します。
4. **極座標モード** で中立から **R1** を押し続けます。左スティックまたは十字キーで並進し、右スティックを半分以上倒して目標方位を指定します。R1を押した時の前方が基準です。上は0°、左は＋90°、右は−90°、下は180°で、斜めも指定できます。R1を押したまま右スティックを中立に戻すと最後の目標方位が保持され、到達するまで旋回が続きます。目標方位が変化してから100 ms未満は角速度の設定値がMainの上限に使われます。方位維持中は最大1 rad/sに制限されます。操舵端で大きく反転する場合は、4輪の減速と操舵が終わるまで一時的に並進が止まります。初期上限は速度3 m/s、加速度5 m/s²、角速度2 rad/sです。駆動条件は[極座標手動操作](../specs/common/control_packet.md#atlasの極座標手動操作)を参照します。
5. **R1解放・Esc・停止ボタン** で走行と補機を停止します。再操作はスティック・十字キーを中立にし、右側の4ボタンとR1を離してから始めます。校正はOptionsを離して中止できます。

### 極座標モードの補機操作

補機対応の4WS Main FWを使います。GUIの「極座標速度」タブで、Mode 3とMode 5 A1/A2のどちらでも操作できます。画面に表示される要求と実出力は異なります。コンデンサーの電圧は帰還欄で確認します。

| ボタン | 操作 |
| --- | --- |
| □ | GUIの充電許可を押すたびに切り替えます。起動時はオフです。チェックボックスでも変更できます。 |
| ○ | R1操作中、押している間だけドリブラーが回ります。 |
| × | R1操作中にストレートキックを1回要求します。 |
| △ | R1操作中にチップキックを1回要求します。 |

充電許可をオンにしてR1を押すと、Mainの手動操作が有効な間だけ100 Vの充電が要求されます。R1を離すと充電が解除され、GUIの許可設定は残ります。充電は最長15秒です。再開するにはR1を離し、中立から押し直します。操作中に□でオフにすると走行も解除されます。Esc、画面の停止、タブ切替、フォーカス喪失、切断時は許可設定もオフになります。

キックは90～110 Vで、前回から500 ms以上経過した場合に限ります。ボールの有無にかかわらず発射を要求するため、発射方向を空けて操作します。充電中に押したまま待っても発射されません。×と△を同時に押した場合は両方を離してから押し直します。

「6 入力確認」でも目標方位が角度で表示されます。右スティックを同じ方向に倒し続けても角度は増えません。角速度上限を変更しても、指定する角度は変わりません。

極座標タブの初期設定はMode 5 [A1](../specs/common/control_modes.md#four_wheel_steering_target_mode-5)の候補指定です。R1を離して「極座標にMode5を使用」のチェックを外すとMode 3に切り替わります。機動性の初期値1.00では直進・単発の切り返しにMode 3と同じ参照速度と操舵目標が使われます。Mode 5方式1で同方向の旋回が続くと、設定加速度が12 m/s²未満の場合に接線方向と向心方向が別々に制限されます。設定5で向心方向は最大10 m/s²、設定8で最大12 m/s²です。実際の上限は操舵追従、電流、推定輪荷重で下がります。操舵端の手前では減速します。0.60まで下げるにつれて、円弧での速度調整とRadxaの操舵候補が強く反映されます。駆動力の配分、電流制限、速度PID、反転保護はMode 5の設定が使われます。方位優先度（初期0.60）を上げると駆動力の配分で旋回誤差が重視されます。いずれも0～1で操作中に変更できます。反転許可速度は0.15 m/s、先読みは20 msです。R1を押したまま中立にすると、静止条件が250 ms続いた後に180°を超えた軸が[巻き戻されます](bridge.md#atlasの低速操舵)。操舵を止めるにはR1を離します。操舵角の欠測で停止したら、中立でR1を離して準備状態を確認します。

R1を離し、「移動設定」で直接指定（A1）または[6種類の移動設定](bridge.md#atlasの移動設定)を選びます。切り返しでは、直進開始から方向を変える地点までの距離を入力します。R1を押して進み、減速後に自分で進行方向を45°以上変えます。自動で曲がったり、指定地点で停止したりする機能はありません。R1を離すと積算距離がリセットされます。自動設定はスティックの方向変化から直進と円弧を判定します。先の経路は使いません。

CSVには方位優先度、方式、A1の機動性、A2の設定番号・距離・手動フラグが記録されます。A2の速度はRadxaで制限される前の要求値で、機動性欄は空です。A1またはA2と照合できた帰還には開始時からの相対方位（度）、制限後の並進目標（m/s）、各輪の駆動電流指令の絶対値（A）も記録されます。送信HEXはRadxaで候補が選択される前の値です。

[制御診断](../specs/common/drive_status.md#atlasの制御診断)が届くと、周期番号と指令エコーが一致した `feedback.csv` の行に次の列が記録されます。診断がない行は空欄です。

| 列 | 読み方 |
|---|---|
| `steer_target_deg_0..3`、`target_rpm_0..3` | Mainの各輪の操舵目標角度と駆動目標回転数 |
| `ff_ma_0..3`、`pid_applied_ma_0..3` | 符号付きFFと、制限後の電流指令からFFを引いた値。和が駆動電流指令 |
| `ff_gate`、`accel_ratio` | A1のFF倍率と、荷重・電圧制限後の要求に対する並進加速度の採用率 |
| `cal_age_ms_0..1`、`steer_age_ms_0..1` | 各基板のキャリブレーション通知と高速帰還を最後に受信してからの時間。ID 1がG2・G3。65535は未受信または上限到達 |

「5 4輪速度・操舵角」タブはR1保持時に画面の4輪設定を送る通信確認用です。Mode 6はPC内の入力確認で、キャリブレーション時以外は停止指令を送ります。VisionのX・Y・θは0固定で、「検出あり」は初期状態でオフです。有効にすると表示用方位に0°の観測が反映されます。手動操作ではR1で許可したときの向きを基準に、IMUのジャイロで方位が維持されます。ジャイロキャリブレーション中は機体を静止させてください。IMU異常で停止した場合は、復帰後に中立でR1を離してから再開します。HEX表示には実際の送信内容を使います。
[共通feedback](../specs/common/feedback_packet.md)の未取得値は「—」で表示します。往復時間は指令番号が帰還に反映されるまでのPC上の計測値です。

## カメラツール

### `cm4-camera`

CM4 側カメラサーバーの HTTP API と multicast 座標を扱う CLI / 共通ライブラリです。

```powershell
uv run cm4-camera config --machine-no 10
uv run cm4-camera get-params --machine-no 10
uv run cm4-camera frame --machine-no 10 --image-name raw --output raw.jpg
uv run cm4-camera params --machine-no 10 --hsv-min 0 100 100 --hsv-max 15 255 255
uv run cm4-camera coords --machine-no 10 --timeout 1.0
uv run cm4-camera roi-calibrate --machine-no 10 --left 90 --top 180 --width 40 --height 40
```

### `cam-viewer`

CM4 側カメラサーバーの raw/mask 画像、座標、HSV 設定を確認する Qt GUI です。

```powershell
uv run cam-viewer --machine-no 10
```

## 生フィードバック用デバッグツール

以下のCLIとQtビューアはOrionMainと4WS Mainの128バイト生フィードバックを扱います。Mainが付けた[共通仕様の同期値](../specs/common/feedback_packet.md#ヘッダ)で機体を自動判別し、両機種とも共通のデコーダを使います。CRC不一致は診断値として表示し、未知の同期値・指定種別との不一致・不正な操舵角符号はdecode errorとして扱います。必要なら`--machine-type orion`または`--machine-type 4ws`で受信する種別を指定できます。共通状態の設計は[共通仕様](../specs/common/cm4_status_packet.md)を参照してください。4WSの未取得の操舵角は軸ごとに無効とし、ほかの項目は表示します。

### `robot-feedback-receiver`

CM4へ購読パケット（UDP 12360）を1秒ごとに送り、unicastで届くMainの生フィードバックを共通形式でデコードして標準出力へ出します。終了時に購読を解除します。受信インターフェイスIPは対象CM4への経路から自動選択します。必要な場合は`--interface-ip`で明示できます。

```powershell
uv run robot-feedback-receiver --machine-no 3
uv run robot-feedback-receiver --machine-no 3 --max-packets 10
uv run robot-feedback-receiver --machine-no 3 --max-packets 1 --receive-timeout 5
uv run robot-feedback-receiver --machine-no 3 --json
uv run robot-feedback-receiver --machine-no 3 --machine-type 4ws --json
```

### `robot-feedback-viewer`

OrionMainと4WS Mainの生フィードバックをQt GUIの共通画面に表示します。表示中の機体タイプは同期値から示します。受信インターフェイスIPは接続時に対象CM4への経路から自動選択し、画面の`interface IP`欄または`--interface-ip`で指定もできます。接続先の機体番号を変えた場合も、`auto`なら選択し直します。
受信レート[packets/s]と直近の受信間隔[ms]を左右別の縦軸を持つ同じ時系列プロットに表示します。4輪の駆動モーター回転数[rps]も1つの時系列プロットに表示します。各輪の回転数・電流[A]・温度[°C]、操舵角[rad]・操舵モーター温度[°C]の現在値は表で確認できます。

```powershell
uv run robot-feedback-viewer --machine-no 10
uv run robot-feedback-viewer --machine-no 10 --interface-ip 192.168.20.200
uv run robot-feedback-viewer --machine-no 10 --machine-type 4ws
```

デコーダと表示項目は[共通feedback配置](../specs/common/feedback_packet.md)に対応しています。

## フリート管理ツール

### `cm4-fleet`

複数台の CM4 へ OTA アップデート・SSH 鍵配布・設定配布を一括で行う CLI です。詳細は [フリート管理](fleet.md) を参照してください。

```powershell
uv sync --extra fleet
uv run cm4-fleet bootstrap --all
uv run cm4-fleet deploy --all
uv run cm4-fleet status --all
```

## ファイル配置

- `host/lib/cm4_control_client.py`
- `host/apps/host_lancher.py`
- `host/lib/cm4_camera_client.py`
- `host/apps/cam_viewer.py`
- `host/lib/feedback/packet.py`
- `host/lib/feedback/receiver.py`
- `host/apps/robot_feedback_receiver_cli.py`
- `host/apps/robot_feedback_viewer.py`
- `host/apps/cm4_fleet_cli.py`
- `host/lib/fleet/`

## 指令タイミング診断

`command-timing-probe`は停止フラグ付きの指令を周期送信し、送信時刻をCSVへ保存します。宛先は`--host`で指定し、`--robot-id`をパケットの識別子として送ることはありません。simを対象にする場合は対応する機体別ポートを指定します。

```powershell
uv run command-timing-probe --host 192.168.20.108 --robot-id 8 --seconds 30 --output .\timing_run1
```

`analyze-command-timing`は複数runを時計ドメインごとに集計します。CM4単独の受信観測には`cm4/bridge/udp_rx_monitor.py`を使います。通常ブリッジと同じUDPポートへ並行bindしないでください。
