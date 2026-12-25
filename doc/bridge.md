# CM4ブリッジ実装

この文書は`cm4/bridge/`のプロセス構成、起動オプション、CM4内の受信と転送を説明する。AI・CM4・Main間のバイト配置と単位は[制御パケット](../specs/common/control_packet.md)、[位置制御設定](../specs/common/config_packet.md)、[feedback](../specs/common/feedback_packet.md)を参照する。機器間の停止条件は[停止判定](../specs/common/safety_stop.md)を正本とする。

## プロセス構成

`cm4/lancher.py`の`POST /start`が`ai_cmd_v2.out`、`robot_feedback.out`、`cam_server_v3`を起動する。`/stop`はそれぞれを停止する。`/status`は`ai_cmd_v2.out`の存在だけで判定するため、feedbackやカメラを含む全機能の正常性は保証しない。

`robot_feedback.out`だけがUARTを読む。`ai_cmd_v2.out`はUARTへ書き込み、現在位置はfeedbackブリッジからloopback UDPで受け取る。UARTを2プロセスで読み合う構成にしない。

## ai_cmd_v2.out

### 起動と入力

`forward_ai_cmd_v2.cpp`をビルドしたバイナリである。既定では`wlan0`のIPv4末尾からロボットIDを決定する。ロボットIDは`--robot-id`で指定でき、指定値または自動判定の結果が0～10の範囲に入らなければ終了する。ランチャーで別のインターフェースを選ぶ設定は[制御API](overview.md#制御api)を参照する。

| オプション | 用途・既定値 |
|---|---|
| `--machine` | `orion`（既定）または`atlas`。登録した構成に合わせる |
| `--serial-port` | UARTデバイス、`/dev/serial0` |
| `-s` | baudrate、`1000000` |
| `--ai-cmd-port` | AI指令の受信、`12345` |
| `--config-port` | 位置制御設定（version 2 / 3）の受信、`12350` |
| `--diag-port` | CM4 診断パケットの送信先ポート、`50300 + ID` |
| `--multicast-if` | 診断パケットの送出インタフェース、既定は`wlan0`のIP |
| `--local-cam-port` | CM4内のカメラ受信、`8890` |
| `--feedback-port` | loopback feedbackの受信、`50100 + ID` |
| `--tx-rate-hz` | 位置制御経路のUART送信レート、`100` Hz |
| `--debug` | UART送信せずバイナリを表示 |
| `--passthrough` | 位置制御せず転送。mode 4の診断では`--debug`を併用 |
| `--path-follow` | mode 4 の経路（`PATH_*`）で目標点と通過速度を決める。既定は無効で、無効のときは受けた指令のサブゴールを使い、`PATH_VALID=1` なら診断の `path_rejected` が立つ。詳細は[位置制御](position_control.md#経路追従) |

`--kp`、`--decel`、`--tolerance`は起動時の位置制御定数を指定する。計算と既定値は[位置制御](position_control.md)、安全停止のタイムアウト指定は[共通仕様](../specs/common/safety_stop.md)を参照する。不明な引数や値の欠落では起動しない。全引数は`-h`で確認する。

### 制御経路

- Orionのmode 4：共有の`position_controller`へデコード済みの入力を渡し、mode 3を生成する。
- それ以外、または`--passthrough`指定時：位置制御せず、受信した指令のカウンタ変化を送信のきっかけにする。Atlasの[Mode 5 A1](../specs/common/control_modes.md#four_wheel_steering_target_mode-5)では、帰還を受けるたびに実舵角・回転数・方位が更新される。[FIELD_YAW](../specs/common/control_packet.md#atlasの極座標手動操作)が1ならMain帰還のbyte 13..16の絶対方位、0ならローカル帰還のbyte 20..23の相対方位が操舵候補と巻き戻し判定に使われる。方式1では各軸の指令範囲内で180°刻みの候補が作られ、実舵角からの移動量と高速反転の費用で基準角が選ばれる。通常は並進が10 mm/s以下のときに実舵角が基準になる。MainのIMU補正と機械範囲によって最終角は変化する。指令の自動再送はしない。

構成と有効な帰還の機種が一致しない間、Atlasのmode 4、OrionへのAtlas専用フラグ付き指令は、送信時に速度ゼロ・停止付きのmode 3へ変換する。Atlasは位置制御に帰還を使用しない。

4WSの[操舵初期化キャリブレーション](../specs/common/control_packet.md#atlasの操舵初期化キャリブレーション)はMode 3の素通し経路を使う。[極座標手動操作](../specs/common/control_packet.md#atlasの極座標手動操作)も同じ経路を使う。位置制御からMode 3を生成するときはキャリブレーション要求と手動許可をクリアする。

受信した指令をコピーして出力を作る。mode 4ではモード・引数・送信カウンタを差し替え、安全停止時は停止フラグとキック・ドリブルも処理する。実機のビジョン座標は上流値を維持する。Mainへ渡す前には`FLAGS`のbit 6（`PATH_VALID`）とbit 7（`SEQUENCE_VALID`）をクリアし、mode 4で`PATH_VALID`が1のときは経路領域（byte 38..60）を、`SEQUENCE_VALID`が1のときは連番領域（byte 61..62）をゼロにする。`SEQUENCE_VALID`が1の指令は全ゼロ判定より前に送信連番を追跡して欠落を数える。経路追従手順は未確定のため、`PATH_VALID`が1でも基本指令のサブゴールを使う。バイト位置は共通仕様から参照し、ローカルの表へ複製しない。

診断パケット（100バイト固定）は`224.5.20.(100 + ID):(50300 + ID)`へ20 Hzの定期送信に加え、`reason`または実効設定が変わった周期（前回送信から20 ms以上空ける）にも送出する。

メインループは`usleep(1000)`でポーリングする。位置制御出力は`--tx-rate-hz`の時間ゲートで送るが、停止理由が変わる周期はゲートを待たない。実機とsimは同じ制御ソースをリンクする。

### カメラとfeedback

カメラのローカルUDPは[カメラ実装](camera.md#cm4向けローカルカメラ-udp)に従って受け、受信値をCM4内に保持する。UARTへコピーしない。

feedbackは`127.0.0.1`にbindして受け、`robot_feedback_packet.h`の共有検証・復号を通す。正しいフレームだけで現在位置と受信時刻を更新する。CRCの計算と位置フィールドの配置はspecsが定義する。

## robot_feedback.out

`forward_robot_feedback.cpp`をビルドしたバイナリで、UARTの唯一の読み手である。デバイスは既定で`/dev/serial0`を開き、`ORION_CM4_SERIAL_PORT`で変更できる。同期を探してフレームを組み立て、共有ヘッダの検証を通過したものだけを、購読者へのunicastとloopbackへ渡す。購読はUDP `12360`で受け、購読パケットの送信元ip:portが返送先になる（TTL既定5 s、上限8、[購読仕様](../specs/common/feedback_subscription.md)）。購読者がいない間は外部へ送らない。

`-n`には機体IDではなくCM4のIP末尾を渡す。たとえばID 4では`-n 104`とする。`lancher.py`が自動設定する。外部宛先は[ネットワーク仕様](../specs/common/system_overview.md#機体番号とネットワーク)、内部宛先は`127.0.0.1:(50000 + n)`である。

Orionと4WSのUART受信は[共通ヘッダ](../specs/common/feedback_packet.md#ヘッダ)で機種を識別し、Orionの共通帰還はそのまま両宛先へ送る。Cubie A7ZではSPI2から読み出した4WSの共通帰還も同じ経路で配信する。

### Atlasの移動推定

Radxaの `AtlasOdometry` で[移動計測](../specs/common/feedback_packet.md#atlasの移動計測)と共通帰還の周期・指令番号が照合される。各輪の積算差分と区間の平均操舵角から、横滑りを無視して転動速度を求める。Mainのジャイロ角速度と車輪位置から旋回分を引き、4輪の平均を機体中心の速度とする。機体座標の速度・角速度には直近最大3区間の平均を使う。世界座標への変換にはMainの補正済み方位を使い、Radxaでは方位を積分しない。

Vision観測位置に観測後の移動量を加算する。観測から500 msを超えた場合や履歴が足りない場合は位置が無効になる。未キャリブレーション、積算の不連続、40 msを超える間隔では速度履歴が破棄される。マウスの変位は車輪と独立に比較できる。

無線の共通帰還には推定結果とVision方位との差が格納される。手動相対角はloopbackに残り、外部には車輪間の速度差のRMSとともに診断として送信される。RMSは4輪が同じ方向に同じだけ滑った場合の誤差を検出できない。

Atlasでは `FeedbackStream` で直後の[駆動状態、制御診断、操舵範囲](../specs/common/drive_status.md)が順に照合され、駆動状態などは診断と同じ外部multicastに転送される。loopbackには共通帰還と操舵範囲が送られる。状態が欠落・破損しても共通帰還は転送される。

### Atlasの円弧走行と候補選択

方式1では機動性にかかわらずRadxaから基準角が送信される。Mainでは機動性0.60以下で走行時の候補選択にこの角度が使われる。0.60を超えると制限後の各輪速度と実舵角に基づく選択の重みが増え、1.00では制限後の速度からMode 3と同じ計算で操舵目標が決まる。Mode 5方式1の連続旋回ではMainの[向心加速度制限](host_tools.md#main-network-gui)も適用される。静止時の巻き戻しには1.00でもRadxaの指定角が使われる。 操舵端ではMainで対角組ごとに反転が進められ、最新の目標速度が各輪の実舵方向に投影される。

Mode 5 A1の方式1では、新しい指令番号ごとに機体に対する進行方向の変化を±πに折り返し、時定数60 msのフィルターで変化率を求める。方向の差が0.5 rad以上、指令間隔が100 ms以上、並進指令が10 mm/s以下の場合は連続した旋回として扱わない。

旋回中は各輪の実周速から100～300 ms先の角度を予測する。予測角の変化は±1.5 radまでとし、軸別の指令範囲の端までの余裕が0.1 radを下回る候補の費用を増やす。速度が高い輪ほど候補変更の費用を増やし、推定操舵時間（移動量を12 rad/sで割った秒数）を評価に含める。反転後180 msは同じ候補が優先される。現在の指令範囲に入らない候補は常に除外される。通信形式は[極座標A1](../specs/common/control_modes.md#four_wheel_steering_target_mode-5)に従う。

### Atlasの移動設定

[Mode 5 A2](../specs/common/control_modes.md#four_wheel_steering_target_mode-5)を使うと、Radxaで次の設定が適用される。方位優先度は送信値が維持される。

| 設定 | 機動性 | 速度制限 |
|---|---|---|
| 高速移動 | 1.00 | 追加なし |
| 高速切り返し | 1.00 | 通過点手前で0.50 m/sまで制限 |
| 円弧追従 | 0.80 | 追加なし |
| 連続精密移動 | 0.62 | 最大1.70 m/s |
| 精密切り返し | 約0.70 | 通過点手前で0.75 m/sまで制限 |
| 自動 | 0.80～1.00 | 2 m/s未満の連続した方向変化で機動性が下がる |

切り返しの上限は、通過速度を v、残距離を d、指定加速度と3.5 m/s²の小さい方を a として、√(v² + 2a × max(0, d − 0.08)) m/s。要求速度を超えない。手動では4輪の回転数と実舵角から並進速度を求め、帰還の時間差で移動距離が積算される。残り0.10 m以下、推定速度1.10 m/s以下、速度指令0.10 m/s以上で、開始方向から45°以上の方向変更を指示すると制限が解除される。1回の操作につき1地点までで、停止指令で履歴が消去される。

### Atlasの低速操舵

方式1で範囲が無効または40 msを超えて更新されないときは走行が停止される。並進指令と各輪の実周速の最大値が0.15 m/sを下回ると、各方向の指令限界の45%を超える角度に対して、超過分の最大1.25倍が候補の費用に加算される。重みは0.05 m/sまで直線的に増える。

[Mode 5方式1の巻き戻し方針](../specs/common/control_modes.md#atlasの巻き戻し方針)はA1/A2の受信ごとに判定される。停止ビットなし、速度指令ゼロ、目標方位一定、全輪0.05 m/s以下、方位偏差約1°以内が250 ms続くと、AUTOでは絶対角が180°を超える軸、REQUESTでは90°を超える軸が候補になる。INHIBITで実行中の巻き戻しと静止時間の計測が中断され、解除後は静止時間が改めて計測される。

4輪で最大16通りの等価角の組み合わせが評価される。各軸の指令範囲内で0°に最も近い角度と、そこから180°ずらして±110°以内に入る角度が候補になる。中立からの距離と操舵量が小さく、隣接輪が同じ側の端に同時に達しにくい組み合わせが優先される。ほかの軸は開始時の角度が保持される。Mainで静止が確認されると駆動電流ゼロで操舵される。巻き戻し中に車輪が受動的に回転したり実方位が変わったりしても目標角は維持される。

全軸の誤差が15°以内で80 ms続くか、要求開始から2秒経過すると通常制御に戻る。同じ停止中は再試行されない。速度指令がゼロ以外になるか目標方位が変わると、巻き戻しは即時解除される。停止指令、帰還や操舵範囲の失効、方式変更でも解除される。

## 非走行での確認

通常サービスと、UARTを使用する他の診断プロセスを停止してから実行する。Pythonには`pyserial`が必要である。

```bash
python3 -m pip install --user --break-system-packages pyserial
sudo systemctl stop control_server.service
python3 cm4/firmware/feedback_probe.py --count 50
python3 cm4/firmware/feedback_bridge_probe.py --bridge cm4/bin/robot_feedback.out --machine-number 104 --count 50
python3 cm4/firmware/command_probe.py --bridge cm4/bin/ai_cmd_v2.out --robot-id 4
sudo systemctl start control_server.service
```

- `feedback_probe.py`：UART生フレームのCRCと位置の有限性を確認する。
- `feedback_bridge_probe.py`：UARTからloopbackまでの転送を確認する。
- `command_probe.py`：停止フラグ付き・速度0・キック0・ドリブル0のmode 3を1回送り、Mainのカウンタ反射を確認する。

途中で失敗した場合も、UARTを使う診断プロセスの終了とサービス復帰を確認する。走行・カメラ追従の確認を兼ねる試験ではない。

## ビルドとテスト

[セットアップ](../SETUP.md)と`cm4/build.sh`を参照する。`robot_packet_layout_test.cpp`は制御・feedbackのサイズと配置、CRCの標準ベクタと破損検出を確認する。Python側の配置・CRC・種別判定は次で検査できる。

```powershell
python -m unittest host.lib.feedback.test_packet_layout host.lib.feedback.test_receiver
```

## Cubie A7ZのSPI2疎通試験

CubieA7Z_Power_V1のJ13とmother_4steer_v3のJ15を専用バスで接続する。電源を別配線で供給する場合はJ13の6番を空ける。MainのPC6がプルアップ入力になる疎通試験対応FWを先に書き込む。PC6を出力する旧FWに戻す場合は先にハーネスを外す。

| 信号 | A7Z物理ピン | Power J13 | Main J15 | STM32 |
|---|---:|---:|---:|---|
| CS | 7 | 1 | 2 | PC6 |
| SCK | 11 | 2 | 3 | PB13 |
| MOSI | 29 | 3 | 5 | PB15 |
| MISO | 31 | 4 | 4 | PB14 |
| GND | GND | 5 | 1 | GND |

Radxa OSでこのリポジトリのルートから次を実行する。PB0〜PB3を使う他のオーバーレイと併用しない。

~~~sh
sudo dtc -@ -I dts -O dtb -o /boot/dtbo/a7z-spi2.dtbo cm4/hardware/a7z-spi2.dts
sudo u-boot-update
sudo install -m 755 cm4/bridge/spi_probe.py /usr/local/bin/a7z-spi-probe
sudo reboot
~~~

再接続後、spidevグループのユーザーで次を実行する。中継を導入済みの場合は、先に `sudo systemctl stop atlas-spi` を実行し、試験後に `sudo systemctl start atlas-spi` で戻す。

~~~sh
a7z-spi-probe --hz 1000000 --count 1000
~~~

/dev/spidev2.0をMode 0で使用する。最初に同期用の転送を入れ、前回の要求に対する応答を128バイトすべて照合する。不一致があれば終了コード1を返す。試験中に同じデバイスを他のプロセスから使用しない。機体の制御指令や共通帰還は扱わない。

## Cubie A7Zの指令と帰還

0番機では上記の配線とオーバーレイを使い、Mainに `Script/build_atlas.ps1 -Spi` のFWを搭載する。[Atlas Subの更新](firmware_update.md#cubie-a7zからatlas-subを更新する)にはJ15を使う。J13 UARTを使うMain自身のFW更新には別途配線が必要になる。A7Z側ではradxaユーザーとspidevグループを使う。リポジトリのルートから次を実行する。

~~~sh
bash cm4/build.sh --no-tests --targets=bridge
sudo install -d /opt/atlas-spi
sudo install -m755 cm4/bin/ai_cmd_v2.out cm4/bin/robot_feedback.out cm4/bridge/atlas_spi.py /opt/atlas-spi/
sudo install -m644 cm4/deploy/systemd/atlas-spi.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now atlas-spi
~~~

wlan0に192.168.20.100が付くと2プロセスが起動される。UDP 12345で受けた指令は専用ソケットで帰還側に渡される。帰還側だけが/dev/spidev2.0を開き、[SPI2転送](../specs/common/atlas_spi.md)を繰り返す。待機中の指令は8 ms未満の最新1件だけを送る。片方が終了すると両方が再起動される。UART版と同時に起動しない。

PCからUDP 12360で共通帰還を購読し、停止指令の番号と帰還のbyte 3を照合する。駆動状態、制御診断、操舵範囲、移動推定診断は224.5.20.100のUDP 50400で受信する。
