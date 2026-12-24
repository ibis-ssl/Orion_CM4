# SBCのセットアップ

同一LANの機体には[共通仕様の機体番号](specs/common/system_overview.md#機体番号とネットワーク)を重複なく割り当てます。SBC交換で番号を引き継ぐ場合は旧機を先に切り離します。

| 構成名 | SBC | NIC・UARTの既定値 | 起動方式 |
|---|---|---|---|
| `orion-cm4` | Raspberry Pi Compute Module 4 | `wlan0`・`/dev/serial0` | 制御APIから両ブリッジとカメラを起動 |
| `atlas-zero` | Radxa ZERO | `orionwifi`・`/dev/ttyAML1` | systemdから両ブリッジを直接起動 |
| `atlas-cubie-a7z` | CubieA7Z | 未設定 | 実機未確認のため登録・配備不可 |

## 初期導入

Linuxの一般ユーザーで作業します。OS、固定IPv4、UARTの有効化、ログインユーザーのUARTアクセス権、Python 3、iproute2、sudoとSSHを準備します。ZEROはJ13接続のUART_AO_Bを使用します。UARTコンソールやほかの読み取りプロセスと共有しないでください。fleetの設置先は `/home/<ユーザー>/Orion_CM4` です。

機体を停止してから、**その機体に該当する行だけ**を実行します。以下はOrion 1番機とAtlas 0番機の例です。初期導入にはAPT接続が必要です。

```bash
cd ~/Orion_CM4
bash cm4/setup.sh orion-cm4 1
# または
bash cm4/setup.sh atlas-zero 0
```

初回に `/etc/ibis-robot/device.json` を登録し、機体番号、SBCのモデル、UART、NICのIPv4を照合します。通常更新ではこのファイルを変更しません。既存の設定は引数で上書きできません。配線差がある場合は管理者が以下の形式でファイルを事前に配置し、`check` を実行してください。`serial` と `interface` は省略できます。

```json
{"profile":"atlas-zero","machine_no":0,"serial":"/dev/ttyAML1","interface":"orionwifi"}
```

```bash
python3 cm4/deploy/device.py check
```

既設機で依存とカメラを導入済みの場合は、新しいソースを配置し、初回だけ `sudo python3 cm4/deploy/device.py register orion-cm4 1` のように登録してから `bash cm4/update.sh` を実行できます。構成を変更するときは旧サービスを停止・無効化し、実機設定を照合してから該当する構成のセットアップを行います。

### Orion（CM4）のWi-Fi

`orion-wifi-no-bgscan.service` が、接続中の定期スキャンだけを止めます。NetworkManagerは接続先を登録するとき、300秒ごと（電波が-65 dBm未満なら30秒ごと）のスキャンを付けます。スキャンの約3秒間は指令が約130 msずつ途切れ、機体が細かく止まるためです。接続が切れたときのスキャンと再接続はこれまでどおりで、ルーターを固定しません。

配備だけでは、つながっている接続には効きません。初回の配備後は、機体停止中に再起動してください。`journalctl -b -u orion-wifi-no-bgscan` に「定期スキャンを止めました」と出れば有効です。

接続中はより電波の強いアクセスポイントへ自動で移らなくなります。同じSSIDのアクセスポイントを複数置く場合は注意してください。

### Atlas 0番機のWi-Fi

Radxa ZEROのオンボード無線 `orionwifi` では、機体用の5 GHzアクセスポイントを指定した `Atlas0-SSL-5G`（優先度60、省電力無効）が優先されます。別のアクセスポイントで同じSSIDを使う場合は、BSSIDを固定しない `SSL_ibis-Orion0`（優先度50）も自動接続の候補になります。どちらも機体IPは `192.168.20.100/24` です。

`nmcli -f NAME,DEVICE,AUTOCONNECT,AUTOCONNECT-PRIORITY connection show` と `iw dev orionwifi link` で設定と接続先を確認します。固定を解除する場合は、機体停止中に管理者が `nmcli connection modify Atlas0-SSL-5G connection.autoconnect no` を実行し、`nmcli connection up SSL_ibis-Orion0 ifname orionwifi` で切り替えます。接続の切り替え中はWi-Fiが途切れます。

## 起動と確認

- Orionでは `control_server.service` がHTTP APIを提供します。通常はAPI待機に戻り、ホストから起動します。初期導入時に限り `SKIP_APT_UPGRADE=1`、`SKIP_KERNEL_HEADERS=1`、既存のカメラ実行ファイルがある場合の `SKIP_CAMERA_BUILD=1` を指定できます。
- ZEROでは `orion-bridge.target` が `orion-command.service` と `orion-feedback.service` を起動します。HTTP APIとカメラは起動しません。ホストGUI用Python依存、カーネルヘッダ、PyInstallerの導入は不要です。Orion用MCU更新ツールを適用しないでください。
- [ひな型](cm4/deploy/systemd/)に設置先とユーザーを反映します。機種別の動作は[ブリッジ](doc/bridge.md)、一括更新は[フリート管理](doc/fleet.md)を参照してください。

```bash
# Orion
systemctl status control_server.service
# Atlas ZERO
systemctl status orion-bridge.target orion-command.service orion-feedback.service
journalctl -u orion-feedback.service -u orion-command.service -n 30
```

## HSV 設定（Orion）

カメラサーバーの HSV 設定は、`cm4/lancher.py` 経由で起動した場合に `cm4/runtime/cam_server_v3_hsv.json` に保存されます。

初回起動時は `cm4/camera/default_hsv_config.json` から作成されます。


## 手動ビルド

ビルド定義は `cm4/build.sh` に一本化されています（`cm4/setup.sh` と `cm4/update.sh` は
これを呼ぶだけです）。sudo も apt も使わないので、ホスト PC (x86_64) でもそのまま実行できます。

```bash
./cm4/build.sh                          # ビルド + テスト一式
./cm4/build.sh --no-tests               # ビルドのみ（全 5 本）
./cm4/build.sh --no-tests --targets=bridge # 実機の2本だけ
./cm4/build.sh --no-tests --targets=sim # cm4_sim.out に必要なものだけ（Docker 用）
```

`cm4/update.sh`（`cm4-fleet deploy` 経由）は `--no-tests` で呼びます。デプロイ中の
実機で UDP を bind するテストプロセスを立てないためです。Orionの初期導入ではテストも実行します。ZEROでは実機用ブリッジだけをビルドします。

テスト一式は実機 UART も STM32 も使わないので、ホスト PC でそのまま走ります。

出力は `cm4/bin/` です。

| バイナリ | 用途 |
|---|---|
| `ai_cmd_v2.out` | AI 制御 UDP を受けて UART で STM32 へ送るブリッジ |
| `robot_feedback.out` | STM32 からの 128B feedback を、購読した相手へ unicast で再配信 |
| `robot_packet_layout_test.out` | `robot_packet.h` が crane 側正本からドリフトしていないか検査 |
| `test_position_controller.out` | 位置制御則の単体テスト |
| `cm4_sim.out` | シミュレータ用の CM4 相当プロセス（**ホスト PC 専用**。実機では使わない） |

### ai_cmd_v2.out

- AI指令は自機IPのUDP `12345`へ65バイト（CHECK_COUNTER 1バイト + 指令64バイト）で送る。
- `--debug` バイナリ表示になる。マイコン側には送信されない。
- `-s` オプションでボーレートを変更できる。**デフォルト 1 Mbps**。
- `--serial-port` で UART デバイスを変更できる（既定 `/dev/serial0`）。
- `--ai-cmd-port` / `--local-cam-port` で待ち受けポートを変更できる
  （既定 `12345` / `8890`。ホスト PC でのテスト用）。
- `--robot-id` でロボット ID を明示指定できる。既定は `wlan0` の IPv4 最終オクテット
  `- 100` で、**決定できない場合は 0 号機として動かず終了します**。
- `--machine atlas` では位置制御を行わず、mode 4 は停止指令に変換します。
- Orionでは `--passthrough` で mode 4 を位置制御せず素通しする。G474 は mode 4 を処理しないため、mode 4 の診断では `--debug` と併用し、実機 UART へ送らない。
- `--tx-rate-hz` で位置制御パスの UART 送信レートを変更できる（既定 `100`）。
  500 Hz は G474 メインループ相当ですが UART 占有率 36% になるので、ST-Link で
  `ORE`/`FE`/`NE`/`PE` を確認してから使ってください。
- `--kp` / `--decel` / `--tolerance` / `--command-timeout-ms` / `--feedback-timeout-ms`
  で位置制御の定数を変更できる。
- `-h` で全オプションを表示します。
- **不明なオプションや値の書き忘れがあると起動せずに終了します**。位置制御の
  ゲインとタイムアウトがこの経路に載っているので、打ち間違いを既定値で
  黙って走らせません。

```bash
./cm4/bin/ai_cmd_v2.out --debug
```

位置制御の実装は[位置制御](doc/position_control.md)、通信契約は[specsの制御パケット](specs/common/control_packet.md)を参照してください。

### robot_feedback.out

- `-n` でIP指定(例:101)
- 構成で指定したUARTの**唯一の読み手**です。UART から読んだ 128B を、UDP `12360` へ購読パケットを送った相手
  （送信元 ip:port）へ unicast で再配信します（[購読仕様](specs/common/feedback_subscription.md)）。
  同時に、`127.0.0.1:(50100 + ロボットID)` へ loopback unicast でも常時投げます。
  `ai_cmd_v2.out` はこれを受けて位置制御ループを閉じます。

```bash
./cm4/bin/robot_feedback.out -n 101
```

### cm4_sim.out（ホスト PC 専用）

シミュレータ環境で CM4 の役を演じるプロセスです。実機では使いません。
`ai_cmd_v2.out` と**同一の位置制御ソース**をリンクしています。
使い方は[sim運用](doc/simulation.md)を参照してください。

```bash
./cm4/bin/cm4_sim.out --help
```

Docker イメージ `ghcr.io/ibis-ssl/orion-cm4-sim` も用意しています（crane の
`docker/scenario/docker-compose.yaml` が `cm4-loop` プロファイルで参照します）。

```bash
# ローカルでビルドする場合
docker build -t orion-cm4-sim -f cm4/Dockerfile cm4
docker run --rm --network host --entrypoint tini orion-cm4-sim -- cm4_sim --help
```

`--network host` が必要です。`cm4_sim` は 127.0.0.1 上で simulator-cli と
やり取りするため、独立したネットワーク名前空間では何も届きません。
イメージ内のバイナリ名は `cm4_sim`（`.out` なし）です。
