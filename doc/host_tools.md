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

以下のCLIとQtビューアはOrionMainと4WS Mainの128バイト生フィードバックを扱います。UDP転送コピーの[共通仕様のUDP同期値](../specs/common/feedback_packet.md#ヘッダ)で機体を自動判別し、両機種とも共通のデコーダを使います。CRC不一致は診断値として表示し、未知の同期値・指定種別との不一致・不正な操舵角符号はdecode errorとして扱います。必要なら`--machine-type orion`または`--machine-type 4ws`で受信する種別を指定できます。共通状態の設計は[specsの提案](../specs/proposals/cm4_status_packet.md)を参照してください。4WS Mainの生データ配信は未実装です。

### `robot-feedback-receiver`

CM4から送信されるMainの生フィードバックをUDP multicastで受信し、共通形式でデコードして標準出力へ出します。受信インターフェイスIPは対象CM4への経路から自動選択します。必要な場合は`--interface-ip`で明示できます。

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
