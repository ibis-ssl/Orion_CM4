# Orion_CM4

Orion 用 CM4 制御、カメラ配信、ホスト側監視ツール一式です。

## ディレクトリ構成

実行場所で大きく分けています。

- `host/`
  - ホスト PC 上で実行する Python CLI / Qt GUI です。
  - 実行アプリケーションは `host/apps/`、共通ライブラリは `host/lib/` に置きます。
- `cm4/`
  - Raspberry Pi CM4 上で実行するコードとセットアップ資材です。
  - `lancher.py`, `setup.sh`, `control_server.service`, `bridge/`, `camera/`
- `host/robot-manager/`
  - 複数台の CM4 を操作する Web 管理 UI です。
- `doc/`
  - 仕様と運用メモです。日本語で記述します。

## 共通仕様の取得

`specs/`はGitサブモジュールです。文書を読む環境で次を実行します。

```powershell
git submodule update --init specs
```

## CM4 側

CM4 側のセットアップ:

```bash
cd /home/ibis/Orion_CM4
chmod +x cm4/setup.sh
./cm4/setup.sh
```

`cm4/setup.sh` は C++ ブリッジを `cm4/bin/` にビルドし、カメラサーバーを `cm4/camera/dist/` にビルドし、`cm4/control_server.service` を systemd に登録します。

`cm4/lancher.py` は `:8000` の FastAPI サーバーとして動き、`/start`, `/stop`, `/status` を提供します。

## ホスト側

ホスト PC 側の依存導入:

```powershell
uv sync
```

主な実行コマンド:

```powershell
uv run cm4-control scan
uv run host-launcher
uv run --extra main-gui main-network-gui
uv run cam-viewer --machine-no 10
uv run robot-feedback-viewer --machine-no 10
```

[4WSネットワークGUI](doc/host_tools.md#main-network-gui)は起動時から50 Hzで送信します。L1でモード切替、Optionsで操舵初期校正、R1保持で極座標操作ができます。低速試験で回転数の振動を確認しているため、接地走行は避けてください。

直接 Python module として実行する場合:

```powershell
uv run python -m host.apps.cm4_control_cli scan
uv run python -m host.apps.cm4_camera_cli config --machine-no 10
```

## フリート管理 (OTA・複数台一括設定)

複数台の CM4 へ、ホスト PC から一括で OTA アップデート・SSH 鍵配布・設定配布を行うツールです。

```powershell
uv sync --extra fleet
uv run cm4-fleet bootstrap --all
uv run cm4-fleet deploy --all
uv run cm4-fleet status --all
```

詳細は [フリート管理](doc/fleet.md) を参照してください。

## Web 管理 UI

```powershell
docker compose up --build
```

Docker build context は `host/robot-manager/` です。

## ドキュメント

システム全体で共有する通信契約は[specs](specs/README.md)、CM4内の実装と運用は[概要](doc/overview.md)を入口にします。

| システム共通仕様（specs） | このrepoの実装・操作 |
|---|---|
| [ネットワーク](specs/common/system_overview.md) | [CM4セットアップ](SETUP.md) |
| [制御パケット](specs/common/control_packet.md)、[設定パケット](specs/common/config_packet.md) | [ブリッジ](doc/bridge.md)、[位置制御](doc/position_control.md) |
| [フィードバック](specs/common/feedback_packet.md) | [ホストツール](doc/host_tools.md) |
| [停止判定](specs/common/safety_stop.md) | [カメラ](doc/camera.md) |
| [MCU更新](specs/common/firmware_update.md) | [更新ツール](doc/firmware_update.md)、[フリート管理](doc/fleet.md) |
| [シミュレーション連携](specs/pc/simulation.md) | [sim運用](doc/simulation.md) |

[開発と文書のルール](doc/development.md)に従って更新します。
