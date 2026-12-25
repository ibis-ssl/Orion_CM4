# 機体SBCとホストツールの概要

OrionのRaspberry Pi CM4とAtlasのRadxa ZEROは、同じ `cm4/` のソースを使う。機種とSBCの組合せは[構成別設定](../cm4/deploy/profiles/)、機体番号は[個体設定](../SETUP.md)に置く。Cubie A7Zは通常配備の対象外。[Cubie A7Z経由のFW更新](firmware_update.md#cubie-a7zから全基板をspiで更新する)にはMainのJ15を使い、Sub、ステア2枚、電源へはCANで転送する。Cubie A7Zの0番機には[UDPとSPI2の中継](bridge.md#cubie-a7zの指令と帰還)を個別に導入する。Windows/Linuxのホストツールは[フリート台帳](fleet.md)で機体を選択する。

Atlas ZEROは `orion-bridge.target` で指令と帰還を直接起動する。[車輪とVisionによる移動推定](bridge.md#atlasの移動推定)は帰還ブリッジで処理される。[Atlas ZEROのFW更新](firmware_update.md#atlasの更新)にはJ13を使う。カメラと位置制御は対象外。Mainの同期値から判別できるのは機種で、SBCの特定には個体設定を使う。

## 文書の責務と参照方向

```text
各repoのREADME・実装文書 → specsのシステム共通仕様
specsの実装参照リンク → 担当repoの実装・操作文書
```

パケット配置、単位、機体間の接続契約、停止責務はspecsにだけ定義する。CM4内のクラス、プロセス、loopback、カメラ処理、ビルドと操作はこのrepoの文書を正本とする。specsから実装文書へのリンクは詳細を読むための入口で、共通仕様の定義を委譲するものではない。

## システム共通仕様

- [システム構成・機体番号・外部通信](../specs/common/system_overview.md)
- [制御パケット](../specs/common/control_packet.md)
- [位置制御設定パケット](../specs/common/config_packet.md)
- [Main共通feedback](../specs/common/feedback_packet.md)
- [停止判定とタイムアウト](../specs/common/safety_stop.md)
- [MainネットワークGUIのドリブラー・充電・キック操作](host_tools.md#極座標モードの補機操作)
- [MCUの版照会と差分更新](firmware_update.md#共通の照会と差分更新)、[Orionの更新仕様](../specs/common/firmware_update.md)、[Atlasの更新仕様](../specs/common/atlas_firmware_update.md)
- [crane連携](../specs/pc/crane_integration.md)
- [シミュレーション接続契約](../specs/pc/simulation.md)
- [未実装のシステム設計案](../specs/proposals/README.md)

## CM4内の構成

| 場所 | 責務 | 文書 |
|---|---|---|
| `cm4/lancher.py` | FastAPIでプロセスを起動・停止 | この文書の制御API |
| `cm4/bridge/` | AI指令のUART送信とfeedback転送 | [ブリッジ](bridge.md) |
| `cm4/control/` | 実機・simで共有する位置制御器 | [位置制御](position_control.md) |
| `cm4/camera/` | 画像取得・ボール検出・HSV保存 | [カメラ](camera.md) |
| `cm4/firmware/` | MCU更新と非走行確認ツール | [FW更新](firmware_update.md)、[ブリッジ確認](bridge.md#非走行での確認) |
| `cm4/deploy/` | 構成と機体の検証・systemdの生成・サービス切替 | [初期導入](../SETUP.md) |
| `cm4/build.sh`、`setup.sh`、`update.sh` | ビルド・初期導入・軽量更新 | [セットアップ](../SETUP.md) |
| `host/apps/`、`host/lib/` | PC上のCLI・Qt GUIと共通処理 | [ホストツール](host_tools.md) |
| `host/apps/main_network_gui.py` | 4WS MainへのUDP指令、feedback表示、DualSenseでのモード選択・操舵初期化キャリブレーション・極座標操作・[Mode 5 A1の円弧走行・候補選択](bridge.md#atlasの円弧走行と候補選択)と[巻き戻し](bridge.md#atlasの低速操舵)、[制御診断とCSV自動保存](host_tools.md#走行ログの自動保存) | [ネットワークデバッグGUI](host_tools.md#main-network-gui) |
| `host/lib/fleet/` | SSHによる複数台デプロイと設定配布 | [フリート管理](fleet.md) |
| `host/robot-manager/` | Web管理UI | [ホストツール](host_tools.md) |
| `host/atlas_sim` | Atlasの閉ループ走行評価と実機ログ同定 | [実行手順](atlas_sim.md) |
| `cm4/bridge/cm4_sim.cpp` | ホストLinux上のCM4相当プロセス | [sim運用](simulation.md) |

生成したC++バイナリは`cm4/bin/`、機体固有のHSV設定は`cm4/runtime/`に置く。

## 制御API

Orionの`cm4/lancher.py`は既定で`wlan0`のIPv4で待ち受ける。`ORION_CM4_NETWORK_INTERFACE`を設定すると、待受、機体IDの決定、カメラのマルチキャストに指定インターフェースを使う。機体IPは共通のネットワーク仕様に従う。`ORION_CM4_SERIAL_PORT`を設定すると、指令とfeedbackの両ブリッジに指定したUARTを使う。

| API | 動作 |
|---|---|
| `POST /start` | 指令ブリッジ・feedbackブリッジ・カメラサーバーを起動 |
| `POST /stop` | 上記プロセスを停止 |
| `GET /status` | 指令ブリッジのプロセスが存在するかを返す |

`/status`は各周辺機能や通信の健全性を検査しない。カメラの保存先はランチャーが`ORION_CM4_HSV_CONFIG`で指定する。バイナリ欠落などの診断はサービスログと各ツールで確認する。

## 開発と記録

[開発ルール](development.md)に従う。実行ログ・計測CSV・packet capture・一時BINはローカルの`runtime/`等へ保存する。`*.log`とルート`runtime/`はGit管理外である。

[作業ログ](work_log.md)と[過去の計画](history/README.md)は現在の仕様の根拠にしない。
