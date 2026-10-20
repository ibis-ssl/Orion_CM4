# MCUファームウェア更新

CM4からUART接続のOrionMain（STM32G474）を更新し、OrionMainをゲートウェイとしてCAN上のSub、左右BLDC、Power（STM32F303）を更新する。OrionMainはA/Bスロット、CANノードは単一アプリ領域を使用する。転送データと書込み結果はCRC32Cで確認する。

## 事前準備と運用

更新対象、ノード番号、給電を考慮した更新順序、確定とロールバックの条件は[共通のMCU更新仕様](../specs/common/firmware_update.md)を参照する。以下のコマンドはその順序で個別に実行する例である。

CM4上のPythonには`pyserial`が必要である。`cm4/setup.sh`の依存には含まれていないため、未導入ならネットワークに接続できる環境で導入する。

```bash
python3 -m pip install --user --break-system-packages pyserial
sudo systemctl stop control_server.service
```

UARTを使用する診断プロセスも停止する。更新後に`fw_version_reader.py`で期待イメージと照合し、通常サービスへ戻す。`all_can_updater.py`の給電上の制約は共通仕様に従う。

## 実行例

以下はツールの引数形式を示す。実行前に対象の機体番号、バス、node ID、イメージを照合する。

```bash
python3 cm4/firmware/sub_can_updater_v2.py sub.bin --port /dev/serial0 --node-can1 4
python3 cm4/firmware/sub_can_updater_v2.py bldc.bin --port /dev/serial0 --node-can1 16 --node-can2 17
python3 cm4/firmware/sub_can_updater_v2.py power.bin --port /dev/serial0 --node-can1 100
python3 cm4/firmware/main_ab_updater.py --slot-a main_a.bin --slot-b main_b.bin --port /dev/serial0
python3 cm4/firmware/fw_version_reader.py --port /dev/serial0 \
  --main-a main_a.bin --main-b main_b.bin --sub sub.bin \
  --bldc-can1 bldc.bin --bldc-can2 bldc.bin --power power.bin
```

各コマンドの詳細な引数は`--help`で確認する。通信契約は[共通仕様](../specs/common/firmware_update.md)、CM4側の処理は`cm4/firmware/`の各ツール、Main内部の起動処理はMainリポジトリを参照する。

## 更新後の復帰

更新処理と照合が終わったら次を実行する。

```bash
sudo systemctl start control_server.service
sudo systemctl status control_server.service
```
