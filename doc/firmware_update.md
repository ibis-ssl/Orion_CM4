# MCUファームウェア更新

## Cubie A7Zから全基板をSPIで更新する

PCからSSHでA7Zの0番機（192.168.20.100）に接続し、Main、Sub、ステアID 0、ID 1、電源の順でアプリを更新する。Main自身はJ15のSPI、SubとステアID 0はMainのCAN1、ステアID 1と電源はCAN2を使う。[保守転送](../specs/common/atlas_spi.md)と[停止・復旧条件](../specs/common/atlas_firmware_update.md)を参照する。

### 準備

- Mainは4WS_MainFWの `doc/atlas_update.md` に従い、J15に対応したブートとA/B版を初回にST-Linkで導入する。各周辺基板にも対応ブートが必要となる。ブート自体はこのツールの更新対象に含まれない。
- A7Zで `atlas-spi` が稼働し、radxaユーザーで `/dev/spidev2.0` とPython 3のpyserialが使えることを確認する。PCのSSHでホスト鍵を確認し、known_hostsに登録する。SSHとsudoにはradxaユーザーの同じパスワードを使う。
- 全輪を浮かせて固定し、GUI、走行指令、ドリブラー、充電、キック、RTT操作を終了する。更新が終わるまで全基板に給電する。照会だけの場合も中継が一時停止される。

### PCでの実行

Orion_CM4のルートで実行する。パスワードはプロンプトに入力する。対象は `info`、`main`、`sub`、`steer0`、`steer1`、`steer`（2枚）、`power`、`all` から選ぶ。

~~~powershell
uv run --frozen --extra fleet python -m host.apps.atlas_update --machine-no 0 info
uv run --frozen --extra fleet python -m host.apps.atlas_update --machine-no 0 all
uv run --frozen --extra fleet python -m host.apps.atlas_update --machine-no 0 all --apply
~~~

`info` で稼働版を確認する。対象だけを指定すると、既存の成果物と稼働版が照合される。`--apply` を付けると差分だけが書き込まれる。未使用側のMainは `INACTIVE` と表示され、更新の判定には稼働側の版が使われる。Main更新時は反対側へ書き込まれ、仮起動と確定後の両方で起動先、周辺起動、サイズ、ビルドID、CRC32Cが照合される。通常中継の復帰後にPCから停止指令が送られ、帰還のCRCと受理番号が10件照合される。走行前に操舵を初期化キャリブレーションする。

`--build` を追加すると、照合前に対象をビルドする。ビルド時刻が変わると同じソースでも差分になる。内容を確認してから書き込む場合は、ビルドと照合を先に済ませ、次に `--build` を外して `--apply` を付ける。

| 引数 | 既定のリポジトリ | 使用する成果物 |
|---|---|---|
| `--main-repo` | `../CubeProjects/4WS_MainFW` | `build/slot0/app.bin` と `build/slot1/app.bin` |
| `--sub-repo` | `~/STM32CubeIDE/workspace_1.17.0/AtlasSubBoard_V1` | `build/can/<ビルドID>/AtlasSubBoard.asb` の最新。ファイル指定は `--package` |
| `--steer-repo` | `../CubeProjects/G474_SWCLDvier` | `build/Release/G474_SWCLDvier.bin` |
| `--power-repo` | `~/STM32CubeIDE/workspace_1.17.0/F303_boost` | `Debug/F303_boost_app.bin`。Windowsのmake.exeは `C:/ST` 以下のCubeIDEから検索し、`--make` で指定できる |

### 更新が中断した場合

A7Zで起動済みの更新処理はSSHが切れても継続される。再接続して `systemctl is-active atlas-sub-update` と `sudo journalctl -b -t <表示されたjob名> -o cat` を確認する。実行中は再起動や別の更新を行わない。失敗時は転送済みのファイルが表示された作業ディレクトリに残る。

- Mainのブートで通信が途絶えた場合は30秒以上待ち、`info` を再実行する。確定済みなら差分を確認する。仮起動中は同じビルドで `main --confirm` を使う。3回未確定のまま起動した次の起動で旧版に戻る。
- Subが `ASB1BOOT` で待機中なら、同じファイルで `sub --package <パス> --apply` を実行する。全基板の照会ができない間もSub単体で復旧できる。
- ステアの互換CAN更新または電源の転送で失敗したら、Mainの電源と駆動禁止を維持する。失敗した1枚に対して `steer0 --recover`、`steer1 --recover`、`power --recover` のいずれかを使う。失敗状態、対象、サイズ、CRC32C、ビルドIDが一致すると先頭から再転送される。復旧中はビルドし直さない。

## Cubie A7ZからAtlas Subを更新する

MainにはSub更新対応のSPI版を使い、Atlas SubをCAN1に1台だけ接続する。CAN2ではC610とIDが重なる。SubにはASB1のCANブートローダーが必要になる。PCでSSH接続先のホスト鍵を確認してknown_hostsに登録し、Paramikoを用意する。A7ZのradxaユーザーのSSHとsudoに同じパスワードを使う構成を対象とする。

全輪を浮かせ、指令送信、モーター、キック、充電、デバッグ操作を停止し、電源を維持する。AtlasSubBoard_V1で `python Script/build_can.py` を実行して表示された出力先のAtlasSubBoard.asbを使う。PCでこのリポジトリのルートから実行する。

~~~powershell
$pkg = "AtlasSubBoard.asbのフルパス"
uv run --frozen --extra fleet python cm4/firmware/atlas_sub_remote.py info
uv run --frozen --extra fleet python cm4/firmware/atlas_sub_remote.py plan $pkg
uv run --frozen --extra fleet python cm4/firmware/atlas_sub_remote.py apply $pkg
~~~

既定の接続先は192.168.20.100。各操作中はatlas-spiが停止され、[保守転送](../specs/common/atlas_spi.md#atlas-subの保守転送)だけが使われる。planで対象と稼働版を照合する。applyでは一致時に書き込みが省略され、更新後にASB1APP1の版とCRC32Cが検査される。処理終了後は中継が再起動される。

SSHが切れても起動済みの更新処理はA7Zで継続される。再接続後に `systemctl is-active atlas-sub-update` と `sudo journalctl -b -u atlas-sub-update` で確認する。更新中にMainをリセットしない。失敗後にASB1BOOTが返る場合は同じファイルでapplyをやり直す。消去後はアプリを確認するまでMainで駆動が禁止される。照会がタイムアウトした場合はCAN1の配線と給電を確認する。

## 共通の照会と差分更新

先にSBCの `cm4/firmware/` 一式を揃える。Python 3.9以上とpyserialを使う。安定給電で全輪を浮かせ、走行・充電・キック・デバッグを止める。下記の機種別手順でUARTを使うサービスを停止してから、リポジトリ直下で実行する。通信が切れても処理が継続される端末を使う。

- `info` でMain両スロットと各CAN基板を照会する。Atlasのステアは旧ブートが `CAN=legacy`、互換ブートが `CAN=v2` と表示される。
- `plan` で更新対象のbinを指定する。照会と比較だけが実行される。MainはA/Bを両方指定し、稼働側だけで更新の要否を判定する。非稼働側に `DIFFERENT` が表示されても、稼働側が一致していればMainは更新されない。
- 内容を確認し、同じ引数で `plan` を `apply` に置き換える。指定した対象のビルドID・CRC32C・取得可能なサイズが一致した基板は更新されない。新旧の順序は判定しない。F303のSub、BLDC、電源はファイル内の情報だけで識別できないため、配布元と指定先を確認する。
- `UNKNOWN` は空スロット、未対応、無応答、検証失敗を含む。更新対象を照合できなければ書込み前に停止する。書込み後は基板ごとに再照会し、不一致なら後続へ進まない。完了後は機種別の復帰手順に従う。

AtlasではMain、ステア0、ステア1、電源の順に処理される。

```bash
.venv/bin/python cm4/firmware/mcu_update.py atlas info
.venv/bin/python cm4/firmware/mcu_update.py atlas plan \
  --main-a ~/atlas-fw/0.bin --main-b ~/atlas-fw/1.bin \
  --steer0 ~/atlas-fw/steer.bin --steer1 ~/atlas-fw/steer.bin --power ~/atlas-fw/power.bin
```

OrionではSub、右BLDC、左BLDC、電源、Mainの順に処理される。共通ツールでは左右の差分を独立して判定し、1枚ずつ書き込む。

```bash
python3 cm4/firmware/mcu_update.py orion info
python3 cm4/firmware/mcu_update.py orion plan \
  --main-a main_a.bin --main-b main_b.bin --sub sub.bin \
  --bldc-can1 bldc.bin --bldc-can2 bldc.bin --power power.bin
```

## Atlasの更新

Radxa ZEROからMain、ステアID 0と1、電源基板の順に更新する。対象と転送条件は[Atlasの更新仕様](../specs/common/atlas_firmware_update.md)を参照する。初回のみ4WS_MainFWの `doc/atlas_update.md` に従ってST-Linkでブートとアプリを導入する。Main単体のDebug／Release ELFで上書きするとJ13から更新できなくなる。

1. 安定した給電を用意し、全輪を浮かせて固定する。走行、充電、キック、RTTデバッグを停止し、停止と電源電圧を確認する。
2. 4WS_MainFWで `pwsh -File Script/build_atlas.ps1` を実行する。`build/slot0/app.bin` と `build/slot1/app.bin` をそれぞれ `0.bin`、`1.bin` としてRadxaの `~/atlas-fw/` に置く。ステアはV4用アプリ `G474_SWCLDvier.bin`、電源はノード100用 `F303_boost_app.bin` を同じ場所に `steer.bin`、`power.bin` として置く。保存設定とブートを含む全Flashイメージは使わない。
3. 両ブリッジを停止してJ13を占有する。通常は上記の共通ツールを使う。以下は版照会に未対応のMainやステアに初めて対応アプリを導入する場合と復旧時の個別操作で、差分判定を省略する。必要な対象だけ1行ずつ実行し、失敗時は次へ進まない。

```bash
cd ~/Orion_CM4
.venv/bin/python -c 'import serial; print(serial.VERSION)'
sudo systemctl stop orion-command orion-feedback
atlas_fw() { .venv/bin/python cm4/firmware/atlas_updater.py "$@"; }
atlas_fw info
atlas_fw main ~/atlas-fw/0.bin ~/atlas-fw/1.bin
atlas_fw steer0 ~/atlas-fw/steer.bin
atlas_fw steer1 ~/atlas-fw/steer.bin
atlas_fw power ~/atlas-fw/power.bin
atlas_fw restart
atlas_fw info
```

ステアの版照会は対応アプリを導入すれば既存ブートでも使える。互換CAN更新を使う場合は、ステア基板ごとにST-LinkでG474_SWCLDvierの `Script/initial_flash.ps1 -Configuration Release` を実行し、設定保持と基板IDを確認する。共通ツールでは版応答に従って転送方式が選択される。互換ブート導入済みで互換更新が中断したときだけ、状態を確認して同じ対象とファイルで `atlas_fw steer0 ~/atlas-fw/steer.bin --v2` のように再試行する。

Mainは `state=4`（確定）、`step=0/1`（A/B）、`error=1`（周辺起動成功）を確認する。ステアと電源は各コマンドの `verified`、全バイトの書込み、CRCの一致を確認する。ステアの結果は最新1枚分で、Mainの再起動で消える。電源の `power version` が未取得なら配線、給電、CAN2と電源基板の応答を確認する。停止の通知がない場合は消去を開始できない。

- Main転送中に途絶したら30秒以上待ち、`info` で起動先を確認する。仮起動中の `state=3` では同じ2ファイルを指定すると、実行中のサイズ・CRCと周辺起動を確認して確定する。`error=2` は周辺起動失敗。原因を解消して `restart` し、起動先を確認する。未確定のまま3回起動した次の起動では確定済みスロットに戻る。
- CAN書込み中は電源を維持する。通信が切れた場合は `info` で処理中か調べる。処理中は再起動や別基板への更新を行わない。受信中断や失敗時は停止を維持し、同じ対象・同じファイルで再試行する。電源の `state=4 step=0 error=3 written=0` は出力停止を確認できず書込み前に中止した状態。電源基板のCANリセットは基板内のエラー保持時にだけ有効。
- 作業終了後は以下で両ブリッジを起動する。帰還、電圧、全輪停止を確認し、走行前に操舵を初期化キャリブレーションする。

```bash
sudo systemctl start orion-feedback orion-command
systemctl is-active orion-command orion-feedback
```

## Orionの更新

Mainの更新前にSub、左右BLDC、電源の版がすべて取得できることを確認する。仮起動後、稼働スロット・ビルドID・CRC32C・同一照会での周辺4枚の応答が確認されると確定要求が送信される。再起動後も確定状態と同じ版・周辺応答が確認される。未確定なら原因を除去して `python3 cm4/firmware/main_ab_updater.py --slot-a main_a.bin --slot-b main_b.bin --confirm-only` で同一成果物を照合して確定する。周辺起動確認に対応するMainと更新ツールを組み合わせる。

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
