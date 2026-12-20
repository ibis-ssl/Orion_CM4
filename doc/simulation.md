# CM4シミュレータの運用

AtlasのMode 3・5と4輪の応答は[オフライン走行評価](atlas_sim.md)で比較する。

`cm4/bridge/cm4_sim.cpp`はホストLinux上で実機CM4の位置制御を代行する。実機UARTは使わず、`position_controller.cpp`を実機ブリッジと共有する。CM4実機のランチャーからは起動しない。WindowsではWSL等のLinux環境を使う。

crane・simulator-cliとの入力・出力形式、ポート、feedback条件、停止動作の差は[specsの接続契約](../specs/pc/simulation.md)を参照する。

## ビルドと起動

```bash
./cm4/build.sh --no-tests --targets=sim
./cm4/bin/cm4_sim.out --help
./cm4/bin/cm4_sim.out --robot-ids 0 --in-port-base 12400 --out-port 12346 --feedback-port-base 50100
```

`--robot-ids`は担当IDの一覧、`--in-port-base`は機体別入力ポートの基点である。設定パケットは`--config-port`でversion 2（28 B）とversion 3（40 B）の両方を受け、プロセス全体へ適用する。設定受理・拒否の累計は機体ごとに記録する。別のゲインを機体ごとに試すときは担当IDと設定ポートを分けてプロセスを起動する。

診断パケット（100 B）は`224.5.20.(100 + id):(--diag-port-base + id)`（既定`50300 + id`）へ20 Hzの定期送信と状態・設定変化時の送信を行う。simulator-cliへ渡す出力では`FLAGS`のbit 6・7と対応領域をクリアする。

simulator-cli、cm4_sim、craneの順で起動し、各ツールの宛先をspecsの接続契約へ揃える。外部リポジトリの起動オプションはそのリポジトリの手順を参照する。craneは`0.0.0.0`のfeedback受信ポートからcm4_simの購読ポート（`--subscribe-port-base` + id、既定`12360 + id`）へ購読パケットを送る。同一ホストではCM4相当のunicast受信（`127.0.0.1:(50100 + id)`）とcraneの受信ポートが衝突するため、craneの受信ポート基準を`50900`へずらす（[specs](../specs/pc/simulation.md)）。

## 診断と劣化注入

- `--rx-delay-ms`、`--rx-jitter-ms`、`--rx-loss-rate`、`--seed`は、craneからCM4相当への入力側に適用する。mode 3・4の両経路に同じ注入処理がかかる。
- `--vision-echo feedback`は既定で有効。無効にする場合はsimulator-cliの位置照合条件を満たすか確認する。
- `--multicast-if`の既定は`127.0.0.1`であり、診断パケットのmulticastをloopbackに閉じる。実ネットワークへ出す場合だけ送信元IPを指定する。
- feedbackの再配信先は購読パケットの送信元ip:portで決まる。`--subscribe-port-base`は購読を受けるポートで、`--feedback-port-base`（simulator-cliからの入力）とは独立している。
- simulator-cliの`command dropped`が継続する場合は、feedbackの経路と座標を確認する。`POSITION_TARGET`の警告はmode変換を確認する手掛かりになる。

## Dockerビルド

`cm4/Dockerfile`は`build.sh --no-tests --targets=sim`を呼び、生成したバイナリをイメージ内の`/usr/local/bin/cm4_sim`へ配置する。

```bash
docker build -t orion-cm4-sim -f cm4/Dockerfile cm4
docker run --rm --network host --entrypoint tini orion-cm4-sim -- cm4_sim --help
```

`.github/workflows/cm4-sim-docker.yml`はmainへの対象コードのpushと手動起動でイメージを配布し、pull requestではビルドだけを行う。配布時はcrane・simulator-cliとの接続確認と匿名pullの可否を確認する。

## テスト

`./cm4/build.sh`が共通制御器の単体テストと`test_cm4_sim.py`等の結合テストを実行する。UARTとSTM32は不要である。接続相手の実装適合は、これらのローカルテストとは別に確認する。
