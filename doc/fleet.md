# SBCのフリート管理（cm4-fleet）

Windows・LinuxのPCからOrionとAtlasを同じ台帳で管理します。[初期導入](../SETUP.md)で個体設定を登録してください。既設CM4でも、構成別配備の初回は本体での設定登録が必要です。機体側のネット接続を使わずに両ブリッジをビルドできます。カメラ再構築はOrion専用で、PC経由のインターネット接続を使います。

```powershell
uv sync --extra fleet
```

## インベントリ

[台帳の例](../host/fleet.example.json)をローカルにコピーし、実機の構成名、SSHユーザー、機体番号を設定します。パスワードや鍵は台帳に書きません。以下はAtlas ZEROを0番、Orion CM4を1番とする例です。

```json
{
  "hosts": [
    {"machine_no": 0, "profile": "atlas-zero", "ssh_user": "radxa"},
    {"machine_no": 1, "profile": "orion-cm4", "ssh_user": "ibis"}
  ]
}
```

```powershell
$env:ORION_FLEET_INVENTORY = "$HOME/robots.json"
uv run cm4-fleet status --all
uv run cm4-fleet status --machines 0 --ask-password
uv run cm4-fleet deploy --machines 0 --ask-password --force
```

`--inventory` でも台帳を指定できます。台帳省略時は0～10番のOrionを想定し、ホストの監視用IPリストは0～12番を走査します。混在時は台帳を指定します。番号とIPの重複は許可しません。`--ips` で未知のIPを指定しても配備できません。配備には[共通仕様の機体IP](../specs/common/system_overview.md#機体番号とネットワーク)を使います。

対象の選択は各コマンド共通で次のいずれかを指定します。

```powershell
--all                     # 全機体
--machines "0,1,5-8"      # 機体番号(範囲指定可)
--ips "192.168.20.101,192.168.20.105"  # IP直接指定（deployは台帳登録機のみ）
```

## 初回セットアップ: SSH 鍵のブートストラップ

鍵認証を使う場合は、このPCの公開鍵を配布します。

```powershell
uv run cm4-fleet bootstrap --ips 192.168.20.101
```

- パスワードは環境変数 `ORION_FLEET_PASSWORD` または対話プロンプトでのみ受け付けます(CLI 引数では受け付けません)。
- 配布する公開鍵は `~/.ssh/id_ed25519.pub` / `~/.ssh/id_rsa.pub` を自動検出します。`--pubkey-file` で明示指定も可能です。
- 既存の `authorized_keys` の内容(他の開発者の鍵)は保持したまま追記します。
- 鍵追加後、鍵認証での再接続を検証してから成功を報告します。失敗した場合は他の対象機には影響しません。
- **ホスト鍵を事前に確認してください。** `status` / `deploy` はデフォルトで未知のホスト鍵を拒否するため、事前にこの PC からその機体へ一度も SSH していない場合は失敗します(`bootstrap` はホスト鍵を自動受理し `~/.ssh/known_hosts` に保存します)。

## OTA デプロイ

```powershell
uv run cm4-fleet deploy --all
uv run cm4-fleet deploy --machines "0,1,5-8"
uv run cm4-fleet deploy --ips 192.168.20.101 --ref v1.2.3   # 特定タグ/コミットへ
uv run cm4-fleet deploy --ips 192.168.20.101 --force        # 稼働中でも上書き
uv run cm4-fleet deploy --ips 192.168.20.101 --rebuild-camera  # カメラも再ビルド(ネット到達は自動)
```

処理内容:

1. ホスト側の未コミット差分を検出(デフォルトは拒否、`--allow-dirty` で許可)。
2. `git archive <ref>` で tarball 作成(`.gitignore` 対象は自然に除外されます)。
3. 転送前に台帳と実機の `/etc/ibis-robot/device.json` を照合します。稼働中はスキップし、保守時に限り対象を限定して `--force` を指定します。構成不一致・状態不明・片側停止は強制更新でも拒否します。既存ツリーへ展開後、`cm4/update.sh` が機体を照合し、一時領域でビルドしてサービスを切り替えます。起動確認後に配備版を記録します。
4. 1 台の失敗は他台に影響しません。成功/失敗をステージ付きでサマリ表示します。

### ロールバック

切り替え時の起動確認で失敗した場合、ブリッジ2本と対象unitを直前の版へ戻します。展開済みソースとカメラは自動復旧の対象外です。手動で戻す場合は構成別配備に対応したrefを指定します。個体設定とHSVは通常更新の対象外です。

```powershell
uv run cm4-fleet deploy --ips 192.168.20.101 --ref <過去のコミットやタグ>
```

ブリッジは毎回再ビルドするため数秒〜十数秒で戻せます。カメラコードを含む変更を跨ぐ場合のみ `--rebuild-camera` が必要です。

## オンデマンドインターネット到達 (`cm4-fleet proxy`)

ロボット用 LAN は常時インターネットに到達できません。デバッグ用に一時的にインターネットへ出たい場合、`cm4-fleet proxy` でこの PC 経由の HTTP プロキシトンネルを張れます。

```powershell
uv run cm4-fleet proxy --ips 192.168.20.101
uv run cm4-fleet proxy --all --port 18080   # ポート番号を変える場合
```

- 実現方式は SSH のリバースポートフォワードです。PC 側で軽量な HTTP フォワードプロキシ(`host/lib/fleet/http_proxy.py`)を起動し、paramiko の固定リバースポートフォワード(`ssh -R` 相当、SOCKS 等の追加プロトコル実装は無し)でデバイス側の `127.0.0.1:<port>` へ中継します。外部の `ssh` バイナリには依存しません。
- **オンデマンド専用です。「常時」インターネットに出られるわけではありません。** このコマンドを実行している間・対象デバイスへの SSH セッションが生きている間だけ有効です。PC がスリープ・ネットワーク切断・シャットダウンするとトンネルは切れます。常時稼働のゲートウェイが必要な用途には向きません。
- 前面で動作し続けます。Ctrl+C で全台のトンネルを閉じて終了します。
- デバイス側で使う場合は `http_proxy` / `https_proxy` 環境変数にこのプロキシを指定します:
  ```bash
  https_proxy=http://127.0.0.1:18080 curl -sS https://pypi.org/simple/
  https_proxy=http://127.0.0.1:18080 http_proxy=http://127.0.0.1:18080 python3 -m pip install --user --break-system-packages <package>
  ```
- `apt` は `Acquire::http::Proxy` / `Acquire::https::Proxy` を設定すればこのプロキシ経由で使えます(実機で `apt-get update` の到達を確認済み)。`http_proxy`/`https_proxy` 環境変数だけでは apt には効かないため、`/etc/apt/apt.conf.d/` に設定ファイルを置く必要がある点に注意してください:
  ```bash
  echo 'Acquire::http::Proxy "http://127.0.0.1:18080";'  | sudo tee /etc/apt/apt.conf.d/99-orion-fleet-proxy.conf
  echo 'Acquire::https::Proxy "http://127.0.0.1:18080";' | sudo tee -a /etc/apt/apt.conf.d/99-orion-fleet-proxy.conf
  ```
  (SOCKS はサポート対象外です。`/usr/lib/apt/methods/` に SOCKS 用メソッドが無く、`apt-transport-*` 系パッケージも未導入のため、reverse dynamic forwarding 方式は使えません。今回 HTTP プロキシ方式を採用したのはこのためです。)
- `pip`・`curl`・`git`(`http.proxy=http://127.0.0.1:<port>`)は `http_proxy`/`https_proxy` 環境変数だけで標準の HTTP プロキシとして問題なく使えます(追加パッケージ不要)。
- `cm4-fleet deploy --rebuild-camera` は内部でこの仕組みを自動的に使い、`cm4/update.sh` の `pip install pyinstaller` にプロキシ環境変数を渡します。手動で `cm4-fleet proxy` を先に実行しておく必要はありません。

## 設定配布

```powershell
uv run cm4-fleet push-config --all --target env --file .\fleet-env.txt
uv run cm4-fleet push-config --machines 3 --target hsv --file .\hsv_101.json
uv run cm4-fleet push-config --ips 192.168.20.101 --target authorized-keys --file .\other-dev-key.pub
uv run cm4-fleet push-config --all --target file --file .\local-note.txt --remote-path ".orion_deploy/local-note.txt"
```

`--target hsv` のような機体固有ファイルは、誤って全台へ同一内容を配布しないよう `--all` との併用を拒否します。

`--target env` は `~/.orion_deploy/env` に配置され、`cm4/deploy/systemd/control_server.service` の `EnvironmentFile` から読み込まれます。反映には `sudo systemctl daemon-reload && sudo systemctl restart control_server.service` が必要です(次回 `cm4-fleet deploy` を実行した際にも `cm4/update.sh` が同じ再起動を行うため自動的に反映されます)。

`--target file` / `--remote-path` で git 管理下のパス(`Orion_CM4/` 配下でリポジトリに追跡されているファイル)を指定しないでください。次回 `cm4-fleet deploy` の展開で上書きされ、変更が消えます。機体固有の恒久的な設定は `.orion_deploy/` 配下など git 管理外の場所に配置してください。

## ステータス確認

```powershell
uv run cm4-fleet status --all
```

構成名・状態・配備版を表示します。OrionはHTTP API、AtlasはSSH経由で2つのunitを確認します。両方稼働なら `Running`、両方停止なら `Stopped`、片方のみ稼働または障害なら `Degraded` です。SSHで個体設定を読めても未登録・不一致なら `Unregistered/Mismatch`、接続できなければ `Offline` です。

## 制約

- デプロイ時はブリッジを毎回ビルドします。`--rebuild-camera` を指定した場合、カメラもフルビルドします。
- 複数台の配備にはSSH鍵と非対話sudoが必要です。1台なら `--ask-password` でSSHとsudoに同一のパスワードを指定できます。カメラ再構築時は鍵認証を使用します。
- `cm4-fleet proxy` は常時稼働のインターネットゲートウェイではありません(前述)。デバイスを恒常的にインターネットへ出したい場合は本ツールの対象外です。
- `cm4-fleet proxy` 経由で `apt` を使うには `Acquire::http::Proxy` の設定が必要です(前述)。`http_proxy`/`https_proxy` 環境変数だけでは効きません。

## トラブルシューティング

- `stage=connect` で `Server not found in known_hosts` のようなエラー: その機体に対して `cm4-fleet bootstrap` を先に実行してください。
- `stage=build` で `そのようなファイルやディレクトリはありません`: `git archive` は git に追跡されているファイルのみを含みます。新規ファイルを追加した場合は `git add` してから(コミット前でも `--allow-dirty` で)デプロイしてください。
- `--rebuild-camera` 時に `pip install pyinstaller` が失敗する: `cm4-fleet deploy` は自動でオンデマンドの HTTP プロキシトンネルを張りますが、この PC 自体がインターネットに到達できていることが前提です(PC のネットワーク接続を確認してください)。`stage=proxy` で失敗する場合はリバースフォワード自体の確立に失敗しています。デバイス側で既に `127.0.0.1:18080` を使う別プロセスが動いていないか確認してください。
