# 動作環境
- OrionはRaspberry Pi CM4（BCM2711、クアッドコア ARM Cortex-A72）、AtlasはRadxa ZEROで動作する。`cm4/`は共通ソースとし、構成は`cm4/deploy/profiles/`で管理する。CubieA7Zは実機確認まで配備対象外。

# 開発
- 趣味開発の少人数チーム（2～3人）を前提に、変更に必要な最小限の手順を使う。詳細は `doc/development.md` を参照する。
- コードファイルの冒頭に、そのファイルの機能と責務をコメントで記述すること。
- `host/apps/host_lancher.py` と `host/apps/cam_viewer.py` は Windows と Linux の両環境に対応させること。

# ドキュメント
- 日本語・UTF-8で記述すること。
- README・セットアップ手順・仕様書には、現在の実装と運用に対応する内容だけを書く。過去の仕様との比較や変更経緯は書かない。
- 作業記録は `doc/work_log.md`、過去の計画資料は `doc/history/` に分離し、現在の仕様の根拠として扱わない。
- 仕様を変更したら該当文書を同じ変更で更新し、古くなった説明を削除する。重要な構成と文書への入口は `doc/overview.md` に残す。

- システム全体にまたがる仕様（パケット定義、単位、接続契約、停止責務）は`specs/`を正本とし、各repoの実装文書から参照する。
- CM4内の実装・設定・操作はこのrepoの文書に置く。specsへ複製しない。specsからのリンクは実装詳細への入口とする。
- specsの変更はspecs repo内の作業ブランチで行う。未実装の共通設計案は`specs/proposals/`に分離する。
