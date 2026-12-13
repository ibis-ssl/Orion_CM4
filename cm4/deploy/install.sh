#!/usr/bin/env bash
# 個体設定を確認し、稼働中のバイナリを変更せずに更新候補をビルドする。
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
python3 "$here/device.py" check "$@"
stage="$(mktemp -d)"
trap 'rm -rf -- "$stage"' EXIT
SBC_BIN_DIR="$stage" bash "$here/../build.sh" --targets=bridge --no-tests </dev/null
if [[ "${SBC_SUDO_STDIN:-0}" == 1 ]]; then
  sudo -S -p '' python3 "$here/install.py" "$stage"
else
  sudo python3 "$here/install.py" "$stage"
fi
