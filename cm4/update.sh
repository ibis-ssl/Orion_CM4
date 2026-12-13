#!/usr/bin/env bash
# このスクリプトは cm4-fleet deploy から呼び出される軽量更新を担当する。
# cm4/setup.sh と異なり、apt/pip install は一切行わない
# (ロボット用 LAN はインターネットに到達できない前提のため)。
set -euo pipefail

CM4_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
mode="$(python3 "$CM4_DIR/deploy/device.py" check)"
CAMERA_DIR="${CM4_DIR}/camera"

REBUILD_CAMERA=0
for arg in "$@"; do
  case "${arg}" in
    --rebuild-camera) REBUILD_CAMERA=1 ;;
    *)
      echo "不明なオプションです: ${arg}" >&2
      exit 1
      ;;
  esac
done

log() {
  printf '\n[%s] %s\n' "$(date '+%H:%M:%S')" "$*"
}

build_camera_server() {
  if [[ "${REBUILD_CAMERA}" != "1" ]]; then
    log "カメラサーバーの再ビルドをスキップします(--rebuild-camera 指定時のみ実行)"
    return
  fi

  log "カメラサーバーを PyInstaller でビルドします(ネットワーク到達が必要です。cm4-fleet deploy 経由の場合は http_proxy/https_proxy が自動設定されます)"
  python3 -m pip install --user --break-system-packages pyinstaller
  (
    cd "${CAMERA_DIR}"
    python3 -m PyInstaller --clean --distpath dist --workpath build cam_server_v3.spec
  )
  chmod +x "${CAMERA_DIR}/dist/cam_server_v3"
}

if [[ "$EUID" -eq 0 ]]; then
  echo "一般ユーザーで実行してください" >&2
  exit 1
fi
if [[ "$mode" == api ]]; then
  build_camera_server
elif [[ "$REBUILD_CAMERA" == 1 ]]; then
  echo "カメラ非搭載構成です" >&2
  exit 1
fi
bash "$CM4_DIR/deploy/install.sh"
