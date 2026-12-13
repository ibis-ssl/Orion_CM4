#!/usr/bin/env bash
# このスクリプトは SBC 側の初期セットアップを担当する。
# 依存パッケージ導入、Python editable install、C++ ブリッジのビルド、
# カメラサーバーの PyInstaller ビルド、systemd 登録をまとめて行う。
set -euo pipefail

CM4_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${CM4_DIR}/.." && pwd)"
CAMERA_DIR="${CM4_DIR}/camera"

APT_PACKAGES=(
  git
  libboost-all-dev
  dkms
  pkg-config
  rsync
  gtkterm
  build-essential
  bc
  python3
  python3-dev
  python3-pip
)

KERNEL_HEADER_PACKAGES=(
  raspberrypi-kernel-headers
  linux-headers-rpi-v8
)

log() {
  printf '\n[%s] %s\n' "$(date '+%H:%M:%S')" "$*"
}

run_sudo() {
  if [[ "${EUID}" -eq 0 ]]; then
    "$@"
  else
    sudo "$@"
  fi
}

install_apt_packages() {
  log "APT パッケージを更新・導入します"
  run_sudo apt update
  if [[ "${SKIP_APT_UPGRADE:-0}" != "1" ]]; then
    run_sudo apt upgrade -y
  fi
  run_sudo apt install -y "${APT_PACKAGES[@]}"
  install_kernel_headers
  run_sudo apt autoremove -y
}

install_kernel_headers() {
  if [[ "${SKIP_KERNEL_HEADERS:-0}" == "1" ]]; then
    log "SKIP_KERNEL_HEADERS=1 のためカーネルヘッダ導入をスキップします"
    return
  fi

  local candidate
  for candidate in "linux-headers-$(uname -r)" "${KERNEL_HEADER_PACKAGES[@]}"; do
    if apt-cache show "${candidate}" >/dev/null 2>&1; then
      log "カーネルヘッダ ${candidate} を導入します"
      run_sudo apt install -y "${candidate}"
      return
    fi
  done

  log "利用可能なカーネルヘッダパッケージが見つかりません。必要な場合は手動で導入してください"
}

install_python_packages() {
  log "Python 依存を導入します"
  python3 -m pip install --user --break-system-packages -e "${REPO_DIR}"
}

build_cpp_binaries() {
  # ビルド定義は cm4/build.sh に一本化している (cm4/update.sh も同じものを呼ぶ)。
  bash "${CM4_DIR}/build.sh"
}

build_camera_server() {
  if [[ "${SKIP_CAMERA_BUILD:-0}" == "1" ]]; then
    log "SKIP_CAMERA_BUILD=1 のためカメラサーバーの再ビルドをスキップします"
    chmod +x "${CAMERA_DIR}/dist/cam_server_v3"
    return
  fi

  log "カメラサーバーを PyInstaller でビルドします"
  python3 -m pip install --user --break-system-packages pyinstaller
  (
    cd "${CAMERA_DIR}"
    python3 -m PyInstaller --clean --distpath dist --workpath build cam_server_v3.spec
  )
  chmod +x "${CAMERA_DIR}/dist/cam_server_v3"
}

main() {
  if [[ "$EUID" -eq 0 ]]; then
    echo "一般ユーザーで実行してください" >&2
    exit 1
  fi
  if [[ $# -eq 2 && ! -e /etc/ibis-robot/device.json ]]; then
    sudo python3 "$CM4_DIR/deploy/device.py" register "$@"
  fi
  mode="$(python3 "$CM4_DIR/deploy/device.py" check "$@")"
  if [[ "$mode" == direct ]]; then
    run_sudo apt update
    run_sudo apt install -y build-essential libboost-dev python3
  else
    install_apt_packages
    install_python_packages
    build_cpp_binaries
    build_camera_server
  fi
  bash "$CM4_DIR/deploy/install.sh" "$@"
}
main "$@"
