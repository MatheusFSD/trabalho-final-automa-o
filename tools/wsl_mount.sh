#!/usr/bin/env bash
# Monta /dev, /proc, /sys, WSLg e o código do projeto dentro do chroot.
# Precisa rodar de novo depois que o WSL reinicia (wsl --shutdown, reboot).
set -euo pipefail

ROOT=${ROOT:-/opt/robotica-jazzy}
REPO=$(cd "$(dirname "$0")/.." && pwd)

cp -L /etc/resolv.conf "$ROOT/etc/resolv.conf"
for item in dev proc sys; do
  mountpoint -q "$ROOT/$item" || mount --rbind "/$item" "$ROOT/$item"
  mount --make-rslave "$ROOT/$item"
done
mkdir -p "$ROOT/mnt/wslg" "$ROOT/tmp/.X11-unix" "$ROOT/work/src"
mountpoint -q "$ROOT/mnt/wslg"     || mount --bind /mnt/wslg "$ROOT/mnt/wslg"
mountpoint -q "$ROOT/tmp/.X11-unix" || mount --bind /tmp/.X11-unix "$ROOT/tmp/.X11-unix"
mkdir -p "$ROOT/usr/lib/wsl"
mountpoint -q "$ROOT/usr/lib/wsl"   || mount --rbind /usr/lib/wsl "$ROOT/usr/lib/wsl"
mountpoint -q "$ROOT/work/src"     || mount --bind "$REPO/src" "$ROOT/work/src"
echo MOUNT_OK
