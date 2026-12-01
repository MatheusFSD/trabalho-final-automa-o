#!/usr/bin/env bash
# Compila o workspace e abre a simulação dentro do chroot ROS 2 Jazzy.
# Uso (no PowerShell, na pasta do projeto):
#   wsl -d Ubuntu -u root -- bash tools/wsl_run.sh            # compila e roda
#   wsl -d Ubuntu -u root -- bash tools/wsl_run.sh build      # só compila
#   wsl -d Ubuntu -u root -- bash tools/wsl_run.sh <cmd...>   # roda um comando com o ROS carregado
set -euo pipefail

ROOT=${ROOT:-/opt/robotica-jazzy}
bash "$(dirname "$0")/wsl_mount.sh" >/dev/null

INNER=$(mktemp -p "$ROOT/tmp" run.XXXX.sh)
cat > "$INNER" <<'EOF'
set -e
source /opt/ros/jazzy/setup.bash
cd /work
if [ "${1:-run}" = run ] || [ "${1:-}" = build ]; then
  colcon build --symlink-install --event-handlers console_direct- \
    --cmake-args -DBUILD_TESTING=OFF
fi
source /work/install/setup.bash
case "${1:-run}" in
  build) ;;
  run)   exec ros2 launch poi_navigation poi_world.launch.py ;;
  *)     exec "$@" ;;
esac
EOF

exec chroot "$ROOT" /usr/bin/env \
  DISPLAY=:0 WAYLAND_DISPLAY= XDG_RUNTIME_DIR=/tmp/xdg QT_X11_NO_MITSHM=1 \
  LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-0} \
  LD_LIBRARY_PATH=/usr/lib/wsl/lib GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12} \
  MESA_D3D12_DEFAULT_ADAPTER_NAME=${GPU_NAME:-NVIDIA} \
  QT_QPA_PLATFORM=xcb HOME=/root LANG=en_US.UTF-8 \
  /bin/bash -c 'mkdir -p /tmp/xdg && chmod 700 /tmp/xdg && exec bash "$0" "$@"' "/tmp/$(basename "$INNER")" "$@"
