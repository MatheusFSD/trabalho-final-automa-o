#!/usr/bin/env bash
# Cria um ambiente ROS 2 Jazzy (Ubuntu 24.04) num chroot dentro do WSL.
# Uso (no PowerShell):  wsl -d Ubuntu -u root -- bash tools/wsl_setup.sh
# Só é necessário se você não tiver um Ubuntu 24.04 com ROS 2 Jazzy instalado.
set -euo pipefail

ROOT=${ROOT:-/opt/robotica-jazzy}

mkdir -p "$ROOT"
if [ ! -e "$ROOT/etc/os-release" ]; then
  curl -fL --retry 3 \
    https://cdimage.ubuntu.com/ubuntu-base/releases/24.04/release/ubuntu-base-24.04.5-base-amd64.tar.gz \
    -o /tmp/ubuntu-base-noble.tar.gz
  tar -xzf /tmp/ubuntu-base-noble.tar.gz -C "$ROOT"
  rm -f /tmp/ubuntu-base-noble.tar.gz
fi

bash "$(dirname "$0")/wsl_mount.sh"

curl -fL --retry 3 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o "$ROOT/usr/share/keyrings/ros-archive-keyring.gpg"
echo 'deb [arch=amd64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main' \
  > "$ROOT/etc/apt/sources.list.d/ros2.list"

chroot "$ROOT" /usr/bin/env DEBIAN_FRONTEND=noninteractive /bin/bash -c '
set -e
apt-get update
apt-get install -y --no-install-recommends \
  ca-certificates locales build-essential cmake python3-colcon-common-extensions python3-pip \
  ros-jazzy-ros-base ros-jazzy-rviz2 ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-turtlebot3 ros-jazzy-turtlebot3-msgs ros-jazzy-turtlebot3-simulations \
  ros-jazzy-ros-gz ros-jazzy-tf-transformations python3-transforms3d \
  fonts-dejavu-core mesa-utils
locale-gen en_US.UTF-8
'
echo ROS_JAZZY_READY
