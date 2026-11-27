#!/usr/bin/env bash
set -euo pipefail

if [[ "$${ROBOT_HANDOFF_PROXY:-1}" == 1 ]]; then
  source "$HOME/.v2ray-wsl-proxy.sh"
  proxy_on
  trap proxy_off EXIT
  proxy_test
fi

sudo --preserve-env=http_proxy,https_proxy,no_proxy apt-get update
sudo --preserve-env=http_proxy,https_proxy,no_proxy apt-get install -y curl ca-certificates software-properties-common unzip locales \
  python3-numpy python3-scipy python3-opencv python3-pil openssh-client
sudo --preserve-env=http_proxy,https_proxy,no_proxy add-apt-repository -y universe

sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

ROS_APT_SOURCE_VERSION="$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | awk -F'"' '{print $4}')"
UBUNTU_CODENAME="$(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}")"
curl -fL -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${UBUNTU_CODENAME}_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo --preserve-env=http_proxy,https_proxy,no_proxy apt-get update
sudo --preserve-env=http_proxy,https_proxy,no_proxy apt-get install -y ros-jazzy-desktop ros-jazzy-rmw-cyclonedds-cpp \
  ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-sqlite3 \
  ros-dev-tools python3-colcon-common-extensions python3-rosdep

set +u
source /opt/ros/jazzy/setup.bash
set -u
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update

OVERLAY="$HOME/robot_physical_interfaces_compat"
rosdep install --from-paths "$OVERLAY/src" --ignore-src --rosdistro jazzy -r -y
cd "$OVERLAY"
colcon --log-base log_isolated build --symlink-install \
  --build-base build_isolated \
  --install-base install_isolated
case "$(dpkg --print-architecture)" in
  amd64) ZENOH_ARCH=x86_64-unknown-linux-gnu ;;
  arm64) ZENOH_ARCH=aarch64-unknown-linux-gnu ;;
  *) echo "Unsupported WSL architecture" >&2; exit 1 ;;
esac
ZENOH_DIR="$HOME/.local/zenoh-bridge-ros2dds/1.10.0"
mkdir -p "$ZENOH_DIR/unpacked"
curl -fL -o /tmp/zenoh-bridge.zip \
  "https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/releases/download/1.10.0/zenoh-plugin-ros2dds-1.10.0-${ZENOH_ARCH}-standalone.zip"
unzip -q -o /tmp/zenoh-bridge.zip -d "$ZENOH_DIR/unpacked"
BRIDGE_BIN="$(find "$ZENOH_DIR/unpacked" -type f -name zenoh-bridge-ros2dds -print -quit)"
test -n "$BRIDGE_BIN"
install -m 755 "$BRIDGE_BIN" "$ZENOH_DIR/zenoh-bridge-ros2dds"

printf 'WSL dependencies installed. Windows FFmpeg and Windows firewall/portproxy setup are separate.\n'