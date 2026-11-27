#!/usr/bin/env bash
set -eo pipefail

bundle="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ros_setup=/opt/ros/jazzy/setup.bash

if [[ "$HOME" != /home/robot1 || "$(uname -m)" != aarch64 || ! -r "$ros_setup" ]]; then
  echo "Use the ARM64 Robot 2 Pi, with HOME=/home/robot1 and ROS 2 Jazzy at $ros_setup." >&2
  exit 2
fi
for command in colcon curl unzip python3 install cmp diff sha256sum; do
  command -v "$command" >/dev/null || { echo "Missing command: $command" >&2; exit 2; }
done

workspaces=(ros2_ws nav2_ws webots_ws)
library=.local/lib/lgpio_diag_20261006_final/liblgpio.so.1
deploy_paths=(
  robot2_custom_frontier_visual_run.sh
  robot2_custom_frontier_visual_stop.sh
  robot2_resilient.rviz
  fastdds_localhost.xml
  .local/zenoh-bridge-ros2dds/robot2_interpi_unknown_pose.json5
  .local/zenoh-bridge-ros2dds/robot2_custom_frontier_rviz_readonly.json5
  "$library"
  .local/lib/lgpio_diag_20261006_final/BUILD_INFO.txt
)

# An interrupted build can be resumed with identical source and configs.
for ws in "${workspaces[@]}"; do
  if [[ -e "$HOME/$ws/src" ]] &&
     ! diff --brief --recursive --exclude=.git --exclude=__pycache__ \
       "$bundle/$ws/src" "$HOME/$ws/src"; then
    echo "Existing source differs in $HOME/$ws/src. Use a fresh deployment." >&2
    exit 2
  fi
done
for path in "${deploy_paths[@]}"; do
  if [[ -e "$HOME/$path" ]] && ! cmp -s "$bundle/$path" "$HOME/$path"; then
    echo "Existing file differs: $HOME/$path" >&2
    exit 2
  fi
done

printf '%s  %s\n' bbf368cc1de8ca7b9af587b9231ea934b85fbe7288b58dca3756e0faff0119d4 \
  "$bundle/$library" | sha256sum -c -
for path in "${deploy_paths[@]}"; do
  mode=644
  [[ "$path" == *.sh ]] && mode=755
  install -Dm "$mode" "$bundle/$path" "$HOME/$path"
done
for ws in "${workspaces[@]}"; do
  mkdir -p "$HOME/$ws/src"
  cp -a "$bundle/$ws/src/." "$HOME/$ws/src/"
done

version=1.10.0
bridge_dir="$HOME/.local/zenoh-bridge-ros2dds/$version"
if [[ ! -x "$bridge_dir/zenoh-bridge-ros2dds" ]]; then
  scratch="$(mktemp -d)"
  trap 'rm -f -- "$scratch/bridge.zip" "$scratch/zenoh-bridge-ros2dds"; rmdir -- "$scratch"' EXIT
  archive="zenoh-plugin-ros2dds-$version-aarch64-unknown-linux-gnu-standalone.zip"
  curl --fail --location --retry 2 \
    "https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/releases/download/$version/$archive" \
    -o "$scratch/bridge.zip"
  unzip -jq "$scratch/bridge.zip" '*zenoh-bridge-ros2dds' -d "$scratch"
  install -Dm 755 "$scratch/zenoh-bridge-ros2dds" "$bridge_dir/zenoh-bridge-ros2dds"
fi

source "$ros_setup"
if [[ "${ROBOT2_INSTALL_ROSDEP:-0}" == 1 ]]; then
  rosdep install --from-paths "$HOME/ros2_ws/src" "$HOME/nav2_ws/src" \
    "$HOME/webots_ws/src" --ignore-src --rosdistro jazzy -y
fi

# The runner checks this exact interpreter path before it starts the stack.
venv="$HOME/.local/share/pipx/venvs/colcon-common-extensions"
if [[ ! -x "$venv/bin/python" ]]; then
  python3 -m venv --system-site-packages "$venv"
fi
"$venv/bin/python" -c 'import numpy; from geometry_msgs.msg import Twist, TwistStamped'
python3 -c 'import cv2, numpy, scipy; from PIL import Image; import rosbag2_py'

export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
for ws in "${workspaces[@]}"; do
  args=(-DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release)
  if [[ "$ws" == nav2_ws ]]; then
    args+=(-DBTCPP_UNIT_TESTS=OFF -DBTCPP_BUILD_TOOLS=OFF -DBTCPP_EXAMPLES=OFF)
  elif [[ "$ws" == webots_ws ]]; then
    args+=("-DLGPIO_LIBRARY=$HOME/$library")
  fi
  (cd "$HOME/$ws" && colcon build --executor sequential --cmake-args "${args[@]}")
  source "$HOME/$ws/install/setup.bash"
done

lattice="share/nav2_smac_planner/sample_primitives/2cm_resolution/0.12m_turning_radius/diff/output.json"
test -s "$(ros2 pkg prefix nav2_smac_planner)/$lattice"
motor="$(ros2 pkg prefix my_epuck_project_cpp)/lib/my_epuck_project_cpp/real_diffdrive_node_cpp"
resolved="$(LD_LIBRARY_PATH="$(dirname "$HOME/$library"):${LD_LIBRARY_PATH:-}" ldd "$motor" |
  awk '$1 == "liblgpio.so.1" {print $3}')"
if [[ -z "$resolved" || "$(readlink -f "$resolved")" != "$(readlink -f "$HOME/$library")" ]]; then
  echo "Motor binary did not resolve the supplied liblgpio.so.1: $resolved" >&2
  exit 2
fi
printf 'Robot 2 overlays built under %s.\n' "$HOME"
