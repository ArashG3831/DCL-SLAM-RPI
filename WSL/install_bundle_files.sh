#!/usr/bin/env bash
set -euo pipefail

WSL_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
BUNDLE_ROOT="$(dirname -- "$WSL_DIR")"
HELPERS="$WSL_DIR/helpers"
SOURCE="$WSL_DIR/source"

for name in robot_pair_view robot_pair_video robot1_visual robot1_stop robot2_visual robot2_stop robot_pair_dashboard.py robot_live_reporter.py robot_pair_video_rosbag_export.py robot_pair_ffmpeg robot_pair_map_gaps.py robot_wifi_login; do
  install -m 755 "$HELPERS/$name" "$HOME/$name"
done
install -m 644 "$HELPERS/.v2ray-wsl-proxy.sh" "$HOME/.v2ray-wsl-proxy.sh"
install -m 644 "$HELPERS/.cyclonedds_robot2_loopback.xml" "$HOME/.cyclonedds_robot2_loopback.xml"

if [[ ! -e "$HOME/.robot1_visual.env" ]]; then
  install -m 600 "$WSL_DIR/config_templates/robot1_visual.env.template" "$HOME/.robot1_visual.env"
else
  echo "Keeping existing ~/.robot1_visual.env"
fi

mkdir -p "$HOME/.ssh"
if [[ ! -e "$HOME/.ssh/config" ]]; then
  install -m 600 "$WSL_DIR/config_templates/ssh_config.example" "$HOME/.ssh/config"
else
  echo "Keeping existing ~/.ssh/config; merge aliases from the example if needed"
fi

PROJECT_ROOT="$HOME/webots_peer_lifecycle_validation_20260912_clean_20260915"
INTERFACE_ROOT="$HOME/robot_physical_interfaces_compat/src/my_epuck_interfaces"
mkdir -p "$PROJECT_ROOT/src" "$HOME/robot_physical_interfaces_compat/src"
if [[ ! -e "$PROJECT_ROOT/src/my_epuck_project" ]]; then
  cp -a "$SOURCE/my_epuck_project" "$PROJECT_ROOT/src/my_epuck_project"
else
  echo "Keeping existing $PROJECT_ROOT/src/my_epuck_project"
fi
if [[ ! -e "$INTERFACE_ROOT" ]]; then
  cp -a "$SOURCE/my_epuck_interfaces" "$INTERFACE_ROOT"
else
  echo "Keeping existing $INTERFACE_ROOT"
fi

# Adapt this laptop's copied scripts/config to the current WSL Linux username.
for name in robot_pair_view robot_pair_video robot1_visual robot1_stop robot2_visual robot2_stop robot_pair_dashboard.py robot_live_reporter.py robot_pair_video_rosbag_export.py robot_pair_ffmpeg robot_pair_map_gaps.py robot_wifi_login .robot1_visual.env; do
  if [[ -f "$HOME/$name" ]]; then
    sed -i "s|/home/arash|$HOME|g" "$HOME/$name"
  fi
done

windows_powershell_dir='/mnt/c/Windows/System32/WindowsPowerShell/v1.0'
powershell_path_line='export PATH="/mnt/c/Windows/System32/WindowsPowerShell/v1.0:$PATH"'
if [[ -d "$windows_powershell_dir" ]]; then
  grep -qxF "$powershell_path_line" "$HOME/.bashrc" || printf '\n%s\n' "$powershell_path_line" >> "$HOME/.bashrc"
fi
source_line='source "$HOME/.v2ray-wsl-proxy.sh"'
grep -qxF "$source_line" "$HOME/.bashrc" || printf '\n%s\n' "$source_line" >> "$HOME/.bashrc"
install -m 755 "$WSL_DIR/install_dependencies.sh" "$HOME/install_robot_handoff_dependencies.sh"

printf 'Copied handoff files into %s. Review IP and Windows paths before use.\n' "$HOME"
printf 'Next: source ~/.bashrc, review ~/.ssh/config and ~/.robot1_visual.env, then run bash ~/install_robot_handoff_dependencies.sh\n'