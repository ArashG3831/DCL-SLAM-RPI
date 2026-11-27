#!/usr/bin/env bash
set -Ee -o pipefail

# Separate supervised runner for the Robot 2 solo custom-frontier launch.
# The cooperative minimal allocator launch remains separate and is intentionally
# not used here because it requires Robot 1.

SCRIPT_PATH="$(readlink -f "$0")"
STATE_DIR="${ROBOT2_CUSTOM_STATE_DIR:-/tmp/robot2_custom_frontier_visual}"
RUNNER_PID_FILE="$STATE_DIR/runner.pid"
ACTIVE_RUN_FILE="$STATE_DIR/active_run"
LAUNCH_PID_FILE="$STATE_DIR/launch.pid"
BAG_PID_FILE="$STATE_DIR/bag.pid"
BRIDGE_PID_FILE="$STATE_DIR/bridge.pid"
LAUNCH_OWNER_FILE="$STATE_DIR/launch.owner"
BAG_OWNER_FILE="$STATE_DIR/bag.owner"
BRIDGE_OWNER_FILE="$STATE_DIR/bridge.owner"
RUN_LOCK_FILE="$STATE_DIR/runner.lock"
BRIDGE_ROOT="$HOME/.local/zenoh-bridge-ros2dds/1.10.0"
BRIDGE_CONFIG="$HOME/.local/zenoh-bridge-ros2dds/robot2_interpi_unknown_pose.json5"
MAX_RUNTIME_S="${ROBOT2_MAX_RUNTIME_S:-0}"
DISPATCH_ENABLED="${ROBOT2_CUSTOM_DISPATCH_ENABLED:-true}"
MAX_NAVIGATION_GOALS="${ROBOT2_MAX_NAVIGATION_GOALS:-0}"
SLAM_SCAN_TIMING_DIAGNOSTICS="${SLAM_TOOLBOX_SCAN_TIMING_DIAGNOSTICS:-1}"
export SLAM_TOOLBOX_SCAN_TIMING_DIAGNOSTICS="$SLAM_SCAN_TIMING_DIAGNOSTICS"
SLAM_PERF_DIAGNOSTICS="${SLAM_TOOLBOX_PERF_DIAGNOSTICS:-1}"
export SLAM_TOOLBOX_PERF_DIAGNOSTICS="$SLAM_PERF_DIAGNOSTICS"
UNKNOWN_POSE_VALIDATION_ENABLED="${ROBOT2_UNKNOWN_POSE_VALIDATION_ENABLED:-true}"
ROSBAG_RECORDING_ENABLED="${ROBOT2_ENABLE_ROSBAG_RECORDING:-true}"
SOLO_STARTUP_SPIN_ENABLED="true"
ALLOCATOR_VARIANT="${ROBOT2_ALLOCATOR_VARIANT:-v2}"
PHONE_VIEW_ENABLED="${ROBOT2_PHONE_VIEW_ENABLED:-false}"
PHONE_VIEW_PORT="${ROBOT2_PHONE_VIEW_PORT:-8088}"
if ! [[ "$MAX_RUNTIME_S" =~ ^[0-9]+$ ]]; then
  echo "ERROR: ROBOT2_MAX_RUNTIME_S must be a non-negative integer (0 means unlimited)."
  exit 2
fi

case "$ALLOCATOR_VARIANT" in
  v1)
    LAUNCH_FILE="robot2_custom_frontier_solo_launch.py"
    ALLOCATOR_MODULE="my_epuck_project.minimal_frontier_allocator"
    COMPACT_CANDIDATE_PAYLOAD=false
    ;;
  v2)
    LAUNCH_FILE="robot2_custom_frontier_solo_v2_launch.py"
    ALLOCATOR_MODULE="my_epuck_project.minimal_frontier_allocator_v2"
    COMPACT_CANDIDATE_PAYLOAD=true
    ;;
  *)
    echo "ERROR: ROBOT2_ALLOCATOR_VARIANT must be v1 or v2."
    exit 2
    ;;
esac
FINISHED=0
UNKNOWN_POSE_ACCEPTANCE_REPORTED=0

case "$DISPATCH_ENABLED" in
  true|false) ;;
  *)
    echo "ERROR: ROBOT2_CUSTOM_DISPATCH_ENABLED must be true or false."
    exit 2
    ;;
esac

case "$UNKNOWN_POSE_VALIDATION_ENABLED" in
  true|false) ;;
  *)
    echo "ERROR: ROBOT2_UNKNOWN_POSE_VALIDATION_ENABLED must be true or false."
    exit 2
    ;;
esac

case "$ROSBAG_RECORDING_ENABLED" in
  true|false) ;;
  *)
    echo "ERROR: ROBOT2_ENABLE_ROSBAG_RECORDING must be true or false."
    exit 2
    ;;
esac

case "$PHONE_VIEW_ENABLED" in
  true|false) ;;
  *)
    echo "ERROR: ROBOT2_PHONE_VIEW_ENABLED must be true or false."
    exit 2
    ;;
esac
if ! [[ "$PHONE_VIEW_PORT" =~ ^[0-9]+$ ]] ||
   [ "$PHONE_VIEW_PORT" -lt 1024 ] || [ "$PHONE_VIEW_PORT" -gt 65535 ]; then
  echo "ERROR: ROBOT2_PHONE_VIEW_PORT must be an integer from 1024 to 65535."
  exit 2
fi

mkdir -p "$STATE_DIR"

process_matches() {
  local pid="${1:-}"
  local expected="${2:-}"
  [[ "$pid" =~ ^[0-9]+$ ]] || return 1
  kill -0 "$pid" 2>/dev/null || return 1
  [ -r "/proc/$pid/cmdline" ] || return 1
  tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null | grep -Fq "$expected"
}

process_start_ticks() {
  local pid="$1"
  [ -r "/proc/$pid/stat" ] || return 1
  awk '{print $22}' "/proc/$pid/stat"
}

process_run_id() {
  local pid="$1"
  [ -r "/proc/$pid/environ" ] || return 1
  tr '\0' '\n' < "/proc/$pid/environ" 2>/dev/null |
    sed -n 's/^ROBOT2_OBSERVER_RUN_ID=//p' | head -n 1
}

owner_field() {
  local file="$1"
  local key="$2"
  [ -r "$file" ] || return 1
  awk -F= -v wanted="$key" '$1 == wanted {print substr($0, index($0, "=") + 1); exit}' "$file"
}

record_group_owner() {
  local pid="$1"
  local file="$2"
  local kind="$3"
  local expected="$4"
  local pgid=""
  local sid=""
  local start_ticks=""
  for _ in 1 2 3 4 5; do
    if process_matches "$pid" "$expected"; then
      pgid="$(ps -p "$pid" -o pgid= 2>/dev/null | tr -d '[:space:]')"
      sid="$(ps -p "$pid" -o sid= 2>/dev/null | tr -d '[:space:]')"
      start_ticks="$(process_start_ticks "$pid" 2>/dev/null || true)"
      if [ "$pgid" = "$pid" ] && [ "$sid" = "$pid" ] && \
         [[ "$start_ticks" =~ ^[0-9]+$ ]]; then
        {
          echo "kind=$kind"
          echo "pid=$pid"
          echo "pgid=$pgid"
          echo "sid=$sid"
          echo "start_ticks=$start_ticks"
          echo "expected=$expected"
          echo "run_id=${ROBOT2_OBSERVER_RUN_ID:-}"
          echo "runner_pid=$$"
        } > "$file"
        return 0
      fi
    fi
    sleep 0.05
  done
  return 1
}

owned_group_live() {
  local file="$1"
  local expected="$2"
  local pid="$(owner_field "$file" pid 2>/dev/null || true)"
  local pgid="$(owner_field "$file" pgid 2>/dev/null || true)"
  local sid="$(owner_field "$file" sid 2>/dev/null || true)"
  local start_ticks="$(owner_field "$file" start_ticks 2>/dev/null || true)"
  local run_id="$(owner_field "$file" run_id 2>/dev/null || true)"
  local member_run_id=""
  local member_pid=""
  local member_pgid=""
  local member_sid=""
  local member_stat=""
  [[ "$pid" =~ ^[0-9]+$ && "$pgid" =~ ^[0-9]+$ && "$sid" =~ ^[0-9]+$ ]] || return 1
  [[ "$start_ticks" =~ ^[0-9]+$ && "$pgid" = "$pid" && "$sid" = "$pid" ]] || return 1
  if process_matches "$pid" "$expected"; then
    [ "$(ps -p "$pid" -o pgid= 2>/dev/null | tr -d '[:space:]')" = "$pgid" ] || return 1
    [ "$(ps -p "$pid" -o sid= 2>/dev/null | tr -d '[:space:]')" = "$sid" ] || return 1
    [ "$(process_start_ticks "$pid" 2>/dev/null || true)" = "$start_ticks" ] || return 1
  fi
  while read -r member_pid member_pgid member_sid member_stat; do
    [ "$member_pgid" = "$pgid" ] || continue
    [ "$member_sid" = "$sid" ] || continue
    [[ "$member_stat" != Z* ]] || continue
    if [ -n "$run_id" ]; then
      member_run_id="$(process_run_id "$member_pid" 2>/dev/null || true)"
      [ "$member_run_id" = "$run_id" ] || continue
    else
      process_matches "$member_pid" "$expected" || continue
    fi
    local member_start="$(process_start_ticks "$member_pid" 2>/dev/null || true)"
    [[ "$member_start" =~ ^[0-9]+$ ]] || continue
    [ "$member_start" -ge "$start_ticks" ] || continue
    return 0
  done < <(ps -eo pid=,pgid=,sid=,stat= 2>/dev/null)
  return 1
}

any_owned_group_live() {
  owned_group_live "$LAUNCH_OWNER_FILE" "robot2_custom_frontier_solo_launch.py" || \
    owned_group_live "$LAUNCH_OWNER_FILE" "robot2_custom_frontier_solo_v2_launch.py" || \
    owned_group_live "$BAG_OWNER_FILE" "ros2 bag record" || \
    owned_group_live "$BRIDGE_OWNER_FILE" "zenoh-bridge-ros2dds"
}

runner_alive() {
  [ -s "$RUNNER_PID_FILE" ] || return 1
  process_matches "$(<"$RUNNER_PID_FILE")" "$SCRIPT_PATH"
}

active_run() {
  local runner_pid=""
  local run_dir=""
  local launch_pid=""
  [ -s "$RUNNER_PID_FILE" ] || return 1
  runner_pid="$(<"$RUNNER_PID_FILE")"
  process_matches "$runner_pid" "$SCRIPT_PATH" || return 1
  [ -s "$ACTIVE_RUN_FILE" ] || return 1
  run_dir="$(<"$ACTIVE_RUN_FILE")"
  [ -d "$run_dir" ] || return 1
  [ -s "$LAUNCH_PID_FILE" ] || return 1
  launch_pid="$(<"$LAUNCH_PID_FILE")"
  kill -0 "$launch_pid" 2>/dev/null || return 1
    ps -p "$launch_pid" -o args= 2>/dev/null | grep -Eq \
    "robot2_custom_frontier_solo(_v2)?_launch.py" || return 1
  printf '%s\n' "$run_dir"
}

remove_stale_state() {
  if [ -s "$RUNNER_PID_FILE" ] && ! runner_alive && ! any_owned_group_live; then
    rm -f "$RUNNER_PID_FILE"
  fi
  if [ -s "$ACTIVE_RUN_FILE" ] && ! active_run >/dev/null 2>&1 && \
     ! any_owned_group_live; then
    rm -f "$ACTIVE_RUN_FILE" "$LAUNCH_PID_FILE" "$BAG_PID_FILE" \
      "$BRIDGE_PID_FILE" "$LAUNCH_OWNER_FILE" "$BAG_OWNER_FILE" \
      "$BRIDGE_OWNER_FILE"
  fi
}

unmanaged_stack_processes() {
  local pid=""
  local args=""
  while read -r pid args; do
    [ -n "$pid" ] || continue
    [ "$pid" = "$$" ] && continue
    if runner_alive && [ "$pid" = "$(<"$RUNNER_PID_FILE")" ]; then
      continue
    fi
    case "$args" in
      *real_diffdrive_node_cpp*|*d500_ros2_scan_cpp*|*static_transform_publisher*|*async_slam_toolbox_node*|*controller_server*|*planner_server*|*behavior_server*|*bt_navigator*|*lifecycle_manager_navigation*|*frontier_candidate_generator*|*frontier_proposal_adapter*|*unknown_pose_frontend*|*unknown_pose_validation_observer*|*cooperative_experiment_logger*|*frontier_explorer*|*minimal_frontier_allocator*|*distributed_frontier_assignment*|*robot2_cpp_slam_frontier_launch.py*|*robot2_custom_frontier_solo_launch.py*|*robot2_custom_frontier_solo_v2_launch.py*|*robot2_cooperative_allocator_launch.py*|*robot2_solo_frontier_launch.py*)
        printf 'pid=%s %s\n' "$pid" "$args"
        ;;
    esac
  done < <(ps -eo pid=,args= 2>/dev/null || true)
}

unmanaged_zenoh_processes() {
  local pid=""
  local args=""
  while read -r pid args; do
    [ -n "$pid" ] || continue
    [ "$pid" = "$$" ] && continue
    case "$args" in
      *zenoh-bridge-ros2dds*)
        if ! [ -s "$BRIDGE_PID_FILE" ] || [ "$pid" != "$(<"$BRIDGE_PID_FILE")" ]; then
          printf 'pid=%s %s\n' "$pid" "$args"
        fi
        ;;
    esac
  done < <(ps -eo pid=,args= 2>/dev/null || true)
}

preflight() {
  remove_stale_state
  if any_owned_group_live; then
    echo "ERROR: stale owned Robot 2 process group detected; run the scoped stop script."
    exit 2
  fi
  if active_run >/dev/null 2>&1; then
    echo "Existing healthy custom-frontier Robot 2 run detected; reusing: $(active_run)"
    exit 0
  fi
  if [ -s /tmp/robot2_full_visual_runner.pid ] && \
     process_matches "$(< /tmp/robot2_full_visual_runner.pid)" "robot2_full_visual_run.sh"; then
    echo "ERROR: baseline robot2_full_visual_run.sh is active; refusing a duplicate hardware stack."
    exit 2
  fi
  local conflicts="$(unmanaged_stack_processes)"
  if [ -n "$conflicts" ]; then
    echo "ERROR: unmanaged Robot 2 processes detected; nothing was killed."
    printf '%s\n' "$conflicts"
    exit 2
  fi
  local bridges="$(unmanaged_zenoh_processes)"
  if [ -n "$bridges" ]; then
    echo "ERROR: unmanaged Zenoh bridge detected; nothing was killed."
    printf '%s\n' "$bridges"
    exit 2
  fi
}

signal_owned_group() {
  local signal="$1"
  local file="$2"
  local expected="$3"
  local pgid="$(owner_field "$file" pgid 2>/dev/null || true)"
  owned_group_live "$file" "$expected" || return 0
  [[ "$pgid" =~ ^[0-9]+$ ]] || return 0
  kill -"$signal" -- "-$pgid" 2>/dev/null || true
}

stop_owned_groups() {
  local deadline_ns=$(( $(date +%s%N) + 20000000000 ))
  local term_sent=0
  local live=1
  signal_owned_group INT "$BAG_OWNER_FILE" "ros2 bag record"
  signal_owned_group INT "$LAUNCH_OWNER_FILE" "$LAUNCH_FILE"
  signal_owned_group INT "$BRIDGE_OWNER_FILE" "zenoh-bridge-ros2dds"
  while [ "$(date +%s%N)" -lt "$deadline_ns" ]; do
    live=0
    any_owned_group_live && live=1
    [ "$live" -eq 0 ] && return 0
    if [ "$term_sent" -eq 0 ] && [ "$(date +%s%N)" -ge "$(( deadline_ns - 10000000000 ))" ]; then
      signal_owned_group TERM "$BAG_OWNER_FILE" "ros2 bag record"
      signal_owned_group TERM "$LAUNCH_OWNER_FILE" "$LAUNCH_FILE"
      signal_owned_group TERM "$BRIDGE_OWNER_FILE" "zenoh-bridge-ros2dds"
      term_sent=1
    fi
    sleep 0.05
  done
  signal_owned_group KILL "$BAG_OWNER_FILE" "ros2 bag record"
  signal_owned_group KILL "$LAUNCH_OWNER_FILE" "$LAUNCH_FILE"
  signal_owned_group KILL "$BRIDGE_OWNER_FILE" "zenoh-bridge-ros2dds"
  sleep 0.2
  if any_owned_group_live; then
    echo "ERROR: owned Robot 2 process group survived scoped KILL; retaining ownership records."
    return 1
  fi
  if command -v fastdds >/dev/null 2>&1; then
    timeout 5 fastdds shm clean || true
  fi
  return 0
}

save_diagnostics() {
  local run_dir="$1"
  mkdir -p "$run_dir/diagnostics" "$run_dir/map"
  timeout 5 ros2 topic list -t > "$run_dir/diagnostics/topic_list.txt" 2>&1 || true
  timeout 5 ros2 node list > "$run_dir/diagnostics/node_list.txt" 2>&1 || true
  timeout 5 ros2 action list -t > "$run_dir/diagnostics/action_list.txt" 2>&1 || true
  timeout 8 ros2 run nav2_map_server map_saver_cli \
    -f "$run_dir/map/final_local_map" \
    --ros-args -p map_topic:=/robot2/map \
    > "$run_dir/logs/map_saver.log" 2>&1 || true
}

finish() {
  [ "$FINISHED" -eq 1 ] && return
  FINISHED=1
  trap - INT TERM EXIT
  local run_dir="$(cat "$ACTIVE_RUN_FILE" 2>/dev/null || true)"
  local cleanup_ok=1
  if [ -n "$run_dir" ] && [ -d "$run_dir" ]; then
    save_diagnostics "$run_dir"
  fi
  if ! stop_owned_groups; then
    cleanup_ok=0
    echo "ERROR: owned stack cleanup is incomplete; retaining PID/PGID/SID ownership records."
  fi
  if [ -n "$run_dir" ] && [ -d "$run_dir" ]; then
    printf 'cleanup_status=%s\nfinished_utc=%s\n' \
      "$([ "$cleanup_ok" -eq 1 ] && echo complete || echo degraded)" \
      "$(date -u +%Y-%m-%dT%H:%M:%SZ)" >> "$run_dir/configs/provenance.txt"
    find "$run_dir" -maxdepth 3 -type f -printf '%P\n' | sort > "$run_dir/artifact_list.txt"
  fi
  if [ "$cleanup_ok" -eq 1 ]; then
    rm -f "$RUNNER_PID_FILE" "$ACTIVE_RUN_FILE" "$LAUNCH_PID_FILE" \
      "$BAG_PID_FILE" "$BRIDGE_PID_FILE" "$LAUNCH_OWNER_FILE" \
      "$BAG_OWNER_FILE" "$BRIDGE_OWNER_FILE"
  fi
}
trap finish INT TERM EXIT

exec 9>"$RUN_LOCK_FILE"
if ! flock -n 9; then
  echo "ERROR: another resilient runner is starting; retry shortly."
  exit 2
fi
preflight

source /opt/ros/jazzy/setup.bash
[ -f "$HOME/ros2_ws/install/setup.bash" ] && source "$HOME/ros2_ws/install/setup.bash"
[ -f "$HOME/nav2_ws/install/setup.bash" ] && source "$HOME/nav2_ws/install/setup.bash"
[ -f "$HOME/webots_ws/install/setup.bash" ] && source "$HOME/webots_ws/install/setup.bash"

LGPIO_DIAG_DIR="$HOME/.local/lib/lgpio_diag_20261006_final"
LGPIO_DIAG_LIBRARY="$LGPIO_DIAG_DIR/liblgpio.so.1"
if [ ! -r "$LGPIO_DIAG_LIBRARY" ]; then
  echo "ERROR: private encoder GPIO diagnostics library is missing: $LGPIO_DIAG_LIBRARY"
  exit 2
fi
if [ -n "$LD_LIBRARY_PATH" ]; then
  export LD_LIBRARY_PATH="$LGPIO_DIAG_DIR:$LD_LIBRARY_PATH"
else
  export LD_LIBRARY_PATH="$LGPIO_DIAG_DIR"
fi

export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
unset PYTHONNOUSERSITE
export FASTRTPS_DEFAULT_PROFILES_FILE="/home/robot1/fastdds_localhost.xml"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export PYTHONPATH="${PYTHONPATH:-}:/usr/lib/python3/dist-packages:/usr/local/lib/python3.13/dist-packages"
RUNTIME_PACKAGE_WORKSPACE="$(readlink -f "$HOME/webots_ws")"
RUNTIME_PACKAGE_PREFIX="$(ros2 pkg prefix my_epuck_project)"
MOTOR_PACKAGE_PREFIX="$(ros2 pkg prefix my_epuck_project_cpp)"
MOTOR_NODE_BINARY="$MOTOR_PACKAGE_PREFIX/lib/my_epuck_project_cpp/real_diffdrive_node_cpp"
if [ ! -x "$MOTOR_NODE_BINARY" ]; then
  echo "ERROR: real_diffdrive_node_cpp is not executable: $MOTOR_NODE_BINARY"
  exit 2
fi
MOTOR_NODE_LGPIO_PATH="$(ldd "$MOTOR_NODE_BINARY" | awk '$1 == "liblgpio.so.1" {print $3; exit}')"
if [ -z "$MOTOR_NODE_LGPIO_PATH" ]; then
  echo "ERROR: motor node has no resolvable liblgpio.so.1 dependency."
  exit 2
fi
MOTOR_NODE_LGPIO_RESOLVED="$(readlink -f "$MOTOR_NODE_LGPIO_PATH")"
EXPECTED_LGPIO_RESOLVED="$(readlink -f "$LGPIO_DIAG_LIBRARY")"
if [ "$MOTOR_NODE_LGPIO_RESOLVED" != "$EXPECTED_LGPIO_RESOLVED" ]; then
  echo "ERROR: motor node resolves liblgpio outside the private diagnostics directory."
  echo "resolved=$MOTOR_NODE_LGPIO_RESOLVED expected=$EXPECTED_LGPIO_RESOLVED"
  exit 2
fi
FRONTIER_PACKAGE_PREFIX="$(ros2 pkg prefix my_epuck_frontier_candidates)"
INTERFACE_PACKAGE_PREFIX="$(ros2 pkg prefix my_epuck_interfaces)"
FRONTIER_GENERATOR_SOURCE="$RUNTIME_PACKAGE_WORKSPACE/src/my_epuck_frontier_candidates/src/frontier_candidate_generator.cpp"
FRONTIER_GENERATOR_INSTALL="$FRONTIER_PACKAGE_PREFIX/lib/my_epuck_frontier_candidates/frontier_candidate_generator"
INTERFACE_CANDIDATE_SOURCE="$RUNTIME_PACKAGE_WORKSPACE/src/my_epuck_interfaces/msg/FrontierCandidate.msg"
INTERFACE_ARRAY_SOURCE="$RUNTIME_PACKAGE_WORKSPACE/src/my_epuck_interfaces/msg/FrontierCandidateArray.msg"
INTERFACE_SUMMARY_SOURCE="$RUNTIME_PACKAGE_WORKSPACE/src/my_epuck_interfaces/msg/FrontierCandidateSummary.msg"
INTERFACE_SUMMARY_ARRAY_SOURCE="$RUNTIME_PACKAGE_WORKSPACE/src/my_epuck_interfaces/msg/FrontierCandidateSummaryArray.msg"
INTERFACE_PATH_SERVICE_SOURCE="$RUNTIME_PACKAGE_WORKSPACE/src/my_epuck_interfaces/srv/GetCandidatePath.srv"
INTERFACE_STATUS_SOURCE="$RUNTIME_PACKAGE_WORKSPACE/src/my_epuck_interfaces/msg/DistributedExplorationStatus.msg"
INTERFACE_CANDIDATE_INSTALL="$INTERFACE_PACKAGE_PREFIX/share/my_epuck_interfaces/msg/FrontierCandidate.msg"
INTERFACE_ARRAY_INSTALL="$INTERFACE_PACKAGE_PREFIX/share/my_epuck_interfaces/msg/FrontierCandidateArray.msg"
INTERFACE_SUMMARY_INSTALL="$INTERFACE_PACKAGE_PREFIX/share/my_epuck_interfaces/msg/FrontierCandidateSummary.msg"
INTERFACE_SUMMARY_ARRAY_INSTALL="$INTERFACE_PACKAGE_PREFIX/share/my_epuck_interfaces/msg/FrontierCandidateSummaryArray.msg"
INTERFACE_PATH_SERVICE_INSTALL="$INTERFACE_PACKAGE_PREFIX/share/my_epuck_interfaces/srv/GetCandidatePath.srv"
INTERFACE_STATUS_INSTALL="$INTERFACE_PACKAGE_PREFIX/share/my_epuck_interfaces/msg/DistributedExplorationStatus.msg"
NAV2_CONFIG_SOURCE="$RUNTIME_PACKAGE_WORKSPACE/src/my_epuck_project/resource/nav2_robot2_cooperative.yaml"
NAV2_CONFIG_INSTALL="$RUNTIME_PACKAGE_PREFIX/share/my_epuck_project/resource/nav2_robot2_cooperative.yaml"
SLAM_CONFIG_SOURCE="$RUNTIME_PACKAGE_WORKSPACE/src/my_epuck_project/resource/slam_toolbox_robot2_cooperative.yaml"
SLAM_CONFIG_INSTALL="$RUNTIME_PACKAGE_PREFIX/share/my_epuck_project/resource/slam_toolbox_robot2_cooperative.yaml"
SLAM_TOOLBOX_PREFIX="$(ros2 pkg prefix slam_toolbox)"
SLAM_FILTER_HEADER_SOURCE="$HOME/ros2_ws/src/slam_toolbox/include/tf2_ros/message_filter.hpp"
SLAM_ASYNC_SOURCE="$HOME/ros2_ws/src/slam_toolbox/src/slam_toolbox_async.cpp"
SLAM_COMMON_SOURCE="$HOME/ros2_ws/src/slam_toolbox/src/slam_toolbox_common.cpp"
SLAM_ASYNC_NODE_INSTALL="$SLAM_TOOLBOX_PREFIX/lib/slam_toolbox/async_slam_toolbox_node"
SLAM_ASYNC_LIBRARY_INSTALL="$SLAM_TOOLBOX_PREFIX/lib/libasync_slam_toolbox.so"
SLAM_COMMON_LIBRARY_INSTALL="$SLAM_TOOLBOX_PREFIX/lib/libtoolbox_common.so"
LAUNCH_SOURCE_FILE="$RUNTIME_PACKAGE_WORKSPACE/src/my_epuck_project/launch/$LAUNCH_FILE"
LAUNCH_INSTALL_FILE="$RUNTIME_PACKAGE_PREFIX/share/my_epuck_project/launch/$LAUNCH_FILE"
MY_EPUCK_RUNTIME_PYTHON_PROVENANCE_JSON="$(python3 - "$RUNTIME_PACKAGE_WORKSPACE" "$RUNTIME_PACKAGE_PREFIX" "$ALLOCATOR_MODULE" <<'PY'
import hashlib
import importlib
import json
import pathlib
import sys

workspace = pathlib.Path(sys.argv[1]).resolve()
prefix = str(pathlib.Path(sys.argv[2]).resolve())
modules = (
    'my_epuck_project.cooperative_experiment_logger',
    'my_epuck_project.minimal_frontier_allocator',
    'my_epuck_project.minimal_frontier_allocator_v2',
    sys.argv[3],
)
records = {}

def sha256(path):
    try:
        return hashlib.sha256(pathlib.Path(path).read_bytes()).hexdigest()
    except OSError:
        return None

for name in modules:
    imported = pathlib.Path(importlib.import_module(name).__file__)
    relative = pathlib.Path(*name.split('.')[1:]).with_suffix('.py')
    source = workspace / 'src/my_epuck_project/my_epuck_project' / relative
    build = workspace / 'build/my_epuck_project/my_epuck_project' / relative
    resolved = imported.resolve()
    records[name] = {
        'module': name,
        'resolved_path': str(resolved),
        'imported_path': str(imported),
        'source_path': str(source),
        'build_path': str(build),
        'install_prefix': prefix,
        'install_path': str(imported),
        'resolved_sha256': sha256(resolved),
        'imported_sha256': sha256(imported),
        'source_sha256': sha256(source),
        'build_sha256': sha256(build),
        'install_sha256': sha256(imported),
        'validation_mode': (
            'symlink-install' if source.exists() and
            source.resolve() == build.resolve() else 'copied-install'),
    }
print(json.dumps(records, sort_keys=True, separators=(',', ':')))
PY
)"
export MY_EPUCK_RUNTIME_PYTHON_PROVENANCE_JSON

PIPX_PY="/home/robot1/.local/share/pipx/venvs/colcon-common-extensions/bin/python"
if ! "$PIPX_PY" -c 'import numpy; from geometry_msgs.msg import Twist, TwistStamped' \
    >/dev/null 2>&1; then
  echo "ERROR: resilient mode manager interpreter cannot import numpy and geometry_msgs."
  echo "No Robot 2 stack was started."
  exit 2
fi

STAMP="$(date +%Y%m%d_%H%M%S)"
RUN_DIR="${ROBOT2_RUN_DIR:-$HOME/robot2_frontier_exploration_results/robot2_custom_frontier_visual_run_${STAMP}}"
mkdir -p "$RUN_DIR"/{configs,diagnostics,logs,map,raw}
UNKNOWN_POSE_OUTPUT_PATH="$RUN_DIR/initial_relative_pose.json"
UNKNOWN_POSE_DIAGNOSTIC_OUTPUT="$RUN_DIR/unknown_pose_diagnostics"
RUNTIME_DIAGNOSTICS_PATH="$RUN_DIR/runtime_diagnostics.jsonl"
export ROBOT2_OBSERVER_OUTPUT_ROOT="$RUN_DIR/observer"
export ROBOT2_OBSERVER_RUN_ID="$(basename "$RUN_DIR")"
printf '%s\n' "$$" > "$RUNNER_PID_FILE"
printf '%s\n' "$RUN_DIR" > "$ACTIVE_RUN_FILE"
exec > >(tee -a "$RUN_DIR/logs/runner.log") 2>&1

{
  echo "physical_robot=Robot 2"
  echo "allocator_variant=$ALLOCATOR_VARIANT"
  echo "launch=ros2 launch my_epuck_project $LAUNCH_FILE dispatch_enabled:=$DISPATCH_ENABLED max_navigation_goals:=$MAX_NAVIGATION_GOALS"
  echo "dispatch_enabled=$DISPATCH_ENABLED"
  echo "max_navigation_goals=$MAX_NAVIGATION_GOALS"
  echo "max_runtime_s=$MAX_RUNTIME_S"
  echo "phone_view_enabled=$PHONE_VIEW_ENABLED"
  echo "phone_view_port=$PHONE_VIEW_PORT"
  echo "slam_toolbox_scan_timing_diagnostics=$SLAM_SCAN_TIMING_DIAGNOSTICS"
  echo "slam_toolbox_perf_diagnostics=$SLAM_PERF_DIAGNOSTICS"
  echo "slam_filter_header_source=$SLAM_FILTER_HEADER_SOURCE"
  echo "slam_filter_header_sha256=$(sha256sum "$SLAM_FILTER_HEADER_SOURCE" | awk '{print $1}')"
  echo "slam_async_source=$SLAM_ASYNC_SOURCE"
  echo "slam_async_source_sha256=$(sha256sum "$SLAM_ASYNC_SOURCE" | awk '{print $1}')"
  echo "slam_common_source=$SLAM_COMMON_SOURCE"
  echo "slam_common_source_sha256=$(sha256sum "$SLAM_COMMON_SOURCE" | awk '{print $1}')"
  echo "slam_async_node_install=$SLAM_ASYNC_NODE_INSTALL"
  echo "slam_async_node_sha256=$(sha256sum "$SLAM_ASYNC_NODE_INSTALL" | awk '{print $1}')"
  echo "slam_async_library_install=$SLAM_ASYNC_LIBRARY_INSTALL"
  echo "slam_async_library_sha256=$(sha256sum "$SLAM_ASYNC_LIBRARY_INSTALL" | awk '{print $1}')"
  echo "slam_common_library_install=$SLAM_COMMON_LIBRARY_INSTALL"
  echo "slam_common_library_sha256=$(sha256sum "$SLAM_COMMON_LIBRARY_INSTALL" | awk '{print $1}')"
  echo "unknown_pose_validation_enabled=$UNKNOWN_POSE_VALIDATION_ENABLED"
  echo "rosbag_recording_enabled=$ROSBAG_RECORDING_ENABLED"
  echo "solo_startup_spin_enabled=$SOLO_STARTUP_SPIN_ENABLED"
  echo "unknown_pose_output_path=$UNKNOWN_POSE_OUTPUT_PATH"
  echo "runtime_diagnostics_path=$RUNTIME_DIAGNOSTICS_PATH"
  echo "ros_domain_id=$ROS_DOMAIN_ID"
  echo "rmw_implementation=$RMW_IMPLEMENTATION"
  echo "discovery_range=$ROS_AUTOMATIC_DISCOVERY_RANGE"
  echo "zenoh_policy=$BRIDGE_CONFIG"
  echo "runtime_workspace=$RUNTIME_PACKAGE_WORKSPACE"
  echo "runtime_package_prefix=$RUNTIME_PACKAGE_PREFIX"
  echo "frontier_package_prefix=$FRONTIER_PACKAGE_PREFIX"
  echo "interface_package_prefix=$INTERFACE_PACKAGE_PREFIX"
  echo "frontier_generator_source_path=$FRONTIER_GENERATOR_SOURCE"
  echo "frontier_generator_source_sha256=$(sha256sum "$FRONTIER_GENERATOR_SOURCE" | awk '{print $1}')"
  echo "frontier_generator_install_path=$FRONTIER_GENERATOR_INSTALL"
  echo "frontier_generator_install_sha256=$(sha256sum "$FRONTIER_GENERATOR_INSTALL" | awk '{print $1}')"
  echo "frontier_candidate_interface_source_sha256=$(sha256sum "$INTERFACE_CANDIDATE_SOURCE" | awk '{print $1}')"
  echo "frontier_candidate_interface_install_sha256=$(sha256sum "$INTERFACE_CANDIDATE_INSTALL" | awk '{print $1}')"
  echo "frontier_array_interface_source_sha256=$(sha256sum "$INTERFACE_ARRAY_SOURCE" | awk '{print $1}')"
  echo "frontier_array_interface_install_sha256=$(sha256sum "$INTERFACE_ARRAY_INSTALL" | awk '{print $1}')"
  echo "frontier_summary_interface_source_sha256=$(sha256sum "$INTERFACE_SUMMARY_SOURCE" | awk '{print $1}')"
  echo "frontier_summary_interface_install_sha256=$(sha256sum "$INTERFACE_SUMMARY_INSTALL" | awk '{print $1}')"
  echo "frontier_summary_array_interface_source_sha256=$(sha256sum "$INTERFACE_SUMMARY_ARRAY_SOURCE" | awk '{print $1}')"
  echo "frontier_summary_array_interface_install_sha256=$(sha256sum "$INTERFACE_SUMMARY_ARRAY_INSTALL" | awk '{print $1}')"
  echo "candidate_path_service_source_sha256=$(sha256sum "$INTERFACE_PATH_SERVICE_SOURCE" | awk '{print $1}')"
  echo "candidate_path_service_install_sha256=$(sha256sum "$INTERFACE_PATH_SERVICE_INSTALL" | awk '{print $1}')"
  echo "compact_candidate_payload=$COMPACT_CANDIDATE_PAYLOAD"
  echo "status_interface_source_sha256=$(sha256sum "$INTERFACE_STATUS_SOURCE" | awk '{print $1}')"
  echo "status_interface_install_sha256=$(sha256sum "$INTERFACE_STATUS_INSTALL" | awk '{print $1}')"
  echo "nav2_config_source_sha256=$(sha256sum "$NAV2_CONFIG_SOURCE" | awk '{print $1}')"
  echo "nav2_config_install_sha256=$(sha256sum "$NAV2_CONFIG_INSTALL" | awk '{print $1}')"
  echo "slam_config_source_sha256=$(sha256sum "$SLAM_CONFIG_SOURCE" | awk '{print $1}')"
  echo "slam_config_install_sha256=$(sha256sum "$SLAM_CONFIG_INSTALL" | awk '{print $1}')"
  echo "runtime_python_provenance_json=$MY_EPUCK_RUNTIME_PYTHON_PROVENANCE_JSON"
  echo "motor_node_binary=$MOTOR_NODE_BINARY"
  echo "motor_node_binary_sha256=$(sha256sum "$MOTOR_NODE_BINARY" | awk '{print $1}')"
  echo "motor_node_lgpio_path=$MOTOR_NODE_LGPIO_RESOLVED"
  echo "motor_node_lgpio_sha256=$(sha256sum "$MOTOR_NODE_LGPIO_RESOLVED" | awk '{print $1}')"
  echo "system_lgpio_sha256=$(sha256sum /usr/lib/aarch64-linux-gnu/liblgpio.so.1 | awk '{print $1}')"
  echo "lgpio_diagnostics_source_archive_sha256=$(sed -n 's/^source_archive_sha256=//p' "$LGPIO_DIAG_DIR/BUILD_INFO.txt")"
  echo "runner_sha256=$(sha256sum "$SCRIPT_PATH" | awk '{print $1}')"
  echo "launch_source_path=$LAUNCH_SOURCE_FILE"
  echo "allocator_module=$ALLOCATOR_MODULE"
  echo "launch_source_sha256=$(sha256sum "$LAUNCH_SOURCE_FILE" | awk '{print $1}')"
  echo "launch_installed_path=$(readlink -f "$LAUNCH_INSTALL_FILE")"
  echo "launch_installed_sha256=$(sha256sum "$LAUNCH_INSTALL_FILE" | awk '{print $1}')"
} > "$RUN_DIR/configs/provenance.txt"

if [ ! -x "$BRIDGE_ROOT/zenoh-bridge-ros2dds" ] || [ ! -f "$BRIDGE_CONFIG" ]; then
  echo "ERROR: custom-frontier Pi Zenoh bridge binary or inter-Pi config is missing."
  exit 2
fi

setsid env -u ROS_LOCALHOST_ONLY ROS_DOMAIN_ID="$ROS_DOMAIN_ID" \
  ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface address="127.0.0.1" multicast="true"/></Interfaces><DontRoute>true</DontRoute></General></Domain></CycloneDDS>' \
  "$BRIDGE_ROOT/zenoh-bridge-ros2dds" \
  -c "$BRIDGE_CONFIG" -d 0 --no-multicast-scouting \
  > "$RUN_DIR/logs/zenoh_bridge.log" 2>&1 < /dev/null 9>&- &
BRIDGE_PID=$!
printf '%s\n' "$BRIDGE_PID" > "$BRIDGE_PID_FILE"
if ! record_group_owner "$BRIDGE_PID" "$BRIDGE_OWNER_FILE" bridge \
    "zenoh-bridge-ros2dds"; then
  echo "ERROR: could not persist verified Zenoh bridge ownership metadata."
  exit 2
fi
printf 'config=%s\nendpoint=tcp/0.0.0.0:7447\n' \
  "$BRIDGE_CONFIG" >> "$BRIDGE_OWNER_FILE"

LAUNCH_ARGS=(
  "unknown_pose_validation_enabled:=$UNKNOWN_POSE_VALIDATION_ENABLED"
  "solo_startup_spin_enabled:=$SOLO_STARTUP_SPIN_ENABLED"
  "unknown_pose_output_path:=$UNKNOWN_POSE_OUTPUT_PATH"
  "unknown_pose_diagnostic_output:=$UNKNOWN_POSE_DIAGNOSTIC_OUTPUT"
  "runtime_diagnostics_path:=$RUNTIME_DIAGNOSTICS_PATH"
  "keep_observer_running_after_acceptance:=true"
  "dispatch_enabled:=$DISPATCH_ENABLED"
  "max_navigation_goals:=$MAX_NAVIGATION_GOALS"
)
if [ "$ALLOCATOR_VARIANT" = "v2" ]; then
  LAUNCH_ARGS+=(
    "solo_startup_spin_angle_rad:=0.1745"
    "phone_dashboard_enabled:=$PHONE_VIEW_ENABLED"
    "phone_dashboard_log_path:=$RUN_DIR/logs/stack.log"
    "phone_dashboard_port:=$PHONE_VIEW_PORT"
  )
fi
setsid ros2 launch my_epuck_project "$LAUNCH_FILE" "${LAUNCH_ARGS[@]}" \
  > "$RUN_DIR/logs/stack.log" 2>&1 < /dev/null 9>&- &
LAUNCH_PID=$!
printf '%s\n' "$LAUNCH_PID" > "$LAUNCH_PID_FILE"
if ! record_group_owner "$LAUNCH_PID" "$LAUNCH_OWNER_FILE" launch \
    "$LAUNCH_FILE"; then
  echo "ERROR: could not persist verified ROS launch ownership metadata."
  exit 2
fi

if [ "$ALLOCATOR_VARIANT" = "v2" ] && [ "$PHONE_VIEW_ENABLED" = "true" ]; then
  PHONE_VIEW_IP="$(hostname -I 2>/dev/null | awk '{for (i=1; i<=NF; i++) if ($i !~ /:/ && $i !~ /^127\./) {print $i; exit}}')"
  if [ -n "$PHONE_VIEW_IP" ]; then
    echo "PHONE_VIEW_URL=http://$PHONE_VIEW_IP:$PHONE_VIEW_PORT/"
  else
    echo "PHONE_VIEW_URL=http://<Robot-2-Wi-Fi-IP>:$PHONE_VIEW_PORT/"
  fi
fi

if [ "$ROSBAG_RECORDING_ENABLED" = "true" ]; then
  setsid ros2 bag record --storage sqlite3 -o "$RUN_DIR/raw/rosbag" \
    /robot1/map /robot1/shared_map /robot2/scan /robot2/odom \
    /robot2/map /robot2/shared_map \
    /robot2/cmd_vel /robot2/cmd_vel_unstamped /robot2/global_costmap/costmap \
    /robot2/global_costmap/costmap_raw \
    /robot2/local_costmap/costmap /robot2/plan /robot2/received_global_plan \
    /robot2/active_follow_path /robot2/follow_path/_action/status \
    /robot2/global_costmap/published_footprint \
    /robot2/local_costmap/published_footprint \
    /robot2/lookahead_collision_arc /robot2/lookahead_point \
    /robot2/curvature_lookahead_point \
    /robot2/frontier_candidates /robot2/frontier_candidate_markers \
    /robot2/task_snapshot /robot2/distributed_status /robot2/distributed_event \
    /robot2/exploration_failure \
    /cslam/relative_pose/descriptors /cslam/relative_pose/crop_requests \
    /cslam/relative_pose/crops /cslam/relative_pose/hypotheses \
    /cslam/unknown_pose/robot1/local_map /cslam/unknown_pose/robot2/local_map \
    /cslam/unknown_pose/robot1/full_map_snapshot_request \
    /cslam/unknown_pose/robot1/full_map_snapshot_response \
    /cslam/unknown_pose/robot2/full_map_snapshot_request \
    /cslam/unknown_pose/robot2/full_map_snapshot_response \
    /robot2/navigate_to_pose/_action/status /tf /tf_static \
    > "$RUN_DIR/logs/rosbag_record.log" 2>&1 < /dev/null 9>&- &
  BAG_PID=$!
  printf '%s\n' "$BAG_PID" > "$BAG_PID_FILE"
  if ! record_group_owner "$BAG_PID" "$BAG_OWNER_FILE" rosbag \
      "ros2 bag record"; then
    echo "ERROR: could not persist verified rosbag ownership metadata."
    exit 2
  fi
else
  BAG_PID=""
  printf '%s\n' 'rosbag recording disabled by ROBOT2_ENABLE_ROSBAG_RECORDING=false' \
    > "$RUN_DIR/logs/rosbag_record.log"
fi

echo "ROBOT2_CUSTOM_FRONTIER_RUN_STARTED run_dir=$RUN_DIR launch_pid=$LAUNCH_PID bridge_pid=$BRIDGE_PID"
START_EPOCH="$(date +%s)"
while kill -0 "$LAUNCH_PID" 2>/dev/null; do
  if [ "$UNKNOWN_POSE_VALIDATION_ENABLED" = "true" ] && \
     [ -s "$UNKNOWN_POSE_OUTPUT_PATH" ]; then
    if [ "$UNKNOWN_POSE_ACCEPTANCE_REPORTED" -eq 0 ]; then
      echo "ROBOT2_UNKNOWN_POSE_ACCEPTED output=$UNKNOWN_POSE_OUTPUT_PATH"
      UNKNOWN_POSE_ACCEPTANCE_REPORTED=1
    fi
  fi
  if [ "$MAX_RUNTIME_S" -gt 0 ] && \
     [ "$(( $(date +%s) - START_EPOCH ))" -ge "$MAX_RUNTIME_S" ]; then
    echo "ROBOT2_MAX_RUNTIME_REACHED seconds=$MAX_RUNTIME_S"
    break
  fi
  sleep 1
done
