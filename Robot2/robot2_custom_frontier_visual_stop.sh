#!/usr/bin/env bash
set -Eeuo pipefail

STATE_DIR="${ROBOT2_CUSTOM_STATE_DIR:-/tmp/robot2_custom_frontier_visual}"
RUNNER_SCRIPT="$(readlink -f /home/robot1/robot2_custom_frontier_visual_run.sh)"
STOP_DEADLINE_NS=$(( $(date +%s%N) + 5000000000 ))

now_ns() {
  date +%s%N
}

process_live() {
  local pid="${1:-}"
  local stat=""
  [[ "$pid" =~ ^[0-9]+$ ]] || return 1
  kill -0 "$pid" 2>/dev/null || return 1
  stat="$(ps -p "$pid" -o stat= 2>/dev/null | tr -d '[:space:]')"
  [ -n "$stat" ] && [[ "$stat" != Z* ]]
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

owned_runner() {
  local pid="${1:-}"
  process_live "$pid" || return 1
  [ -r "/proc/$pid/cmdline" ] || return 1
  tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null | grep -Fq "$RUNNER_SCRIPT"
}

# A group is owned only when its persisted leader identity still matches its
# recorded start time and the surviving group contains the expected command.
# This also permits recovery after the runner/setsid leader has exited.
owned_group() {
  local file="$1"
  local expected="$2"
  local pid="$(owner_field "$file" pid 2>/dev/null || true)"
  local pgid="$(owner_field "$file" pgid 2>/dev/null || true)"
  local sid="$(owner_field "$file" sid 2>/dev/null || true)"
  local start_ticks="$(owner_field "$file" start_ticks 2>/dev/null || true)"
  local run_id="$(owner_field "$file" run_id 2>/dev/null || true)"
  local recorded_expected="$(owner_field "$file" expected 2>/dev/null || true)"
  local member_run_id=""
  local member_pid=""
  local member_pgid=""
  local member_sid=""
  local member_stat=""
  [[ "$pid" =~ ^[0-9]+$ && "$pgid" =~ ^[0-9]+$ && "$sid" =~ ^[0-9]+$ ]] || return 1
  [[ "$start_ticks" =~ ^[0-9]+$ && "$pgid" = "$pid" && "$sid" = "$pid" ]] || return 1
  [ "$recorded_expected" = "$expected" ] || return 1

  if process_live "$pid"; then
    [ "$(ps -p "$pid" -o pgid= 2>/dev/null | tr -d '[:space:]')" = "$pgid" ] || return 1
    [ "$(ps -p "$pid" -o sid= 2>/dev/null | tr -d '[:space:]')" = "$sid" ] || return 1
    [ "$(process_start_ticks "$pid" 2>/dev/null || true)" = "$start_ticks" ] || return 1
    if [ -r "/proc/$pid/cmdline" ]; then
      tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null | grep -Fq "$expected" || return 1
    fi
  fi

  while read -r member_pid member_pgid member_sid member_stat; do
    [ "$member_pgid" = "$pgid" ] || continue
    [ "$member_sid" = "$sid" ] || continue
    [[ "$member_stat" != Z* ]] || continue
    if [ -n "$run_id" ]; then
      member_run_id="$(process_run_id "$member_pid" 2>/dev/null || true)"
      [ "$member_run_id" = "$run_id" ] || continue
    else
      [ -r "/proc/$member_pid/cmdline" ] || continue
      tr '\0' ' ' < "/proc/$member_pid/cmdline" 2>/dev/null | grep -Fq "$expected" || continue
    fi
    local member_start="$(process_start_ticks "$member_pid" 2>/dev/null || true)"
    [[ "$member_start" =~ ^[0-9]+$ ]] || continue
    [ "$member_start" -ge "$start_ticks" ] || continue
    return 0
  done < <(ps -eo pid=,pgid=,sid=,stat= 2>/dev/null)
  return 1
}

remove_state_files() {
  rm -f \
    "$STATE_DIR/runner.pid" \
    "$STATE_DIR/launch.pid" \
    "$STATE_DIR/bag.pid" \
    "$STATE_DIR/bridge.pid" \
    "$STATE_DIR/launch.owner" \
    "$STATE_DIR/bag.owner" \
    "$STATE_DIR/active_run" \
    "$STATE_DIR/bridge.owner" \
    "$STATE_DIR"/recovered-*.owner
}

RUNNER_PID=""
if [ -s "$STATE_DIR/runner.pid" ]; then
  RUNNER_PID="$(<"$STATE_DIR/runner.pid")"
fi

GROUP_FILES=()
GROUP_EXPECTED=()
add_group_if_owned() {
  local file="$1"
  local expected="$2"
  if [ -s "$file" ] && owned_group "$file" "$expected"; then
    GROUP_FILES+=("$file")
    GROUP_EXPECTED+=("$expected")
  fi
}

add_group_if_owned "$STATE_DIR/launch.owner" "robot2_custom_frontier_solo_launch.py"
add_group_if_owned "$STATE_DIR/launch.owner" "robot2_custom_frontier_solo_v2_launch.py"
add_group_if_owned "$STATE_DIR/bag.owner" "ros2 bag record"
add_group_if_owned "$STATE_DIR/bridge.owner" "zenoh-bridge-ros2dds"

discover_orphaned_run_groups() {
  local pid pgid sid run_id run_dir expected owner_file member_pid member_pgid
  local member_sid member_stat member_args member_start min_start safe group_start
  local candidate_seen
  for proc in /proc/[0-9]*; do
    pid="${proc##*/}"
    [ -r "$proc/environ" ] || continue
    run_id="$(process_run_id "$pid" 2>/dev/null || true)"
    [[ "$run_id" =~ ^robot2_custom_frontier_visual_run_[0-9]{8}_[0-9]{6}$ ]] || continue
    run_dir="$HOME/robot2_frontier_exploration_results/$run_id"
    [ -r "$run_dir/configs/provenance.txt" ] || continue
    expected="$(sed -n 's/^launch=ros2 launch my_epuck_project \([^ ]*\).*/\1/p' \
      "$run_dir/configs/provenance.txt" | head -n 1)"
    case "$expected" in
      robot2_custom_frontier_solo_launch.py|robot2_custom_frontier_solo_v2_launch.py) ;;
      *) continue ;;
    esac
    pgid="$(ps -p "$pid" -o pgid= 2>/dev/null | tr -d '[:space:]')"
    sid="$(ps -p "$pid" -o sid= 2>/dev/null | tr -d '[:space:]')"
    [ -n "$pgid" ] && [ "$pgid" = "$sid" ] || continue
    candidate_seen=0
    for owner_file in "${GROUP_FILES[@]}"; do
      [ "$(owner_field "$owner_file" pgid 2>/dev/null || true)" = "$pgid" ] && candidate_seen=1
    done
    [ "$candidate_seen" -eq 0 ] || continue

    safe=1
    min_start=""
    group_start=""
    while read -r member_pid member_pgid member_sid member_stat member_args; do
      [ "$member_pgid" = "$pgid" ] && [ "$member_sid" = "$sid" ] || continue
      [[ "$member_stat" != Z* ]] || continue
      if [ "$(process_run_id "$member_pid" 2>/dev/null || true)" != "$run_id" ]; then
        safe=0
        break
      fi
      member_start="$(process_start_ticks "$member_pid" 2>/dev/null || true)"
      [[ "$member_start" =~ ^[0-9]+$ ]] || { safe=0; break; }
      if [ -z "$min_start" ] || [ "$member_start" -lt "$min_start" ]; then
        min_start="$member_start"
      fi
      if [ "$member_pid" = "$pgid" ]; then
        group_start="$member_start"
      fi
    done < <(ps -eo pid=,pgid=,sid=,stat=,args= 2>/dev/null)
    [ "$safe" -eq 1 ] && [ -n "$min_start" ] || continue
    [ -n "$group_start" ] || group_start="$min_start"

    owner_file="$STATE_DIR/recovered-$pgid.owner"
    {
      echo "kind=recovered"
      echo "pid=$pgid"
      echo "pgid=$pgid"
      echo "sid=$sid"
      echo "start_ticks=$group_start"
      echo "expected=$expected"
      echo "run_id=$run_id"
      echo "recovered_min_start_ticks=$min_start"
    } > "$owner_file"
    GROUP_FILES+=("$owner_file")
    GROUP_EXPECTED+=("$expected")
    echo "Recovered orphaned Robot 2 run group pgid=$pgid run_id=$run_id"
  done
}

discover_orphaned_run_groups

runner_is_owned=0
if [ -n "$RUNNER_PID" ] && owned_runner "$RUNNER_PID"; then
  runner_is_owned=1
fi

if [ "$runner_is_owned" -eq 0 ] && [ "${#GROUP_FILES[@]}" -eq 0 ]; then
  remove_state_files
  echo "No supervised custom-frontier Robot 2 run is recorded."
  exit 0
fi

echo "Stopping supervised custom-frontier Robot 2 run${RUNNER_PID:+ pid=$RUNNER_PID}"

signal_runner() {
  local signal="$1"
  [ "$runner_is_owned" -eq 1 ] || return 0
  owned_runner "$RUNNER_PID" || return 0
  kill -"$signal" "$RUNNER_PID" 2>/dev/null || true
}

signal_groups() {
  local signal="$1"
  local i
  local pgid=""
  for i in "${!GROUP_FILES[@]}"; do
    owned_group "${GROUP_FILES[$i]}" "${GROUP_EXPECTED[$i]}" || continue
    pgid="$(owner_field "${GROUP_FILES[$i]}" pgid 2>/dev/null || true)"
    [[ "$pgid" =~ ^[0-9]+$ ]] || continue
    kill -"$signal" -- "-$pgid" 2>/dev/null || true
  done
}

any_owned_targets_live() {
  local live=0
  local i
  if [ "$runner_is_owned" -eq 1 ] && owned_runner "$RUNNER_PID"; then
    live=1
  fi
  for i in "${!GROUP_FILES[@]}"; do
    owned_group "${GROUP_FILES[$i]}" "${GROUP_EXPECTED[$i]}" && live=1
  done
  [ "$live" -eq 1 ]
}

any_owned_groups_live() {
  local i
  for i in "${!GROUP_FILES[@]}"; do
    owned_group "${GROUP_FILES[$i]}" "${GROUP_EXPECTED[$i]}" && return 0
  done
  return 1
}

# Stop the owned ROS process groups first. In particular this lets the motor
# node receive SIGINT and run its explicit zero-PWM shutdown before escalation.
signal_groups INT
signal_runner INT
GROUP_GRACE_DEADLINE_NS=$(( $(date +%s%N) + 3000000000 ))
while any_owned_groups_live && [ "$(now_ns)" -lt "$GROUP_GRACE_DEADLINE_NS" ]; do
  sleep 0.05
done

if any_owned_groups_live; then
  echo "Robot 2 graceful shutdown exceeded 3 seconds; escalating owned groups to TERM."
  signal_groups TERM
  GROUP_TERM_DEADLINE_NS=$(( $(date +%s%N) + 1000000000 ))
  while any_owned_groups_live && [ "$(now_ns)" -lt "$GROUP_TERM_DEADLINE_NS" ]; do
    sleep 0.05
  done
fi

if any_owned_groups_live; then
  echo "Robot 2 owned process groups did not exit after TERM; applying scoped KILL."
  signal_groups KILL
  sleep 0.1
fi

if any_owned_groups_live; then
  echo "ERROR: scoped Robot 2 cleanup did not finish; ownership records are retained."
  exit 1
fi

# The runner is already handling SIGINT and finalizing the run artifact
# (diagnostic ROS queries and map save). Do not wait for that slow artifact
# work before returning from the stop command. Orphaned groups have no runner
# to perform this cleanup, so their recovered state can be cleared here.
if [ "$runner_is_owned" -eq 0 ]; then
  remove_state_files
fi
echo "Robot 2 motion processes stopped. Run artifact finalization may continue briefly in the background."
