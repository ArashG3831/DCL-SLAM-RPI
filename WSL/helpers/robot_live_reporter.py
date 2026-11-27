#!/usr/bin/env python3
"""Passive low-traffic live allocator reporter for WSL visualization."""

import argparse
import json
import math
import os
import queue
import sys
import threading
import time
from urllib.request import Request, urlopen

import rclpy
from action_msgs.msg import GoalStatusArray
from my_epuck_interfaces.msg import (
    DistributedExplorationEvent,
    DistributedExplorationStatus,
    FrontierCandidateArray,
    FrontierCandidateSummaryArray,
    RelativePoseHypothesis,
)
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


def stamp(message):
    value = message.header.stamp
    return float(value.sec) + float(value.nanosec) * 1.0e-9


def short_id(value):
    text = str(value or "")
    return text if len(text) <= 12 else text[:12] + "…"


def display_label(value):
    """Turn ROS-style enum text into compact human-readable text."""
    return " ".join(str(value or "").replace("_", " ").split()).lower()


def subscribe_candidate_topic(node, prefix, qos, allocator_variant):
    """Subscribe using only the candidate message type selected by the runner."""
    message_types = {
        "v1": FrontierCandidateArray,
        "v2": FrontierCandidateSummaryArray,
    }
    try:
        message_type = message_types[allocator_variant]
    except KeyError as exc:
        raise ValueError(f"unsupported allocator variant: {allocator_variant}") from exc
    return node.create_subscription(
        message_type,
        f"{prefix}/frontier_candidates",
        node.on_frontiers,
        qos,
    )


def yaw_from_quaternion(z, w):
    return 2.0 * math.atan2(float(z), float(w))


def angle_difference(first, second):
    return (first - second + math.pi) % (2.0 * math.pi) - math.pi


class LiveReporter(Node):
    def __init__(self, robot, start_epoch=None, allocator_variant="v2", phone_url=""):
        super().__init__(f"{robot}_live_reporter")
        self.robot = robot
        self.allocator_variant = allocator_variant
        self.phone_urls = tuple(url.strip() for url in phone_url.split(",") if url.strip())
        self.phone_queue = queue.Queue(maxsize=256)
        if self.phone_urls:
            threading.Thread(target=self._phone_forwarder, daemon=True,
                             name="robot-reporter-phone-forwarder").start()
        self.start_epoch = start_epoch if start_epoch is not None else time.time()
        self.last_status = None
        self.last_actions = {}
        self.seen_navigation_terminal_events = set()
        self.handoff_reported = False
        self.frontier_snapshot_count = None
        self.activity_start_monotonic = None
        self.startup_spin_seen = False
        self.startup_spin_complete = False
        self.terminal_monotonic = None
        self.traffic_waiting = False
        self.last_odom = None
        self.last_odom_received_monotonic = None
        self.last_navigation_terminal_monotonic = None
        self.productive_seconds = 0.0
        self.eligible_seconds = 0.0
        self.productivity_odom_stale_reported = False
        qos = QoSProfile(depth=20)
        qos.reliability = ReliabilityPolicy.RELIABLE
        prefix = f"/{robot}"
        self.create_subscription(
            DistributedExplorationEvent,
            f"{prefix}/distributed_event",
            self.on_event,
            qos,
        )
        self.create_subscription(
            RelativePoseHypothesis,
            "/cslam/relative_pose/hypotheses",
            self.on_handoff_hypothesis,
            qos,
        )
        self.create_subscription(
            DistributedExplorationStatus,
            f"{prefix}/distributed_status",
            self.on_status,
            qos,
        )
        subscribe_candidate_topic(self, prefix, qos, self.allocator_variant)
        self.create_subscription(
            Odometry,
            f"{prefix}/odom",
            self.on_odom,
            qos,
        )
        for action in ("follow_path", "navigate_to_pose"):
            self.create_subscription(
                GoalStatusArray,
                f"{prefix}/{action}/_action/status",
                lambda message, action=action: self.on_action(action, message),
                qos,
            )
        self.create_timer(5.0, self.on_productivity_timer)

    def output(self, kind, **fields):
        elapsed = max(0.0, time.time() - self.start_epoch)
        robot_number = self.robot.removeprefix("robot")
        prefix = f"[{elapsed:.1f}s] R{robot_number}"
        if kind == "STATE":
            state_names = {
                0: "idle",
                1: "allocating",
                2: "waiting",
                3: "navigating",
                5: "complete",
            }
            state = fields.pop("state", "?")
            parts = [state_names.get(state, display_label(f"state_{state}"))]
            fields.pop("task_id", "")
            fields.pop("goal_active", False)
            remaining = fields.pop("remaining_frontiers", None)
            reachable = fields.pop("actionable_reachable", None)
            terminal = fields.pop("terminal", False)
            reason = fields.pop("terminal_reason", "") or fields.pop("reason", "")
            reason_text = display_label(reason)
            if terminal and parts[0] == "complete" and reason_text:
                # The terminal reason is more informative than repeating the
                # generic state label, e.g. "complete [mission complete ...]".
                parts = []
            counts = []
            if remaining is not None:
                counts.append(f"frontiers left={remaining}")
            if reachable is not None:
                counts.append(f"reachable={reachable}")
            counts.append(self.productivity_text())
            if counts:
                parts.append("[" + ", ".join(counts) + "]")
            if reason_text:
                parts.append(f"[{reason_text}]")
            if terminal and not parts:
                parts.append("complete")
            self.emit(f"{prefix} " + " ".join(parts))
            return
        if kind == "EVENT":
            event = fields.pop("event_type", fields.pop("result", "event"))
            parts = [display_label(event)]
            fields.pop("task_id", "")
            for key, label in (("navigation_duration_s", "duration"),
                               ("path_length_m", "path"),
                               ("travelled_distance_m", "travel")):
                value = float(fields.pop(key, 0.0))
                if value > 0.0:
                    suffix = "s" if label == "duration" else "m"
                    parts.append(f"{label}={value:.2f}{suffix}")
            reason = fields.pop("reason", "")
            if reason:
                parts.append(f"[{display_label(reason)}]")
            error_name = fields.pop("nav2_error_name", "")
            error_message = fields.pop("nav2_error_message", "")
            error_code = fields.pop("nav2_error_code", 0)
            if error_name or error_message or error_code:
                parts.append(
                    f"Nav2 error: {display_label(error_name or 'unknown')} "
                    f"(code {error_code}): {error_message or 'no message'}")
            self.emit(f"{prefix} " + " ".join(parts))
            return
        if kind == "HANDOFF":
            pose_robot = fields.pop("pose_robot", "?")
            frame_robot = fields.pop("frame_robot", "?")
            x = float(fields.pop("x", 0.0))
            y = float(fields.pop("y", 0.0))
            yaw_deg = float(fields.pop("yaw_deg", 0.0))
            yaw_direction = " CCW" if yaw_deg > 0.0 else " CW" if yaw_deg < 0.0 else ""
            self.emit(
                f"{prefix} handoff accepted: {pose_robot} in {frame_robot} frame "
                f"x={x:.3f}m y={y:.3f}m "
                f"yaw={yaw_deg:.2f}deg{yaw_direction}")
            return
        if kind == "PRODUCTIVITY":
            value = fields.pop("value", "n/a")
            self.emit(f"{prefix} productivity={value}")
            return

    def emit(self, line):
        print(line, flush=True)
        if not self.phone_urls:
            return
        try:
            self.phone_queue.put_nowait(line)
        except queue.Full:
            try:
                self.phone_queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self.phone_queue.put_nowait(line)
            except queue.Full:
                pass

    def _phone_forwarder(self):
        while True:
            line = self.phone_queue.get()
            if line is None:
                return
            batch = [line]
            while len(batch) < 32:
                try:
                    batch.append(self.phone_queue.get_nowait())
                except queue.Empty:
                    break
            payload = json.dumps({"lines": batch}).encode("utf-8")
            for endpoint in self.phone_urls:
                try:
                    request = Request(
                        endpoint, data=payload,
                        headers={"Content-Type": "application/json"},
                        method="POST",
                    )
                    with urlopen(request, timeout=0.5):
                        pass
                except Exception:
                    # Terminal output remains authoritative if a viewer is offline.
                    pass

    def productivity_text(self):
        if self.eligible_seconds <= 0.0:
            return "productivity=n/a"
        return f"productivity={100.0 * self.productive_seconds / self.eligible_seconds:.1f}%"

    def on_frontiers(self, message):
        """Use the full detected snapshot, not only actionable candidates.

        ``detected_frontier_count`` is the generator's full snapshot count and
        includes unreachable/small/out-of-range regions.  A stale runtime can
        report zero while still carrying candidate entries, so use the latter
        as a conservative sanity floor for the live display.
        """
        self.frontier_snapshot_count = max(
            int(message.detected_frontier_count), len(message.candidates))

    def on_odom(self, message):
        now = time.monotonic()
        self.last_odom_received_monotonic = now
        pose = message.pose.pose
        current = (
            now,
            float(pose.position.x),
            float(pose.position.y),
            yaw_from_quaternion(pose.orientation.z, pose.orientation.w),
        )
        previous = self.last_odom
        self.last_odom = current
        if previous is None or self.activity_start_monotonic is None:
            return
        if self.terminal_monotonic is not None:
            return
        start = max(previous[0], self.activity_start_monotonic)
        end = current[0]
        dt = end - start
        if dt <= 0.0:
            return
        translation_rate = math.hypot(
            current[1] - previous[1], current[2] - previous[2]) / dt
        rotation_rate = abs(angle_difference(current[3], previous[3])) / dt
        if not self.traffic_waiting:
            self.eligible_seconds += dt
            if translation_rate >= 0.01 or rotation_rate >= 0.02:
                self.productive_seconds += dt

    def on_productivity_timer(self):
        """Keep the live meter visible and flag a stalled odometry feed."""
        if self.activity_start_monotonic is None or self.terminal_monotonic is not None:
            return
        now = time.monotonic()
        last_odom = self.last_odom_received_monotonic
        if last_odom is None:
            odom_age = now - self.activity_start_monotonic
        else:
            odom_age = now - last_odom
        if odom_age > 2.0:
            if not self.productivity_odom_stale_reported:
                self.output(
                    "PRODUCTIVITY",
                    value=f"paused (odom stale {odom_age:.1f}s)",
                )
                self.productivity_odom_stale_reported = True
            return
        self.productivity_odom_stale_reported = False
        self.output("PRODUCTIVITY", value=self.productivity_text().split("=", 1)[-1])

    def on_handoff_hypothesis(self, message):
        """Print the accepted relative transform once per reporter run."""
        if (self.handoff_reported or not bool(message.accepted) or
                str(message.status).upper() != "ACCEPTED"):
            return
        transform = message.source_to_target
        rotation = transform.rotation
        source_to_target_yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z))
        # The message carries source_to_target.  The handoff TF publishes its
        # inverse: the target robot's pose expressed in the source frame.
        c, sn = math.cos(source_to_target_yaw), math.sin(source_to_target_yaw)
        target_x = float(transform.translation.x)
        target_y = float(transform.translation.y)
        target_in_source_x = -c * target_x - sn * target_y
        target_in_source_y = sn * target_x - c * target_y
        target_in_source_yaw = -source_to_target_yaw
        self.handoff_reported = True
        self.output(
            "HANDOFF",
            pose_robot=message.target_robot_id,
            frame_robot=message.source_robot_id,
            x=target_in_source_x,
            y=target_in_source_y,
            yaw_deg=math.degrees(target_in_source_yaw),
        )

    def on_event(self, message):
        if message.event_type == "PLANNER_QUERY_IDLE":
            return
        navigation_terminal_events = {
                "NAVIGATION_SUCCEEDED", "NAVIGATION_FAILED",
                "NAVIGATION_CANCELED", "NAVIGATION_CANCELLED",
                "NAVIGATION_TIMEOUT", "NAV_GOAL_CANCELLED"}
        if message.event_type in navigation_terminal_events:
            event_identity = str(
                message.canonical_task_id or
                getattr(message, "physical_task_signature", "") or "")
            if event_identity:
                event_key = (str(message.event_type), event_identity)
                if event_key in self.seen_navigation_terminal_events:
                    return
                self.seen_navigation_terminal_events.add(event_key)
            self.last_navigation_terminal_monotonic = time.monotonic()
        self.output(
            "EVENT",
            event_type=message.event_type,
            task_id=message.canonical_task_id,
            reason=message.reason,
            result=message.result,
            path_length_m=float(message.path_length_m),
            travelled_distance_m=float(message.travelled_distance_m),
            navigation_duration_s=float(message.navigation_duration_s),
            failure_class=int(message.failure_class),
            nav2_error_code=int(message.nav2_error_code),
            nav2_error_name=message.nav2_error_name,
            nav2_error_message=message.nav2_error_message,
        )

    def on_status(self, message):
        now = time.monotonic()
        reason = str(getattr(message, "reason", "") or "")
        reason_text = reason.lower().replace("_", " ")
        startup_spin_status = "startup spin" in reason_text
        startup_spin_finished = startup_spin_status and any(
            marker in reason_text
            for marker in (
                "succeed", "success", "failed", "timeout", "rejected",
                "cancelled", "canceled", "spin complete",
            )
        )
        if startup_spin_status:
            # Do not let readiness waiting or the one-shot discovery spin enter
            # the productivity denominator.  Reset as well in case the first
            # status arrived before the allocator announced the spin.
            self.startup_spin_seen = True
            # A later status such as "startup spin command returned" is
            # nonterminal.  It must not undo an earlier succeeded/failed/
            # timeout result or keep productivity disabled forever.
            if startup_spin_finished:
                self.startup_spin_complete = True
            if not self.startup_spin_complete:
                self.activity_start_monotonic = None
                self.productive_seconds = 0.0
                self.eligible_seconds = 0.0
                self.last_odom = None
        elif (self.activity_start_monotonic is None and
              (not self.startup_spin_seen or self.startup_spin_complete)):
            # Start only on the first ordinary post-startup status.  This also
            # keeps physical runs without a startup spin compatible.
            self.activity_start_monotonic = now
        self.traffic_waiting = int(message.state) == 2
        is_final_complete = (
            bool(message.terminal) and
            int(message.state) == 5 and
            not bool(message.local_nav_goal_active))
        if is_final_complete:
            self.terminal_monotonic = (
                self.last_navigation_terminal_monotonic or now)
        else:
            # A transient/stale terminal flag must not freeze live accounting
            # while the allocator is still active or waiting for more work.
            self.terminal_monotonic = None
        remaining = self.frontier_snapshot_count
        if remaining is None:
            remaining = int(message.remaining_frontier_count)
        value = {
            "state": int(message.state),
            "task_id": message.active_canonical_task_id,
            "goal_active": bool(message.local_nav_goal_active),
            "terminal": bool(message.terminal),
            "terminal_reason": message.terminal_reason,
            "remaining_frontiers": int(remaining),
            "actionable_reachable": int(message.actionable_reachable_count),
            "reason": message.reason,
        }
        state_key = (value["state"], value["task_id"], value["goal_active"],
                     value["terminal"], value["remaining_frontiers"],
                     value["actionable_reachable"], value["reason"],
                     value["terminal_reason"])
        if state_key == self.last_status:
            return
        self.last_status = state_key
        self.output("STATE", **value)

    def on_action(self, action, message):
        statuses = tuple(sorted(
            (bytes(item.goal_info.goal_id.uuid).hex(), int(item.status))
            for item in message.status_list
        ))
        if statuses == self.last_actions.get(action):
            return
        self.last_actions[action] = statuses


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", required=True, choices=("robot1", "robot2"))
    parser.add_argument("--start-epoch", type=float, default=None)
    parser.add_argument("--phone-url", default=os.environ.get("ROBOT2_PHONE_REPORT_URL", ""))
    parser.add_argument("--allocator-variant", choices=("v1", "v2"),
                        default=os.environ.get("ROBOT1_ALLOCATOR_VARIANT", "v2"))
    args = parser.parse_args(argv)
    rclpy.init()
    node = LiveReporter(args.robot, args.start_epoch, args.allocator_variant, args.phone_url)
    external_shutdown = False
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        external_shutdown = True
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if not external_shutdown:
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
