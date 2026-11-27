"""Independent allocator with self-contained local bid batches.

Each robot owns its candidate/cost result.  A peer contributes only its
current status and, while both robots are idle, one self-contained bid batch.
The allocator deliberately does not exchange or wait for raw peer candidate
arrays.
"""

from __future__ import annotations

import hashlib
import json
import math
import time
import uuid

from action_msgs.msg import GoalStatus
from nav2_msgs.action import BackUp, FollowPath, Spin
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Path
from my_epuck_interfaces.srv import GetCandidatePath
from std_srvs.srv import Trigger
from my_epuck_interfaces.msg import (
    DistributedExplorationEvent,
    DistributedExplorationStatus,
    FrontierCandidateSummary,
    FrontierCandidateSummaryArray,
    TaskBidArray,
)
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from . import minimal_frontier_navigation as navigation
from . import minimal_frontier_protocol as protocol
from . import minimal_frontier_traffic as traffic
from .distributed_assignment.local_nav2 import (
    LocalNav2,
    NavigationOutcome,
    classify_follow_path_controller_error,
    follow_path_controller_error_name,
)
from .distributed_assignment.models import FailureClass
from .distributed_assignment.models import Bid, BidBatch


class MinimalFrontierAllocatorV2:
    """Small robot-local decision-cycle coordinator."""

    MIN_PEER_GOAL_SEPARATION_M = 5.0
    GOAL_XY_TOLERANCE_M = 0.30
    SOLO_STARTUP_SPIN_ANGLE_RAD = 0.1745
    FAILURE_BACKUP_DISTANCE_M = 0.15
    FAILURE_BACKUP_SPEED_MPS = 0.05

    IDLE = 'IDLE'
    EVALUATING = 'EVALUATING'
    WAITING_TRAFFIC = 'WAITING_TRAFFIC'
    NAVIGATING = 'NAVIGATING'
    COMPLETE = 'COMPLETE'
    BLOCKED = 'BLOCKED'

    LOCAL_ONLY = 'LOCAL_ONLY'
    PAIR = 'PAIR'
    NONE = 'NONE'

    def __init__(
        self,
        node: Node,
        robot_id: str | None = None,
        *,
        configure_io: bool = True,
        solo_mode: bool | None = None,
    ) -> None:
        self._node = node
        self._solo_mode = bool(solo_mode) if solo_mode is not None else False
        self._status_frame_id = 'shared_map'
        self._global_frame = 'shared_map'
        configured_id = (
            node.declare_parameter('robot_id', '').value
            if robot_id is None else robot_id
        )
        self._robot_id = str(configured_id)
        if self._robot_id not in ('robot1', 'robot2'):
            raise ValueError('robot_id must be robot1 or robot2')
        self._peer_id = 'robot2' if self._robot_id == 'robot1' else 'robot1'

        self._nav: LocalNav2 | None = None
        self._bid_publisher = None
        self._status_publisher = None
        self._event_publisher = None
        self._start_ready_publisher = None
        self._start_ready_published = False
        self._heartbeat_timer = None

        self._initialize_state()
        if configure_io:
            self._configure_io()

    def _initialize_state(self) -> None:
        # Temporary data for one local decision cycle.
        self._local_candidate = None
        self._local_candidate_callback_entry_wall_ns = 0
        self._local_candidate_batch_stamp_ns = 0
        self._selected_path_client = None
        self._selected_path_request = None
        self._selected_path_ready = None
        self._selected_path_timeout_s = 5.0
        self._local_batch: BidBatch | None = None
        self._peer_batch: BidBatch | None = None
        self._pending_peer_batch: BidBatch | None = None
        self._peer_bid_frame_id = ''
        self._pending_peer_bid_frame_id = ''
        self._peer_bid_stamp_ns = 0
        self._pending_peer_bid_stamp_ns = 0
        self._traffic_decision = None
        self._cycle_active = False
        self._cycle_mode = self.NONE
        self._awaiting_local_candidate = True

        # The accepted local result is also the terminal input for this cycle.
        self._local_result_complete = False
        self._local_no_work = False
        self._local_retryable_result = False
        self._local_work_available = False
        self._local_actionable_work = False

        # Persistent mission/history and peer-status data.
        self._completed_ids: set[str] = set()
        self._peer_busy = False
        self._peer_active_goal: str | None = None
        self._peer_active_goal_xy: tuple[float, float] | None = None
        self._peer_status_frame_id = ''
        self._peer_status_stamp_ns = 0
        self._peer_status_state: int | None = None
        self._peer_result_complete = False
        self._peer_no_work = False
        self._peer_work_available = False
        self._peer_actionable_work = False
        self._peer_terminal_reason = ''
        self._peer_terminal_summary: dict[str, int] | None = None

        self._active_goal_id: str | None = None
        self._active_goal_xy: tuple[float, float] | None = None
        self._active_goal_batch_hash: str | None = None
        self._goal_token = 0
        self._terminal_reason: str | None = None
        self._terminal_summary: dict[str, int] | None = None

        self._state = self.IDLE
        self._allocation_reason = 'initial allocation'
        self._released = True
        self._start_release_required = False
        self._startup_spin_required = False
        self._startup_spin_enabled = True
        self._startup_spin_angle_rad = self.SOLO_STARTUP_SPIN_ANGLE_RAD
        self._startup_spin_started = False
        self._startup_spin_command_returned = False
        self._startup_wait_reason = ''
        self._startup_cycle_timer = None
        self._startup_spin_client = None
        self._startup_behavior_state_client = None
        self._startup_behavior_state_future = None
        self._startup_behavior_active = False
        self._follow_path_client = None
        self._backup_client = None
        self._backup_goal_handle = None
        self._backup_recovery = None
        # This is scoped to the single fresh-map recheck after the latest
        # BackUp; it is reset when the recheck finds reachable work.
        self._backup_recheck_pending = False
        self._follow_path_goal_handle = None
        self._follow_path_callback = None
        self._follow_path_pending_path = None
        self._follow_path_active_path = None
        self._follow_path_started_steady_s = 0.0
        self._follow_path_start_distance_m = 0.0
        self._follow_path_cancel_requested = False
        self._follow_path_action_goal_uuid = ""
        self._dispatch_enabled = True
        self._max_navigation_goals = 0
        self._navigation_goal_count = 0
        self._map_update_before_cycle_enabled = False
        self._map_update_client = None
        self._map_update_pending = False
        self._map_update_future = None
        self._map_update_wait_log_steady_ns = 0

        self._safe_radius = 0.08
        self._reference_speed = 0.13
        self._eta_tie_s = 0.05

    @staticmethod
    def _stamp_ns(message) -> int:
        header = getattr(message, 'header', None)
        stamp = getattr(header, 'stamp', None)
        if stamp is None:
            return 0
        return int(getattr(stamp, 'sec', 0)) * 1_000_000_000 + int(
            getattr(stamp, 'nanosec', 0))

    def _now_ns(self) -> int:
        try:
            return int(self._node.get_clock().now().nanoseconds)
        except (AttributeError, TypeError, ValueError):
            return 0

    def _configure_io(self) -> None:
        declare = self._node.declare_parameter
        self._solo_mode = bool(declare('solo_mode', self._solo_mode).value)
        # Match the current Robot 2 experiment controls: navigation dispatch is
        # opt-in, zero goal cap means unlimited, and the startup spin runs only
        # when both dispatch and the spin setting are enabled.
        self._dispatch_enabled = bool(
            declare('dispatch_enabled', False).value)
        self._max_navigation_goals = max(
            0, int(declare('max_navigation_goals', 0).value))
        self._map_update_before_cycle_enabled = bool(
            declare('map_update_before_cycle_enabled', False).value)
        map_update_service = str(declare(
            'map_update_service', f'/{self._robot_id}/slam_toolbox/update_map'
        ).value)
        if self._map_update_before_cycle_enabled:
            self._map_update_client = self._node.create_client(
                Trigger, map_update_service)
        self._startup_spin_enabled = bool(
            declare('solo_startup_spin_enabled', True).value)
        self._startup_spin_angle_rad = float(
            declare(
                'solo_startup_spin_angle_rad',
                self.SOLO_STARTUP_SPIN_ANGLE_RAD,
            ).value)
        self._startup_spin_required = bool(
            self._solo_mode and self._dispatch_enabled and
            self._startup_spin_enabled)
        default_status_frame = (
            f'{self._robot_id}/map'
            if self._solo_mode and self._robot_id == 'robot2'
            else self._status_frame_id)
        self._status_frame_id = str(
            declare('status_frame_id', default_status_frame).value)
        self._start_release_required = bool(
            declare('common_start_release_required', False).value)
        self._released = not self._start_release_required
        self._safe_radius = float(
            declare('traffic_safe_radius_m', 0.08).value)
        self._reference_speed = float(
            declare('traffic_reference_speed_mps', 0.13).value)
        self._eta_tie_s = float(declare('traffic_eta_tie_s', 0.05).value)
        self._nav = LocalNav2(self._node, phase_gated=False)
        self._global_frame = self._status_frame_id
        self._selected_path_timeout_s = float(
            declare('selected_path_request_timeout_s', 5.0).value)
        if not math.isfinite(self._selected_path_timeout_s) or self._selected_path_timeout_s <= 0.0:
            self._selected_path_timeout_s = 5.0
        if self._dispatch_enabled:
            self._selected_path_client = self._node.create_client(
                GetCandidatePath, f'/{self._robot_id}/get_candidate_path')
            self._follow_path_client = ActionClient(
                self._node, FollowPath, f"/{self._robot_id}/follow_path")
            self._backup_client = ActionClient(
                self._node, BackUp, f"/{self._robot_id}/backup")
        if self._startup_spin_required:
            self._startup_spin_client = ActionClient(
                self._node, Spin, f'/{self._robot_id}/spin')
            self._startup_behavior_state_client = self._node.create_client(
                GetState, f'/{self._robot_id}/behavior_server/get_state')

        reliable = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        if self._dispatch_enabled:
            self._active_follow_path_publisher = self._node.create_publisher(
                Path, f"/{self._robot_id}/active_follow_path", reliable)
        volatile = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        candidate_topic = str(
            declare('candidate_topic', 'frontier_candidates').value).lstrip('/')
        if not self._solo_mode:
            self._bid_publisher = self._node.create_publisher(
                TaskBidArray, f'/{self._robot_id}/task_bids', volatile)
        self._status_publisher = self._node.create_publisher(
            DistributedExplorationStatus,
            f'/{self._robot_id}/distributed_status', reliable)
        event_qos = QoSProfile(
            depth=50,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._event_publisher = self._node.create_publisher(
            DistributedExplorationEvent,
            f'/{self._robot_id}/distributed_event', event_qos)
        if bool(declare('publish_cooperative_start_ready', False).value):
            self._start_ready_publisher = self._node.create_publisher(
                String,
                f'/cslam/unknown_pose/cooperative_start_ready/{self._robot_id}',
                QoSProfile(
                    depth=1,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                ),
            )

        # v2 consumes only its own candidate/cost result.
        self._node.create_subscription(
            FrontierCandidateSummaryArray,
            f'/{self._robot_id}/{candidate_topic}',
            self.on_candidate_array,
            volatile,
        )
        if not self._solo_mode:
            self._node.create_subscription(
                TaskBidArray,
                f'/{self._peer_id}/task_bids',
                self.on_peer_bid,
                volatile,
            )
            self._node.create_subscription(
                DistributedExplorationStatus,
                f'/{self._peer_id}/distributed_status',
                self.on_peer_status,
                reliable,
            )
            self._node.create_subscription(
                DistributedExplorationEvent,
                f'/{self._peer_id}/distributed_event',
                self.on_peer_event,
                event_qos,
            )
        if self._start_release_required:
            self._node.create_subscription(
                String,
                '/cslam/unknown_pose/start_release',
                self.on_start_release,
                reliable,
            )

        self._heartbeat_timer = self._node.create_timer(0.5, self._tick)
        self._publish_start_ready()
        self._log_info(
            'MINIMAL_ALLOCATOR_V2_CONFIG '
            f'robot={self._robot_id} solo_mode={self._solo_mode} '
            f'status_frame={self._status_frame_id} '
            f'dispatch_enabled={self._dispatch_enabled} '
            f'max_navigation_goals={self._max_navigation_goals} '
            f'startup_spin_enabled={self._startup_spin_enabled} '
            f'startup_spin_angle_rad={self._startup_spin_angle_rad:.4f} '
            'navigation_action=FollowPath')
        if self._released:
            if self._startup_spin_required:
                self._allocation_reason = 'waiting for solo startup spin'
                self._publish_status()
            else:
                self._schedule_next_cycle('startup')
        else:
            self._publish_status()

    def _set_startup_wait_reason(self, reason: str) -> None:
        if self._startup_wait_reason == reason:
            return
        self._startup_wait_reason = reason
        self._allocation_reason = reason
        self._log_info(
            'MINIMAL_ALLOCATOR_SOLO_STARTUP_WAIT '
            f'robot={self._robot_id} reason={reason}')
        self._publish_status()

    def _on_startup_behavior_state(self, future) -> None:
        if self._startup_behavior_state_future is future:
            self._startup_behavior_state_future = None
        try:
            state_id = int(future.result().current_state.id)
        except Exception as exc:  # noqa: B902 - retry on the next heartbeat
            self._startup_behavior_active = False
            self._set_startup_wait_reason(
                f'Nav2 behavior_server state query failed: {exc}')
            return
        self._startup_behavior_active = (
            state_id == LifecycleState.PRIMARY_STATE_ACTIVE)
        if not self._startup_behavior_active:
            self._set_startup_wait_reason(
                f'waiting for Nav2 behavior_server active state={state_id}')
        else:
            self._startup_wait_reason = ''
            self._allocation_reason = (
                'Nav2 behavior_server active; ready for startup Spin')
            self._publish_status()

    def _start_solo_startup_spin(self) -> None:
        if self._startup_spin_started or self._startup_spin_command_returned:
            return
        client = self._startup_spin_client
        if client is None:
            self._set_startup_wait_reason('Nav2 Spin client unavailable')
            return
        if not client.server_is_ready():
            self._set_startup_wait_reason('waiting for Nav2 Spin action server')
            return
        state_client = self._startup_behavior_state_client
        if not self._startup_behavior_active:
            if state_client is None or not state_client.service_is_ready():
                self._set_startup_wait_reason(
                    'waiting for Nav2 behavior_server state service')
                return
            if self._startup_behavior_state_future is not None:
                return
            try:
                future = state_client.call_async(GetState.Request())
                self._startup_behavior_state_future = future
                future.add_done_callback(self._on_startup_behavior_state)
            except Exception as exc:  # noqa: B902 - retry on the next heartbeat
                self._set_startup_wait_reason(
                    f'Nav2 behavior_server state query failed: {exc}')
            return
        goal = Spin.Goal()
        goal.target_yaw = float(self._startup_spin_angle_rad)
        goal.time_allowance.sec = 10
        goal.time_allowance.nanosec = 0
        self._startup_spin_started = True
        self._startup_wait_reason = ''
        self._allocation_reason = 'solo startup spin active'
        self._log_info(
            'MINIMAL_ALLOCATOR_SOLO_STARTUP_SPIN_SENT '
            f'robot={self._robot_id} angle_rad={goal.target_yaw:.4f}')
        try:
            future = client.send_goal_async(goal)
            future.add_done_callback(self._on_solo_startup_spin_goal_response)
            # send_goal_async returns immediately with a future. Start the
            # requested one-second delay from that return; do not let a missing
            # action response or result keep the generator process unstarted.
            self._release_cycle_after_startup_spin_command()
        except Exception as exc:  # noqa: B902 - keep the first cycle gated
            self._startup_spin_started = False
            self._set_startup_wait_reason(
                f'solo startup spin send failed: {exc}')

    def _on_solo_startup_spin_goal_response(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: B902 - response has returned with error
            self._startup_spin_started = False
            self._log_info(
                'MINIMAL_ALLOCATOR_V2_STARTUP_SPIN_RESPONSE_FAILED '
                f'robot={self._robot_id} error={exc}')
            return
        if goal_handle is None or not goal_handle.accepted:
            self._startup_spin_started = False
            self._log_info(
                'MINIMAL_ALLOCATOR_V2_STARTUP_SPIN_REJECTED '
                f'robot={self._robot_id}')
            return
        try:
            result = goal_handle.get_result_async()
            result.add_done_callback(self._on_solo_startup_spin_result)
        except Exception as exc:  # noqa: B902 - goal response already arrived
            self._log_info(
                'MINIMAL_ALLOCATOR_V2_STARTUP_SPIN_RESULT_SETUP_FAILED '
                f'robot={self._robot_id} error={exc}')
        

    def _release_cycle_after_startup_spin_command(self) -> None:
        if self._startup_spin_command_returned:
            return
        self._startup_spin_command_returned = True
        self._allocation_reason = (
            'solo startup Spin command returned; waiting 1 second before first cycle')
        self._log_info(
            'MINIMAL_ALLOCATOR_V2_STARTUP_SPIN_COMMAND_RETURNED '
            f'robot={self._robot_id}')
        self._publish_status()
        self._startup_cycle_timer = self._node.create_timer(
            1.0, self._on_startup_cycle_delay_elapsed,
            clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _on_solo_startup_spin_result(self, future) -> None:
        try:
            wrapped = future.result()
            result = getattr(wrapped, 'result', None)
            status = int(getattr(wrapped, 'status', 0) or 0)
            error_code = int(getattr(result, 'error_code', 0) or 0)
            succeeded = (
                status == GoalStatus.STATUS_SUCCEEDED and
                result is not None and error_code == 0)
        except Exception as exc:  # noqa: B902 - result has returned with error
            status = 0
            error_code = 0
            succeeded = False
            self._allocation_reason = (
                f'solo startup spin returned with result error: {exc}')
        self._log_info(
            'MINIMAL_ALLOCATOR_V2_STARTUP_SPIN_RESULT '
            f'robot={self._robot_id} status={status} '
            f'error_code={error_code} succeeded={succeeded}')
        self._allocation_reason = (
            'solo startup Spin result: succeeded' if succeeded else
            'solo startup Spin result: not successful')
        self._publish_status()

    def _on_startup_cycle_delay_elapsed(self) -> None:
        timer = self._startup_cycle_timer
        if timer is None:
            return
        timer.cancel()
        self._startup_cycle_timer = None
        if self._terminal_reason is not None or not self._startup_spin_command_returned:
            return
        self._schedule_next_cycle('solo startup Spin command returned')

    def _log_info(self, message: str) -> None:
        get_logger = getattr(self._node, 'get_logger', None)
        if get_logger is not None:
            get_logger().info(message)

    def _publish_status(self) -> None:
        if self._status_publisher is None:
            return
        message = DistributedExplorationStatus()
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.header.frame_id = self._status_frame_id
        message.source_robot_id = self._robot_id
        if self._active_goal_xy is not None:
            message.active_goal_pose_valid = True
            message.active_goal_x = float(self._active_goal_xy[0])
            message.active_goal_y = float(self._active_goal_xy[1])
        message.active_canonical_task_id = self._active_goal_id or ''
        message.local_nav_goal_active = bool(self._active_goal_id)
        message.state = {
            self.IDLE: DistributedExplorationStatus.WAITING_FOR_INPUTS,
            self.EVALUATING: DistributedExplorationStatus.BIDDING,
            self.WAITING_TRAFFIC: DistributedExplorationStatus.WAITING_FOR_TRAFFIC,
            self.NAVIGATING: DistributedExplorationStatus.NAVIGATING,
            self.COMPLETE: DistributedExplorationStatus.COMPLETE,
            self.BLOCKED: DistributedExplorationStatus.BLOCKED,
        }[self._state]
        batch_hash = self._local_batch.union_hash if self._local_batch else ''
        message.union_hash = batch_hash
        message.round_id = batch_hash
        message.terminal = self._terminal_reason is not None
        message.terminal_reason = self._terminal_reason or ''
        message.reason = self._allocation_reason or self._state

        candidate = self._local_candidate
        if candidate is not None and self._local_result_complete:
            message.candidate_source_healthy = True
            message.detected_not_queried_count = int(
                getattr(candidate, 'detected_not_queried_count', 0))
            message.remaining_frontier_count = int(
                getattr(candidate, 'detected_frontier_count', 0))
            message.remaining_small_frontier_count = int(
                getattr(candidate, 'small_frontier_count', 0))
            message.below_minimum_gain_count = int(
                getattr(candidate, 'below_minimum_gain_count', 0))
            message.remaining_out_of_range_count = int(
                getattr(candidate, 'out_of_range_frontier_count', 0))
            message.remaining_unreachable_count = int(
                getattr(candidate, 'unreachable_frontier_count', 0))
            message.planner_failure_count = int(
                getattr(candidate, 'planner_failure_count', 0))
            message.actionable_reachable_count = len(
                self._eligible_local_choices())
            message.feasible_work_available = bool(self._local_work_available)
            message.actionable_work_available = bool(
                self._local_actionable_work)
            if self._local_actionable_work:
                message.work_availability_reason = 'ACTIONABLE_REACHABLE'
            elif self._local_work_available:
                message.work_availability_reason = 'REACHABLE_BELOW_GAIN'
            elif message.below_minimum_gain_count:
                message.work_availability_reason = 'BELOW_MINIMUM_GAIN'
            elif message.detected_not_queried_count:
                message.work_availability_reason = 'UNQUERIED_EVIDENCE_PENDING'
            elif (message.remaining_frontier_count and
                  any(str(item.frontier_id) in self._completed_ids
                      for item in candidate.candidates)):
                message.work_availability_reason = (
                    'NO_ELIGIBLE_UNCOMPLETED_TASK')
            elif message.remaining_frontier_count:
                message.work_availability_reason = 'NO_FEASIBLE_REACHABLE_TASK'
            else:
                message.work_availability_reason = 'NO_DETECTED_FRONTIER'
        elif self._terminal_reason is not None:
            summary = self._terminal_summary or {}
            message.candidate_source_healthy = True
            message.remaining_frontier_count = int(
                summary.get('remaining_frontier_count', 0))
            message.remaining_small_frontier_count = int(
                summary.get('remaining_small_frontier_count', 0))
            message.below_minimum_gain_count = int(
                summary.get('below_minimum_gain_count', 0))
            message.remaining_out_of_range_count = int(
                summary.get('remaining_out_of_range_count', 0))
            message.remaining_unreachable_count = int(
                summary.get('remaining_unreachable_count', 0))
            message.planner_failure_count = int(
                summary.get('planner_failure_count', 0))
            message.detected_not_queried_count = int(
                summary.get('detected_not_queried_count', 0))
            message.actionable_reachable_count = 0
            message.feasible_work_available = False
            message.actionable_work_available = False
            message.work_availability_reason = (
                'NO_REACHABLE_FRONTIERS'
                if self._terminal_reason ==
                'MISSION_INCOMPLETE_NO_REACHABLE_FRONTIERS'
                else 'NO_REMAINING_WORK')
        self._status_publisher.publish(message)
        self._allocation_reason = ''

    def _clear_cycle_data(self) -> None:
        """Drop all temporary candidate, bid, assignment, and goal data."""
        pending_path = self._selected_path_request
        if pending_path is not None:
            timer = pending_path.get('timer')
            if timer is not None:
                timer.cancel()
        self._selected_path_request = None
        self._selected_path_ready = None
        self._goal_token += 1
        self._active_goal_id = None
        self._active_goal_xy = None
        self._active_goal_batch_hash = None
        self._local_candidate = None
        self._local_candidate_callback_entry_wall_ns = 0
        self._local_candidate_batch_stamp_ns = 0
        self._local_batch = None
        self._peer_batch = None
        self._pending_peer_batch = None
        self._peer_bid_frame_id = ''
        self._pending_peer_bid_frame_id = ''
        self._peer_bid_stamp_ns = 0
        self._pending_peer_bid_stamp_ns = 0
        self._traffic_decision = None
        self._cycle_active = False
        self._cycle_mode = self.NONE
        self._awaiting_local_candidate = True
        self._local_result_complete = False
        self._local_no_work = False
        self._local_retryable_result = False
        self._local_work_available = False
        self._local_actionable_work = False

    def _schedule_next_cycle(self, reason: str) -> None:
        if self._terminal_reason is not None:
            return
        self._clear_cycle_data()
        self._state = self.IDLE
        if self._released and self._terminal_reason is None:
            if self._map_update_before_cycle_enabled:
                self._map_update_pending = True
                self._map_update_future = None
                self._allocation_reason = (
                    f'{reason}; waiting for SLAM map update')
                self._publish_status()
                self._try_request_map_update()
            else:
                self._allocation_reason = reason
                self._publish_status()
                self._start_cycle_once()
        else:
            self._map_update_pending = False
            self._allocation_reason = reason
            self._publish_status()

    def _try_request_map_update(self) -> None:
        if (not self._map_update_pending or self._map_update_future is not None or
                self._terminal_reason is not None):
            return
        client = self._map_update_client
        now_steady_ns = time.monotonic_ns()
        if client is None or not client.service_is_ready():
            if now_steady_ns - self._map_update_wait_log_steady_ns >= 5_000_000_000:
                self._log_info(
                    'V2_MAP_UPDATE_WAIT service=slam_toolbox/update_map '
                    'state=service_unavailable')
                self._map_update_wait_log_steady_ns = now_steady_ns
            return
        try:
            future = client.call_async(Trigger.Request())
        except Exception as error:
            if now_steady_ns - self._map_update_wait_log_steady_ns >= 5_000_000_000:
                self._log_info(
                    f'V2_MAP_UPDATE_WAIT state=request_failed error={error!r}')
                self._map_update_wait_log_steady_ns = now_steady_ns
            return
        self._map_update_future = future
        self._log_info('V2_MAP_UPDATE_REQUEST service=slam_toolbox/update_map')
        future.add_done_callback(self._on_map_update_response)

    def _on_map_update_response(self, future) -> None:
        if future is not self._map_update_future or not self._map_update_pending:
            return
        self._map_update_future = None
        try:
            response = future.result()
            if not response.success:
                raise RuntimeError(str(response.message or 'SLAM map update failed'))
        except Exception as error:
            now_steady_ns = time.monotonic_ns()
            if now_steady_ns - self._map_update_wait_log_steady_ns >= 5_000_000_000:
                self._log_info(
                    f'V2_MAP_UPDATE_WAIT state=update_incomplete error={error!r}')
                self._map_update_wait_log_steady_ns = now_steady_ns
            return
        self._map_update_pending = False
        self._allocation_reason = 'fresh cycle bidding after SLAM map update'
        self._log_info('V2_MAP_UPDATE_COMPLETE')
        self._start_cycle_once()

    def _start_cycle_once(self) -> None:
        if (not self._released or self._terminal_reason is not None or
                self._cycle_active or self._map_update_pending or
                (self._startup_spin_required and
                 not self._startup_spin_command_returned)):
            return
        self._cycle_mode = (
            self.LOCAL_ONLY if self._solo_mode or self._peer_busy
            else self.PAIR)
        self._awaiting_local_candidate = True
        self._cycle_active = True
        self._state = self.EVALUATING
        self._allocation_reason = 'fresh cycle bidding'
        if self._pending_peer_batch is not None and not self._peer_busy:
            self._peer_batch = self._pending_peer_batch
            self._peer_bid_frame_id = self._pending_peer_bid_frame_id
            self._peer_bid_stamp_ns = self._pending_peer_bid_stamp_ns
            self._pending_peer_batch = None
            self._pending_peer_bid_frame_id = ''
            self._pending_peer_bid_stamp_ns = 0
        self._publish_status()

    def _publish_start_ready(self) -> None:
        if self._start_ready_publisher is None or self._start_ready_published:
            return
        message = String()
        message.data = json.dumps({
            'event': 'COOPERATIVE_START_STATE_READY',
            'robot_id': self._robot_id,
            'traffic_scheduler_ready': True,
        }, sort_keys=True, separators=(',', ':'))
        self._start_ready_publisher.publish(message)
        self._start_ready_published = True

    @staticmethod
    def _candidate_xy(candidate) -> tuple[float, float] | None:
        if candidate is None:
            return None
        position = candidate.approach_pose.pose.position
        x, y = float(position.x), float(position.y)
        return (x, y) if math.isfinite(x) and math.isfinite(y) else None

    @staticmethod
    def _candidate_follow_path_start_xy(
            candidate) -> tuple[float, float] | None:
        pose = getattr(candidate, 'validated_path_start', None)
        if pose is None:
            return None
        position = pose.pose.position
        x, y = float(position.x), float(position.y)
        return (x, y) if math.isfinite(x) and math.isfinite(y) else None

    @staticmethod
    def _candidate_follow_path_endpoint_xy(
            candidate) -> tuple[float, float] | None:
        pose = getattr(candidate, 'validated_path_endpoint', None)
        if pose is None:
            return None
        position = pose.pose.position
        x, y = float(position.x), float(position.y)
        return (x, y) if math.isfinite(x) and math.isfinite(y) else None

    def _current_robot_xy(self) -> tuple[float, float] | None:
        nav = self._nav
        lookup_pose = getattr(nav, 'lookup_pose_in_global', None)
        base_frame = str(getattr(nav, '_base_frame', '')) if nav else ''
        if not callable(lookup_pose) or not base_frame:
            return None
        pose = lookup_pose(base_frame)
        if pose is None:
            return None
        try:
            x, y = float(pose[0][0]), float(pose[0][1])
        except (IndexError, TypeError, ValueError):
            return None
        return (x, y) if math.isfinite(x) and math.isfinite(y) else None

    @staticmethod
    def _bid_goal_xy(bid) -> tuple[float, float] | None:
        if bid is None or not bid.path:
            return None
        x, y = bid.path[-1]
        return (float(x), float(y)) if math.isfinite(x) and math.isfinite(y) else None

    @staticmethod
    def _generator_result_retryable(message: FrontierCandidateSummaryArray) -> bool:
        # Keep a fresh cycle for unresolved work or real planner failures. A
        # complete batch containing only already-completed/ineligible tasks is
        # settled work and must not reopen itself on the one-second timer.
        return bool(
            int(getattr(message, 'detected_not_queried_count', 0)) > 0 or
            int(getattr(message, 'planner_failure_count', 0)) > 0 or
            int(getattr(message, 'unclassified_frontier_count', 0)) > 0)

    def _candidate_work_flags(self, message: FrontierCandidateSummaryArray):
        batch = self._build_local_batch(message)
        available = bool(batch and any(
            self._bid_is_eligible(bid) for bid in batch.bids))
        actionable = bool(self._eligible_local_choices(batch, message))
        return available, actionable

    def _batch_signature(self, frame_id: str, bids: tuple[Bid, ...]) -> str:
        payload = {
            'frame_id': frame_id,
            'bids': [],
        }
        for bid in bids:
            goal = self._bid_goal_xy(bid)
            payload['bids'].append([
                bid.canonical_task_id,
                bool(bid.path_valid),
                round(float(goal[0]), 6) if goal else None,
                round(float(goal[1]), 6) if goal else None,
                round(float(bid.estimated_travel_cost), 6),
                round(float(bid.path_length_m), 6),
                round(float(bid.heading_cost), 6),
            ])
        return hashlib.sha256(json.dumps(
            payload, sort_keys=True, separators=(',', ':'), allow_nan=False,
        ).encode('utf-8')).hexdigest()

    def _build_local_batch(
            self, message: FrontierCandidateSummaryArray | None = None) -> BidBatch | None:
        message = self._local_candidate if message is None else message
        if message is None:
            return None
        bids = []
        seen = set()
        for candidate in message.candidates:
            task_id = str(candidate.frontier_id)
            if task_id in seen:
                continue
            seen.add(task_id)
            goal = self._candidate_xy(candidate)
            try:
                length = float(candidate.path_length_m)
                heading = float(candidate.heading_change_rad)
            except (TypeError, ValueError):
                length, heading = math.inf, math.inf
            valid = bool(
                candidate.reachability_state == candidate.REACHABLE and
                goal is not None and math.isfinite(length) and length >= 0.0 and
                math.isfinite(heading) and heading >= 0.0 and
                task_id not in self._completed_ids)
            path = tuple(
                (float(point.x), float(point.y))
                for point in getattr(candidate, 'local_path_samples', ())
                if math.isfinite(float(point.x)) and math.isfinite(float(point.y))
            )
            # TaskBid.msg has path samples but no separate goal field.  Make
            # the final sample exactly the approach point so the peer can run
            # the 4 m check without receiving raw candidates.
            if valid:
                if not path:
                    path = (goal,)
                elif path[-1] != goal:
                    path = path + (goal,)
            else:
                length, heading, path = 0.0, 0.0, ()
            bids.append(Bid(
                canonical_task_id=task_id,
                path_valid=valid,
                path_length_m=length if valid else 0.0,
                estimated_travel_cost=length if valid else 0.0,
                heading_cost=heading if valid else 0.0,
                path=path,
            ))
        bid_tuple = tuple(bids)
        signature = self._batch_signature(str(message.header.frame_id), bid_tuple)
        return BidBatch(
            round_id=signature,
            union_hash=signature,
            source_robot_id=self._robot_id,
            source_session_id='0' * 32,
            source_snapshot_epoch=0,
            validity_s=0.0,
            bids=bid_tuple,
        )

    def _publish_batch(self) -> None:
        if self._local_batch is None or self._bid_publisher is None:
            return
        self._bid_publisher.publish(protocol.to_msg(
            self._local_batch, self._node.get_clock().now().to_msg()))

    def _publish_navigation_event(
            self, event_type: str, task_id: str, batch_hash: str | None,
            *, reason: str = '', path_length_m: float = 0.0,
            previous_state: str = '', action_goal_uuid: str = '',
            outcome: NavigationOutcome | None = None):
        if self._event_publisher is None:
            return
        event = DistributedExplorationEvent()
        event.header.stamp = self._node.get_clock().now().to_msg()
        event.header.frame_id = self._status_frame_id
        event.source_robot_id = self._robot_id
        event.event_type = event_type
        event.round_id = batch_hash or ''
        event.union_hash = batch_hash or ''
        event.canonical_task_id = task_id
        event.physical_task_signature = task_id
        event.previous_state = previous_state
        event.next_state = self.NAVIGATING if event_type == 'NAV_GOAL_SENT' else ''
        event.reason = reason or event_type
        event.path_length_m = max(0.0, float(path_length_m))
        event.result = event_type
        if outcome is not None or action_goal_uuid:
            status_payload = {'action_goal_uuid': action_goal_uuid}
        else:
            status_payload = None
        if outcome is not None:
            status_payload.update({
                'status': int(outcome.status),
                'accepted': bool(outcome.accepted),
                'action_goal_uuid': (getattr(outcome, 'action_goal_uuid', '')
                                     or action_goal_uuid),
                'error_code': int(outcome.error_code),
                'error_message': str(outcome.error_message),
                'failure_class': str(getattr(
                    outcome.failure_class, 'value', outcome.failure_class)),
                'duration_s': float(outcome.duration_s),
                'travelled_distance_m': float(outcome.travelled_distance_m),
                'recoveries': int(outcome.recoveries),
                'nav2_error_name': str(outcome.nav2_error_name),
                'follow_path_error_code': int(outcome.follow_path_error_code),
                'follow_path_error_name': str(outcome.follow_path_error_name),
                'controller_failure_family': str(
                    outcome.controller_failure_family),
                'deepest_failure_classification': str(
                    outcome.deepest_failure_classification),
                'deepest_failure_timestamp_ros_ns': int(
                    outcome.deepest_failure_timestamp_ros_ns),
            })
            event.travelled_distance_m = float(outcome.travelled_distance_m)
            event.navigation_duration_s = float(outcome.duration_s)
            event.recoveries = int(outcome.recoveries)
            event.nav2_error_code = min(65535, max(0, int(outcome.error_code)))
            event.nav2_error_message = str(outcome.error_message)
            event.nav2_error_name = str(outcome.nav2_error_name)
        if status_payload is not None:
            event.result = json.dumps(
                status_payload, sort_keys=True, separators=(',', ':'))
        try:
            self._event_publisher.publish(event)
        except Exception as error:  # noqa: BLE001 - telemetry must not stop allocation
            try:
                self._node.get_logger().warning(
                    'NAVIGATION_EVENT_PUBLISH_FAILED: %s' % error)
            except Exception:  # noqa: BLE001 - logger may already be shutting down
                pass

    def _accept_candidate(self, message: FrontierCandidateSummaryArray) -> None:
        self._local_candidate = message
        self._local_batch = self._build_local_batch()
        self._local_result_complete = True
        self._local_work_available, self._local_actionable_work = (
            self._candidate_work_flags(self._local_candidate))
        self._local_no_work = not self._local_actionable_work
        self._local_retryable_result = self._generator_result_retryable(message)
        self._awaiting_local_candidate = False

    def _mark_terminal(self, reason: str) -> None:
        if self._terminal_reason is not None:
            return
        local = self._local_candidate
        local_summary = {
            'remaining_frontier_count': int(getattr(
                local, 'detected_frontier_count', 0)) if local is not None else 0,
            'remaining_small_frontier_count': int(getattr(
                local, 'small_frontier_count', 0)) if local is not None else 0,
            'below_minimum_gain_count': int(getattr(
                local, 'below_minimum_gain_count', 0)) if local is not None else 0,
            'remaining_out_of_range_count': int(getattr(
                local, 'out_of_range_frontier_count', 0)) if local is not None else 0,
            'remaining_unreachable_count': int(getattr(
                local, 'unreachable_frontier_count', 0)) if local is not None else 0,
            'planner_failure_count': int(getattr(
                local, 'planner_failure_count', 0)) if local is not None else 0,
            'detected_not_queried_count': int(getattr(
                local, 'detected_not_queried_count', 0)) if local is not None else 0,
        }
        peer_summary = self._peer_terminal_summary or {}
        if int(peer_summary.get('remaining_frontier_count', 0)) > int(
                local_summary['remaining_frontier_count']):
            local_summary.update(peer_summary)
        local_summary['remaining_frontier_count'] = max(
            int(local_summary['remaining_frontier_count']),
            int(peer_summary.get('remaining_frontier_count', 0)))
        local_summary['remaining_unreachable_count'] = max(
            int(local_summary['remaining_unreachable_count']),
            int(peer_summary.get('remaining_unreachable_count', 0)))
        local_summary['below_minimum_gain_count'] = max(
            int(local_summary['below_minimum_gain_count']),
            int(peer_summary.get('below_minimum_gain_count', 0)))

        self._terminal_summary = local_summary
        self._terminal_reason = reason
        self._clear_cycle_data()
        self._state = (
            self.BLOCKED if reason ==
            'MISSION_INCOMPLETE_NO_REACHABLE_FRONTIERS' else self.COMPLETE)
        self._allocation_reason = self._terminal_reason
        self._publish_status()

    def _maybe_complete(self) -> bool:
        if self._terminal_reason is not None or not self._released:
            return self._terminal_reason is not None
        if self._backup_recovery is not None:
            return False
        if (not self._cycle_active or self._active_goal_id is not None or
                self._state in (self.NAVIGATING, self.WAITING_TRAFFIC)):
            return False
        if self._local_retryable_result:
            return False
        if self._solo_mode:
            if not self._local_result_complete or not self._local_no_work:
                return False
            incomplete = bool(
                int(getattr(
                    self._local_candidate, 'unreachable_frontier_count', 0)) > 0 or
                int(getattr(
                    self._local_candidate, 'below_minimum_gain_count', 0)) > 0)
            self._mark_terminal(
                'MISSION_INCOMPLETE_NO_REACHABLE_FRONTIERS'
                if incomplete else 'MISSION_COMPLETE_NO_REMAINING_WORK')
            return True
        if (self._peer_status_state is None or self._peer_busy or
                not self._local_result_complete or not self._local_no_work or
                self._local_retryable_result):
            return False
        if self._peer_status_state not in (
                DistributedExplorationStatus.WAITING_FOR_INPUTS,
                DistributedExplorationStatus.BIDDING,
                DistributedExplorationStatus.DEGRADED_SOLO,
                DistributedExplorationStatus.COMPLETE,
                DistributedExplorationStatus.BLOCKED):
            return False
        if not self._peer_result_complete or not self._peer_no_work:
            return False
        incomplete = bool(
            int(getattr(
                self._local_candidate, 'unreachable_frontier_count', 0)) > 0 or
            int(getattr(
                self._local_candidate, 'below_minimum_gain_count', 0)) > 0 or
            int((self._peer_terminal_summary or {}).get(
                'below_minimum_gain_count', 0)) > 0 or
            int((self._peer_terminal_summary or {}).get(
                'remaining_unreachable_count', 0)) > 0 or
            self._peer_terminal_reason ==
            'MISSION_INCOMPLETE_NO_REACHABLE_FRONTIERS')
        self._mark_terminal(
            'MISSION_INCOMPLETE_NO_REACHABLE_FRONTIERS'
            if incomplete else 'MISSION_COMPLETE_NO_REMAINING_WORK')
        return True

    def on_candidate_array(self, message: FrontierCandidateSummaryArray) -> None:
        callback_entry_wall_ns = time.time_ns()
        if str(message.source_robot_id) != self._robot_id:
            return
        # One-shot bidding has no autonomous producer after this allocator
        # stops requesting cycles. Completion is terminal; external candidate
        # publications cannot silently reopen a finished mission.
        if self._terminal_reason is not None:
            return
        if (not self._cycle_active or not self._awaiting_local_candidate):
            return
        if int(getattr(message, 'detected_not_queried_count', 0)) > 0:
            # Keep this cycle open until the generator publishes the complete
            # costing result.  No old result is used as a substitute.
            return
        self._local_candidate_callback_entry_wall_ns = callback_entry_wall_ns
        self._local_candidate_batch_stamp_ns = self._stamp_ns(message)
        self._accept_candidate(message)
        # Share the completed result before allocation can finish and clear
        # this temporary batch. The peer uses these counts for terminal status.
        self._publish_status()
        self._publish_batch()
        if self._handle_unreachable_recovery_batch(message):
            return
        if self._maybe_complete():
            return
        self._try_allocate()

    def on_peer_bid(self, message: TaskBidArray) -> None:
        if self._terminal_reason is not None:
            return
        try:
            batch = protocol.from_msg(message)
        except (TypeError, ValueError):
            return
        if batch.source_robot_id != self._peer_id or self._peer_busy:
            return
        frame_id = str(getattr(getattr(message, 'header', None), 'frame_id', ''))
        stamp_ns = self._stamp_ns(message)
        # The peer publishes its idle/BIDDING status before its bid.  A
        # nonzero bid stamp older than that status belongs to the prior cycle.
        if (stamp_ns and self._peer_status_stamp_ns and
                stamp_ns < self._peer_status_stamp_ns):
            return
        if not self._cycle_active:
            # This one early-bid buffer is cleared at every cycle boundary.
            self._pending_peer_batch = batch
            self._pending_peer_bid_frame_id = frame_id
            self._pending_peer_bid_stamp_ns = stamp_ns
            return
        self._peer_batch = batch
        self._peer_bid_frame_id = frame_id
        self._peer_bid_stamp_ns = stamp_ns
        self._try_allocate()

    def on_peer_status(self, message: DistributedExplorationStatus) -> None:
        if str(message.source_robot_id) != self._peer_id:
            return
        was_busy = self._peer_busy
        busy = bool(message.local_nav_goal_active) or int(message.state) == int(
            DistributedExplorationStatus.NAVIGATING)
        self._peer_busy = busy
        self._peer_active_goal = (
            str(message.active_canonical_task_id) or None if busy else None)
        self._peer_active_goal_xy = None
        if busy and bool(getattr(message, 'active_goal_pose_valid', False)):
            x = float(getattr(message, 'active_goal_x', math.nan))
            y = float(getattr(message, 'active_goal_y', math.nan))
            if math.isfinite(x) and math.isfinite(y):
                self._peer_active_goal_xy = (x, y)
        self._peer_status_frame_id = str(message.header.frame_id)
        self._peer_status_stamp_ns = self._stamp_ns(message)
        self._peer_status_state = int(message.state)
        self._peer_terminal_reason = str(
            getattr(message, 'terminal_reason', ''))
        self._peer_terminal_summary = {
            'remaining_frontier_count': int(
                getattr(message, 'remaining_frontier_count', 0)),
            'remaining_small_frontier_count': int(
                getattr(message, 'remaining_small_frontier_count', 0)),
            'below_minimum_gain_count': int(
                getattr(message, 'below_minimum_gain_count', 0)),
            'remaining_out_of_range_count': int(
                getattr(message, 'remaining_out_of_range_count', 0)),
            'remaining_unreachable_count': int(
                getattr(message, 'remaining_unreachable_count', 0)),
            'planner_failure_count': int(
                getattr(message, 'planner_failure_count', 0)),
            'detected_not_queried_count': int(
                getattr(message, 'detected_not_queried_count', 0)),
        }
        self._peer_result_complete = bool(
            getattr(message, 'candidate_source_healthy', False))
        self._peer_work_available = bool(
            getattr(message, 'feasible_work_available', False))
        self._peer_actionable_work = bool(
            getattr(message, 'actionable_work_available', False))
        self._peer_no_work = bool(
            self._peer_result_complete and not self._peer_work_available and
            not self._peer_actionable_work and int(
                getattr(message, 'detected_not_queried_count', 0)) == 0 and
            int(getattr(message, 'planner_failure_count', 0)) == 0 and
            str(getattr(message, 'work_availability_reason', '')) not in (
                'UNQUERIED_EVIDENCE_PENDING', 'ACTIONABLE_REACHABLE',
                'REACHABLE_BELOW_GAIN'))

        # A later idle/status publication closes the peer's previous bid
        # window.  This is a one-cycle timestamp gate, not generation history.
        if (not busy and self._peer_status_stamp_ns and
                self._peer_bid_stamp_ns and
                self._peer_bid_stamp_ns < self._peer_status_stamp_ns):
            self._peer_batch = None
            self._peer_bid_frame_id = ''
            self._peer_bid_stamp_ns = 0
        if (not busy and self._peer_status_stamp_ns and
                self._pending_peer_bid_stamp_ns and
                self._pending_peer_bid_stamp_ns < self._peer_status_stamp_ns):
            self._pending_peer_batch = None
            self._pending_peer_bid_frame_id = ''
            self._pending_peer_bid_stamp_ns = 0

        if busy:
            self._peer_batch = None
            self._pending_peer_batch = None
            self._peer_bid_frame_id = ''
            self._pending_peer_bid_frame_id = ''
            self._peer_bid_stamp_ns = 0
            self._pending_peer_bid_stamp_ns = 0
            if self._cycle_active and self._cycle_mode == self.PAIR:
                self._cycle_mode = self.LOCAL_ONLY
                self._state = self.EVALUATING
                self._allocation_reason = 'peer navigating; local allocation'
                self._publish_status()
        elif (self._cycle_active and self._cycle_mode == self.LOCAL_ONLY and
              self._active_goal_id is None):
            if was_busy:
                if self._maybe_complete():
                    return
                # The local result was obtained while the peer was moving.
                # Refresh it after the peer becomes idle instead of using it
                # for a pair decision.
                self._schedule_next_cycle('peer idle; refresh local result')
                return
            self._cycle_mode = self.PAIR
            self._peer_batch = None
            self._peer_bid_frame_id = ''
            self._peer_bid_stamp_ns = 0
            self._state = self.EVALUATING
            self._allocation_reason = 'peer idle; waiting for peer bid'
            self._publish_status()

        if self._maybe_complete():
            return
        self._try_allocate()

    def on_peer_event(self, message: DistributedExplorationEvent) -> None:
        if (str(message.source_robot_id) != self._peer_id or
                message.event_type != 'NAVIGATION_SUCCEEDED'):
            return
        task_id = str(message.canonical_task_id)
        if task_id:
            self._completed_ids.add(task_id)
        if self._cycle_active and self._local_candidate is not None:
            self._local_batch = self._build_local_batch()
            self._publish_batch()
            self._try_allocate()

    def on_start_release(self, message: String) -> None:
        try:
            released = json.loads(str(message.data)).get('event') == 'START_RELEASE'
        except (TypeError, ValueError, json.JSONDecodeError):
            released = False
        if released:
            self._released = True
            if not self._cycle_active:
                self._schedule_next_cycle('start release')

    @staticmethod
    def _bid_for_task(batch: BidBatch | None, task_id: str):
        if batch is None:
            return None
        return next((bid for bid in batch.bids
                     if str(bid.canonical_task_id) == str(task_id)), None)

    @staticmethod
    def _bid_is_eligible(bid) -> bool:
        if bid is None or not bool(bid.path_valid):
            return False
        try:
            values = (
                float(bid.estimated_travel_cost),
                float(bid.path_length_m),
                float(bid.heading_cost),
            )
        except (TypeError, ValueError):
            return False
        return all(math.isfinite(value) and value >= 0.0 for value in values)

    def _bid_path(self, batch: BidBatch | None, task_id: str):
        bid = self._bid_for_task(batch, task_id)
        return () if bid is None else bid.path

    def _candidate_for_task(self, task_id: str):
        if self._local_candidate is None:
            return None
        return next((candidate for candidate in self._local_candidate.candidates
                     if str(candidate.frontier_id) == str(task_id)), None)

    def _peer_goal_too_close(
            self, candidate, candidate_array: FrontierCandidateSummaryArray | None = None
    ) -> bool:
        if not self._peer_busy:
            return False
        candidate_xy = self._candidate_xy(candidate)
        if self._peer_active_goal_xy is None or candidate_xy is None:
            return True
        local_candidate = (
            self._local_candidate if candidate_array is None else candidate_array)
        local_frame = str(local_candidate.header.frame_id) if local_candidate else ''
        if (not local_frame or not self._peer_status_frame_id or
                local_frame != self._peer_status_frame_id):
            return True
        return math.dist(candidate_xy, self._peer_active_goal_xy) < (
            self.MIN_PEER_GOAL_SEPARATION_M)

    def _eligible_local_choices(
            self, batch: BidBatch | None = None,
            candidate_array: FrontierCandidateSummaryArray | None = None):
        batch = self._local_batch if batch is None else batch
        candidate_array = (
            self._local_candidate if candidate_array is None else candidate_array)
        if batch is None or candidate_array is None:
            return []
        choices = []
        candidates_by_id = {
            str(candidate.frontier_id): candidate
            for candidate in candidate_array.candidates
        }
        for bid in batch.bids:
            if not self._bid_is_eligible(bid):
                continue
            task_id = str(bid.canonical_task_id)
            if task_id in self._completed_ids or task_id == self._peer_active_goal:
                continue
            candidate = candidates_by_id.get(task_id)
            if candidate is None or self._peer_goal_too_close(
                    candidate, candidate_array):
                continue
            choices.append((bid, candidate))
        return choices

    def _best_local_bid(
            self, batch: BidBatch | None = None,
            candidate_array: FrontierCandidateSummaryArray | None = None):
        choices = self._eligible_local_choices(batch, candidate_array)
        if not choices:
            return None
        eligible_count = len(choices)

        robot_xy = self._current_robot_xy()
        distance_source = 'tf' if robot_xy is not None else 'path_start'
        farther_choices = []
        distances_by_task = {}
        for choice in choices:
            candidate = choice[1]
            endpoint_pose = getattr(candidate, 'validated_path_endpoint', None)
            start_pose = getattr(candidate, 'validated_path_start', None)
            if (endpoint_pose is None or start_pose is None or
                    str(getattr(endpoint_pose.header, 'frame_id', '')) !=
                    self._global_frame or
                    str(getattr(start_pose.header, 'frame_id', '')) !=
                    self._global_frame):
                continue
            endpoint = self._candidate_follow_path_endpoint_xy(candidate)
            origin = (robot_xy if robot_xy is not None else
                      self._candidate_follow_path_start_xy(candidate))
            if endpoint is None or origin is None:
                continue
            distance = math.dist(origin, endpoint)
            task_id = str(choice[0].canonical_task_id)
            distances_by_task[task_id] = distance
            if distance > self.GOAL_XY_TOLERANCE_M:
                farther_choices.append(choice)

        used_fallback = not farther_choices
        if farther_choices:
            choices = farther_choices
        selected = min(choices, key=lambda item: (
            float(item[0].estimated_travel_cost),
            float(item[0].path_length_m),
            float(item[0].heading_cost),
            str(item[0].canonical_task_id),
        ))
        selected_id = str(selected[0].canonical_task_id)
        selected_distance = distances_by_task.get(selected_id)
        distance_text = (
            'unavailable' if selected_distance is None else
            f'{selected_distance:.6f}')
        self._log_info(
            'MINIMAL_ALLOCATOR_V2_SELECTION_DISTANCE '
            f'distance_source={distance_source} '
            f'measured={len(distances_by_task)} eligible={eligible_count} '
            f'beyond_tolerance={len(farther_choices)} '
            f'fallback_all={str(used_fallback).lower()} '
            f'selected_task_id={selected_id} selected_distance_m={distance_text}')
        return selected

    def _robot_batches(self):
        if self._robot_id == 'robot1':
            return self._local_batch, self._peer_batch
        return self._peer_batch, self._local_batch

    def _pair_assignment(self):
        """Return a safe pair, or a deterministic single-task fallback."""
        robot1_batch, robot2_batch = self._robot_batches()
        if robot1_batch is None or robot2_batch is None:
            return None
        local_frame = (
            str(self._local_candidate.header.frame_id)
            if self._local_candidate is not None else '')
        peer_frame = self._peer_bid_frame_id
        if not local_frame or not peer_frame or local_frame != peer_frame:
            return None
        valid1 = [bid for bid in robot1_batch.bids
                  if self._bid_is_eligible(bid) and
                  str(bid.canonical_task_id) not in self._completed_ids]
        valid2 = [bid for bid in robot2_batch.bids
                  if self._bid_is_eligible(bid) and
                  str(bid.canonical_task_id) not in self._completed_ids]
        safe_pairs = []
        for first in valid1:
            first_xy = self._bid_goal_xy(first)
            if first_xy is None:
                continue
            for second in valid2:
                if first.canonical_task_id == second.canonical_task_id:
                    continue
                second_xy = self._bid_goal_xy(second)
                if second_xy is None or math.dist(first_xy, second_xy) < (
                        self.MIN_PEER_GOAL_SEPARATION_M):
                    continue
                safe_pairs.append((
                    first, second,
                    (
                        float(first.estimated_travel_cost) +
                        float(second.estimated_travel_cost),
                        float(first.path_length_m) + float(second.path_length_m),
                        float(first.heading_cost) + float(second.heading_cost),
                        str(first.canonical_task_id),
                        str(second.canonical_task_id),
                    ),
                ))
        if safe_pairs:
            first, second, _ = min(safe_pairs, key=lambda item: item[2])
            return ('PAIR', str(first.canonical_task_id),
                    str(second.canonical_task_id))

        # No safe two-goal pair: choose one task globally and leave the peer
        # idle.  The robot ID is the final deterministic tie-break.
        singles = []
        for robot_id, batch in (('robot1', robot1_batch),
                                ('robot2', robot2_batch)):
            for bid in batch.bids:
                if (self._bid_is_eligible(bid) and
                        str(bid.canonical_task_id) not in self._completed_ids):
                    singles.append((
                        float(bid.estimated_travel_cost),
                        float(bid.path_length_m),
                        float(bid.heading_cost),
                        robot_id,
                        str(bid.canonical_task_id),
                    ))
        if not singles:
            return None
        _, _, _, winner, task_id = min(singles)
        return ('SINGLE', winner, task_id)

    def _pair_dispatch_goal(self, robot_id: str, task_id: str):
        batch = self._local_batch if robot_id == self._robot_id else self._peer_batch
        return self._bid_goal_xy(self._bid_for_task(batch, task_id))

    def _pair_goals_safe(self, local_candidate, peer_goal_xy) -> bool:
        local_xy = self._candidate_xy(local_candidate)
        if local_xy is None or peer_goal_xy is None:
            return False
        return math.dist(local_xy, peer_goal_xy) >= (
            self.MIN_PEER_GOAL_SEPARATION_M)

    def _try_allocate(self) -> None:
        if (self._terminal_reason is not None or not self._cycle_active or
                self._active_goal_id is not None or
                self._selected_path_request is not None or
                self._backup_recovery is not None):
            return
        if self._selected_path_ready is not None:
            ready = self._selected_path_ready
            self._dispatch(
                ready['candidate'], ready['bid_path'], ready['validated_path'],
                peer_goal_xy=ready['peer_goal_xy'],
                selection_wall_ns=ready['selection_wall_ns'])
            return
        if self._local_batch is None:
            return
        if not self._solo_mode and self._peer_status_state is None:
            return
        if self._cycle_mode == self.LOCAL_ONLY or self._peer_busy:
            selected = self._best_local_bid()
            if selected is None:
                if self._local_retryable_result:
                    self._schedule_next_cycle('retryable candidate costing result')
                    return
                if self._peer_busy:
                    # A free robot with no eligible local task waits for the
                    # peer to finish; a missing pose/separation conflict is the
                    # same traffic wait, not a new costing cycle.
                    self._state = self.WAITING_TRAFFIC
                    self._allocation_reason = (
                        'no eligible local task; waiting for peer'
                        if self._local_no_work else
                        'waiting for peer goal separation or peer goal pose')
                    self._publish_status()
                    return
                if self._local_no_work:
                    # The complete batch contains no selectable, uncompleted
                    # task. _maybe_complete() normally made this terminal; in a
                    # paired cycle, hold the result for the peer instead.
                    self._state = self.IDLE
                    self._allocation_reason = 'no eligible local task; waiting for peer'
                    self._publish_status()
                    return
                self._schedule_next_cycle('no local valid assignment')
                return
            bid, candidate = selected
            self._traffic_decision = None
            self._request_selected_path(candidate, bid.path)
            return
        if self._cycle_mode != self.PAIR or self._peer_batch is None:
            return

        local_frame = (
            str(self._local_candidate.header.frame_id)
            if self._local_candidate is not None else '')
        if (not local_frame or not self._peer_bid_frame_id or
                local_frame != self._peer_bid_frame_id):
            self._state = self.WAITING_TRAFFIC
            self._allocation_reason = 'waiting for matching bid frame'
            self._publish_status()
            return

        assignment = self._pair_assignment()
        if assignment is None:
            if self._maybe_complete():
                return
            if self._local_retryable_result:
                self._schedule_next_cycle('retryable candidate costing result')
                return
            if self._local_no_work:
                # Keep this complete result available while the peer's
                # independent current result arrives.
                self._state = self.IDLE
                self._allocation_reason = (
                    'no reachable task; waiting for peer result')
                self._publish_status()
                return
            self._schedule_next_cycle('no reachable task')
            return
        kind, first, second = assignment
        if kind == 'SINGLE':
            winner, task_id = first, second
            if winner != self._robot_id:
                self._schedule_next_cycle(f'single task assigned to {winner}')
                return
            candidate = self._candidate_for_task(task_id)
            bid = self._bid_for_task(self._local_batch, task_id)
            if candidate is None or not self._bid_is_eligible(bid):
                self._schedule_next_cycle('single task unavailable locally')
                return
            self._traffic_decision = None
            self._request_selected_path(candidate, bid.path)
            return

        robot1_id, robot2_id = first, second
        local_id = robot1_id if self._robot_id == 'robot1' else robot2_id
        peer_id = robot2_id if self._robot_id == 'robot1' else robot1_id
        candidate = self._candidate_for_task(local_id)
        if candidate is None:
            self._schedule_next_cycle('pair task unavailable locally')
            return
        peer_goal_xy = self._pair_dispatch_goal(self._peer_id, peer_id)
        if not self._pair_goals_safe(candidate, peer_goal_xy):
            self._state = self.WAITING_TRAFFIC
            self._allocation_reason = 'pair goal separation recheck'
            self._publish_status()
            return
        robot1_batch, robot2_batch = self._robot_batches()
        path1 = self._bid_path(robot1_batch, robot1_id)
        path2 = self._bid_path(robot2_batch, robot2_id)
        self._traffic_decision = traffic.decide(
            path1,
            path2,
            robot1_safe_radius_m=self._safe_radius,
            robot2_safe_radius_m=self._safe_radius,
            reference_speed_mps=self._reference_speed,
            eta_tie_s=self._eta_tie_s,
            active_robots=frozenset(),
        )
        if traffic.should_wait(self._robot_id, self._traffic_decision):
            self._state = self.WAITING_TRAFFIC
            self._allocation_reason = 'waiting for traffic coordination'
            self._publish_status()
            return
        self._request_selected_path(
            candidate,
            path1 if self._robot_id == 'robot1' else path2,
            peer_goal_xy=peer_goal_xy,
        )

    def _request_selected_path(
            self, candidate, bid_path, *, peer_goal_xy=None) -> None:
        """Fetch only the selected candidate's original validated path."""
        if (self._selected_path_client is None or
                self._selected_path_request is not None or
                self._local_candidate is None):
            self._schedule_next_cycle('selected path service unavailable')
            return
        batch = self._local_candidate
        generation = int(getattr(batch, 'candidate_generation_id', 0) or 0)
        batch_stamp_ns = self._local_candidate_batch_stamp_ns
        task_id = int(candidate.frontier_id)
        selection_wall_ns = time.time_ns()
        self._goal_token += 1
        token = self._goal_token
        request = GetCandidatePath.Request()
        request.candidate_generation_id = generation
        request.batch_stamp = batch.header.stamp
        request.frontier_id = task_id
        pending = {
            'token': token, 'generation': generation,
            'batch_stamp_ns': batch_stamp_ns, 'task_id': str(task_id),
            'candidate': candidate, 'bid_path': bid_path,
            'peer_goal_xy': peer_goal_xy, 'selection_wall_ns': selection_wall_ns,
            'timer': None,
        }
        self._selected_path_request = pending
        self._allocation_reason = 'requesting selected validated path'
        self._publish_status()
        pending['timer'] = self._node.create_timer(
            self._selected_path_timeout_s,
            lambda: self._selected_path_timeout(token),
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        try:
            future = self._selected_path_client.call_async(request)
            future.add_done_callback(
                lambda done: self._selected_path_response(done, token))
        except Exception as error:  # noqa: BLE001 - no path means no dispatch
            self._log_info(
                'MINIMAL_ALLOCATOR_SELECTED_PATH_FAILED '
                f'task_id={task_id} reason={type(error).__name__}')
            self._finish_goal_and_schedule(token, 'selected path request failed')

    def _selected_path_timeout(self, token: int) -> None:
        pending = self._selected_path_request
        if pending is None or int(pending['token']) != int(token):
            return
        self._log_info(
            'MINIMAL_ALLOCATOR_SELECTED_PATH_FAILED '
            f"task_id={pending['task_id']} reason=timeout")
        self._finish_goal_and_schedule(token, 'selected path request timeout')

    def _selected_path_response(self, future, token: int) -> None:
        pending = self._selected_path_request
        if (pending is None or int(pending['token']) != int(token) or
                token != self._goal_token):
            return
        timer = pending.get('timer')
        if timer is not None:
            timer.cancel()
        self._selected_path_request = None
        try:
            response = future.result()
        except Exception as error:  # noqa: B902 - fail closed on transport failure
            self._log_info(
                'MINIMAL_ALLOCATOR_SELECTED_PATH_FAILED '
                f"task_id={pending['task_id']} reason={type(error).__name__}")
            self._finish_goal_and_schedule(token, 'selected path response failed')
            return
        path = getattr(response, 'path', None)
        expected_stamp = int(pending['batch_stamp_ns'])
        response_time = getattr(response, 'batch_stamp', None)
        response_stamp = (
            int(getattr(response_time, 'sec', 0)) * 1_000_000_000 +
            int(getattr(response_time, 'nanosec', 0)))
        matches = (
            bool(getattr(response, 'success', False)) and
            int(getattr(response, 'candidate_generation_id', -1)) ==
                int(pending['generation']) and
            int(getattr(response, 'frontier_id', -1)) ==
                int(pending['task_id']) and response_stamp == expected_stamp)
        endpoint = self._candidate_follow_path_endpoint_xy(pending['candidate'])
        start = self._candidate_follow_path_start_xy(pending['candidate'])
        path_valid = (
            path is not None and bool(path.poses) and
            str(path.header.frame_id) == self._global_frame and
            start is not None and endpoint is not None and
            str(pending['candidate'].validated_path_start.header.frame_id) ==
                self._global_frame and
            str(pending['candidate'].validated_path_endpoint.header.frame_id) ==
                self._global_frame and
            math.dist(start, (float(path.poses[0].pose.position.x),
                              float(path.poses[0].pose.position.y))) <= 1e-6 and
            math.dist(endpoint, (float(path.poses[-1].pose.position.x),
                                float(path.poses[-1].pose.position.y))) <= 1e-6 and
            all(math.isfinite(float(p.pose.position.x)) and
                math.isfinite(float(p.pose.position.y)) and
                math.isfinite(float(p.pose.position.z)) for p in path.poses))
        if not matches or not path_valid:
            self._log_info(
                'MINIMAL_ALLOCATOR_SELECTED_PATH_FAILED '
                f"task_id={pending['task_id']} "
                f"reason={'identity_mismatch' if not matches else 'invalid_path'}")
            self._finish_goal_and_schedule(token, 'selected validated path unavailable')
            return
        self._selected_path_ready = {
            'candidate': pending['candidate'], 'bid_path': pending['bid_path'],
            'validated_path': path, 'peer_goal_xy': pending['peer_goal_xy'],
            'selection_wall_ns': int(pending['selection_wall_ns']),
        }
        self._dispatch(
            pending['candidate'], pending['bid_path'], path,
            peer_goal_xy=pending['peer_goal_xy'],
            selection_wall_ns=int(pending['selection_wall_ns']))

    def _dispatch(
            self, candidate, path, validated_path=None, *, peer_goal_xy=None,
            selection_wall_ns=None) -> None:
        selection_wall_ns = int(selection_wall_ns or time.time_ns())
        batch_stamp_ns = self._local_candidate_batch_stamp_ns
        callback_entry_wall_ns = self._local_candidate_callback_entry_wall_ns
        if self._active_goal_id is not None:
            return
        if not self._dispatch_enabled:
            self._clear_cycle_data()
            self._state = self.IDLE
            self._allocation_reason = 'dispatch disabled'
            self._log_info(
                'MINIMAL_ALLOCATOR_DISPATCH_BLOCKED '
                f'robot={self._robot_id} reason=dispatch_disabled')
            self._publish_status()
            return
        if (self._max_navigation_goals > 0 and
                self._navigation_goal_count >= self._max_navigation_goals):
            self._clear_cycle_data()
            self._state = self.IDLE
            self._allocation_reason = 'max_navigation_goals reached'
            self._log_info(
                'MINIMAL_ALLOCATOR_DISPATCH_BLOCKED '
                f'robot={self._robot_id} reason=goal_cap '
                f'count={self._navigation_goal_count} '
                f'cap={self._max_navigation_goals}')
            self._publish_status()
            return
        if self._nav is None:
            self._schedule_next_cycle('navigation unavailable')
            return
        if peer_goal_xy is not None and not self._pair_goals_safe(
                candidate, peer_goal_xy):
            self._state = self.WAITING_TRAFFIC
            self._allocation_reason = 'selected goals are too close'
            self._publish_status()
            return
        if self._peer_goal_too_close(candidate):
            self._state = self.WAITING_TRAFFIC
            self._allocation_reason = 'waiting for peer goal separation'
            self._publish_status()
            return
        candidate_xy = self._candidate_xy(candidate)
        if candidate_xy is None:
            self._schedule_next_cycle('candidate has no valid approach pose')
            return
        self._selected_path_ready = None
        task_id = str(candidate.frontier_id)
        batch_hash = self._local_batch.union_hash if self._local_batch else ''
        previous_state = self._state
        path_length_m = float(
            getattr(candidate, 'path_length_m', 0.0) or
            getattr(candidate, 'local_path_length_m', 0.0) or 0.0)
        self._goal_token += 1
        token = self._goal_token
        self._active_goal_id = task_id
        self._active_goal_xy = candidate_xy
        self._active_goal_batch_hash = batch_hash
        self._state = self.NAVIGATING
        self._allocation_reason = 'navigation dispatch'
        self._publish_status()
        try:
            # Keep task conversion inside the exception-safe dispatch boundary;
            # FollowPath itself receives the exact separately fetched path.
            navigation.to_physical_task(candidate, self._robot_id)
            if validated_path is None or not validated_path.poses:
                raise ValueError("candidate has no complete validated planner path")
            if str(validated_path.header.frame_id) != self._global_frame:
                raise ValueError(
                    "validated path frame does not match allocator global frame")
            sent = self._send_validated_follow_path(
                candidate, validated_path, task_id, batch_hash, path_length_m,
                previous_state,
                lambda outcome: self.on_navigation_outcome(token, outcome),
                batch_stamp_ns=batch_stamp_ns,
                callback_entry_wall_ns=callback_entry_wall_ns,
                selection_wall_ns=selection_wall_ns,
            )
        except Exception as error:  # noqa: BLE001 - cleanup is the point
            self._log_info(
                'MINIMAL_ALLOCATOR_NAVIGATION_EXCEPTION '
                f'robot={self._robot_id} error={type(error).__name__}')
            self._finish_goal_and_schedule(
                token, 'navigation dispatch exception')
            return
        if sent:
            self._navigation_goal_count += 1
            self._publish_navigation_event(
                'NAV_GOAL_SENT', task_id, batch_hash,
                reason='local validated FollowPath goal sent',
                path_length_m=path_length_m,
                previous_state=previous_state)
            self._log_info(
                'MINIMAL_ALLOCATOR_NAVIGATION_DISPATCH '
                f'robot={self._robot_id} task_id={task_id} sim_time='
                f'{self._now_ns() / 1e9:.6f}')
        else:
            self._finish_goal_and_schedule(
                token, 'immediate navigation send failure')

    @staticmethod
    def _follow_path_uuid(goal_handle) -> str:
        try:
            goal_id = goal_handle.goal_id
            return uuid.UUID(bytes=bytes(goal_id.uuid)).hex
        except (AttributeError, TypeError, ValueError):
            return ''

    def _send_validated_follow_path(
            self, candidate, validated_path, task_id, batch_hash,
            path_length_m, previous_state, callback, *, batch_stamp_ns=0,
            callback_entry_wall_ns=0, selection_wall_ns=0) -> bool:
        client = self._follow_path_client
        if (client is None or not client.server_is_ready() or
                validated_path is None or not validated_path.poses):
            return False
        goal = FollowPath.Goal()
        # Forward the exact path checked by the generator's IsPathValid call.
        goal.path = validated_path
        goal.controller_id = 'FollowPath'
        goal.goal_checker_id = 'goal_checker'
        goal.progress_checker_id = 'progress_checker'
        self._follow_path_pending_path = validated_path
        self._follow_path_callback = callback
        self._follow_path_started_steady_s = time.monotonic()
        self._follow_path_start_distance_m = float(getattr(
            self._nav, 'travelled_distance_m', 0.0))
        self._follow_path_cancel_requested = False
        future = client.send_goal_async(goal)
        follow_path_send_wall_ns = time.time_ns()
        token = self._goal_token
        future.add_done_callback(
            lambda done: self._follow_path_goal_response(
                done, token, task_id, batch_hash, path_length_m,
                previous_state))
        self._log_info(
            'MINIMAL_ALLOCATOR_V2_CYCLE_TIMING '
            f'batch_stamp_ns={batch_stamp_ns} task_id={task_id} '
            f'callback_entry_wall_ns={callback_entry_wall_ns} '
            f'selection_wall_ns={selection_wall_ns} '
            f'follow_path_send_wall_ns={follow_path_send_wall_ns}')
        self._log_info(
            'MINIMAL_ALLOCATOR_V2_FOLLOW_PATH_SENT '
            f'task_id={task_id} path_poses={len(validated_path.poses)} '
            f'frame={validated_path.header.frame_id} '
            f'active_path_topic=/{self._robot_id}/active_follow_path')
        return True

    def _set_optional_goal_monitoring(self, enabled: bool) -> None:
        setter = getattr(self._nav, 'set_optional_goal_monitoring_enabled', None)
        if not callable(setter):
            return
        try:
            setter(enabled)
        except Exception as error:  # noqa: BLE001 - diagnostics must not break navigation
            self._log_info(
                'MINIMAL_ALLOCATOR_OPTIONAL_MONITORING_TOGGLE_FAILED '
                f'enabled={int(bool(enabled))} error={type(error).__name__}')

    def _follow_path_goal_response(
            self, future, token, task_id, batch_hash, path_length_m,
            previous_state) -> None:
        try:
            goal_handle = future.result()
        except Exception as error:  # noqa: B902
            self._finish_follow_path(
                False, GoalStatus.STATUS_UNKNOWN, 0,
                'FollowPath goal response exception: ' + str(error), token)
            return
        if goal_handle is None or not goal_handle.accepted:
            self._finish_follow_path(
                False, GoalStatus.STATUS_UNKNOWN, 0,
                'FollowPath goal rejected', token)
            return
        if token != self._goal_token or self._active_goal_id != task_id:
            try:
                goal_handle.cancel_goal_async()
            except Exception:
                pass
            return
        self._follow_path_goal_handle = goal_handle
        self._set_optional_goal_monitoring(False)
        self._follow_path_action_goal_uuid = self._follow_path_uuid(goal_handle)
        active_path = self._follow_path_pending_path
        self._follow_path_pending_path = None
        if active_path is not None:
            self._follow_path_active_path = active_path
            publisher = self._active_follow_path_publisher
            if publisher is not None:
                publisher.publish(active_path)
        self._publish_navigation_event(
            'NAV_GOAL_ACCEPTED', task_id, batch_hash,
            reason='FollowPath goal accepted',
            path_length_m=path_length_m,
            previous_state=previous_state,
            action_goal_uuid=self._follow_path_action_goal_uuid)
        if self._follow_path_cancel_requested:
            goal_handle.cancel_goal_async()
        try:
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda done: self._follow_path_result_done(done, token))
        except Exception as error:  # noqa: B902
            self._finish_follow_path(
                True, GoalStatus.STATUS_UNKNOWN, 0,
                'FollowPath result setup exception: ' + str(error), token)

    def _follow_path_result_done(self, future, token) -> None:
        if token != self._goal_token:
            return
        try:
            wrapped = future.result()
            result = wrapped.result
            status = int(wrapped.status)
            error_code = int(result.error_code)
            error_message = str(result.error_msg)
        except Exception as error:  # noqa: B902
            self._follow_path_goal_handle = None
            self._finish_follow_path(
                True, GoalStatus.STATUS_UNKNOWN, 0,
                'FollowPath result exception: ' + str(error), token)
            return
        self._follow_path_goal_handle = None
        self._finish_follow_path(
            True, status, error_code, error_message, token)

    def _handle_unreachable_recovery_batch(
            self, message: FrontierCandidateSummaryArray) -> bool:
        if not self._solo_mode:
            return False
        reachable_count = sum(
            int(candidate.reachability_state) ==
            int(candidate.REACHABLE)
            for candidate in message.candidates)
        if reachable_count:
            self._backup_recheck_pending = False
            return False

        detected = int(getattr(message, 'detected_frontier_count', 0))
        if detected == 0:
            self._backup_recheck_pending = False
            return False

        # Wait for a complete, classifiable full batch. Planner failures and
        # unqueried work keep the existing retry behavior.
        if self._generator_result_retryable(message):
            return False

        unreachable = int(getattr(message, 'unreachable_frontier_count', 0))
        if unreachable == 0:
            # Below-gain/small/out-of-range classifications are not evidence
            # that a NavFn/Smac-queried frontier is unreachable.
            self._backup_recheck_pending = False
            return False

        if self._backup_recheck_pending:
            # This is the one full fresh-map costing cycle following BackUp.
            # If it still has no reachable task, let the existing incomplete
            # terminal logic finish the mission.
            self._backup_recheck_pending = False
            self._log_info(
                'MINIMAL_ALLOCATOR_BACKUP_RECHECK_EMPTY '
                f'unreachable={unreachable}')
            return False

        self._start_unreachable_backup()
        return True

    def _start_unreachable_backup(self) -> None:
        client = self._backup_client
        token = self._goal_token
        if client is None or not client.server_is_ready():
            self._backup_recovery = None
            self._log_info(
                'MINIMAL_ALLOCATOR_BACKUP_FAILED reason=server_unavailable')
            self._mark_terminal('MISSION_INCOMPLETE_NO_REACHABLE_FRONTIERS')
            return

        goal = BackUp.Goal()
        goal.target.x = self.FAILURE_BACKUP_DISTANCE_M
        goal.target.y = 0.0
        goal.target.z = 0.0
        goal.speed = self.FAILURE_BACKUP_SPEED_MPS
        goal.time_allowance.sec = 5
        self._backup_recovery = {'cycle_token': token}
        self._state = self.NAVIGATING
        self._allocation_reason = (
            'brief BackUp before retrying unreachable frontiers')
        self._publish_status()
        try:
            future = client.send_goal_async(goal)
            future.add_done_callback(
                lambda done: self._collision_backup_goal_response(done, token))
        except Exception as error:  # noqa: BLE001 - fail closed
            self._finish_collision_backup(
                token, False, f'send failed: {type(error).__name__}')
            return
        self._log_info(
            'MINIMAL_ALLOCATOR_BACKUP_SENT '
            f'distance_m={self.FAILURE_BACKUP_DISTANCE_M:.2f} '
            f'speed_mps={self.FAILURE_BACKUP_SPEED_MPS:.2f}')

    def _collision_backup_goal_response(self, future, token) -> None:
        recovery = self._backup_recovery
        if (recovery is None or recovery['cycle_token'] != token or
                token != self._goal_token):
            return
        try:
            handle = future.result()
        except Exception as error:  # noqa: BLE001 - fail closed
            self._finish_collision_backup(
                token, False, f'response exception: {type(error).__name__}')
            return
        if handle is None or not handle.accepted:
            self._finish_collision_backup(token, False, 'goal rejected')
            return
        self._backup_goal_handle = handle
        try:
            result_future = handle.get_result_async()
            result_future.add_done_callback(
                lambda done: self._collision_backup_result_done(done, token))
        except Exception as error:  # noqa: BLE001 - fail closed
            self._finish_collision_backup(
                token, False, f'result exception: {type(error).__name__}')

    def _collision_backup_result_done(self, future, token) -> None:
        try:
            wrapped = future.result()
            result = wrapped.result
            succeeded = (
                int(wrapped.status) == GoalStatus.STATUS_SUCCEEDED and
                int(result.error_code) == 0)
            reason = str(getattr(result, 'error_msg', ''))
        except Exception as error:  # noqa: BLE001 - fail closed
            succeeded = False
            reason = f'result exception: {type(error).__name__}'
        self._finish_collision_backup(token, succeeded, reason)

    def _finish_collision_backup(
            self, token, succeeded: bool, reason: str) -> None:
        recovery = self._backup_recovery
        if (recovery is None or recovery['cycle_token'] != token or
                token != self._goal_token):
            return
        self._backup_recovery = None
        self._backup_goal_handle = None
        if not succeeded:
            self._log_info(
                'MINIMAL_ALLOCATOR_BACKUP_FAILED '
                f'reason={reason or "unspecified"}')
            self._mark_terminal('MISSION_INCOMPLETE_NO_REACHABLE_FRONTIERS')
            return
        self._log_info('MINIMAL_ALLOCATOR_BACKUP_SUCCEEDED')
        self._backup_recheck_pending = True
        self._schedule_next_cycle(
            'BackUp succeeded; forcing a fresh map and costing cycle')

    def _finish_follow_path(
            self, accepted, status, error_code, error_message, token) -> None:
        if token != self._goal_token:
            return
        self._set_optional_goal_monitoring(True)
        callback = self._follow_path_callback
        self._follow_path_callback = None
        duration_s = max(
            0.0, time.monotonic() - self._follow_path_started_steady_s)
        travelled = max(
            0.0,
            float(getattr(self._nav, 'travelled_distance_m', 0.0)) -
            self._follow_path_start_distance_m)
        succeeded = (
            accepted and int(status) == GoalStatus.STATUS_SUCCEEDED and
            int(error_code) == int(FollowPath.Result.NONE))
        error_name = follow_path_controller_error_name(int(error_code))
        outcome = NavigationOutcome(
            bool(accepted), int(status), int(error_code), str(error_message),
            FailureClass.UNKNOWN if succeeded else
            classify_follow_path_controller_error(int(error_code)),
            duration_s, travelled, 0, error_name, int(error_code), error_name,
            'CONTROLLER_EXECUTION' if not succeeded and error_name else '',
            error_name if not succeeded and error_name else '',
            self._now_ns(), '')
        self._follow_path_goal_handle = None
        self._backup_goal_handle = None
        self._backup_recovery = None
        self._clear_active_follow_path()
        if callback is not None:
            callback(outcome)

    def _clear_active_follow_path(self) -> None:
        self._follow_path_pending_path = None
        active_path = self._follow_path_active_path
        self._follow_path_active_path = None
        publisher = self._active_follow_path_publisher
        if active_path is None or publisher is None:
            return
        cleared = Path()
        cleared.header.frame_id = active_path.header.frame_id
        cleared.header.stamp = self._node.get_clock().now().to_msg()
        publisher.publish(cleared)

    def cancel_active(self) -> bool:
        if self._backup_recovery is not None:
            handle = self._backup_goal_handle
            if handle is None:
                return True
            try:
                handle.cancel_goal_async()
                return True
            except Exception:
                return False
        if self._active_goal_id is None:
            return False
        self._follow_path_cancel_requested = True
        backup_handle = self._backup_goal_handle
        if backup_handle is not None:
            try:
                backup_handle.cancel_goal_async()
                return True
            except Exception:
                return False
        if self._backup_recovery is not None:
            # Goal response is pending; the response callback cancels it if accepted.
            return True
        handle = self._follow_path_goal_handle
        if handle is None:
            return True
        try:
            handle.cancel_goal_async()
            return True
        except Exception:
            return False

    def on_navigation_outcome(
            self, token: int, outcome: NavigationOutcome) -> None:
        if token != self._goal_token or self._active_goal_id is None:
            return
        task_id = self._active_goal_id
        batch_hash = self._active_goal_batch_hash
        if (outcome.accepted and
                outcome.status == GoalStatus.STATUS_SUCCEEDED and
                int(outcome.error_code) == int(FollowPath.Result.NONE)):
            self._completed_ids.add(task_id)
            event_type = 'NAVIGATION_SUCCEEDED'
        elif not outcome.accepted:
            event_type = 'NAV_GOAL_REJECTED'
        elif outcome.status == GoalStatus.STATUS_CANCELED:
            event_type = 'NAVIGATION_CANCELED'
        else:
            event_type = 'NAVIGATION_FAILED'
        self._publish_navigation_event(
            event_type, task_id, batch_hash,
            reason='goal success' if event_type == 'NAVIGATION_SUCCEEDED'
            else 'goal rejected' if event_type == 'NAV_GOAL_REJECTED'
            else 'goal canceled' if event_type == 'NAVIGATION_CANCELED'
            else 'goal failure',
            outcome=outcome, action_goal_uuid=(
                getattr(outcome, 'action_goal_uuid', '') or
                self._follow_path_action_goal_uuid))
        reason = (
            'goal success' if outcome.status == GoalStatus.STATUS_SUCCEEDED
            else 'goal cancel/watchdog'
            if outcome.status == GoalStatus.STATUS_CANCELED else 'goal failure'
        )
        self._log_info(
            'MINIMAL_ALLOCATOR_NAVIGATION_TERMINAL '
            f'robot={self._robot_id} status={outcome.status} sim_time='
            f'{self._now_ns() / 1e9:.6f}')
        self._finish_goal_and_schedule(token, reason)

    def _finish_goal_and_schedule(self, token: int, reason: str) -> None:
        if token != self._goal_token:
            return
        self._goal_token += 1
        self._active_goal_id = None
        self._active_goal_xy = None
        self._active_goal_batch_hash = None
        self._clear_active_follow_path()
        self._follow_path_action_goal_uuid = ''
        self._follow_path_goal_handle = None
        self._follow_path_callback = None
        self._schedule_next_cycle(reason)

    def _tick(self) -> None:
        if self._map_update_pending:
            self._try_request_map_update()
            return
        if (self._startup_spin_required and
                not self._startup_spin_command_returned):
            self._start_solo_startup_spin()
            return
        if self._maybe_complete():
            return
        if self._state in (self.EVALUATING, self.WAITING_TRAFFIC):
            self._try_allocate()


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = Node('minimal_frontier_allocator_v2')
    MinimalFrontierAllocatorV2(node)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
