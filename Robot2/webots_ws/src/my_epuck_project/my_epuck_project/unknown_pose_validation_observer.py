"""One-shot passive recorder for the initial unknown-pose acceptance."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import time

import rclpy
from my_epuck_interfaces.msg import (
    FullMapSnapshotResponse,
    RelativePoseHypothesis,
)
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def _stamp_dict(stamp):
    return {'sec': int(stamp.sec), 'nanosec': int(stamp.nanosec)}


def _stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _yaw(rotation):
    return math.atan2(
        2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
        1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
    )


class UnknownPoseValidationObserver(Node):
    """Record one accepted map-to-map hypothesis and then stop cleanly."""

    def __init__(self):
        super().__init__('unknown_pose_validation_observer')
        output_path = str(self.declare_parameter('output_path', '').value)
        self.output_path = Path(output_path) if output_path else None
        self.source_robot_id = str(self.declare_parameter(
            'source_robot_id', 'robot1').value)
        self.target_robot_id = str(self.declare_parameter(
            'target_robot_id', 'robot2').value)
        self.source_map_topic = str(self.declare_parameter(
            'source_map_topic', '/robot1/map').value)
        self.target_map_topic = str(self.declare_parameter(
            'target_map_topic', '/robot2/map').value)
        self.source_map_frame = str(self.declare_parameter(
            'source_map_frame', 'robot1/map').value)
        self.target_map_frame = str(self.declare_parameter(
            'target_map_frame', 'robot2/map').value)
        self.motor_fault_topic = str(self.declare_parameter(
            'motor_fault_topic', '/robot2/motor_safety/fault').value)
        runtime_diagnostics_path = str(self.declare_parameter(
            'runtime_diagnostics_path', '').value)
        self.runtime_diagnostics_path = (
            Path(runtime_diagnostics_path) if runtime_diagnostics_path else None)
        self.keep_running_after_acceptance = bool(self.declare_parameter(
            'keep_running_after_acceptance', False).value)
        self._runtime_hz = float(os.sysconf('SC_CLK_TCK'))
        self._runtime_cpu_core_count = os.cpu_count() or 1
        self._runtime_identity_cache = {}
        self._runtime_stream = None
        if self.runtime_diagnostics_path is not None:
            self._runtime_previous_cpu = self._read_cpu_totals()
            self._runtime_previous_processes = self._read_process_cpu_ticks()
        else:
            self._runtime_previous_cpu = None
            self._runtime_previous_processes = {}
        self._runtime_previous_wall = time.monotonic()
        self._maps = {}
        self._map_samples = {'source': 0, 'target': 0}
        self._snapshot_revisions = {}
        self._accepted_key = None
        self._finished = False

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        hypothesis_qos = QoSProfile(
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(
            OccupancyGrid, self.source_map_topic,
            lambda message: self._map_callback('source', message), map_qos)
        self.create_subscription(
            OccupancyGrid, self.target_map_topic,
            lambda message: self._map_callback('target', message), map_qos)
        for owner in (self.source_robot_id, self.target_robot_id):
            self.create_subscription(
                FullMapSnapshotResponse,
                f'/cslam/unknown_pose/{owner}/full_map_snapshot_response',
                lambda message, item=owner: self._snapshot_callback(item, message),
                hypothesis_qos,
            )
        self.create_subscription(
            RelativePoseHypothesis,
            '/cslam/relative_pose/hypotheses',
            self._hypothesis_callback,
            hypothesis_qos,
        )
        if self.runtime_diagnostics_path:
            self.runtime_diagnostics_path.parent.mkdir(parents=True, exist_ok=True)
            self._runtime_stream = self.runtime_diagnostics_path.open(
                'a', encoding='utf-8', buffering=1)
            self._write_runtime_record({
                'record_type': 'RUNTIME_DIAGNOSTICS_STARTED',
                'wall_time_ns': time.time_ns(),
            })
            self.create_subscription(
                String, self.motor_fault_topic, self._motor_fault_callback,
                QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
            self._runtime_timer = self.create_timer(
                1.0, self._runtime_diagnostics_callback)
        else:
            self._runtime_timer = None
        self._finish_timer = None

    @staticmethod
    def _read_cpu_totals():
        try:
            with open('/proc/stat', 'r', encoding='ascii') as stream:
                fields = stream.readline().split()[1:]
            values = [int(value) for value in fields]
            # Guest counters are already included in user/nice. Keep the same
            # eight-counter system denominator used by process attribution.
            total = sum(values[:8])
            idle = values[3] + (values[4] if len(values) > 4 else 0)
            return total, idle, values
        except (OSError, ValueError, IndexError):
            return None

    @staticmethod
    def _read_process_cpu_ticks():
        processes = {}
        try:
            with os.scandir('/proc') as entries:
                pids = (entry.name for entry in entries if entry.name.isdigit())
                for pid in pids:
                    try:
                        with open(f'/proc/{pid}/stat', 'r', encoding='ascii') as stream:
                            stat = stream.read()
                        closing = stat.rfind(')')
                        if closing < 0:
                            continue
                        after_comm = stat[closing + 1:].split()
                        processes[pid] = {
                            'comm': stat[stat.find('(') + 1:closing],
                            'parent_pid': int(after_comm[1]),
                            'ticks': int(after_comm[11]) + int(after_comm[12]),
                            'start_ticks': int(after_comm[19]),
                        }
                    except (OSError, ValueError, IndexError):
                        # Processes commonly exit between enumeration and read.
                        continue
        except OSError:
            return processes
        return processes

    @staticmethod
    def _read_process_identity(pid, current):
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as stream:
                argv = [item.decode(errors='replace')
                        for item in stream.read().split(b'\0') if item]
        except OSError:
            argv = []
        try:
            executable = os.readlink(f'/proc/{pid}/exe')
        except OSError:
            executable = f"[{current['comm']}]"
        command = executable
        if len(argv) > 1 and os.path.basename(executable).startswith('python'):
            script = argv[1]
            if script.startswith(('/home/robot1/', '/opt/ros/')):
                command += ' ' + script
                if (os.path.basename(script) == 'ros2' and len(argv) > 2 and
                        argv[2] in {'bag', 'launch', 'run', 'daemon'}):
                    command += ' ' + argv[2]
            elif (script == '-m' and len(argv) > 2 and argv[2] in {
                    'launch', 'launch_ros', 'ros2cli.daemon.daemonize'}):
                command += ' -m ' + argv[2]
            elif (os.path.basename(script) == 'ros2' and len(argv) > 2 and
                  argv[2] in {'bag', 'launch', 'run', 'daemon'}):
                command += ' ' + script + ' ' + argv[2]
        elif (len(argv) > 1 and os.path.basename(executable) == 'ros2' and
              argv[1] in {'bag', 'launch', 'run', 'daemon'}):
            command += ' ' + argv[1]
        return command

    def _write_runtime_record(self, record):
        stream = self._runtime_stream
        if stream is None:
            return
        try:
            stream.write(json.dumps(record, sort_keys=True) + '\n')
            # At 1 Hz this inexpensive flush keeps the latest diagnostic useful
            # after an abrupt power loss; the handle itself stays open.
            stream.flush()
        except OSError as exc:
            self.get_logger().error(f'Runtime diagnostics write failed: {exc}')
            self._close_runtime_stream()

    def _close_runtime_stream(self):
        stream = getattr(self, '_runtime_stream', None)
        self._runtime_stream = None
        if stream is not None:
            try:
                stream.flush()
            except OSError:
                pass
            try:
                stream.close()
            except OSError:
                pass

    def _motor_fault_callback(self, message):
        self._write_runtime_record({
            'record_type': 'MOTOR_SAFETY_FAULT',
            'wall_time_ns': time.time_ns(),
            'fault': str(message.data),
        })

    def _runtime_diagnostics_callback(self):
        now = time.monotonic()
        elapsed = max(now - self._runtime_previous_wall, 1e-6)
        cpu = self._read_cpu_totals()
        processes = self._read_process_cpu_ticks()
        record = {
            'record_type': 'RUNTIME_CPU_SAMPLE',
            'wall_time_ns': time.time_ns(),
            'loadavg': list(os.getloadavg()),
            'sample_period_s': elapsed,
            'processes': {},
        }
        if cpu is not None and self._runtime_previous_cpu is not None:
            total_delta = cpu[0] - self._runtime_previous_cpu[0]
            active_delta = (cpu[0] - cpu[1]) - (
                self._runtime_previous_cpu[0] - self._runtime_previous_cpu[1])
            record['system_active_cpu_percent'] = (
                100.0 * active_delta / total_delta if total_delta > 0 else 0.0)
            if total_delta > 0:
                names = ('user', 'nice', 'system', 'idle', 'iowait',
                         'irq', 'softirq', 'steal')
                record['system_cpu_breakdown_percent'] = {
                    name: 100.0 * (current - previous) / total_delta
                    for name, current, previous in zip(
                        names, cpu[2], self._runtime_previous_cpu[2])
                }
        accounted_cpu = 0.0
        record['process_scope'] = 'all_active_pids'
        record['sampled_process_count'] = len(processes)
        record['cpu_core_count'] = self._runtime_cpu_core_count
        previous_processes = self._runtime_previous_processes
        identity_cache = self._runtime_identity_cache
        for pid, current in processes.items():
            previous = previous_processes.get(pid)
            if (previous is None or
                    previous['start_ticks'] != current['start_ticks']):
                identity_cache.pop(pid, None)
                continue
            delta = current['ticks'] - previous['ticks']
            if delta <= 0:
                continue
            identity = identity_cache.get(pid)
            if identity is None or identity[0] != current['start_ticks']:
                identity = (current['start_ticks'],
                            self._read_process_identity(pid, current))
                identity_cache[pid] = identity
            one_core_cpu = 100.0 * delta / self._runtime_hz / elapsed
            accounted_cpu += one_core_cpu
            record['processes'][pid] = {
                'command': identity[1],
                'parent_pid': current['parent_pid'],
                'cpu_percent_one_core': one_core_cpu,
            }
        # Retain metadata only for processes still present; PID reuse is
        # independently guarded by start_ticks before an identity is reused.
        for pid in tuple(identity_cache):
            if pid not in processes:
                identity_cache.pop(pid, None)
        record['accounted_process_cpu_percent_one_core'] = accounted_cpu
        if 'system_active_cpu_percent' in record:
            record['unattributed_cpu_percent_one_core'] = max(
                0.0, record['system_active_cpu_percent'] *
                record['cpu_core_count'] - accounted_cpu)
        self._write_runtime_record(record)
        self._runtime_previous_cpu = cpu
        self._runtime_previous_processes = processes
        self._runtime_previous_wall = now

    def _map_callback(self, role, message):
        stamp = message.header.stamp
        self._maps[role] = {
            'frame_id': str(message.header.frame_id),
            'timestamp': _stamp_dict(stamp),
            'timestamp_ns': _stamp_ns(stamp),
        }
        self._map_samples[role] += 1

    def _snapshot_callback(self, owner, message):
        if not bool(message.available):
            return
        self._snapshot_revisions[owner] = {
            'revision': int(message.revision),
            'snapshot_id': str(message.snapshot_id),
            'timestamp_ns': int(message.timestamp_ns),
            'frame_id': str(message.frame_id),
        }

    def _map_record(self, role, fallback_frame):
        metadata = self._maps.get(role)
        if metadata is None:
            return {
                'frame_id': fallback_frame,
                'timestamp': None,
                'timestamp_ns': None,
                'samples_observed': int(self._map_samples[role]),
            }
        return {
            'frame_id': metadata['frame_id'] or fallback_frame,
            'timestamp': metadata['timestamp'],
            'timestamp_ns': metadata['timestamp_ns'],
            'samples_observed': int(self._map_samples[role]),
        }

    @staticmethod
    def _metrics(message):
        names = (
            'descriptor_similarity', 'descriptor_margin',
            'geometric_inlier_ratio', 'reverse_inlier_ratio',
            'registration_residual_m', 'occupied_free_agreement',
            'overlap_fraction', 'temporal_consistency', 'final_confidence',
            'constraint_count', 'consistent_constraint_count',
            'spatial_baseline_m', 'angular_spread_rad',
            'median_registration_residual_m',
            'p95_registration_residual_m', 'projected_error_m',
            'translation_uncertainty_m', 'yaw_uncertainty_rad',
            'condition_number', 'selector_score', 'selector_null_score',
            'selector_runner_up_score', 'selector_runner_up_margin',
            'mode_index', 'mode_support', 'mode_log_weight',
        )
        return {name: getattr(message, name) for name in names}

    @staticmethod
    def _matches_robot_pair(
            source_robot_id, target_robot_id,
            configured_source_robot_id, configured_target_robot_id):
        configured_pair = (
            str(configured_source_robot_id),
            str(configured_target_robot_id),
        )
        received_pair = (str(source_robot_id), str(target_robot_id))
        return received_pair in {
            configured_pair,
            (configured_pair[1], configured_pair[0]),
        }

    def _hypothesis_callback(self, message):
        if (not bool(message.accepted) or
                str(message.status) != 'ACCEPTED'):
            return
        if not self._matches_robot_pair(
                message.source_robot_id, message.target_robot_id,
                self.source_robot_id, self.target_robot_id):
            return
        key = (
            str(message.source_robot_id), str(message.target_robot_id),
            str(message.source_keyframe_id), str(message.target_keyframe_id),
            str(message.evidence_set_hash),
        )
        if self._accepted_key == key:
            return
        if self._accepted_key is not None:
            return
        self._accepted_key = key
        transform = message.source_to_target
        record = {
            'record_type': 'INITIAL_RELATIVE_POSE_ACCEPTED',
            'acceptance_timestamp': _stamp_dict(message.header.stamp),
            'acceptance_timestamp_ns': _stamp_ns(message.header.stamp),
            'source_robot_id': str(message.source_robot_id),
            'target_robot_id': str(message.target_robot_id),
            'source_keyframe_id': str(message.source_keyframe_id),
            'target_keyframe_id': str(message.target_keyframe_id),
            'source_to_target': {
                'translation_x': float(transform.translation.x),
                'translation_y': float(transform.translation.y),
                'translation_z': float(transform.translation.z),
                'yaw_rad': _yaw(transform.rotation),
            },
            'source_map': self._map_record('source', self.source_map_frame),
            'target_map': self._map_record('target', self.target_map_frame),
            'source_snapshot': self._snapshot_revisions.get(
                self.source_robot_id),
            'target_snapshot': self._snapshot_revisions.get(
                self.target_robot_id),
            'evidence_set_hash': str(message.evidence_set_hash),
            'evidence_source_keyframe_ids': list(
                message.evidence_source_keyframe_ids),
            'evidence_target_keyframe_ids': list(
                message.evidence_target_keyframe_ids),
            'status': str(message.status),
            'rejection_reason': str(message.rejection_reason),
            'selector_status': str(message.selector_status),
            'physical_evidence_id': str(message.physical_evidence_id),
            'covariance': list(message.covariance),
            'selector_inlier_probabilities': list(
                message.selector_inlier_probabilities),
            'source_viewpoint': {
                'available': bool(message.source_viewpoint_available),
                'x': float(message.source_viewpoint_x),
                'y': float(message.source_viewpoint_y),
                'yaw': float(message.source_viewpoint_yaw),
            },
            'target_viewpoint': {
                'available': bool(message.target_viewpoint_available),
                'x': float(message.target_viewpoint_x),
                'y': float(message.target_viewpoint_y),
                'yaw': float(message.target_viewpoint_yaw),
            },
            'metrics': self._metrics(message),
            'post_acceptance_odometry_correction': False,
            'ground_truth_transform_used': False,
        }
        if self.output_path is None:
            self.get_logger().info(json.dumps(record, sort_keys=True))
        else:
            self.output_path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.output_path.with_suffix(
                self.output_path.suffix + '.tmp')
            temporary.write_text(json.dumps(record, indent=2, sort_keys=True) + '\n')
            temporary.replace(self.output_path)
        self.get_logger().info(
            'INITIAL_RELATIVE_POSE_ACCEPTED source=%s target=%s '
            'evidence_set_hash=%s' % (
                message.source_robot_id, message.target_robot_id,
                message.evidence_set_hash))
        if not self.keep_running_after_acceptance:
            self._finish_timer = self.create_timer(0.1, self._finish)

    def destroy_node(self):
        if getattr(self, '_observer_destroyed', False):
            return True
        self._observer_destroyed = True
        self._close_runtime_stream()
        return super().destroy_node()

    def _finish(self):
        if self._finished:
            return
        self._finished = True
        if self._finish_timer is not None:
            self.destroy_timer(self._finish_timer)
        self.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = UnknownPoseValidationObserver()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
