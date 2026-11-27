#!/usr/bin/env python3
"""Opt-in Robot 2 physical solo pipeline using allocator v2.

This launch reuses the validated namespaced hardware/SLAM/Nav2 foundation and
adds the custom candidate, proposal, allocator v2, and passive observer.
The v1 runner remains separate and unchanged.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


ROBOT_NAMESPACE = "robot2"


def generate_launch_description():
    project_share = get_package_share_directory("my_epuck_project")
    local_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            project_share,
            "launch",
            "robot2_cooperative_local_slam_nav2_launch.py",
        )),
    )

    unknown_pose_frontend = Node(
        package="my_epuck_project",
        executable="unknown_pose_frontend",
        namespace=ROBOT_NAMESPACE,
        name="unknown_pose_frontend",
        output="screen",
        condition=IfCondition(
            LaunchConfiguration("unknown_pose_validation_enabled")),
        parameters=[{
            "use_sim_time": False,
            "robot_id": "robot2",
            "peer_robot_id": "robot1",
            "map_topic": "/robot2/map",
            "descriptor_topic": "/cslam/relative_pose/descriptors",
            "crop_request_topic": "/cslam/relative_pose/crop_requests",
            "crop_topic": "/cslam/relative_pose/crops",
            "hypothesis_topic": "/cslam/relative_pose/hypotheses",
            "peer_map_topic": "/cslam/unknown_pose/robot2/local_map",
            "full_map_registration": True,
            "full_map_registration_period_s": 1.0,
            "full_map_max_snapshots": 64,
            "peer_map_publish_period_s": 5.0,
            "shared_frame": "shared_map",
            "diagnostic_output": LaunchConfiguration(
                "unknown_pose_diagnostic_output"),
            "registration_backend": "legacy",
            "max_verification_batches": 4,
            "verification_lifetime_s": 600.0,
        }],
    )


    shared_map_fusion = Node(
        package="my_epuck_project",
        executable="source_aware_map_fusion",
        namespace=ROBOT_NAMESPACE,
        name="source_aware_map_fusion",
        output="screen",
        remappings=[("tf", "/tf"), ("tf_static", "/tf_static")],
        parameters=[{
            "use_sim_time": False,
            "local_map_topic": "/robot2/map",
            "remote_peer_topic": "/cslam/unknown_pose/robot1/local_map",
            "expected_remote_source": "robot1",
            "output_topic": "/robot2/shared_map",
            "output_frame": "robot2/map",
            "resolution": 0.05,
            "live_robot_frames": ["robot1/base_link", "robot2/base_link"],
            "handoff_gated": True,
            "min_fusion_rebuild_period_s": 1.0,
            "publish_on_callback": False,
            "sanitize_live_footprints": True,
        }],
    )

    unknown_pose_observer = Node(
        package="my_epuck_project",
        executable="unknown_pose_validation_observer",
        name="unknown_pose_validation_observer",
        output="screen",
        condition=IfCondition(
            LaunchConfiguration("unknown_pose_validation_enabled")),
        parameters=[{
            "output_path": LaunchConfiguration("unknown_pose_output_path"),
            "source_robot_id": "robot1",
            "target_robot_id": "robot2",
            "source_map_topic": "/robot1/map",
            "target_map_topic": "/robot2/map",
            "source_map_frame": "robot1/map",
            "target_map_frame": "robot2/map",
            "motor_fault_topic": "/robot2/motor_safety/fault",
            "runtime_diagnostics_path": LaunchConfiguration(
                "runtime_diagnostics_path"),
            "keep_running_after_acceptance": LaunchConfiguration(
                "keep_observer_running_after_acceptance"),
        }],
    )

    candidate_generator = Node(
        package="my_epuck_frontier_candidates",
        executable="frontier_candidate_generator",
        namespace=ROBOT_NAMESPACE,
        name="frontier_candidate_generator",
        output="screen",
        remappings=[("tf", "/tf"), ("tf_static", "/tf_static")],
        parameters=[{
            "robot_id": ROBOT_NAMESPACE,
            "map_topic": "/robot2/map",
            "shared_map_topic": "/robot2/shared_map",
            "peer_active_path_topic": "/robot1/active_follow_path",
            "peer_goal_minimum_separation_m": 5.0,
            "global_costmap_topic": "/robot2/global_costmap/costmap",
            "global_frame": "robot2/map",
            "robot_base_frame": "robot2/base_link",
            "compute_path_action": "/robot2/compute_path_to_pose",
            "path_valid_service": "/robot2/is_path_valid",
            "path_valid_preflight_enabled": False,
            "candidate_topic": "/robot2/frontier_candidates",
            "compact_candidate_payload": True,
            "marker_topic": "/robot2/frontier_candidate_markers",
            "processing_rate_hz": 1.0,
            "grid_subscription_reliability": "reliable",
            "grid_subscription_durability": "transient_local",
            "frontier_map_optimization_enabled": True,
            "sigma_s": 2.0,
            "sigma_r": 30.0,
            "dilation_kernel_radius_cells": 2,
            "minimum_frontier_cells": 15,
            "minimum_frontier_length_m": 0.75,
            "stable_id_quantization_m": 0.05,
            "approach_clearance_m": 0.30,
            "frontier_goal_stepback_m": 0.0,
            "planner_tolerance_m": 0.0,
            "minimum_robot_distance_m": 0.08,
            "planner_id": "GridBased",
            "occupied_threshold": 50,
            "occupied_threshold_for_global_costmap": 100,
            "costmap_blocked_threshold": 99,
            "visible_gain_range_m": 12.0,
            "minimum_visible_reveal_gain_m": 0.000001,
            "maximum_candidates_before_path_check": 10000,
            "maximum_path_queries_per_cycle": 10000,
            "path_query_timeout_s": 5.5,
            "navfn_first_enabled": True,
            "navfn_planner_id": "NavFn",
            "smac_planner_id": "GridBased",
            "diagnostic_frontier_capture": True,
            "cost_only_reference_linear_speed_mps": 0.13,
            "cost_only_reference_angular_speed_radps": 0.35,
            "selection_policy": "frontier_cost_only",
            "upstream_route_ordering_enabled": False,
            "handoff_gated": False,
            "stop_after_handoff": False,
            "event_driven_costing": False,
            "frontier_costing_mode": "bidding",
            "pause_planner_queries_while_navigating": True,
            "revalidate_reachable_paths_on_costmap_change": False,
            "require_known_approach": True,
            "use_sim_time": False,
        }],
    )

    proposal_adapter = Node(
        package="my_epuck_project",
        executable="frontier_proposal_adapter",
        namespace=ROBOT_NAMESPACE,
        name="frontier_proposal_adapter",
        output="screen",
        parameters=[{
            "robot_id": ROBOT_NAMESPACE,
            "candidate_topic": "frontier_candidates",
            "compact_candidate_payload": True,
            "task_snapshot_topic": "task_snapshot",
            "maximum_tasks": 10000,
            "validity_s": 8.0,
            "stop_after_handoff": False,
            "use_sim_time": False,
        }],
    )

    allocator = Node(
        package="my_epuck_project",
        executable="minimal_frontier_allocator_v2",
        namespace=ROBOT_NAMESPACE,
        name="minimal_frontier_allocator_v2",
        output="screen",
        remappings=[("tf", "/tf"), ("tf_static", "/tf_static")],
        parameters=[{
            "robot_id": ROBOT_NAMESPACE,
            "solo_mode": True,
            "status_frame_id": "robot2/map",
            "dispatch_enabled": LaunchConfiguration("dispatch_enabled"),
            "max_navigation_goals": LaunchConfiguration(
                "max_navigation_goals",
            ),
            "solo_startup_spin_enabled": LaunchConfiguration(
                "solo_startup_spin_enabled",
            ),
            "solo_startup_spin_angle_rad": LaunchConfiguration(
                "solo_startup_spin_angle_rad",
            ),
            "global_frame": "robot2/map",
            "robot_base_frame": "robot2/base_link",
            "map_topic": "/robot2/map",
            "local_path_gate_mode": "MODE_B",
            "candidate_topic": "frontier_candidates",
            "common_start_release_required": False,
            "map_update_before_cycle_enabled": True,
            "map_update_service": "/robot2/slam_toolbox/update_map",
            "publish_cooperative_start_ready": False,
            "use_sim_time": False,
        }],
    )

    phone_dashboard = Node(
        package="my_epuck_project",
        executable="robot2_phone_dashboard",
        name="robot2_phone_dashboard",
        output="screen",
        condition=IfCondition(LaunchConfiguration("phone_dashboard_enabled")),
        parameters=[{
            "map_topic": "/robot2/map",
            "plan_topic": "/robot2/plan",
            "active_path_topic": "/robot2/active_follow_path",
            "odom_topic": "/robot2/odom",
            "tf_topic": "/tf",
            "map_frame": "robot2/map",
            "odom_frame": "robot2/odom",
            "log_path": LaunchConfiguration("phone_dashboard_log_path"),
            "http_port": ParameterValue(
                LaunchConfiguration("phone_dashboard_port"), value_type=int),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "unknown_pose_validation_enabled",
            default_value="false",
            choices=["true", "false"],
            description=(
                "Run the unknown-pose frontend and stop-on-accept observer "
                "in the bounded validation mode."
            ),
        ),
        DeclareLaunchArgument(
            "unknown_pose_output_path",
            default_value="",
            description="JSON path for the one-shot accepted transform record.",
        ),
        DeclareLaunchArgument(
            "unknown_pose_diagnostic_output",
            default_value="",
            description="Directory for bounded estimator diagnostics.",
        ),
        DeclareLaunchArgument(
            "runtime_diagnostics_path",
            default_value="",
            description="Optional JSONL CPU and motor-fault observer output.",
        ),
        DeclareLaunchArgument(
            "keep_observer_running_after_acceptance",
            default_value="false",
            choices=["true", "false"],
            description="Keep the validation observer alive for runtime diagnostics.",
        ),
        DeclareLaunchArgument(
            "solo_startup_spin_enabled",
            default_value="true",
            choices=["true", "false"],
            description=(
                "Enable the physical solo startup spin; disable it for "
                "stationary initial-pose estimator validation."
            ),
        ),
        DeclareLaunchArgument(
            "dispatch_enabled",
            default_value="false",
            choices=["true", "false"],
            description="Enable v2 dispatch of the generator-validated path through FollowPath.",
        ),
        DeclareLaunchArgument(
            "solo_startup_spin_angle_rad",
            default_value="0.1745",
            description="Robot 2 startup Spin target yaw in radians.",
        ),
        DeclareLaunchArgument(
            "max_navigation_goals",
            default_value="0",
            description=(
                "Bound FollowPath dispatches for a controlled test; "
                "zero means unlimited."
            ),
        ),
        DeclareLaunchArgument(
            "phone_dashboard_enabled",
            default_value="true",
            choices=["true", "false"],
            description="Serve the Robot 2 phone map and live log on the LAN.",
        ),
        DeclareLaunchArgument(
            "phone_dashboard_log_path",
            default_value="",
            description="Stack log file displayed by the Robot 2 phone dashboard.",
        ),
        DeclareLaunchArgument(
            "phone_dashboard_port",
            default_value="8088",
            description="HTTP port for the Robot 2 LAN dashboard.",
        ),
        local_stack,
        candidate_generator,
        unknown_pose_frontend,
        shared_map_fusion,
        unknown_pose_observer,
        allocator,
        proposal_adapter,
        phone_dashboard,
    ])
