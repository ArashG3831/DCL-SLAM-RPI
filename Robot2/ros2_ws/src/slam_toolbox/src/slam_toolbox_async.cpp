/*
 * slam_toolbox
 * Copyright Work Modifications (c) 2018, Simbe Robotics, Inc.
 * Copyright Work Modifications (c) 2019, Steve Macenski
 *
 * THE WORK (AS DEFINED BELOW) IS PROVIDED UNDER THE TERMS OF THIS CREATIVE
 * COMMONS PUBLIC LICENSE ("CCPL" OR "LICENSE"). THE WORK IS PROTECTED BY
 * COPYRIGHT AND/OR OTHER APPLICABLE LAW. ANY USE OF THE WORK OTHER THAN AS
 * AUTHORIZED UNDER THIS LICENSE OR COPYRIGHT LAW IS PROHIBITED.
 *
 * BY EXERCISING ANY RIGHTS TO THE WORK PROVIDED HERE, YOU ACCEPT AND AGREE TO
 * BE BOUND BY THE TERMS OF THIS LICENSE. THE LICENSOR GRANTS YOU THE RIGHTS
 * CONTAINED HERE IN CONSIDERATION OF YOUR ACCEPTANCE OF SUCH TERMS AND
 * CONDITIONS.
 *
 */

/* Author: Steven Macenski */

#include <memory>
#include <chrono>
#include "slam_toolbox/slam_toolbox_async.hpp"

namespace slam_toolbox
{

namespace
{
int64_t scan_timing_steady_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
}

/*****************************************************************************/
AsynchronousSlamToolbox::AsynchronousSlamToolbox(rclcpp::NodeOptions options)
: SlamToolbox(options)
/*****************************************************************************/
{
}

/*****************************************************************************/
void AsynchronousSlamToolbox::laserCallback(
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
/*****************************************************************************/
{
  const int64_t scan_ns =
    static_cast<int64_t>(scan->header.stamp.sec) * 1000000000LL +
    static_cast<int64_t>(scan->header.stamp.nanosec);
  const int64_t entry_steady_ns = scan_timing_steady_now_ns();
  const int64_t entry_ros_ns = now().nanoseconds();
  const uint64_t scan_seq = scan_timing_scan_seq_.fetch_add(1) + 1;
  int64_t subscriber_steady_ns = 0;
  if (scan_timing_diagnostics_enabled_) {
    std::lock_guard<std::mutex> lock(scan_timing_arrival_mutex_);
    auto arrival = scan_timing_arrival_steady_ns_.find(scan_ns);
    if (arrival != scan_timing_arrival_steady_ns_.end()) {
      subscriber_steady_ns = arrival->second;
      scan_timing_arrival_steady_ns_.erase(arrival);
    }
  }
  // store scan header before gating and Karto; TF timing diagnostics capture this
  // scan separately from the last scan whose map->odom estimate was committed.
  scan_header = scan->header;
  scan_timing_header_stamp_ns_.store(scan_ns);
  scan_timing_header_seq_.store(scan_seq);
  if (scan_timing_diagnostics_enabled_) {
    RCLCPP_INFO(
      get_logger(),
      "SLAM_CALLBACK_ENTRY scan_seq=%llu scan_ns=%lld entry_steady_ns=%lld "
      "entry_ros_ns=%lld sensor_age_ms=%.3f subscriber_steady_ns=%lld "
      "subscriber_to_callback_ms=%.3f filter_queue_capacity=%d",
      static_cast<unsigned long long>(scan_seq), static_cast<long long>(scan_ns),
      static_cast<long long>(entry_steady_ns), static_cast<long long>(entry_ros_ns),
      static_cast<double>(entry_ros_ns - scan_ns) / 1.0e6,
      static_cast<long long>(subscriber_steady_ns),
      subscriber_steady_ns > 0 ?
        static_cast<double>(entry_steady_ns - subscriber_steady_ns) / 1.0e6 : -1.0,
      scan_queue_size_);
  }
  // no odom info
  Pose2 pose;
  const int64_t odom_lookup_start_ns = scan_timing_steady_now_ns();
  if (!pose_helper_->getOdomPose(pose, scan->header.stamp)) {
    if (scan_timing_diagnostics_enabled_) {
      const int64_t end_ns = scan_timing_steady_now_ns();
      RCLCPP_INFO(
        get_logger(),
        "SLAM_ODOM_LOOKUP_FAILED scan_seq=%llu scan_ns=%lld elapsed_ms=%.3f",
        static_cast<unsigned long long>(scan_seq), static_cast<long long>(scan_ns),
        static_cast<double>(end_ns - odom_lookup_start_ns) / 1.0e6);
    }
    RCLCPP_WARN(get_logger(), "Failed to compute odom pose");
    return;
  }
  if (scan_timing_diagnostics_enabled_) {
    const int64_t end_ns = scan_timing_steady_now_ns();
    RCLCPP_INFO(
      get_logger(),
      "SLAM_ODOM_LOOKUP_OK scan_seq=%llu scan_ns=%lld elapsed_ms=%.3f",
      static_cast<unsigned long long>(scan_seq), static_cast<long long>(scan_ns),
      static_cast<double>(end_ns - odom_lookup_start_ns) / 1.0e6);
  }

  // ensure the laser can be used
  LaserRangeFinder * laser = getLaser(scan);

  if (!laser) {
    RCLCPP_WARN(get_logger(), "Failed to create laser device for"
      " %s; discarding scan", scan->header.frame_id.c_str());
    return;
  }

  // if not paused, process scan
  const bool should_process = shouldProcessScan(scan, pose);
  const int64_t process_gate_steady_ns = scan_timing_steady_now_ns();
  if (should_process) {
    addScan(laser, scan, pose);
  }
  const int64_t callback_end_steady_ns = scan_timing_steady_now_ns();
  if (scan_timing_diagnostics_enabled_) {
    RCLCPP_INFO(
      get_logger(),
      "SLAM_CALLBACK_END scan_seq=%llu scan_ns=%lld should_process=%s "
      "gate_steady_ns=%lld end_steady_ns=%lld callback_duration_ms=%.3f",
      static_cast<unsigned long long>(scan_seq), static_cast<long long>(scan_ns),
      should_process ? "true" : "false",
      static_cast<long long>(process_gate_steady_ns),
      static_cast<long long>(callback_end_steady_ns),
      static_cast<double>(callback_end_steady_ns - entry_steady_ns) / 1.0e6);
  }
}

/*****************************************************************************/
bool AsynchronousSlamToolbox::deserializePoseGraphCallback(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Request> req,
  std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Response> resp)
/*****************************************************************************/
{
  if (req->match_type == procType::LOCALIZE_AT_POSE) {
    RCLCPP_WARN(get_logger(), "Requested a localization deserialization "
      "in non-localization mode.");
    return false;
  }

  return SlamToolbox::deserializePoseGraphCallback(request_header, req, resp);
}

}  // namespace slam_toolbox

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(slam_toolbox::AsynchronousSlamToolbox)
