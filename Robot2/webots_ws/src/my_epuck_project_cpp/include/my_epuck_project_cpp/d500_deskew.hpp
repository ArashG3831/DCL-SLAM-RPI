#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace my_epuck_project_cpp {

struct OdomPose2D {
  double stamp_s{0.0};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct DeskewedScan2D {
  std::vector<float> ranges;
  std::vector<float> intensities;
};

inline double normalize_angle(double angle)
{
  constexpr double kTwoPi = 6.28318530717958647692;
  angle = std::fmod(angle, kTwoPi);
  if (angle < 0.0) angle += kTwoPi;
  return angle;
}

inline double shortest_angle_delta(double from, double to)
{
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kTwoPi = 2.0 * kPi;
  double delta = std::fmod(to - from + kPi, kTwoPi);
  if (delta < 0.0) delta += kTwoPi;
  return delta - kPi;
}

inline bool interpolate_odom_pose(
  const std::vector<OdomPose2D> & samples,
  double stamp_s,
  double max_extrapolation_s,
  OdomPose2D & result)
{
  if (samples.empty() || !std::isfinite(stamp_s)) return false;
  if (samples.size() == 1U) {
    if (std::abs(samples.front().stamp_s - stamp_s) > max_extrapolation_s) return false;
    result = samples.front();
    result.stamp_s = stamp_s;
    return true;
  }

  const auto upper = std::lower_bound(
    samples.begin(), samples.end(), stamp_s,
    [](const OdomPose2D & pose, double value) { return pose.stamp_s < value; });

  if (upper == samples.begin()) {
    if (samples.front().stamp_s - stamp_s > max_extrapolation_s) return false;
    result = samples.front();
    result.stamp_s = stamp_s;
    return true;
  }
  if (upper == samples.end()) {
    if (stamp_s - samples.back().stamp_s > max_extrapolation_s) return false;
    result = samples.back();
    result.stamp_s = stamp_s;
    return true;
  }

  const OdomPose2D & after = *upper;
  const OdomPose2D & before = *(upper - 1);
  const double span = after.stamp_s - before.stamp_s;
  if (!(span > 0.0) || span > max_extrapolation_s * 2.0) return false;
  const double alpha = std::clamp((stamp_s - before.stamp_s) / span, 0.0, 1.0);
  result.stamp_s = stamp_s;
  result.x = before.x + alpha * (after.x - before.x);
  result.y = before.y + alpha * (after.y - before.y);
  result.yaw = before.yaw + alpha * shortest_angle_delta(before.yaw, after.yaw);
  return true;
}

inline bool deskew_scan_2d(
  const std::vector<float> & ranges,
  const std::vector<float> & intensities,
  const std::vector<double> & point_time_offsets_s,
  double scan_start_s,
  double reference_time_s,
  double angle_min,
  double angle_increment,
  const std::vector<OdomPose2D> & odom_samples,
  double max_odom_extrapolation_s,
  DeskewedScan2D & result)
{
  const std::size_t count = ranges.size();
  if (count == 0U || point_time_offsets_s.size() != count ||
      !(angle_increment > 0.0) || !std::isfinite(scan_start_s) ||
      !std::isfinite(reference_time_s)) {
    return false;
  }

  OdomPose2D reference_pose;
  if (!interpolate_odom_pose(
      odom_samples, reference_time_s, max_odom_extrapolation_s, reference_pose)) {
    return false;
  }

  result.ranges.assign(count, std::numeric_limits<float>::infinity());
  result.intensities.assign(intensities.size() == count ? count : 0U, 0.0F);
  std::size_t valid_points = 0U;

  for (std::size_t i = 0; i < count; ++i) {
    const float range = ranges[i];
    const double offset_s = point_time_offsets_s[i];
    if (!std::isfinite(range) || range <= 0.0F || !std::isfinite(offset_s)) continue;

    OdomPose2D point_pose;
    if (!interpolate_odom_pose(
        odom_samples, scan_start_s + offset_s, max_odom_extrapolation_s, point_pose)) {
      return false;
    }

    const double angle = angle_min + static_cast<double>(i) * angle_increment;
    const double local_x = static_cast<double>(range) * std::cos(angle);
    const double local_y = static_cast<double>(range) * std::sin(angle);
    const double world_x = point_pose.x + std::cos(point_pose.yaw) * local_x -
      std::sin(point_pose.yaw) * local_y;
    const double world_y = point_pose.y + std::sin(point_pose.yaw) * local_x +
      std::cos(point_pose.yaw) * local_y;
    const double dx = world_x - reference_pose.x;
    const double dy = world_y - reference_pose.y;
    const double corrected_x = std::cos(reference_pose.yaw) * dx +
      std::sin(reference_pose.yaw) * dy;
    const double corrected_y = -std::sin(reference_pose.yaw) * dx +
      std::cos(reference_pose.yaw) * dy;
    const double corrected_range = std::hypot(corrected_x, corrected_y);
    const double corrected_angle = normalize_angle(std::atan2(corrected_y, corrected_x));
    const double normalized_index = normalize_angle(corrected_angle - angle_min) /
      angle_increment;
    const std::size_t output_index =
      static_cast<std::size_t>(std::llround(normalized_index)) % count;

    if (corrected_range < result.ranges[output_index]) {
      result.ranges[output_index] = static_cast<float>(corrected_range);
      if (!result.intensities.empty()) result.intensities[output_index] = intensities[i];
    }
    ++valid_points;
  }

  return valid_points > 0U;
}

}  // namespace my_epuck_project_cpp
