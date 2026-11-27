#ifndef MY_EPUCK_FRONTIER_CANDIDATES__PATH_VALIDATION_HPP_
#define MY_EPUCK_FRONTIER_CANDIDATES__PATH_VALIDATION_HPP_

#include <cmath>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>

namespace my_epuck_frontier_candidates::path_validation
{

struct NavFnValidationPath
{
  nav_msgs::msg::Path path;
  std::string error;

  explicit operator bool() const noexcept
  {
    return error.empty() && path.poses.size() >= 2;
  }
};

inline double yaw_from_quaternion(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

inline geometry_msgs::msg::Quaternion quaternion_from_yaw(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(yaw / 2.0);
  q.w = std::cos(yaw / 2.0);
  return q;
}

// NavFn 1.3.12 emits identity quaternions for its path poses. This copy assigns
// each retained point the incoming geometric route tangent. It is sent only to
// IsPathValid; the original path, including its endpoint orientation, remains
// untouched for FollowPath and the position-only goal checker.
inline NavFnValidationPath make_navfn_validation_path(const nav_msgs::msg::Path & input)
{
  NavFnValidationPath result;
  result.path.header = input.header;
  if (input.poses.empty()) {
    result.error = "EMPTY_PATH";
    return result;
  }

  constexpr double kDuplicateEpsilon = 1e-9;
  std::vector<geometry_msgs::msg::PoseStamped> unique_points;
  unique_points.reserve(input.poses.size());
  for (const auto & pose : input.poses) {
    const auto & point = pose.pose.position;
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      result.error = "NONFINITE_PATH_POSITION";
      return result;
    }
    if (unique_points.empty() || std::hypot(
        point.x - unique_points.back().pose.position.x,
        point.y - unique_points.back().pose.position.y) > kDuplicateEpsilon)
    {
      unique_points.push_back(pose);
    }
  }
  if (unique_points.size() < 2) {
    result.error = "NAVFN_PATH_HAS_NO_GEOMETRIC_TANGENT";
    return result;
  }

  result.path.poses.reserve(unique_points.size());
  for (std::size_t i = 0; i < unique_points.size(); ++i) {
    const auto & from = unique_points[i == 0 ? 0 : i - 1].pose.position;
    const auto & to = unique_points[i == 0 ? 1 : i].pose.position;
    const double dx = to.x - from.x;
    const double dy = to.y - from.y;
    if (std::hypot(dx, dy) <= kDuplicateEpsilon) {
      result.error = "NAVFN_PATH_HAS_DEGENERATE_TANGENT";
      result.path.poses.clear();
      return result;
    }
    auto pose = unique_points[i];
    pose.header = input.header;
    pose.pose.orientation = quaternion_from_yaw(std::atan2(dy, dx));
    result.path.poses.push_back(std::move(pose));
  }
  return result;
}

}  // namespace my_epuck_frontier_candidates::path_validation

#endif  // MY_EPUCK_FRONTIER_CANDIDATES__PATH_VALIDATION_HPP_
