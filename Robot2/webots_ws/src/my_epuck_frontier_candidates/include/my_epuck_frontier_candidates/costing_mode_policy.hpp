#pragma once

#include <string_view>

namespace my_epuck_frontier_candidates {

inline bool should_use_shared_map(
  bool handoff_accepted, bool shared_map_configured,
  bool shared_map_available) noexcept
{
  return handoff_accepted && shared_map_configured && shared_map_available;
}

inline bool one_shot_costing_mode(std::string_view mode) noexcept
{
  return mode == "bidding";
}

inline bool may_reuse_query_result(std::string_view mode) noexcept
{
  return mode != "bidding";
}

inline bool may_reject_context_changed_result(std::string_view mode) noexcept
{
  return mode != "bidding";
}

}  // namespace my_epuck_frontier_candidates
