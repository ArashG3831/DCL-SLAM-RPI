#ifndef MY_EPUCK_FRONTIER_CANDIDATES__CANDIDATE_PATH_STORE_HPP_
#define MY_EPUCK_FRONTIER_CANDIDATES__CANDIDATE_PATH_STORE_HPP_

#include <cstdint>
#include <unordered_map>
#include <utility>

#include <nav_msgs/msg/path.hpp>

namespace my_epuck_frontier_candidates {

// Holds only the complete paths for the most recently published compact batch.
// A successful selected-path transfer consumes the batch paths; a new cycle
// replaces or clears any unrequested paths.
class CandidatePathStore
{
public:
  using Paths = std::unordered_map<uint64_t, nav_msgs::msg::Path>;

  void replace(uint64_t generation, int64_t batch_stamp_ns, Paths paths)
  {
    clear();
    generation_ = generation;
    batch_stamp_ns_ = batch_stamp_ns;
    paths_ = std::move(paths);
    active_ = true;
  }

  void clear()
  {
    paths_.clear();
    generation_ = 0;
    batch_stamp_ns_ = 0;
    active_ = false;
  }

  bool take(
    uint64_t generation, int64_t batch_stamp_ns, uint64_t frontier_id,
    nav_msgs::msg::Path & path)
  {
    if (!active_ || generation != generation_ || batch_stamp_ns != batch_stamp_ns_) {
      return false;
    }
    const auto found = paths_.find(frontier_id);
    if (found == paths_.end() || found->second.poses.empty()) {
      return false;
    }
    path = std::move(found->second);
    paths_.erase(found);
    return true;
  }

  bool active() const {return active_;}
  std::size_t size() const {return paths_.size();}

private:
  uint64_t generation_{0};
  int64_t batch_stamp_ns_{0};
  Paths paths_;
  bool active_{false};
};

}  // namespace my_epuck_frontier_candidates

#endif  // MY_EPUCK_FRONTIER_CANDIDATES__CANDIDATE_PATH_STORE_HPP_
