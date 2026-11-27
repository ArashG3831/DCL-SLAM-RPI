#ifndef MY_EPUCK_FRONTIER_CANDIDATES__VALIDATION_LIFECYCLE_HPP_
#define MY_EPUCK_FRONTIER_CANDIDATES__VALIDATION_LIFECYCLE_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>

namespace my_epuck_frontier_candidates::validation_lifecycle
{

struct RequestIdentity
{
  uint64_t validation_id{0};
  uint64_t cycle_id{0};
  uint64_t request_id{0};

  bool operator==(const RequestIdentity & other) const noexcept
  {
    return validation_id == other.validation_id &&
           cycle_id == other.cycle_id && request_id == other.request_id;
  }
};

template<typename Payload>
class PendingRequests
{
  struct Entry
  {
    RequestIdentity identity;
    Payload payload;
  };

public:
  bool insert(const RequestIdentity & identity, Payload payload)
  {
    if (entries_.find(identity.validation_id) != entries_.end()) {
      return false;
    }
    entries_.emplace(identity.validation_id, Entry{identity, std::move(payload)});
    return true;
  }

  Payload * find(const RequestIdentity & identity)
  {
    const auto it = entries_.find(identity.validation_id);
    if (it == entries_.end() || !(it->second.identity == identity)) {
      return nullptr;
    }
    return &it->second.payload;
  }

  const Payload * find(const RequestIdentity & identity) const
  {
    const auto it = entries_.find(identity.validation_id);
    if (it == entries_.end() || !(it->second.identity == identity)) {
      return nullptr;
    }
    return &it->second.payload;
  }

  std::optional<Payload> take(const RequestIdentity & identity)
  {
    const auto it = entries_.find(identity.validation_id);
    if (it == entries_.end() || !(it->second.identity == identity)) {
      return std::nullopt;
    }
    Payload payload = std::move(it->second.payload);
    entries_.erase(it);
    return payload;
  }

  std::vector<Payload> clear()
  {
    std::vector<Payload> payloads;
    payloads.reserve(entries_.size());
    for (auto & item : entries_) {
      payloads.push_back(std::move(item.second.payload));
    }
    entries_.clear();
    return payloads;
  }

  bool empty() const noexcept {return entries_.empty();}
  std::size_t size() const noexcept {return entries_.size();}

private:
  std::unordered_map<uint64_t, Entry> entries_;
};

inline bool new_queries_allowed(bool navigation_paused) noexcept
{
  return !navigation_paused;
}

inline bool planner_idle_ack_allowed(
  bool navigation_paused, bool planner_request_active, bool planner_action_active,
  std::size_t pending_validation_count) noexcept
{
  return navigation_paused && !planner_request_active && !planner_action_active &&
         pending_validation_count == 0;
}

inline bool path_validation_accepts(bool checked, bool valid) noexcept
{
  return checked && valid;
}

}  // namespace my_epuck_frontier_candidates::validation_lifecycle

#endif  // MY_EPUCK_FRONTIER_CANDIDATES__VALIDATION_LIFECYCLE_HPP_
