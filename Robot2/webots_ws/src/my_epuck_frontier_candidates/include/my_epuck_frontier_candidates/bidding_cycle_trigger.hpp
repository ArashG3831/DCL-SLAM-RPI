#pragma once

#include <cstdint>

namespace my_epuck_frontier_candidates {

// Starts one costing pass on each transition into BIDDING. Any non-BIDDING
// status re-arms the next pass; repeated BIDDING publications are ignored.
class BiddingCycleTrigger
{
public:
  bool observe(uint8_t state, uint8_t bidding) noexcept
  {
    if (state != bidding) {
      bidding_ = false;
      return false;
    }
    if (bidding_) {
      return false;
    }
    bidding_ = true;
    return true;
  }

  bool bidding() const noexcept {return bidding_;}

private:
  bool bidding_{false};
};

}  // namespace my_epuck_frontier_candidates
