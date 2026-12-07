// lane_stub.cpp: see lane_stub.h.
#include "lane_stub.h"
#include "leg_interp.h"
#include <cmath>
namespace CanBridge {
int          g_lane_stop_calls = 0;
uint8_t      g_lane_stop_mask  = 0;
LaneStopCall g_lane_stop_last[6] = {};
uint8_t      g_lane_owned = 0;
void lane_stub_reset() {
  g_lane_stop_calls = 0; g_lane_stop_mask = 0; g_lane_owned = 0;
  for (auto& c : g_lane_stop_last) c = LaneStopCall{0.0f, 0.0f, false};
}
bool lane_stop(uint8_t i, float seg_lo, float seg_hi, bool stopping_distance) {
  if (i >= NUM_LEGS || !std::isfinite(seg_lo) || !std::isfinite(seg_hi)) return false;
  ++g_lane_stop_calls;
  g_lane_stop_mask = (uint8_t)(g_lane_stop_mask | (1u << i));
  g_lane_stop_last[i] = LaneStopCall{seg_lo, seg_hi, stopping_distance};
  return true;
}
uint8_t lane_owned_mask() { return g_lane_owned; }
}  // namespace CanBridge
