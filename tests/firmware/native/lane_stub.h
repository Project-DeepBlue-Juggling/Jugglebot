// lane_stub.h: a recording lane_stop() for the native drivers that link
// leg_stow_gate.o WITHOUT the real leg_interp.cpp (FW 57 U3: leg_freeze_tx is a
// lane stop). Drivers that #include leg_interp.cpp get the real lane instead and
// must NOT link lane_stub.o (duplicate definition).
#pragma once
#include <cstdint>
namespace CanBridge {
struct LaneStopCall { float lo; float hi; bool sd; };
extern int          g_lane_stop_calls;               // since lane_stub_reset()
extern uint8_t      g_lane_stop_mask;                // Legs that got a stop since the reset
extern LaneStopCall g_lane_stop_last[6];             // the latest stop per Leg
extern uint8_t      g_lane_owned;                    // what lane_owned_mask() returns (audit finding 2)
void lane_stub_reset();
}  // namespace CanBridge
