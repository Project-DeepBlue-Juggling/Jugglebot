// =============================================================================
//  coldstart_hal.cpp — self-contained fake HAL for the cold-start move drivers
// =============================================================================
//  Defines the leaf symbols leg_homing/activate/deactivate.cpp need from TUs we
//  do not compile on the host (can_buses.cpp, time_base.cpp, fault_machine.cpp):
//  a controllable clock, a settable CAN3 bus-health + fault gate, and a RECORDING
//  can_jugglebot_send so a test asserts exactly which CAN3 frames the real ladder
//  emitted. It deliberately does NOT define the *_active() predicates (each driver
//  supplies its two siblings inline; the real one comes from the #included module)
//  and is NEVER linked alongside fake_hal.o. See coldstart_hal.h.
// =============================================================================

#include "coldstart_hal.h"

#include <vector>

#include "odrive_protocol.h"   // ODrive::CanFrame (return type of can_jugglebot_send)
#include "can_buses.h"         // CanStats + declares can_jugglebot_send/can_buses_stats/commands_allowed
#include "time_base.h"         // declares micros64 / now_wall_us
#include "fault_machine.h"     // declares fault_can_bus_down / fault_guard_mode
#include "udp_protocol.h"      // JbUdp::BusHealth / GuardMode
#include "axis_state.h"        // axes[], write_pos_vel (the staging helpers)

namespace CanBridge {

// ── State ────────────────────────────────────────────────────────────────────
static uint64_t g_mono_us = 0;
static uint8_t  g_health = JbUdp::BusHealth::OK;    // default: bus healthy → gate open
static bool     g_can_bus_down = false;
static bool     g_guard_estop = false;
static bool     g_commands_allowed = true;
static bool     g_mpc_active = false;              // MPC-stream interlock (reject cold-start ops while the MPC drives the legs); default: not driving
static bool     g_stow_pending = false;
static int      g_hand_stall_notified = 0;          // FW 48: fault_notify_hand_stall() calls            // deferred-stow interlock (review fix); default: no stow
static std::vector<CsSentFrame> g_sent;
static bool g_record_limits = true;   // I-FW-23: see cs_record_limits
static int g_send_fail_index = -1;
static int g_send_defer_index = -1;   // attempt (0-based) that DEFERS (and is recorded); -1 = never
static int g_send_attempts   = 0;

// ── Reset ────────────────────────────────────────────────────────────────────
void cs_reset() {
  g_mono_us = 0;
  g_record_limits = true;
  g_health = JbUdp::BusHealth::OK;
  g_can_bus_down = false;
  g_guard_estop = false;
  g_commands_allowed = true;
  g_mpc_active = false;
  g_stow_pending = false;
  g_hand_stall_notified = 0;
  g_send_fail_index = -1;
  g_send_defer_index = -1;
  g_send_attempts = 0;
  g_sent.clear();
}

// ── Clock ────────────────────────────────────────────────────────────────────
void cs_advance(uint64_t delta_us) { g_mono_us += delta_us; }
void cs_set_mono(uint64_t mono_us) { g_mono_us = mono_us; }
uint64_t micros64()    { return g_mono_us; }   // HAL: time_base.h
uint64_t now_wall_us() { return g_mono_us; }   // HAL: time_base.h (cold-start uses only micros64)

// ── Bus / fault gate ─────────────────────────────────────────────────────────
// Setting the reported health ALSO moves the command gate to the verdict the
// real firmware would reach for that bus state. Before 2026-07-29 the cold-start
// gates re-derived their bus term from can_buses_stats().jugglebot_health, so a
// test could drive them with this setter alone; they now call the shared
// jugglebot_commands_allowed() (one enforcement point — classify_command_gate in
// can_buses.h). Coupling the two knobs here keeps those tests honest instead of
// silently passing against a gate nobody set.
//
// The coupling is a DEFAULT, not an invariant: production has two classifiers
// that agree on every cell except passive-but-not-yet-sustained, where health
// reports WARN while the gate still allows. A test modelling that cell calls
// cs_set_commands_allowed() AFTER this setter to force the disagreement.
void cs_set_jugglebot_health(uint8_t health) {
  g_health = health;
  g_commands_allowed = (health != JbUdp::BusHealth::WARN &&
                        health != JbUdp::BusHealth::BUS_OFF);
}
void cs_set_can_bus_down(bool down)          { g_can_bus_down = down; }
void cs_set_guard_estop(bool estop)          { g_guard_estop = estop; }
void cs_set_commands_allowed(bool allowed)   { g_commands_allowed = allowed; }
void cs_set_mpc_active(bool active)          { g_mpc_active = active; }
void cs_set_stow_pending(bool pending)       { g_stow_pending = pending; }

CanStats can_buses_stats() {                  // HAL: can_buses.h
  CanStats s{};
  s.jugglebot_health = g_health;
  return s;
}
bool jugglebot_commands_allowed() { return g_commands_allowed; }   // HAL: can_buses.h
bool fault_can_bus_down() { return g_can_bus_down; }               // HAL: fault_machine.h
uint8_t fault_guard_mode() {                                       // HAL: fault_machine.h
  return g_guard_estop ? JbUdp::GuardMode::ESTOP : JbUdp::GuardMode::ENABLED;
}
bool fault_mpc_active() { return g_mpc_active; }                    // HAL: fault_machine.h (MPC-stream interlock)
bool fault_stow_pending() { return g_stow_pending; }
void fault_notify_hand_stall() { ++g_hand_stall_notified; }        // HAL: fault_machine.h (FW 48 latch)
bool fault_hand_stall_latched() { return g_hand_stall_notified > 0; }
int  cs_hand_stall_notified() { return g_hand_stall_notified; }                // HAL: fault_machine.h (deferred-stow interlock)

// ── Recording CAN3 TX ────────────────────────────────────────────────────────
void cs_set_send_fail_index(int attempt_index) {
  g_send_fail_index = attempt_index;
  g_send_attempts = 0;
}
void cs_set_send_defer_index(int attempt_index) {
  g_send_defer_index = attempt_index;
  g_send_attempts = 0;
}
void cs_record_limits(bool on) { g_record_limits = on; }
TxResult can_jugglebot_tx(const ODrive::CanFrame& f, uint8_t /*cls*/) {   // HAL: can_buses.h
  // I-FW-23: with recording off, a Set_Limits frame reaches the wire (MAILBOX) but
  // is neither recorded nor counted as an attempt, so a pre-FEAT-76 case's frame
  // counts and fail/defer indices are unchanged.
  if (!g_record_limits && ODrive::cmd_of(f.id) == ODriveCmd::set_vel_curr_limits) return TxResult::MAILBOX;
  const int attempt = g_send_attempts++;
  if (attempt == g_send_fail_index) return TxResult::FAILED;   // presence gate refused — not recorded
  CsSentFrame s;
  s.id = f.id;
  s.len = f.len;
  for (int i = 0; i < 8; ++i) s.buf[i] = f.buf[i];
  g_sent.push_back(s);
  // DEFERRED is recorded: the frame is queued and transmits in order. The ladders
  // reach this through the can_jugglebot_send bool wrapper, which now reads TRUE —
  // so a ladder no longer aborts mid-move on TX pressure, which is the safer
  // behaviour (aborting left a leg with a live input_vel and no monitor).
  if (attempt == g_send_defer_index) return TxResult::DEFERRED;
  return TxResult::MAILBOX;
}
size_t             cs_sent_count() { return g_sent.size(); }
const CsSentFrame& cs_sent_at(size_t i) { return g_sent.at(i); }
void               cs_clear_sent() { g_sent.clear(); }

// ── Axis-cache staging ───────────────────────────────────────────────────────
static uint64_t stamp_at(int64_t age_us) {
  if (age_us == CS_NO_STAMP) return 0;
  return (uint64_t)((int64_t)g_mono_us - age_us);
}
void cs_stage_leg(uint8_t i, uint8_t state, float pos, float vel,
                  int64_t hb_age_us, int64_t enc_age_us) {
  AxisState& a = axes[i];
  a.heartbeat_seen = true;
  a.active_errors = 0;
  a.axis_state = state;
  a.last_heartbeat_us = stamp_at(hb_age_us);
  write_pos_vel(a, pos, vel, stamp_at(enc_age_us));
}
void cs_clear_axes() {
  for (uint8_t i = 0; i < NUM_AXES; ++i) {
    AxisState& a = axes[i];
    a.heartbeat_seen = false;
    a.active_errors = 0;
    a.disarm_reason = 0;
    a.axis_state = 0;
    a.last_heartbeat_us = 0;
    a.last_rx_us = 0;
    write_pos_vel(a, 0.0f, 0.0f, 0);
  }
}

}  // namespace CanBridge
