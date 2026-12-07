// =============================================================================
//  test_leg_activate.cpp — compiled test of the REAL firmware activate ladder
// =============================================================================
//  Drives the actual compiled leg_activate.cpp (#includes the .cpp) against the
//  self-contained cold-start fake HAL, asserting the safety-relevant BEHAVIOURS of
//  the ACTIVATE op that no test compiled before:
//
//    * activate_request VALIDATION: never latches on a dead/WARN CAN3, an E-STOP'd
//      guard, or a fault_can_bus_down; rejects a concurrent HOME/DEACTIVATE; rejects
//      when no target leg is present; is idempotent (re-request while active fails);
//    * the SETUP ladder emits the exact 5-frame per-leg preamble (seed input_pos at
//      the NON-clipped current pos, traj vel/acc limits, POSITION/TRAP_TRAJ mode,
//      CLOSED_LOOP) — byte-identical to the ODrive encoders, ONE leg per tick;
//    * COMMAND emits encode_leg_setpoint(ACTIVATE_POSITION_REVS) after the settle;
//    * FW 53 (I-FW-19, owner rule 2026-11-25): no Leg is IDLE'd above Stow. Every
//      leg state change goes through the Stow gate (leg_stow_gate.cpp, linked), so
//      the fixture stages each present Leg with a FRESH IDLE heartbeat + encoder
//      (cs_stage_leg; the Hand stays raw-present, as the lane-guard cases need). A
//      pre-rise abort IDLEs from Stow after a bounded wait for CL confirmation; a
//      mid-rise abort RETURNS the Platform to Stow and IDLEs the Legs on arrival
//      (the owner's choice, replacing the design's freeze); a disarmed Leg freezes
//      the others; bus down sends nothing to a Leg (fw53_design.md 3.2 + the
//      2026-11-25 decision; logbook 2026-11-25-fw53-u3-activate-returns-to-stow).
//
//  The two sibling cold-start predicates (homing_active / deactivate_active) are
//  supplied inline here (controllable) — the real activate_active() comes from the
//  #included leg_activate.cpp. SCOPE: decision logic, not FreeRTOS/500 Hz timing.
// =============================================================================

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

#include <cstdint>
#include <cstring>
#include <limits>

#include "udp_protocol.h"
#include "protocol_config.h"
#include "odrive_protocol.h"
#include "canbridge_config.h"
#include "hardware_config.h"
#include "axis_state.h"
#include "can_buses.h"
#include "leg_stow_gate.h"
#include "coldstart_hal.h"

// ── Sibling cold-start predicates (the two ACTIVATE excludes) ─────────────────
//  activate_request rejects a concurrent HOME/DEACTIVATE; a test flips these to
//  drive the mutual-exclusion paths. The REAL activate_active() is defined by the
//  #included leg_activate.cpp below.
namespace CanBridge {
static bool g_sib_homing = false;
static bool g_sib_deactivate = false;
bool homing_active()     { return g_sib_homing; }
bool deactivate_active() { return g_sib_deactivate; }
uint8_t homing_axis_in_flight() { return 0xFF; }   // leg_stow_gate.o needs it; no HOME here
// FW 57 U3: leg_interp.cpp (the real Leg lane and choke, #included below) reads the
// time base; the ladder never depends on the wall anchor, so these are inert.
bool     time_synced()        { return true; }
uint64_t time_anchor_age_us() { return 0; }
bool     time_base_last_jump(uint64_t*, int64_t*) { return false; }
}

#include "leg_activate.cpp"   // the unit under test
#include "leg_interp.cpp"     // FW 57 U3: the Leg lane the ladder moves the Legs with

#include <vector>
using namespace CanBridge;

// FW 57 U3: the Leg lane's mailbox (leg_interp.cpp's statics, #included above). A
// ladder tick with no ISR tick after it leaves what it commanded the Legs there: a
// goal (the seed hold, the rise, the RETURN to Stow) or a stop (the freeze).
static bool goal_posted(uint8_t i, float g) {
  return (s_lane_req_mask & (1u << i)) != 0 && s_lane_req_goal[i] == g;
}
static bool stop_posted(uint8_t i) { return (s_lane_stop_mask & (1u << i)) != 0; }
static int n_stops_posted() { int n = 0; for (uint8_t i = 0; i < NUM_LEGS; ++i) n += stop_posted(i); return n; }

static constexpr uint64_t T0 = 100000000ull;   // 100 s: every staged age fits below it
static constexpr int64_t  FRESH_HB  = 50000;   // 50 ms
static constexpr int64_t  FRESH_ENC = 2000;    // 2 ms
static constexpr uint32_t ST_IDLE = ODriveState::IDLE;
static constexpr uint32_t ST_CL   = ODriveState::CLOSED_LOOP;

// Mark axes present (leg_present() == heartbeat_seen) and reset per-axis state.
// The mask spans all NUM_AXES now — bit HAND_AXIS (0x40) marks the hand present,
// so a test can drive the hand-less bench (legs only) and the full robot alike.
static void present_only(uint8_t mask) {
  for (uint8_t i = 0; i < NUM_AXES; ++i) {
    axes[i].heartbeat_seen = (mask & (uint8_t)(1u << i)) != 0;
    axes[i].active_errors = 0;
    axes[i].disarm_reason = 0;      // FW 53 audit follow-up: a test may stage one
    axes[i].pos_rev = 0.0f;
    axes[i].vel_rps = 0.0f;
    axes[i].iq_measured = 0.0f;
    axes[i].iq_timestamp_us = 0;    // FW 48: no Get_Iq sample yet
    axes[i].pos_timestamp_us = 0;
    axes[i].axis_state = 0;         // FW 49: no heartbeat state known (unknown counts)
    axes[i].last_heartbeat_us = 0;
  }
  // FW 53: a present LEG carries a fresh IDLE heartbeat + encoder at 0 rev (homed,
  // at Stow), so the Stow gate can judge it. Needs the clock set first.
  for (uint8_t i = 0; i < NUM_LEGS; ++i)
    if (mask & (uint8_t)(1u << i)) cs_stage_leg(i, (uint8_t)ST_IDLE, 0.0f, 0.0f, FRESH_HB, FRESH_ENC);
}

static void full_reset(uint8_t present_mask) {
  cs_reset();
  cs_set_mono(T0);
  leg_stow_gate_init();
  g_sib_homing = false;
  g_sib_deactivate = false;
  present_only(present_mask);
  activate_init();
  interp_reset();            // FW 57 U3: the lane and the choke start empty
  cs_record_limits(false);   // I-FW-23 frames: asserted by the "I-FW-23:" cases only
}

// FW 53 U8: a CLOSED_LOOP heartbeat received NOW for every Leg in `mask`, keeping
// its staged position and velocity: what lets COMMAND's confirmation pass once the
// clock is CL_ENGAGE_SETTLE_US past each Leg's CLOSED_LOOP command.
static void cl_confirm(uint8_t mask) {
  for (uint8_t i = 0; i < NUM_LEGS; ++i)
    if (mask & (uint8_t)(1u << i))
      cs_stage_leg(i, (uint8_t)ST_CL, axes[i].pos_rev, axes[i].vel_rps, 0, 0);
}

// ── request validation ────────────────────────────────────────────────────────

TEST_CASE("activate_request refuses a dead/WARN CAN3 (ERR_BUS_DOWN, nothing latched)") {
  full_reset(0x01);   // leg 0 present
  cs_set_jugglebot_health(JbUdp::BusHealth::BUS_OFF);
  CHECK(activate_request(0) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  CHECK_FALSE(activate_active());

  full_reset(0x01);
  cs_set_jugglebot_health(JbUdp::BusHealth::WARN);
  CHECK(activate_request(0) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  CHECK_FALSE(activate_active());
}

TEST_CASE("activate_request refuses a fault_can_bus_down and an E-STOP'd guard") {
  full_reset(0x01);
  cs_set_can_bus_down(true);
  CHECK(activate_request(0) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  CHECK_FALSE(activate_active());

  full_reset(0x01);
  cs_set_guard_estop(true);
  CHECK(activate_request(0) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  CHECK_FALSE(activate_active());
}

TEST_CASE("activate_request rejects a concurrent HOME or DEACTIVATE (mutual exclusion)") {
  full_reset(0x01);
  g_sib_homing = true;
  CHECK(activate_request(0) == JbUdp::RpcStatus::ERR_REJECTED);
  CHECK_FALSE(activate_active());

  full_reset(0x01);
  g_sib_deactivate = true;
  CHECK(activate_request(0) == JbUdp::RpcStatus::ERR_REJECTED);
  CHECK_FALSE(activate_active());
}

TEST_CASE("activate_request rejects while the MPC stream is actively driving (interlock)") {
  full_reset(0x01);
  cs_set_mpc_active(true);                               // guard ENABLED on the Jetson → MPC driving legs
  CHECK(activate_request(0) == JbUdp::RpcStatus::ERR_REJECTED);
  CHECK_FALSE(activate_active());
  cs_set_mpc_active(false);
  CHECK(activate_request(0) == JbUdp::RpcStatus::OK);    // OK once the MPC stops driving
  CHECK(activate_active());
}

TEST_CASE("activate_request rejects while a deferred stow is pending (review fix)") {
  full_reset(0x01);
  cs_set_stow_pending(true);
  CHECK(activate_request(0) == JbUdp::RpcStatus::ERR_REJECTED);
  CHECK_FALSE(activate_active());
  cs_set_stow_pending(false);
  CHECK(activate_request(0) == JbUdp::RpcStatus::OK);
}

TEST_CASE("activate_request rejects when no target leg is present (ERR_BAD_ARGS)") {
  full_reset(0x00);   // nothing present
  CHECK(activate_request(JbUdp::RpcArgs::AXIS_ALL) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(activate_request(0) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK_FALSE(activate_active());
}

TEST_CASE("activate_request accepts a valid request and is idempotent") {
  full_reset(0x01);
  CHECK(activate_request(0) == JbUdp::RpcStatus::OK);
  CHECK(activate_active());
  // Re-request while active → rejected (no second latch).
  CHECK(activate_request(0) == JbUdp::RpcStatus::ERR_REJECTED);
  CHECK(activate_active());
}

// ── SETUP ladder: per-leg preamble byte-parity, one leg per tick ──────────────

// FW 57 U3: a Leg's SETUP is the seed (through the choke, clipped to the wire's
// floor), POSITION/PASSTHROUGH and CLOSED_LOOP (the flight-limit frame is recorded
// only by the I-FW-23 cases); no traj limits, no TRAP_TRAJ. The lane takes the Leg
// at its seed (goal posted = the seed).
TEST_CASE("activate SETUP emits the 3-frame per-leg preamble (seed, PASSTHROUGH, CLOSED_LOOP) and holds the seed on the lane") {
  full_reset(0x01);            // leg 0 present
  axes[0].pos_rev = -0.10f;    // on the sub-zero hardstop: seeded at the clip floor
  REQUIRE(activate_request(0) == JbUdp::RpcStatus::OK);

  cs_clear_sent();
  activate_step();             // consumes the start + configures leg 0 this tick

  REQUIRE(cs_sent_count() == 3);
  // FW 57 Part A: the seed is the measured -0.10 rev, never clipped to 0.
  const auto f0 = ODrive::encode_leg_setpoint(0, -0.10f, 0.0f, 0.0f, STOW_WINDOW_MIN_REV);
  CHECK(cs_sent_at(0).id == f0.id);
  CHECK(memcmp(cs_sent_at(0).buf, f0.buf, 8) == 0);
  const auto f1 = ODrive::encode_set_controller_mode(
      0, ODriveControlMode::POSITION, ODriveInputMode::PASSTHROUGH);
  CHECK(cs_sent_at(1).id == f1.id);
  CHECK(memcmp(cs_sent_at(1).buf, f1.buf, 8) == 0);
  const auto f2 = ODrive::encode_set_state(0, ODriveState::CLOSED_LOOP);
  CHECK(cs_sent_at(2).id == f2.id);
  CHECK(memcmp(cs_sent_at(2).buf, f2.buf, 8) == 0);
  CHECK(goal_posted(0, -0.10f));
  CHECK(axes[0].input_mode == (uint8_t)ODriveInputMode::PASSTHROUGH);
}

TEST_CASE("activate SETUP aborts (leaves the leg errored, no CLOSED_LOOP) on a pre-existing ODrive error") {
  full_reset(0x01);
  axes[0].active_errors = 0x40;   // legacy _gentle_move parity: refuse to arm an errored leg
  REQUIRE(activate_request(0) == JbUdp::RpcStatus::OK);

  cs_clear_sent();
  activate_step();                // SETUP error gate fires before any drive frame

  CHECK_FALSE(activate_active());
  CHECK(activate_result(0) == ACTIVATE_FAILED);
  // Never a CLOSED_LOOP on an errored leg (the error gate fires first).
  const auto cl = ODrive::encode_set_state(0, ODriveState::CLOSED_LOOP);
  bool saw_closed_loop = false;
  for (size_t i = 0; i < cs_sent_count(); ++i)
    if (cs_sent_at(i).id == cl.id && memcmp(cs_sent_at(i).buf, cl.buf, 8) == 0)
      saw_closed_loop = true;
  CHECK_FALSE(saw_closed_loop);
}

// ── COMMAND: the active-pose target after the settle ──────────────────────────

TEST_CASE("activate COMMAND emits the active-pose leg_setpoint after SETUP + settle") {
  full_reset(0x01);
  axes[0].pos_rev = -0.10f;
  REQUIRE(activate_request(0) == JbUdp::RpcStatus::OK);
  activate_step();                 // SETUP configures leg 0
  activate_step();                 // SETUP cursor runs off the end → COMMAND (settle clock starts)
  cs_advance(20000);               // > CL_ENGAGE_SETTLE_US (10 ms)
  cl_confirm(0x01);                // FW 53 U8: leg 0's post-CL heartbeat
  cs_clear_sent();
  activate_step();                 // COMMAND fires the target

  // FW 57 U3: the rise is a lane goal (the ISR ramps it), never a frame from here.
  CHECK(cs_sent_count() == 0);
  CHECK(goal_posted(0, JBOp::ACTIVATE_POSITION_REVS[0]));
}

// ── Safety crux: any abort leaves the targeted legs in IDLE ────────────────────

// FW 53 U3: commands-not-allowed (BUS_OFF) in SETUP is not bus down: the pre-rise
// abort waits for leg 0's CLOSED_LOOP to be confirmed, then IDLEs it from Stow (FW
// 52's end state, through the gate). Was: one IDLE frame in the abort tick.
TEST_CASE("commands-not-allowed in SETUP after Homing: wait for CL confirmation, then the gated IDLE") {
  full_reset(0x01);
  REQUIRE(activate_request(0) == JbUdp::RpcStatus::OK);
  activate_step();                 // enter SETUP / configure leg 0 (CL sent through the gate)
  REQUIRE(activate_active());

  cs_set_jugglebot_health(JbUdp::BusHealth::BUS_OFF);
  cs_advance(10000);
  cs_clear_sent();
  activate_step();                 // the abort: leg 0 CL_UNCONFIRMED only → wait
  CHECK(activate_active());
  CHECK(cs_sent_count() == 0);

  cs_advance(10000);
  cs_stage_leg(0, (uint8_t)ST_CL, 0.0f, 0.0f, 0, 0);   // the confirming heartbeat: CL, still, at Stow
  activate_step();
  CHECK_FALSE(activate_active());
  CHECK(activate_result(0) == ACTIVATE_FAILED);
  REQUIRE(cs_sent_count() == 1);
  const auto idle = ODrive::encode_set_state(0, ODriveState::IDLE);
  CHECK(cs_sent_at(0).id == idle.id);
  CHECK(memcmp(cs_sent_at(0).buf, idle.buf, 8) == 0);
  CHECK(leg_held_mask() == 0);
}

// FW 53 U3: the timeout before the rise (SETUP) is a pre-rise abort: the Leg is
// IDLE'd only because it is at Stow (re-staged fresh after the 11 s jump).
TEST_CASE("an overall timeout before the rise IDLEs the leg from Stow") {
  full_reset(0x01);
  REQUIRE(activate_request(0) == JbUdp::RpcStatus::OK);
  activate_step();                 // enter SETUP
  REQUIRE(activate_active());

  cs_advance((uint64_t)(JBOp::GENTLE_MOVE_TIMEOUT_S * 1.0e6f) + 1000000ull);
  cs_stage_leg(0, (uint8_t)ST_CL, -0.1f, 0.0f, 0, 0);
  cs_clear_sent();
  activate_step();                 // timeout abort

  CHECK_FALSE(activate_active());
  CHECK(activate_result(0) == ACTIVATE_FAILED);
  REQUIRE(cs_sent_count() == 1);
  const auto idle = ODrive::encode_set_state(0, ODriveState::IDLE);
  CHECK(cs_sent_at(0).id == idle.id);
}


// ── skill-stack R1: ACTIVATE energises and parks the HAND (axis 6) ─────────────
//  Owner decision 2026-09-11: there is one hand master (the streamed lane in
//  leg_interp.cpp) and ACTIVATE is its handover. The operator's `--close-loop`
//  energise step retires, so these behaviours are now safety-relevant:
//    * AXIS_ALL targets the hand when it is present, and does NOT when it is not
//      (a hand-less bench must still raise its six legs);
//    * the hand's target is JBOp::HAND_ACTIVATE_POSITION_REV, NEVER a leg's
//      ACTIVATE_POSITION_REVS[6] (there is no such element);
//    * the op ENDS with axis 6 in POSITION/PASSTHROUGH — leaving it in TRAP_TRAJ
//      is the FW 18 silently-inert-lane fault in a new dress;
//    * a failed hand-off fails the activate (never a quiet ACTIVATE_OK).

static constexpr uint8_t HAND_BIT = (uint8_t)(1u << HAND_AXIS);

// Run the ladder to the point where the target(s) have been commanded. FW 53 U8:
// every target Leg confirms CLOSED_LOOP (a heartbeat after its CL command + settle)
// before COMMAND.
static void run_to_monitor(uint8_t n_setup_ticks) {
  for (uint8_t k = 0; k < n_setup_ticks; ++k) activate_step();  // one axis per tick
  activate_step();            // cursor runs off the end → COMMAND (settle starts)
  cs_advance(20000);          // > CL_ENGAGE_SETTLE_US
  cl_confirm(s_targets);
  activate_step();            // COMMAND fires the targets
}

TEST_CASE("activate AXIS_ALL includes the hand when present and skips it when absent") {
  full_reset((uint8_t)(0x3F | HAND_BIT));      // six legs + hand
  REQUIRE(activate_request(JbUdp::RpcArgs::AXIS_ALL) == JbUdp::RpcStatus::OK);
  activate_step();                              // consume + SETUP leg 0
  CHECK(activate_result(HAND_AXIS) == ACTIVATE_RUNNING);

  full_reset(0x3F);                             // hand-less bench: six legs only
  REQUIRE(activate_request(JbUdp::RpcArgs::AXIS_ALL) == JbUdp::RpcStatus::OK);
  activate_step();
  CHECK(activate_result(HAND_AXIS) == ACTIVATE_NONE);   // never targeted
  CHECK(activate_result(0) == ACTIVATE_RUNNING);        // the legs still activate
}

TEST_CASE("activate refuses the hand axis when the hand is absent (ERR_BAD_ARGS)") {
  full_reset(0x3F);
  CHECK(activate_request(HAND_AXIS) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK_FALSE(activate_active());
}

TEST_CASE("activate SETUP gives the hand the same gentle TRAP_TRAJ preamble, seeded off the stop") {
  full_reset(HAND_BIT);
  axes[HAND_AXIS].pos_rev = Homing::HAND_ABS_POS_REV;   // homed, on the stop (-0.10)
  REQUIRE(activate_request(HAND_AXIS) == JbUdp::RpcStatus::OK);

  cs_clear_sent();
  activate_step();

  REQUIRE(cs_sent_count() == 5);
  const auto f0 = ODrive::encode_set_input_pos(
      HAND_AXIS, ODrive::leg_sign(HAND_AXIS, Homing::HAND_ABS_POS_REV), 0, 0);
  CHECK(cs_sent_at(0).id == f0.id);
  CHECK(memcmp(cs_sent_at(0).buf, f0.buf, 8) == 0);
  const auto f1 = ODrive::encode_set_traj_vel_limit(HAND_AXIS, JBOp::GENTLE_MOVE_VEL_LIMIT_RPS);
  CHECK(cs_sent_at(1).id == f1.id);
  CHECK(memcmp(cs_sent_at(1).buf, f1.buf, 8) == 0);
  const auto f3 = ODrive::encode_set_controller_mode(
      HAND_AXIS, ODriveControlMode::POSITION, ODriveInputMode::TRAP_TRAJ);
  CHECK(cs_sent_at(3).id == f3.id);
  CHECK(memcmp(cs_sent_at(3).buf, f3.buf, 8) == 0);
  const auto f4 = ODrive::encode_set_state(HAND_AXIS, ODriveState::CLOSED_LOOP);
  CHECK(cs_sent_at(4).id == f4.id);
  CHECK(memcmp(cs_sent_at(4).buf, f4.buf, 8) == 0);
}

TEST_CASE("activate COMMAND parks the hand at HAND_ACTIVATE_POSITION_REV") {
  full_reset(HAND_BIT);
  axes[HAND_AXIS].pos_rev = Homing::HAND_ABS_POS_REV;
  REQUIRE(activate_request(HAND_AXIS) == JbUdp::RpcStatus::OK);
  cs_clear_sent();
  run_to_monitor(1);

  REQUIRE(cs_sent_count() == 6);      // 5 preamble + 1 target
  const auto tgt = ODrive::encode_leg_setpoint(
      HAND_AXIS, JBOp::HAND_ACTIVATE_POSITION_REV, 0.0f, 0.0f);
  CHECK(cs_sent_at(5).id == tgt.id);
  CHECK(memcmp(cs_sent_at(5).buf, tgt.buf, 8) == 0);
}

TEST_CASE("activate ends the hand in POSITION/PASSTHROUGH — the streamed lane's mode") {
  full_reset(HAND_BIT);
  axes[HAND_AXIS].pos_rev = Homing::HAND_ABS_POS_REV;
  REQUIRE(activate_request(HAND_AXIS) == JbUdp::RpcStatus::OK);
  run_to_monitor(1);
  REQUIRE(activate_active());                       // MONITOR: not there yet

  axes[HAND_AXIS].pos_rev = JBOp::HAND_ACTIVATE_POSITION_REV;   // arrived + settled
  axes[HAND_AXIS].vel_rps = 0.0f;
  cs_clear_sent();
  activate_step();

  CHECK_FALSE(activate_active());
  CHECK(activate_result(HAND_AXIS) == ACTIVATE_OK);
  REQUIRE(cs_sent_count() == 1);                    // the handover frame, nothing else
  const auto pt = ODrive::encode_set_controller_mode(
      HAND_AXIS, ODriveControlMode::POSITION, ODriveInputMode::PASSTHROUGH);
  CHECK(cs_sent_at(0).id == pt.id);
  CHECK(memcmp(cs_sent_at(0).buf, pt.buf, 8) == 0);
  CHECK(axes[HAND_AXIS].input_mode == (uint8_t)ODriveInputMode::PASSTHROUGH);
}

TEST_CASE("a failed hand hand-off FAILS the activate and IDLEs the hand") {
  full_reset(HAND_BIT);
  axes[HAND_AXIS].pos_rev = Homing::HAND_ABS_POS_REV;
  REQUIRE(activate_request(HAND_AXIS) == JbUdp::RpcStatus::OK);
  run_to_monitor(1);
  axes[HAND_AXIS].pos_rev = JBOp::HAND_ACTIVATE_POSITION_REV;
  axes[HAND_AXIS].vel_rps = 0.0f;

  cs_set_send_fail_index(0);          // the hand-off mode frame cannot go out
  activate_step();
  cs_set_send_fail_index(-1);

  CHECK_FALSE(activate_active());
  CHECK(activate_result(HAND_AXIS) == ACTIVATE_FAILED);   // never a quiet OK
}

TEST_CASE("the legs' activate is unchanged when the hand rides along") {
  full_reset((uint8_t)(0x01 | HAND_BIT));    // leg 0 + hand
  axes[0].pos_rev = -0.10f;
  axes[HAND_AXIS].pos_rev = Homing::HAND_ABS_POS_REV;
  REQUIRE(activate_request(JbUdp::RpcArgs::AXIS_ALL) == JbUdp::RpcStatus::OK);
  cs_clear_sent();
  run_to_monitor(2);                         // one SETUP tick per present axis

  // FW 57 U3: 3 (Leg) + 5 (Hand, unchanged TRAP_TRAJ) preamble frames, then in the
  // one COMMAND tick the Hand's target frame and the Leg's lane goal.
  REQUIRE(cs_sent_count() == 9);
  CHECK(goal_posted(0, JBOp::ACTIVATE_POSITION_REVS[0]));
  const auto hand_tgt = ODrive::encode_hand_park(JBOp::HAND_ACTIVATE_POSITION_REV);
  CHECK(cs_sent_at(8).id == hand_tgt.id);
  CHECK(memcmp(cs_sent_at(8).buf, hand_tgt.buf, 8) == 0);
}

TEST_CASE("an abort with the hand targeted leaves the HAND in IDLE too") {
  full_reset((uint8_t)(0x01 | HAND_BIT));
  REQUIRE(activate_request(JbUdp::RpcArgs::AXIS_ALL) == JbUdp::RpcStatus::OK);
  activate_step();
  cs_set_guard_estop(true);                  // E-STOP mid-ladder
  cs_clear_sent();
  activate_step();

  // FW 53: the Hand is IDLE'd in the abort tick; leg 0 waits for its CL confirmation.
  CHECK(activate_active());
  CHECK(activate_result(HAND_AXIS) == ACTIVATE_FAILED);
  const auto idle = ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE);
  bool saw_hand_idle = false;
  for (size_t i = 0; i < cs_sent_count(); ++i)
    if (cs_sent_at(i).id == idle.id && memcmp(cs_sent_at(i).buf, idle.buf, 8) == 0)
      saw_hand_idle = true;
  CHECK(saw_hand_idle);
}

// ── HAND_MOVE_TO (FW 26): ACTIVATE's axis-6 ladder with a caller target ────────
//  The contract (leg_activate.h): axis 6 only; finite target in
//  [0, HAND_MOTOR_MAX_POSITION]; 0 < vel <= GENTLE_MOVE_VEL_LIMIT_RPS; ACTIVATE's
//  gates; the caller's cruise on the traj vel limit; 10 s timeout -> IDLE +
//  ERR_TIMEOUT; arrival -> the PASSTHROUGH hand-off + OK ARRIVED; exactly one
//  deferred reply per accepted request; a second request retargets (SUPERSEDED).
static int drain_replies(HandMoveReply* out, int cap) {
  int n = 0; HandMoveReply r;
  while (hand_move_pop_reply(r)) { if (n < cap) out[n] = r; ++n; }
  return n;
}
static bool sent_frame(const ODrive::CanFrame& f) {
  for (size_t i = 0; i < cs_sent_count(); ++i)
    if (cs_sent_at(i).id == f.id && memcmp(cs_sent_at(i).buf, f.buf, 8) == 0) return true;
  return false;
}
static constexpr float HM_V = 2.0f;

TEST_CASE("hand_move_request refuses every out-of-contract argument (ERR_BAD_ARGS, nothing latched)") {
  full_reset((uint8_t)(0x3F | HAND_BIT));
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  for (uint8_t leg = 0; leg < NUM_LEGS; ++leg)                         // legs refused
    CHECK(hand_move_request(leg, 1.0f, HM_V, 1) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(hand_move_request(JbUdp::RpcArgs::AXIS_ALL, 1.0f, HM_V, 1) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(hand_move_request(HAND_AXIS, -0.001f, HM_V, 1) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(hand_move_request(HAND_AXIS, HAND_MOTOR_MAX_POSITION + 0.001f, HM_V, 1) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(hand_move_request(HAND_AXIS, nan, HM_V, 1) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(hand_move_request(HAND_AXIS, inf, HM_V, 1) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(hand_move_request(HAND_AXIS, 1.0f, 0.0f, 1) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(hand_move_request(HAND_AXIS, 1.0f, -1.0f, 1) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(hand_move_request(HAND_AXIS, 1.0f, nan, 1) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(hand_move_request(HAND_AXIS, 1.0f, JBOp::GENTLE_MOVE_VEL_LIMIT_RPS + 0.01f, 1) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK_FALSE(hand_move_active());
  CHECK_FALSE(activate_active());
  // The closed bounds are admissible.
  CHECK(hand_move_request(HAND_AXIS, 0.0f, JBOp::GENTLE_MOVE_VEL_LIMIT_RPS, 1) == JbUdp::RpcStatus::OK);
  full_reset((uint8_t)(0x3F | HAND_BIT));
  CHECK(hand_move_request(HAND_AXIS, HAND_MOTOR_MAX_POSITION, HM_V, 1) == JbUdp::RpcStatus::OK);
  full_reset(0x3F);                                                     // hand absent
  CHECK(hand_move_request(HAND_AXIS, 1.0f, HM_V, 1) == JbUdp::RpcStatus::ERR_BAD_ARGS);
}

TEST_CASE("hand_move_request carries ACTIVATE's gates: latch/bus -> ERR_BUS_DOWN, stream/siblings -> ERR_REJECTED") {
  full_reset(HAND_BIT); cs_set_guard_estop(true);               // the latched E-STOP
  CHECK(hand_move_request(HAND_AXIS, 1.0f, HM_V, 1) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  full_reset(HAND_BIT); cs_set_can_bus_down(true);
  CHECK(hand_move_request(HAND_AXIS, 1.0f, HM_V, 1) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  full_reset(HAND_BIT); cs_set_jugglebot_health(JbUdp::BusHealth::BUS_OFF);
  CHECK(hand_move_request(HAND_AXIS, 1.0f, HM_V, 1) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  full_reset(HAND_BIT); cs_set_mpc_active(true);                 // stream live
  CHECK(hand_move_request(HAND_AXIS, 1.0f, HM_V, 1) == JbUdp::RpcStatus::ERR_REJECTED);
  full_reset(HAND_BIT); g_sib_homing = true;
  CHECK(hand_move_request(HAND_AXIS, 1.0f, HM_V, 1) == JbUdp::RpcStatus::ERR_REJECTED);
  full_reset(HAND_BIT); g_sib_deactivate = true;
  CHECK(hand_move_request(HAND_AXIS, 1.0f, HM_V, 1) == JbUdp::RpcStatus::ERR_REJECTED);
  full_reset(HAND_BIT); cs_set_stow_pending(true);
  CHECK(hand_move_request(HAND_AXIS, 1.0f, HM_V, 1) == JbUdp::RpcStatus::ERR_REJECTED);
  full_reset(HAND_BIT); axes[HAND_AXIS].active_errors = 0x1;
  CHECK(hand_move_request(HAND_AXIS, 1.0f, HM_V, 1) == JbUdp::RpcStatus::ERR_REJECTED);
  CHECK(cs_sent_count() == 0);                                   // refusals send nothing
  CHECK_FALSE(hand_move_active());
  // ACTIVATE and HAND_MOVE_TO exclude each other both ways.
  full_reset((uint8_t)(0x01 | HAND_BIT));
  REQUIRE(activate_request(0) == JbUdp::RpcStatus::OK);
  CHECK(hand_move_request(HAND_AXIS, 1.0f, HM_V, 1) == JbUdp::RpcStatus::ERR_REJECTED);
  full_reset((uint8_t)(0x01 | HAND_BIT));
  REQUIRE(hand_move_request(HAND_AXIS, 1.0f, HM_V, 1) == JbUdp::RpcStatus::OK);
  CHECK(activate_request(0) == JbUdp::RpcStatus::ERR_REJECTED);
  CHECK(activate_active());                    // holds HOME/DEACTIVATE + the coldstart interlock off
  CHECK(hand_move_request(HAND_AXIS, 2.0f, HM_V, 2) == JbUdp::RpcStatus::ERR_REJECTED);  // one latch at a time
}

TEST_CASE("HAND_MOVE_TO runs the hand ladder with the caller's target + cruise and replies ARRIVED after the hand-off") {
  full_reset((uint8_t)(0x3F | HAND_BIT));
  axes[HAND_AXIS].pos_rev = 1.20f;             // stalled mid-stroke
  REQUIRE(hand_move_request(HAND_AXIS, 2.20f, HM_V, 0x4242) == JbUdp::RpcStatus::OK);
  activate_step();                             // consume + SETUP the hand (one axis)
  // Only the hand is configured: seed at the MEASURED position, the caller's cruise.
  REQUIRE(cs_sent_count() == 5);
  for (size_t i = 0; i < cs_sent_count(); ++i)
    CHECK((cs_sent_at(i).id >> 5) == HAND_AXIS);                // no leg frame, ever
  CHECK(sent_frame(ODrive::encode_set_input_pos(HAND_AXIS, ODrive::leg_sign(HAND_AXIS, 1.20f), 0, 0)));
  CHECK(sent_frame(ODrive::encode_set_traj_vel_limit(HAND_AXIS, HM_V)));
  CHECK(sent_frame(ODrive::encode_set_controller_mode(HAND_AXIS, ODriveControlMode::POSITION, ODriveInputMode::TRAP_TRAJ)));
  activate_step();                             // -> COMMAND
  cs_advance(20000); cs_clear_sent();
  activate_step();                             // COMMAND
  REQUIRE(cs_sent_count() == 1);
  CHECK(sent_frame(ODrive::encode_leg_setpoint(HAND_AXIS, 2.20f, 0.0f, 0.0f)));
  HandMoveReply r[4];
  CHECK(drain_replies(r, 4) == 0);             // not arrived: no reply yet
  activate_step();                             // MONITOR, still at 1.20
  CHECK(drain_replies(r, 4) == 0);
  axes[HAND_AXIS].pos_rev = 2.205f; axes[HAND_AXIS].vel_rps = 0.02f;  // arrived + settled
  cs_clear_sent();
  activate_step();
  CHECK(sent_frame(ODrive::encode_set_controller_mode(HAND_AXIS, ODriveControlMode::POSITION, ODriveInputMode::PASSTHROUGH)));
  CHECK_FALSE(hand_move_active());
  CHECK_FALSE(activate_active());
  CHECK(activate_result(HAND_AXIS) == ACTIVATE_OK);
  REQUIRE(drain_replies(r, 4) == 1);
  CHECK(r[0].req_id == 0x4242);
  CHECK(r[0].status == JbUdp::RpcStatus::OK);
  CHECK(r[0].result.outcome == HAND_MOVE_ARRIVED);
  CHECK(r[0].result.pos_rev == doctest::Approx(2.205f));
  CHECK(r[0].result.target_rev == doctest::Approx(2.20f));
  CHECK(r[0].result.elapsed_ms >= 20);
}

TEST_CASE("HAND_MOVE_TO never touches the current limit (no SET_VEL_CURR_LIMITS frame)") {
  full_reset(HAND_BIT);
  REQUIRE(hand_move_request(HAND_AXIS, 1.0f, HM_V, 1) == JbUdp::RpcStatus::OK);
  run_to_monitor(1);
  axes[HAND_AXIS].pos_rev = 1.0f;
  activate_step();
  const uint32_t limits_id = ODrive::encode_set_vel_curr_limits(HAND_AXIS, 1.0f, 1.0f).id;
  for (size_t i = 0; i < cs_sent_count(); ++i) CHECK(cs_sent_at(i).id != limits_id);
}

TEST_CASE("HAND_MOVE_TO times out after GENTLE_MOVE_TIMEOUT_S: hand IDLE + ERR_TIMEOUT, exactly one reply") {
  full_reset(HAND_BIT);
  REQUIRE(hand_move_request(HAND_AXIS, 3.0f, HM_V, 9) == JbUdp::RpcStatus::OK);
  run_to_monitor(1);                           // never arrives (pos stays 0)
  cs_clear_sent();
  cs_advance((uint64_t)(JBOp::GENTLE_MOVE_TIMEOUT_S * 1.0e6f) + 1000);
  activate_step();
  CHECK(sent_frame(ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE)));
  CHECK_FALSE(hand_move_active());
  CHECK(activate_result(HAND_AXIS) == ACTIVATE_FAILED);
  HandMoveReply r[4];
  REQUIRE(drain_replies(r, 4) == 1);
  CHECK(r[0].req_id == 9);
  CHECK(r[0].status == JbUdp::RpcStatus::ERR_TIMEOUT);
  CHECK(r[0].result.outcome == HAND_MOVE_TIMEOUT);
  activate_step();
  CHECK(drain_replies(r, 4) == 0);
}

TEST_CASE("HAND_MOVE_TO aborts to IDLE with ERR_BUS_DOWN when the guard latches mid-move") {
  full_reset(HAND_BIT);
  REQUIRE(hand_move_request(HAND_AXIS, 3.0f, HM_V, 5) == JbUdp::RpcStatus::OK);
  run_to_monitor(1);
  cs_set_guard_estop(true); cs_clear_sent();
  activate_step();
  CHECK(sent_frame(ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE)));
  HandMoveReply r[4];
  REQUIRE(drain_replies(r, 4) == 1);
  CHECK(r[0].status == JbUdp::RpcStatus::ERR_BUS_DOWN);
  CHECK(r[0].result.outcome == HAND_MOVE_ABORTED);
}

TEST_CASE("a second HAND_MOVE_TO retargets in flight: old answered SUPERSEDED, new cruise + target sent, fresh timeout") {
  full_reset(HAND_BIT);
  axes[HAND_AXIS].pos_rev = 2.0f;
  REQUIRE(hand_move_request(HAND_AXIS, 0.0f, HM_V, 100) == JbUdp::RpcStatus::OK);   // lower
  run_to_monitor(1);
  cs_advance((uint64_t)(JBOp::GENTLE_MOVE_TIMEOUT_S * 1.0e6f) - 500000);  // stalled, near timeout
  activate_step();
  REQUIRE(hand_move_request(HAND_AXIS, 4.5f, 1.0f, 101) == JbUdp::RpcStatus::OK);     // raise again
  cs_clear_sent();
  activate_step();
  CHECK(sent_frame(ODrive::encode_set_traj_vel_limit(HAND_AXIS, 1.0f)));
  CHECK(sent_frame(ODrive::encode_leg_setpoint(HAND_AXIS, 4.5f, 0.0f, 0.0f)));
  CHECK_FALSE(sent_frame(ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE)));
  HandMoveReply r[4];
  REQUIRE(drain_replies(r, 4) == 1);
  CHECK(r[0].req_id == 100);
  CHECK(r[0].status == JbUdp::RpcStatus::OK);
  CHECK(r[0].result.outcome == HAND_MOVE_SUPERSEDED);
  CHECK(r[0].result.target_rev == doctest::Approx(0.0f));
  // The old deadline passes without an IDLE: the retarget restarted the clock.
  cs_advance(1000000); cs_clear_sent();
  activate_step();
  CHECK(hand_move_active());
  CHECK_FALSE(sent_frame(ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE)));
  axes[HAND_AXIS].pos_rev = 4.5f; axes[HAND_AXIS].vel_rps = 0.0f;
  activate_step();
  REQUIRE(drain_replies(r, 4) == 1);
  CHECK(r[0].req_id == 101);
  CHECK(r[0].result.outcome == HAND_MOVE_ARRIVED);
}

// ── FW 36 hand stall guard (BUG-56) ───────────────────────────────────────────
//  Owner rule: no motion with high current for >= 300 ms aborts the move. The
//  2026-11-02 incident: ACTIVATE parked the hand into its stop (zero lost to an
//  ODrive GUI save) and the position loop held ~70 A for 5.5 s to MOTOR_OVER_TEMP.
//  activate_step runs at HOMING_RATE_HZ, so the tests tick it every 10 ms.
static constexpr uint64_t TICK_US = 1000000ull / HOMING_RATE_HZ;   // 10 ms
static void tick_for(uint64_t us) {
  for (uint64_t t = 0; t < us; t += TICK_US) { cs_advance(TICK_US); activate_step(); }
}
// The incident's stalled state: well past the current threshold, not moving.
static void hand_pinned() {
  axes[HAND_AXIS].iq_measured = -(HAND_STALL_IQ_A + 20.0f);   // sign-agnostic
  axes[HAND_AXIS].vel_rps     = 0.3f * HAND_STALL_VEL_RPS;
}

TEST_CASE("stall guard: a HAND_MOVE_TO pinned at high current is IDLEd at 300 ms and answered STALLED") {
  full_reset(HAND_BIT);
  axes[HAND_AXIS].pos_rev = 0.49f;
  REQUIRE(hand_move_request(HAND_AXIS, 0.0f, JBOp::GENTLE_MOVE_VEL_LIMIT_RPS, 77) == JbUdp::RpcStatus::OK);
  run_to_monitor(1);
  axes[HAND_AXIS].pos_rev = 0.22f;             // on the stop, 0.22 rev short
  hand_pinned();
  activate_step();                             // first stalled tick opens the window
  cs_clear_sent();
  tick_for(HAND_STALL_HOLD_US - TICK_US);      // 290 ms in: not yet
  CHECK(hand_move_active());
  CHECK_FALSE(sent_frame(ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE)));
  HandMoveReply r[4];
  CHECK(drain_replies(r, 4) == 0);
  tick_for(TICK_US);                           // 300 ms: the guard fires
  CHECK(sent_frame(ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE)));
  CHECK_FALSE(hand_move_active());
  CHECK_FALSE(activate_active());              // HOME / DEACTIVATE are free again
  CHECK(activate_result(HAND_AXIS) == ACTIVATE_FAILED);
  CHECK(activate_stalled(HAND_AXIS));
  REQUIRE(drain_replies(r, 4) == 1);           // exactly one, named reply
  CHECK(r[0].req_id == 77);
  CHECK(r[0].status == JbUdp::RpcStatus::ERR_REJECTED);
  CHECK(r[0].result.outcome == HAND_MOVE_STALLED);
  CHECK(r[0].result.pos_rev == doctest::Approx(0.22f));
  cs_clear_sent();
  tick_for(10 * TICK_US);                      // over: nothing more is sent
  CHECK(cs_sent_count() == 0);
  CHECK(drain_replies(r, 4) == 0);
}

TEST_CASE("stall guard: a hand MOVING under high current is never aborted") {
  full_reset(HAND_BIT);
  REQUIRE(hand_move_request(HAND_AXIS, 9.0f, JBOp::GENTLE_MOVE_VEL_LIMIT_RPS, 3) == JbUdp::RpcStatus::OK);
  run_to_monitor(1);
  axes[HAND_AXIS].iq_measured = HAND_STALL_IQ_A + 20.0f;
  axes[HAND_AXIS].vel_rps = 2.0f * HAND_STALL_VEL_RPS;          // moving
  tick_for(3 * HAND_STALL_HOLD_US);
  CHECK(hand_move_active());
  CHECK_FALSE(activate_stalled(HAND_AXIS));
  CHECK_FALSE(sent_frame(ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE)));
  // ...and a hand standing still at a modest current is not a stall either.
  axes[HAND_AXIS].vel_rps = 0.0f;
  axes[HAND_AXIS].iq_measured = 0.9f * HAND_STALL_IQ_A;
  tick_for(3 * HAND_STALL_HOLD_US);
  CHECK(hand_move_active());
  CHECK_FALSE(activate_stalled(HAND_AXIS));
}

TEST_CASE("stall guard: stalls shorter than 300 ms never abort, and any break restarts the window") {
  full_reset(HAND_BIT);
  REQUIRE(hand_move_request(HAND_AXIS, 5.0f, JBOp::GENTLE_MOVE_VEL_LIMIT_RPS, 4) == JbUdp::RpcStatus::OK);
  run_to_monitor(1);
  for (int k = 0; k < 5; ++k) {
    hand_pinned();
    tick_for(HAND_STALL_HOLD_US - 2 * TICK_US);   // 280 ms of stall...
    axes[HAND_AXIS].iq_measured = 2.0f;           // ...one quiet tick
    tick_for(TICK_US);
  }
  CHECK(hand_move_active());
  CHECK_FALSE(activate_stalled(HAND_AXIS));
  // A NaN current never reads as a stall.
  axes[HAND_AXIS].iq_measured = std::numeric_limits<float>::quiet_NaN();
  axes[HAND_AXIS].vel_rps = 0.0f;
  tick_for(2 * HAND_STALL_HOLD_US);
  CHECK(hand_move_active());
}

TEST_CASE("stall guard: a healthy ACTIVATE park completes and leaves no stall record") {
  full_reset(HAND_BIT);
  axes[HAND_AXIS].pos_rev = Homing::HAND_ABS_POS_REV;
  REQUIRE(activate_request(HAND_AXIS) == JbUdp::RpcStatus::OK);
  run_to_monitor(1);
  // The 2026-11-01 levelling: <= 5 A moving, 1.5 A holding.
  axes[HAND_AXIS].iq_measured = 5.0f; axes[HAND_AXIS].vel_rps = 0.05f;   // starting off
  tick_for(HAND_STALL_HOLD_US);
  axes[HAND_AXIS].vel_rps = JBOp::GENTLE_MOVE_VEL_LIMIT_RPS;
  tick_for(TICK_US);
  axes[HAND_AXIS].pos_rev = JBOp::HAND_ACTIVATE_POSITION_REV;
  axes[HAND_AXIS].vel_rps = 0.0f; axes[HAND_AXIS].iq_measured = HandEnv::GRAVITY_HOLD_CURRENT_A;
  tick_for(TICK_US);
  CHECK_FALSE(activate_active());
  CHECK(activate_result(HAND_AXIS) == ACTIVATE_OK);
  CHECK_FALSE(activate_stalled(HAND_AXIS));
}

TEST_CASE("stall guard: an ACTIVATE AXIS_ALL IDLEs only the stalled hand; the legs finish") {
  full_reset((uint8_t)(0x3F | HAND_BIT));
  axes[HAND_AXIS].pos_rev = 0.49f;
  REQUIRE(activate_request(JbUdp::RpcArgs::AXIS_ALL) == JbUdp::RpcStatus::OK);
  run_to_monitor(7);
  hand_pinned();
  axes[HAND_AXIS].pos_rev = 0.22f;
  cs_clear_sent();
  tick_for(HAND_STALL_HOLD_US + TICK_US);
  CHECK(sent_frame(ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE)));
  for (uint8_t leg = 0; leg < NUM_LEGS; ++leg)               // the Platform is NOT dropped
    CHECK_FALSE(sent_frame(ODrive::encode_set_state(leg, ODriveState::IDLE)));
  CHECK(activate_active());                                  // the legs are still rising
  CHECK(activate_result(HAND_AXIS) == ACTIVATE_FAILED);
  CHECK(activate_stalled(HAND_AXIS));
  for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) {
    axes[leg].pos_rev = JBOp::ACTIVATE_POSITION_REVS[leg];
    axes[leg].vel_rps = 0.0f;
  }
  cs_clear_sent();
  tick_for(TICK_US);
  CHECK_FALSE(activate_active());
  for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) CHECK(activate_result(leg) == ACTIVATE_OK);
  CHECK(activate_result(HAND_AXIS) == ACTIVATE_FAILED);      // no PASSTHROUGH hand-off for an IDLE hand
  CHECK_FALSE(sent_frame(ODrive::encode_set_controller_mode(
      HAND_AXIS, ODriveControlMode::POSITION, ODriveInputMode::PASSTHROUGH)));
  // The sticky record clears when the next ladder that targets the hand starts.
  axes[HAND_AXIS].iq_measured = 0.0f;
  REQUIRE(hand_move_request(HAND_AXIS, 1.0f, HM_V, 8) == JbUdp::RpcStatus::OK);
  activate_step();
  CHECK_FALSE(activate_stalled(HAND_AXIS));
}

TEST_CASE("stall guard: a refused IDLE frame is re-sent on the next tick") {
  full_reset(HAND_BIT);
  REQUIRE(hand_move_request(HAND_AXIS, 3.0f, HM_V, 6) == JbUdp::RpcStatus::OK);
  run_to_monitor(1);
  hand_pinned();
  tick_for(HAND_STALL_HOLD_US);                // window open, one tick short of firing
  cs_clear_sent();
  cs_set_send_fail_index(0);                   // the guard's IDLE is refused
  tick_for(TICK_US);
  CHECK(hand_move_active());                   // still targeted, still guarded
  cs_clear_sent();
  tick_for(TICK_US);
  CHECK(sent_frame(ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE)));
  CHECK_FALSE(hand_move_active());
  HandMoveReply r[4];
  REQUIRE(drain_replies(r, 4) == 1);
  CHECK(r[0].result.outcome == HAND_MOVE_STALLED);
}

// ── FW 48 Hand lane stall guard (BUG-123) ────────────────────────────────────
//  Owner decision 2026-11-20: 40 A / 1 rev/s / 150 ms, then IDLE, whenever the
//  ladder does not own the Hand. The 2026-11-20 incident: the Hand stalled on its
//  top stop on the streamed lane, MAX_DEVIATION latched (a latch only freezes the
//  output) and the drive pushed 68-70 A for 4.4 s. The guard counts its window on
//  Get_Iq sample STAMPS; each lane_sample() below is one received sample (iq and
//  encoder stamped together, as the 9 ms Hand messages arrive) and one tick.
static constexpr uint64_t SAMPLE_US = 10000;   // one sample per tick (the Hand sends every 9 ms)
static void lane_sample(float iq, float vel, uint64_t dt_us = SAMPLE_US) {
  cs_advance(dt_us);
  axes[HAND_AXIS].iq_measured = iq;
  axes[HAND_AXIS].vel_rps = vel;
  axes[HAND_AXIS].iq_timestamp_us = micros64();
  axes[HAND_AXIS].pos_timestamp_us = micros64();
  activate_step();
}
// `n` samples spaced `dt` apart, the first `dt` after now.
static void lane_samples(int n, float iq, float vel, uint64_t dt_us = SAMPLE_US) {
  for (int k = 0; k < n; ++k) lane_sample(iq, vel, dt_us);
}
static const ODrive::CanFrame HAND_IDLE = ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE);
static size_t idle_count() {
  size_t n = 0;
  for (size_t i = 0; i < cs_sent_count(); ++i) {
    const CsSentFrame& f = cs_sent_at(i);
    if (f.id == HAND_IDLE.id && f.len == HAND_IDLE.len && memcmp(f.buf, HAND_IDLE.buf, 8) == 0) ++n;
  }
  return n;
}
static constexpr float STALL_A = -70.0f;   // the incident's current (sign-agnostic)
static constexpr float STILL_RPS = 0.2f;

TEST_CASE("lane stall guard: 150 ms of 40 A without motion on the streamed lane IDLEs the Hand and latches HAND_STALL") {
  full_reset(HAND_BIT);
  cs_clear_sent();
  lane_sample(STALL_A, STILL_RPS);              // t0: the window opens
  lane_samples(14, STALL_A, STILL_RPS);         // 140 ms of stamps
  CHECK(idle_count() == 0);
  CHECK(cs_hand_stall_notified() == 0);
  CHECK_FALSE(hand_lane_stalled(HAND_AXIS));
  lane_sample(STALL_A, STILL_RPS);              // 150 ms: trip
  CHECK(idle_count() == 1);
  CHECK(cs_hand_stall_notified() == 1);
  CHECK(hand_lane_stalled(HAND_AXIS));
  for (uint8_t leg = 0; leg < NUM_LEGS; ++leg)   // the Legs are never IDLEd here
    CHECK_FALSE(hand_lane_stalled(leg));
  CHECK_FALSE(activate_active());               // the guard is not a ladder op
}

TEST_CASE("lane stall guard: the boundaries (149 ms, 39.9 A, 1.01 rev/s) never trip; 40 A and 1 rev/s exactly do") {
  SUBCASE("149 ms") {
    full_reset(HAND_BIT); cs_clear_sent();
    lane_sample(STALL_A, STILL_RPS);
    lane_samples(14, STALL_A, STILL_RPS);       // 140 ms
    lane_sample(STALL_A, STILL_RPS, 9000);      // 149 ms
    CHECK(idle_count() == 0);
    CHECK(cs_hand_stall_notified() == 0);
    lane_sample(STALL_A, STILL_RPS, 1000);      // 150 ms
    CHECK(idle_count() == 1);
  }
  SUBCASE("39.9 A for a second") {
    full_reset(HAND_BIT); cs_clear_sent();
    lane_samples(100, 39.9f, 0.0f);
    CHECK(idle_count() == 0);
    CHECK(cs_hand_stall_notified() == 0);
  }
  SUBCASE("1.01 rev/s for a second") {
    full_reset(HAND_BIT); cs_clear_sent();
    lane_samples(100, STALL_A, -1.01f);
    CHECK(idle_count() == 0);
  }
  SUBCASE("exactly 40 A at exactly 1 rev/s") {
    full_reset(HAND_BIT); cs_clear_sent();
    lane_samples(16, HAND_LANE_STALL_IQ_A, HAND_LANE_STALL_VEL_RPS);
    CHECK(idle_count() == 1);
  }
  SUBCASE("a NaN current never reads as a stall") {
    full_reset(HAND_BIT); cs_clear_sent();
    lane_samples(100, std::numeric_limits<float>::quiet_NaN(), 0.0f);
    CHECK(idle_count() == 0);
  }
}

TEST_CASE("lane stall guard: an interrupted condition restarts the window; the 2026-11-20 pinch (72 A, 90 ms) does not trip") {
  SUBCASE("one sample below the current restarts it") {
    full_reset(HAND_BIT); cs_clear_sent();
    for (int k = 0; k < 6; ++k) {
      lane_samples(14, STALL_A, STILL_RPS);     // 130 ms of stall from its first sample
      lane_sample(5.0f, STILL_RPS);             // one quiet sample
    }
    CHECK(idle_count() == 0);
  }
  SUBCASE("one moving sample restarts it (the Throw's bottom reversal)") {
    full_reset(HAND_BIT); cs_clear_sent();
    for (int k = 0; k < 6; ++k) {
      lane_samples(14, 48.0f, 0.0f);
      lane_sample(48.0f, 30.0f);
    }
    CHECK(idle_count() == 0);
  }
  SUBCASE("a trapped-Ball pinch: 72.3 A for 90 ms, then relief") {
    full_reset(HAND_BIT); cs_clear_sent();
    lane_samples(10, 72.3f, 0.0f);              // 90 ms of stamps from the first
    lane_samples(100, 4.0f, 0.0f);
    CHECK(idle_count() == 0);
    CHECK(cs_hand_stall_notified() == 0);
  }
}

TEST_CASE("lane stall guard: stale or missing samples never trip, and a sample hole restarts the window") {
  SUBCASE("ticks without a new sample neither advance nor trip") {
    full_reset(HAND_BIT); cs_clear_sent();
    lane_sample(STALL_A, STILL_RPS);
    tick_for(1000000);                          // a second of ticks, the stamp frozen
    CHECK(idle_count() == 0);
    CHECK(cs_hand_stall_notified() == 0);
  }
  SUBCASE("a velocity older than the gap bound is unknown, not still") {
    full_reset(HAND_BIT); cs_clear_sent();
    for (int k = 0; k < 100; ++k) {
      cs_advance(SAMPLE_US);
      axes[HAND_AXIS].iq_measured = STALL_A;
      axes[HAND_AXIS].vel_rps = 0.0f;
      axes[HAND_AXIS].iq_timestamp_us = micros64();
      axes[HAND_AXIS].pos_timestamp_us = 1;     // the encoder stopped long ago
      activate_step();
    }
    CHECK(idle_count() == 0);
  }
  SUBCASE("a hole over 50 ms restarts the window at the next sample") {
    full_reset(HAND_BIT); cs_clear_sent();
    lane_samples(11, STALL_A, STILL_RPS);       // 0..100 ms
    lane_sample(STALL_A, STILL_RPS, 60000);     // 160 ms after the first, across a 60 ms hole
    CHECK(idle_count() == 0);
    lane_samples(14, STALL_A, STILL_RPS);       // 140 ms after the restart
    CHECK(idle_count() == 0);
    lane_sample(STALL_A, STILL_RPS);            // 150 ms after the restart
    CHECK(idle_count() == 1);
  }
  SUBCASE("a 40 ms hole does not restart it") {
    full_reset(HAND_BIT); cs_clear_sent();
    lane_samples(8, STALL_A, STILL_RPS);        // 0..70 ms
    lane_sample(STALL_A, STILL_RPS, 40000);     // 110 ms
    lane_samples(3, STALL_A, STILL_RPS);        // 140 ms
    CHECK(idle_count() == 0);
    lane_sample(STALL_A, STILL_RPS);            // 150 ms
    CHECK(idle_count() == 1);
  }
}

TEST_CASE("lane stall guard: armed during a latched hold (guard E-STOP), trips the same") {
  full_reset(HAND_BIT);
  cs_set_guard_estop(true);                     // MAX_DEVIATION latched: output frozen
  cs_clear_sent();
  lane_samples(16, STALL_A, STILL_RPS);
  CHECK(idle_count() == 1);
  CHECK(cs_hand_stall_notified() == 1);
}

TEST_CASE("lane stall guard: the action is one IDLE plus the latch; nothing re-arms the Hand") {
  full_reset(HAND_BIT);
  cs_clear_sent();
  lane_samples(16, STALL_A, STILL_RPS);
  REQUIRE(idle_count() == 1);
  // The drive obeyed: current gone, Hand on the bottom stop. A second of samples
  // and ticks sends nothing at all: no CLOSED_LOOP, no mode, no setpoint.
  cs_clear_sent();
  lane_samples(100, 0.0f, 0.0f);
  CHECK(cs_sent_count() == 0);
  CHECK(hand_lane_stalled(HAND_AXIS));          // sticky
  // Under the latch the fault machine raises guard ESTOP; the ladder refuses to
  // re-energise the Hand until the operator clears.
  cs_set_guard_estop(true);
  CHECK(activate_request(HAND_AXIS) != JbUdp::RpcStatus::OK);
  CHECK(hand_move_request(HAND_AXIS, 1.0f, HM_V, 9) != JbUdp::RpcStatus::OK);
  CHECK(cs_sent_count() == 0);
}

TEST_CASE("lane stall guard: a refused IDLE is re-sent every tick until queued") {
  full_reset(HAND_BIT);
  lane_samples(15, STALL_A, STILL_RPS);         // one sample short
  cs_clear_sent();
  cs_set_send_fail_index(0);                    // the trip's IDLE is refused
  lane_sample(STALL_A, STILL_RPS);
  CHECK(cs_hand_stall_notified() == 1);         // latched anyway: the Legs hold
  CHECK(idle_count() == 0);
  tick_for(TICK_US);
  CHECK(idle_count() == 1);
  tick_for(10 * TICK_US);
  CHECK(idle_count() == 1);                     // and only once
}

TEST_CASE("lane stall guard: the ladder keeps its own guard; the sticky record clears on the next ladder") {
  full_reset(HAND_BIT);
  axes[HAND_AXIS].pos_rev = 0.49f;
  REQUIRE(hand_move_request(HAND_AXIS, 0.0f, JBOp::GENTLE_MOVE_VEL_LIMIT_RPS, 41) == JbUdp::RpcStatus::OK);
  run_to_monitor(1);
  cs_clear_sent();
  // 45 A, still: 150 ms is the lane guard's number, not the ladder's.
  lane_samples(16, -(HAND_STALL_IQ_A + 20.0f), 0.3f * HAND_STALL_VEL_RPS);
  CHECK(idle_count() == 0);
  CHECK(cs_hand_stall_notified() == 0);
  CHECK(hand_move_active());
  lane_samples(15, -(HAND_STALL_IQ_A + 20.0f), 0.3f * HAND_STALL_VEL_RPS);   // 300 ms: the ladder fires
  CHECK(idle_count() == 1);
  CHECK(activate_stalled(HAND_AXIS));
  CHECK_FALSE(hand_lane_stalled(HAND_AXIS));
  CHECK(cs_hand_stall_notified() == 0);
  // A lane trip later, then a fresh HAND_MOVE_TO (the operator's) clears bit3.
  full_reset(HAND_BIT);
  lane_samples(16, STALL_A, STILL_RPS);
  REQUIRE(hand_lane_stalled(HAND_AXIS));
  axes[HAND_AXIS].iq_measured = 0.0f;
  REQUIRE(hand_move_request(HAND_AXIS, 1.0f, HM_V, 42) == JbUdp::RpcStatus::OK);
  activate_step();
  CHECK_FALSE(hand_lane_stalled(HAND_AXIS));
}

// ── BUG-131 item 1 (FW 49): a lane trip's refused IDLE and the next ladder ────
//  s_lane_idle_pending used to clear only when its IDLE was finally queued, so a
//  flag that outlived the operator's clear made the next Hand ladder send a lane
//  IDLE after it had started (here: on the tick after its start, ahead of SETUP's
//  CLOSED_LOOP; a later acceptance lands mid-move). The rule (leg_activate.cpp
//  stall_reset_for_targets): a ladder that TARGETS the Hand drops the flag; the
//  retry keeps running across the latch clear itself (the IDLE may never have
//  reached a Hand still in CLOSED_LOOP against its stop), and a Legs-only ladder
//  does not drop it. Each tick's first TX attempt is the lane retry, so
//  refused_ticks() refuses exactly that frame.
static void refused_ticks(int n) {
  for (int k = 0; k < n; ++k) { cs_advance(TICK_US); cs_set_send_fail_index(0); activate_step(); }
}
static size_t frame_count(const ODrive::CanFrame& want) {
  size_t n = 0;
  for (size_t i = 0; i < cs_sent_count(); ++i) {
    const CsSentFrame& f = cs_sent_at(i);
    if (f.id == want.id && f.len == want.len && memcmp(f.buf, want.buf, 8) == 0) ++n;
  }
  return n;
}
// Leg 0 + the Hand present; a lane trip whose IDLE the bus refuses through the
// latch (guard ESTOP) and through the operator's clear.
static void trip_with_idle_refused() {
  full_reset((uint8_t)(0x01 | HAND_BIT));
  lane_samples(15, STALL_A, STILL_RPS);           // one sample short
  cs_clear_sent();
  cs_set_send_fail_index(0);
  lane_sample(STALL_A, STILL_RPS);                // trip: the latch is raised, the IDLE refused
  REQUIRE(cs_hand_stall_notified() == 1);
  axes[HAND_AXIS].iq_measured = 0.0f;
  cs_set_guard_estop(true);                       // the HAND_STALL latch holds guard ESTOP
  refused_ticks(20);
  cs_set_guard_estop(false);                      // the operator's CLEAR_ERRORS released it
  refused_ticks(5);                               // the retry is still refused
  REQUIRE(idle_count() == 0);
}

TEST_CASE("BUG-131: a Hand ladder drops a lane trip's refused IDLE; the clear alone and a Legs-only ladder do not") {
  const ODrive::CanFrame HAND_CL = ODrive::encode_set_state(HAND_AXIS, ODriveState::CLOSED_LOOP);
  SUBCASE("no ladder: the pending IDLE outlives the clear and goes out once, when the bus takes it") {
    trip_with_idle_refused();
    cs_set_send_fail_index(-1);
    tick_for(TICK_US);
    CHECK(idle_count() == 1);
    tick_for(20 * TICK_US);
    CHECK(idle_count() == 1);
  }
  SUBCASE("a HAND_MOVE_TO started on a refused tick: no lane IDLE once it owns the Hand") {
    trip_with_idle_refused();
    axes[HAND_AXIS].pos_rev = 0.49f;
    REQUIRE(hand_move_request(HAND_AXIS, 1.0f, HM_V, 51) == JbUdp::RpcStatus::OK);
    refused_ticks(1);                             // the start tick: the retry's last try is refused too
    REQUIRE(hand_move_active());
    cs_set_send_fail_index(-1);
    run_to_monitor(1);
    tick_for(10 * TICK_US);
    CHECK(idle_count() == 0);                     // no stray IDLE ahead of, or after, the ladder's CLOSED_LOOP
    CHECK(frame_count(HAND_CL) == 1);             // the ladder took the Hand over itself
    CHECK(hand_move_active());
  }
  SUBCASE("a Legs-only ACTIVATE does not own the Hand: the retry carries on") {
    trip_with_idle_refused();
    REQUIRE(activate_request(0) == JbUdp::RpcStatus::OK);
    refused_ticks(1);                             // the start tick (leg 0's SETUP goes out; the retry does not)
    REQUIRE(activate_active());
    cs_set_send_fail_index(-1);
    tick_for(TICK_US);
    CHECK(idle_count() == 1);
  }
}

// ── BUG-131 item 2 (FW 49): the lane guard counts only a Hand that may be in ──
//  CLOSED_LOOP. Bench 2026-11-23 (FW 49): the guard tripped correctly (Hand IDLE
//  190 ms after the first 40 A sample), then the IDLE drive kept broadcasting its
//  LAST Iq (44.9 A, fresh frames, for > 250 ms: the FOC loop that updates it is
//  stopped), so "40 A and not moving" held on an Idle Hand and the latch was back
//  31 s after CLEAR_ERRORS. The rule (leg_activate.cpp hand_lane_stall_guard): a
//  sample is excluded when a heartbeat no older than CAN_HEARTBEAT_STALE_US at the
//  sample reports any state but CLOSED_LOOP; a never-seen or stale heartbeat is
//  unknown and still counts. hand_heartbeat() is one Hand heartbeat received now.
static void hand_heartbeat(uint32_t state) {
  REQUIRE(micros64() != 0);   // a 0 stamp reads as "never received" (the fake clock starts at 0)
  axes[HAND_AXIS].heartbeat_seen = true;
  axes[HAND_AXIS].axis_state = (uint8_t)state;
  axes[HAND_AXIS].last_heartbeat_us = micros64();
}
// Samples on the drive's real cadences: one Get_Iq every SAMPLE_US, a heartbeat
// reporting `state` every HB_US starting at `next_hb_us` (in/out).
static constexpr uint64_t HB_US = 100000;   // heartbeat_msg_rate_ms 99
static void hb_samples(int n, float iq, float vel, uint32_t state, uint64_t& next_hb_us) {
  for (int k = 0; k < n; ++k) {
    cs_advance(SAMPLE_US);
    if (micros64() >= next_hb_us) { hand_heartbeat(state); next_hb_us = micros64() + HB_US; }
    axes[HAND_AXIS].iq_measured = iq;
    axes[HAND_AXIS].vel_rps = vel;
    axes[HAND_AXIS].iq_timestamp_us = micros64();
    axes[HAND_AXIS].pos_timestamp_us = micros64();
    activate_step();
  }
}
static constexpr float FROZEN_A = 44.9f;   // the bench's frozen report, 2026-11-23

// The flown sequence up to the trip: a Closed-loop Hand stalled at 44.9 A with a
// fresh CLOSED_LOOP heartbeat on every sample. Returns with the trip just taken.
static void closed_loop_stall_to_trip() {
  full_reset(HAND_BIT);
  cs_clear_sent();
  for (int k = 0; k < 16; ++k) {
    cs_advance(SAMPLE_US);
    hand_heartbeat(ODriveState::CLOSED_LOOP);     // a fresh CLOSED_LOOP report, then the sample
    lane_sample(FROZEN_A, 0.0f, 0);
    if (k == 14) { REQUIRE(idle_count() == 0); REQUIRE(cs_hand_stall_notified() == 0); }
  }
  REQUIRE(idle_count() == 1);
  REQUIRE(cs_hand_stall_notified() == 1);
}

TEST_CASE("BUG-131 item 2: after a trip the IDLE Hand's frozen 44.9 A never re-trips, through the clear and 2 s of samples") {
  closed_loop_stall_to_trip();
  // The drive obeyed and is IDLE, but its next heartbeat comes a full period later
  // (worst-case lag): for 100 ms the last report still reads CLOSED_LOOP. Iq stays
  // frozen at 44.9 A with fresh stamps, the Hand still on the stop (vel 0).
  uint64_t next_hb = micros64() + HB_US;
  cs_set_guard_estop(true);                       // the HAND_STALL latch holds guard ESTOP
  hb_samples(30, FROZEN_A, 0.0f, ODriveState::IDLE, next_hb);   // 300 ms
  cs_set_guard_estop(false);                      // the operator's CLEAR_ERRORS
  hb_samples(200, FROZEN_A, 0.0f, ODriveState::IDLE, next_hb);  // 2 s more
  CHECK(cs_hand_stall_notified() == 1);           // no re-latch
  CHECK(idle_count() == 1);                       // no second IDLE frame
}

TEST_CASE("BUG-131 item 2: an Idle Hand reporting a frozen 45 A from boot never trips") {
  full_reset(HAND_BIT);
  cs_clear_sent();
  // Boot: Get_Iq frames come first; the first heartbeat (IDLE) lands 90 ms in, so
  // the first nine samples are unknown and count, which is short of 150 ms.
  uint64_t next_hb = micros64() + 9 * SAMPLE_US;
  hb_samples(300, 45.0f, 0.0f, ODriveState::IDLE, next_hb);     // 3 s
  CHECK(idle_count() == 0);
  CHECK(cs_hand_stall_notified() == 0);
  CHECK_FALSE(hand_lane_stalled(HAND_AXIS));
}

TEST_CASE("BUG-131 item 2: a Closed-loop stall still trips at 150 ms, heartbeats on their real cadence") {
  full_reset(HAND_BIT);
  cs_clear_sent();
  uint64_t next_hb = 0;                           // a CLOSED_LOOP heartbeat with the first sample
  hb_samples(15, STALL_A, STILL_RPS, ODriveState::CLOSED_LOOP, next_hb);   // 0..140 ms
  CHECK(idle_count() == 0);
  hb_samples(1, STALL_A, STILL_RPS, ODriveState::CLOSED_LOOP, next_hb);    // 150 ms
  CHECK(idle_count() == 1);
  CHECK(cs_hand_stall_notified() == 1);
  // and an Idle report mid-window restarts it, like any non-stalled sample
  full_reset(HAND_BIT);
  cs_clear_sent();
  cs_advance(SAMPLE_US);
  for (int k = 0; k < 6; ++k) {
    hand_heartbeat(ODriveState::CLOSED_LOOP);
    lane_samples(14, STALL_A, STILL_RPS);         // 130 ms from the run's first sample
    hand_heartbeat(ODriveState::IDLE);
    lane_sample(STALL_A, STILL_RPS);
  }
  CHECK(idle_count() == 0);
}

TEST_CASE("BUG-131 item 2: an unknown or stale heartbeat counts; a fresh non-CLOSED_LOOP one is required to exclude") {
  SUBCASE("never seen: FW 48's predicate, trips at 150 ms") {
    full_reset(HAND_BIT); cs_clear_sent();
    axes[HAND_AXIS].heartbeat_seen = false;
    lane_samples(16, STALL_A, STILL_RPS);
    CHECK(idle_count() == 1);
  }
  SUBCASE("an IDLE heartbeat older than CAN_HEARTBEAT_STALE_US is unknown") {
    full_reset(HAND_BIT); cs_clear_sent();
    cs_advance(SAMPLE_US);
    hand_heartbeat(ODriveState::IDLE);
    cs_advance(CAN_HEARTBEAT_STALE_US);           // the samples below are all past it
    lane_samples(16, STALL_A, STILL_RPS);
    CHECK(idle_count() == 1);
  }
  SUBCASE("the last report IDLE, then heartbeats lost: excluded for 0.5 s, then 150 ms to trip") {
    full_reset(HAND_BIT); cs_clear_sent();
    cs_advance(SAMPLE_US);
    hand_heartbeat(ODriveState::IDLE);
    lane_samples(50, STALL_A, STILL_RPS);         // ..500 ms after it: fresh, excluded
    lane_samples(15, STALL_A, STILL_RPS);         // 510..650 ms: the window opens at 510
    CHECK(idle_count() == 0);
    lane_sample(STALL_A, STILL_RPS);              // 660 ms: 150 ms of unknown samples
    CHECK(idle_count() == 1);
    CHECK(cs_hand_stall_notified() == 1);
  }
  SUBCASE("other non-CLOSED_LOOP states exclude too (the owner's rule: Closed-loop only)") {
    full_reset(HAND_BIT); cs_clear_sent();
    uint64_t next_hb = 0;
    hb_samples(100, STALL_A, STILL_RPS, ODriveState::ENCODER_INDEX_SEARCH, next_hb);
    CHECK(idle_count() == 0);
  }
}

TEST_CASE("BUG-131 item 2: a trip followed by LOST heartbeats re-latches once, then the IDLE report ends it") {
  // The exposure of the heartbeat lag: if the IDLE heartbeat does not arrive for
  // 150 ms of samples after the trip, the stale CLOSED_LOOP report lets the frozen
  // current re-trip once (another IDLE, the latch set again). A clear inside that
  // window is undone once; the first IDLE heartbeat ends it, so the next clear holds.
  closed_loop_stall_to_trip();
  lane_samples(16, FROZEN_A, 0.0f);               // 150 ms of stamps, no heartbeat: still reads CLOSED_LOOP
  CHECK(cs_hand_stall_notified() == 2);
  CHECK(idle_count() == 2);
  uint64_t next_hb = 0;                           // the IDLE report arrives with the next sample
  hb_samples(200, FROZEN_A, 0.0f, ODriveState::IDLE, next_hb);
  CHECK(cs_hand_stall_notified() == 2);
  CHECK(idle_count() == 2);
}

// ── ACTIVATE_TO (FW 51, BUG-130): the Levelled Active pose, bounded by a band ──
//  activate_to_request is the ONE enforcement point for what the host may ask:
//  six finite Leg targets, each within ACTIVATE_TO_BAND_REV of the constant
//  Active pose, all six Legs present, then exactly ACTIVATE's gates. The move is
//  ACTIVATE(AXIS_ALL)'s ladder with the caller's Leg targets; the Hand park and
//  ACTIVATE itself are unchanged.
static constexpr uint8_t ALL_LEGS = 0x3F;
static void const_targets(float out[6]) {
  for (uint8_t i = 0; i < 6; ++i) out[i] = JBOp::ACTIVATE_POSITION_REVS[i];
}

TEST_CASE("ACTIVATE_TO: the band edges, both signs, every Leg (inside accepted, outside refused, nothing latched)") {
  for (uint8_t leg = 0; leg < 6; ++leg) {
    for (float sign : {+1.0f, -1.0f}) {
      float t[6]; const_targets(t);
      full_reset((uint8_t)(ALL_LEGS | HAND_BIT));
      t[leg] = JBOp::ACTIVATE_POSITION_REVS[leg] + sign * (ACTIVATE_TO_BAND_REV - 0.001f);
      CHECK(activate_to_request(t) == JbUdp::RpcStatus::OK);
      CHECK(activate_active());

      full_reset((uint8_t)(ALL_LEGS | HAND_BIT));
      t[leg] = JBOp::ACTIVATE_POSITION_REVS[leg] + sign * (ACTIVATE_TO_BAND_REV + 0.001f);
      CHECK(activate_to_request(t) == JbUdp::RpcStatus::ERR_BAD_ARGS);
      CHECK_FALSE(activate_active());
    }
  }
  CHECK(ACTIVATE_TO_BAND_REV == doctest::Approx(0.10f));
}

TEST_CASE("ACTIVATE_TO: one Leg out of band (or non-finite) refuses the whole request") {
  const float bad[] = {JBOp::ACTIVATE_POSITION_REVS[3] + 0.2f, NAN, INFINITY, -INFINITY,
                       0.0f /* the stow end: a host that sent a stow pose */,
                       JBOp::ACTIVATE_POSITION_REVS[3] / 0.01408f /* mm sent as rev */};
  for (float b : bad) {
    float t[6]; const_targets(t);
    t[3] = b;
    full_reset((uint8_t)(ALL_LEGS | HAND_BIT));
    cs_clear_sent();
    CHECK(activate_to_request(t) == JbUdp::RpcStatus::ERR_BAD_ARGS);
    CHECK_FALSE(activate_active());
    activate_step();
    CHECK(cs_sent_count() == 0);      // nothing latched, nothing sent
  }
}

TEST_CASE("ACTIVATE_TO: a board with any Leg absent is refused (a whole-Platform pose only)") {
  float t[6]; const_targets(t);
  full_reset((uint8_t)(0x1F | HAND_BIT));   // Leg 5 absent
  CHECK(activate_to_request(t) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK_FALSE(activate_active());
  full_reset(0x01);                          // the single-leg bench
  CHECK(activate_to_request(t) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK_FALSE(activate_active());
}

TEST_CASE("ACTIVATE_TO: ACTIVATE's gates, in ACTIVATE's order") {
  float t[6]; const_targets(t);
  full_reset(ALL_LEGS);
  cs_set_jugglebot_health(JbUdp::BusHealth::BUS_OFF);
  CHECK(activate_to_request(t) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  CHECK_FALSE(activate_active());
  full_reset(ALL_LEGS);
  g_sib_homing = true;
  CHECK(activate_to_request(t) == JbUdp::RpcStatus::ERR_REJECTED);
  CHECK_FALSE(activate_active());
  full_reset(ALL_LEGS);
  g_sib_deactivate = true;
  CHECK(activate_to_request(t) == JbUdp::RpcStatus::ERR_REJECTED);
  full_reset(ALL_LEGS);
  REQUIRE(activate_to_request(t) == JbUdp::RpcStatus::OK);
  CHECK(activate_to_request(t) == JbUdp::RpcStatus::ERR_REJECTED);   // idempotent busy
  CHECK(activate_request(JbUdp::RpcArgs::AXIS_ALL) == JbUdp::RpcStatus::ERR_REJECTED);
}

// The Levelled Active pose of BUG-130 (effective offset (-0.044, +0.574) deg),
// from the IK probe of 2026-11-25: the per-Leg deltas in rev.
static const float LEVELLED_DELTA_REV[6] = {-0.02480f, -0.00419f, -0.00007f,
                                            +0.02651f, +0.02465f, -0.02247f};

TEST_CASE("ACTIVATE_TO: COMMAND sends the caller's six Leg targets and the unchanged Hand park; MONITOR finishes on them") {
  float t[6];
  for (uint8_t i = 0; i < 6; ++i) t[i] = JBOp::ACTIVATE_POSITION_REVS[i] + LEVELLED_DELTA_REV[i];
  full_reset((uint8_t)(ALL_LEGS | HAND_BIT));
  for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = -0.10f;
  axes[HAND_AXIS].pos_rev = Homing::HAND_ABS_POS_REV;
  REQUIRE(activate_to_request(t) == JbUdp::RpcStatus::OK);
  cs_clear_sent();
  run_to_monitor(7);
  // FW 57 U3: 6 x 3 + 5 preamble frames, then the Hand's target frame; the six Leg
  // targets are lane goals posted in the same COMMAND tick.
  REQUIRE(cs_sent_count() == 6 * 3 + 5 + 1);
  for (uint8_t i = 0; i < 6; ++i) CHECK(goal_posted(i, t[i]));
  const auto hand = ODrive::encode_hand_park(JBOp::HAND_ACTIVATE_POSITION_REV);
  CHECK(memcmp(cs_sent_at(23).buf, hand.buf, 8) == 0);

  // MONITOR: Legs parked on the CONSTANTS are NOT done (the leveled targets are
  // up to 0.027 rev away, past TARGET_REACHED_POS_TOL_REV) ...
  for (uint8_t i = 0; i < 6; ++i) { axes[i].pos_rev = JBOp::ACTIVATE_POSITION_REVS[i]; axes[i].vel_rps = 0.0f; }
  axes[HAND_AXIS].pos_rev = JBOp::HAND_ACTIVATE_POSITION_REV; axes[HAND_AXIS].vel_rps = 0.0f;
  tick_for(TICK_US);
  CHECK(activate_active());
  // ... and on the caller's targets they are.
  for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = t[i];
  tick_for(TICK_US);
  CHECK_FALSE(activate_active());
  for (uint8_t i = 0; i < 6; ++i) CHECK(activate_result(i) == ACTIVATE_OK);
}

TEST_CASE("ACTIVATE after an ACTIVATE_TO is bit-identical to ACTIVATE: the constants re-latch") {
  float t[6];
  for (uint8_t i = 0; i < 6; ++i) t[i] = JBOp::ACTIVATE_POSITION_REVS[i] + LEVELLED_DELTA_REV[i];
  full_reset(ALL_LEGS);
  REQUIRE(activate_to_request(t) == JbUdp::RpcStatus::OK);
  run_to_monitor(6);
  for (uint8_t i = 0; i < 6; ++i) { axes[i].pos_rev = t[i]; axes[i].vel_rps = 0.0f; }
  tick_for(TICK_US);
  REQUIRE_FALSE(activate_active());

  REQUIRE(activate_request(JbUdp::RpcArgs::AXIS_ALL) == JbUdp::RpcStatus::OK);
  cs_clear_sent();
  run_to_monitor(6);
  REQUIRE(cs_sent_count() == 6 * 3);              // FW 57 U3: the targets are lane goals
  for (uint8_t i = 0; i < 6; ++i) CHECK(goal_posted(i, JBOp::ACTIVATE_POSITION_REVS[i]));
}

// ── FW 53 U3 (I-FW-19): the ACTIVATE abort table, with the owner's return to Stow ──
//  Robot case unless stated: Legs homed (IDLE on the stop, -0.10 rev), so every
//  pre-CL heartbeat the fixture staged reads IDLE. Ticks are 10 ms.
static constexpr float HOMED = -0.10f;

static void homed(uint8_t mask) {
  full_reset(mask);
  for (uint8_t i = 0; i < NUM_LEGS; ++i)
    if (mask & (uint8_t)(1u << i)) cs_stage_leg(i, (uint8_t)ST_IDLE, HOMED, 0.0f, FRESH_HB, FRESH_ENC);
}
// A heartbeat + encoder received NOW (after the ladder's CL command + 10 ms once the
// clock has moved past it).
static void confirmed(uint8_t i, uint32_t state, float pos, float vel = 0.0f) {
  cs_stage_leg(i, (uint8_t)state, pos, vel, 0, 0);
}
static void legs_confirmed(uint8_t mask, uint32_t state, float pos, float vel) {
  for (uint8_t i = 0; i < NUM_LEGS; ++i) if (mask & (uint8_t)(1u << i)) confirmed(i, state, pos, vel);
}
// Step in 10 ms ticks until the ladder is in MONITOR (one SETUP tick per target).
static void to_monitor(uint8_t axis) {
  REQUIRE(activate_request(axis) == JbUdp::RpcStatus::OK);
  for (int k = 0; k < 20 && s_phase != APhase::MONITOR; ++k) {
    activate_step();
    cs_advance(10000);
    if (s_phase == APhase::COMMAND) cl_confirm(s_targets);   // FW 53 U8
  }
  REQUIRE(s_phase == APhase::MONITOR);
}
static size_t n_cmd(uint8_t cmd, int axis = -1) {
  size_t n = 0;
  for (size_t k = 0; k < cs_sent_count(); ++k)
    if (ODrive::cmd_of(cs_sent_at(k).id) == cmd &&
        (axis < 0 || ODrive::axis_of(cs_sent_at(k).id) == (uint8_t)axis)) ++n;
  return n;
}
static size_t n_leg_frames() {
  size_t n = 0;
  for (size_t k = 0; k < cs_sent_count(); ++k) if (ODrive::axis_of(cs_sent_at(k).id) < NUM_LEGS) ++n;
  return n;
}
static bool sent_exact(const ODrive::CanFrame& f) {
  for (size_t k = 0; k < cs_sent_count(); ++k)
    if (cs_sent_at(k).id == f.id && memcmp(cs_sent_at(k).buf, f.buf, 8) == 0) return true;
  return false;
}
// Enter RETURN from a mid-rise Soft E-stop (Legs in `mask` rising at 1.0 rev, 2.5 rev/s).
static void abort_mid_rise(uint8_t mask) {
  legs_confirmed(mask, ST_CL, 1.0f, 2.5f);
  cs_set_guard_estop(true);
  cs_clear_sent();
  activate_step();
  REQUIRE(s_phase == APhase::RETURN);
}

// Mutation caught: the wait removed (the verdict never WAITs): the abort tick holds,
// ends at once with no IDLE and leaves six HELD bits.
TEST_CASE("abort before any Leg left the window IDLEs the Legs as FW 52 (after CL confirmation)") {
  homed(0x3F);
  REQUIRE(activate_request(JbUdp::RpcArgs::AXIS_ALL) == JbUdp::RpcStatus::OK);
  for (int k = 0; k < 3; ++k) { activate_step(); cs_advance(10000); }   // legs 0-2 configured
  for (uint8_t i = 0; i < 3; ++i) REQUIRE(leg_cl_cmd_us(i) != 0u);
  cs_set_guard_estop(true);
  cs_clear_sent();
  activate_step();                                 // abort: only CL_UNCONFIRMED refusals → wait
  CHECK(activate_active());
  CHECK(cs_sent_count() == 0);
  cs_advance(10000);
  activate_step();
  CHECK(cs_sent_count() == 0);                     // still waiting, nothing sent
  cs_advance(10000);
  legs_confirmed(0x07, ST_CL, HOMED, 0.0f);        // the three confirming heartbeats
  activate_step();
  CHECK_FALSE(activate_active());
  CHECK(n_cmd(ODriveCmd::set_requested_state) == 6);
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    CHECK(sent_exact(ODrive::encode_set_state(i, ODriveState::IDLE)));
    CHECK(activate_result(i) == ACTIVATE_FAILED);
  }
  CHECK(leg_held_mask() == 0);
  CHECK(leg_deenergise_refusals() == 0u);
}

// Mutations caught: an unbounded wait (the ladder never ends); the per-Leg walk
// replaced by the first refusal's reason is caught by the posed case below.
TEST_CASE("the CL-confirmation wait is bounded: no confirming heartbeat → hold at CL_CONFIRM_WAIT_US, HELD, no IDLE") {
  homed(0x3F);
  REQUIRE(activate_request(JbUdp::RpcArgs::AXIS_ALL) == JbUdp::RpcStatus::OK);
  activate_step(); cs_advance(10000);              // leg 0 configured
  cs_set_guard_estop(true);
  cs_clear_sent();
  activate_step();                                 // the abort: t_abort = now
  const uint64_t t_abort = micros64();
  REQUIRE(activate_active());
  cs_set_mono(t_abort + CL_CONFIRM_WAIT_US - 10000);
  activate_step();
  CHECK(activate_active());                        // 240 ms: still waiting
  CHECK(cs_sent_count() == 0);
  cs_set_mono(t_abort + CL_CONFIRM_WAIT_US + 10000);
  activate_step();                                 // 260 ms: hold
  CHECK_FALSE(activate_active());
  CHECK(cs_sent_count() == 0);
  CHECK(leg_held_mask() == 0x3F);
  for (uint8_t i = 0; i < NUM_LEGS; ++i) CHECK(activate_result(i) == ACTIVATE_FAILED);
}

// The unconfigured-Leg decision: an abort BEFORE the rise never starts a descent.
// ACTIVATE_TO from a posed Platform (the Level flow), Soft E-stop at SETUP tick 3:
// Legs 0-1 hold their seed, Legs 2-5 their stream pose; no frame, HELD. Mutations
// caught: the return entered from SETUP (Stow targets sent); the wait keyed on the
// first refusing Leg's reason (Leg 0 is CL_UNCONFIRMED, so the ladder would wait).
TEST_CASE("pre-rise abort from a posed Platform holds: no return, no frame, HELD") {
  full_reset(0x3F);
  for (uint8_t i = 0; i < NUM_LEGS; ++i)
    cs_stage_leg(i, (uint8_t)ST_CL, JBOp::ACTIVATE_POSITION_REVS[i], 0.0f, FRESH_HB, FRESH_ENC);
  REQUIRE(activate_to_request(JBOp::ACTIVATE_POSITION_REVS) == JbUdp::RpcStatus::OK);
  activate_step(); cs_advance(10000);
  activate_step(); cs_advance(10000);              // legs 0, 1 configured
  cs_set_guard_estop(true);
  cs_clear_sent();
  activate_step();
  CHECK_FALSE(activate_active());
  CHECK(cs_sent_count() == 0);
  CHECK(leg_held_mask() == 0x3F);
  CHECK(s_seed[0] == doctest::Approx(JBOp::ACTIVATE_POSITION_REVS[0]));
}

// Mutations caught: FW 52's IDLE-everything abort mid-rise; the return interrupted
// by the Soft E-stop (freeze); the arrival IDLE sent raw (bypassing the gate).
TEST_CASE("Soft E-stop mid-rise (Hand fault): Hand IDLE, Legs returned to Stow, IDLE'd on arrival; FAILED, not HELD") {
  homed((uint8_t)(0x3F | HAND_BIT));
  to_monitor(JbUdp::RpcArgs::AXIS_ALL);
  abort_mid_rise(0x3F);
  CHECK(sent_exact(ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE)));
  CHECK(n_cmd(ODriveCmd::set_requested_state) == 1);            // the Hand only
  for (uint8_t i = 0; i < NUM_LEGS; ++i) CHECK(goal_posted(i, STOW_OFF_POSE_REV));   // FW 57 U3: a lane goal
  CHECK(cs_sent_count() == 1);
  CHECK(activate_result(HAND_AXIS) == ACTIVATE_FAILED);
  CHECK(activate_result(0) == ACTIVATE_RUNNING);                // the ladder owns the return
  CHECK(activate_request(JbUdp::RpcArgs::AXIS_ALL) != JbUdp::RpcStatus::OK);
  cs_set_commands_allowed(false);                               // and a transient commands-not-allowed
  for (int k = 0; k < 40; ++k) {                                // 400 ms of descent under the Soft E-stop
    cs_advance(10000);
    legs_confirmed(0x3F, ST_CL, 1.1f - 0.025f * k, -2.5f);
    cs_clear_sent();
    activate_step();
    REQUIRE(activate_active());
    REQUIRE(cs_sent_count() == 0);
  }
  cs_advance(10000);
  legs_confirmed(0x3F, ST_CL, 0.0f, 0.0f);                      // encoder-confirmed arrival at Stow
  cs_clear_sent();
  activate_step();
  CHECK_FALSE(activate_active());
  CHECK(n_cmd(ODriveCmd::set_requested_state) == 6);
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    CHECK(sent_exact(ODrive::encode_set_state(i, ODriveState::IDLE)));
    CHECK(activate_result(i) == ACTIVATE_FAILED);
  }
  CHECK(leg_held_mask() == 0);
}

// The HAND_STALL latch on the streamed lane during a Legs-only rise: the lane guard
// IDLEs the Hand (through the gate, exempt) and the latch raises the Soft E-stop
// (modelled here: the fault machine is the HAL), and the rising Leg returns to Stow.
TEST_CASE("HAND_STALL latch mid-rise: Hand IDLE, the rising Leg returns to Stow") {
  homed((uint8_t)(0x01 | HAND_BIT));
  to_monitor(0);                                               // Leg 0 alone; the Hand is not a target
  legs_confirmed(0x01, ST_CL, 1.0f, 2.5f);
  cs_clear_sent();
  lane_samples(17, -70.0f, 0.2f);                              // 160 ms of 70 A without motion
  REQUIRE(hand_lane_stalled(HAND_AXIS));
  CHECK(sent_exact(ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE)));
  cs_set_guard_estop(true);                                    // the latch's Soft E-stop
  legs_confirmed(0x01, ST_CL, 1.3f, 2.5f);
  cs_clear_sent();
  activate_step();
  CHECK(s_phase == APhase::RETURN);
  CHECK(goal_posted(0, STOW_OFF_POSE_REV));
  CHECK(n_cmd(ODriveCmd::set_requested_state, 0) == 0);
}

// Mutation caught: the timeout mid-rise IDLEs (FW 52). FW 57 U3: the RETURN is one
// lane goal per Leg (a mailbox write the ISR re-sends every tick), so there is no
// refused Stow frame to re-send; the ladder sends no Leg frame of its own.
TEST_CASE("timeout mid-rise returns to Stow by a lane goal, no frame from the ladder") {
  homed(0x03);
  to_monitor(JbUdp::RpcArgs::AXIS_ALL);
  cs_set_mono(s_t_start_us + A_TIMEOUT_US + 1);
  legs_confirmed(0x03, ST_CL, 1.6f, 0.0f);                     // blocked at 1.6 rev
  cs_clear_sent();
  activate_step();
  REQUIRE(s_phase == APhase::RETURN);
  CHECK(n_cmd(ODriveCmd::set_requested_state) == 0);
  CHECK(cs_sent_count() == 0);
  CHECK(goal_posted(0, STOW_OFF_POSE_REV));
  CHECK(goal_posted(1, STOW_OFF_POSE_REV));
  cs_advance(10000);
  cs_clear_sent();
  activate_step();
  CHECK(cs_sent_count() == 0);
}

static JbUdp::LadderEventPayload drain_events(std::vector<JbUdp::LadderEventPayload>& out) {
  JbUdp::LadderEventPayload e{}; out.clear();
  while (ladder_event_pop(&e)) out.push_back(e);
  return e;
}

// FW 57 U5 (I-FW-25): a mid-rise timeout is uplinked: a TIMEOUT event (reason TIMEOUT, phase MONITOR,
// both Legs holding, PASSTHROUGH, their targets) and the RETURN_START that follows, same ladder run.
TEST_CASE("FW 57 U5: a mid-rise timeout posts TIMEOUT then RETURN_START, with the holding axes and targets") {
  { std::vector<JbUdp::LadderEventPayload> junk; drain_events(junk); }
  homed(0x03);
  to_monitor(JbUdp::RpcArgs::AXIS_ALL);
  CHECK((ladder_active_bits() & 0x01) == 0x01);
  cs_set_mono(s_t_start_us + A_TIMEOUT_US + 1);
  legs_confirmed(0x03, ST_CL, 1.6f, 0.0f);
  activate_step();
  REQUIRE(s_phase == APhase::RETURN);
  std::vector<JbUdp::LadderEventPayload> evs; drain_events(evs);
  REQUIRE(evs.size() >= 2u);
  CHECK(evs[0].kind == JbUdp::LadderEventKind::TIMEOUT);
  CHECK(evs[0].reason == JbUdp::LadderReason::TIMEOUT);
  CHECK(evs[0].phase == (uint8_t)APhase::MONITOR);
  CHECK((evs[0].holding_mask & 0x03) == 0x03);
  CHECK(evs[0].holding_axis == 0);
  CHECK(evs[0].input_mode[0] == (uint8_t)ODriveInputMode::PASSTHROUGH);
  CHECK(evs[0].pos[0] == doctest::Approx(1.6f));
  CHECK(evs[1].kind == JbUdp::LadderEventKind::RETURN_START);
  CHECK(evs[1].ev_seq == evs[0].ev_seq + 1u);
  CHECK((ladder_active_bits() & 0x01) == 0x01);                // the RETURN still owns the Legs
}

// Mutations caught: no return timeout (the ladder never ends); the return timeout
// IDLEs above Stow. The freeze target is the stopping point clamped to the hull of
// [seed, target] and Stow. The next accepted ACTIVATE clears the HELD bits.
TEST_CASE("the return's own timeout: freeze within [seed, target], HELD, no IDLE") {
  homed(0x03);
  to_monitor(JbUdp::RpcArgs::AXIS_ALL);
  abort_mid_rise(0x03);
  const uint64_t t_ret = micros64();
  cs_set_mono(t_ret + A_TIMEOUT_US - 10000);
  legs_confirmed(0x03, ST_CL, 0.8f, 0.0f);                     // blocked at 0.8 rev on the way down
  cs_clear_sent();
  activate_step();
  CHECK(activate_active());
  CHECK(cs_sent_count() == 0);
  cs_set_mono(t_ret + A_TIMEOUT_US + 10000);
  legs_confirmed(0x03, ST_CL, 0.8f, -0.5f);
  cs_clear_sent();
  activate_step();
  CHECK_FALSE(activate_active());
  CHECK(n_cmd(ODriveCmd::set_requested_state) == 0);
  CHECK(cs_sent_count() == 0);                                 // FW 57 U3: the freeze is a lane stop
  for (uint8_t i = 0; i < 2; ++i) {
    const float t = leg_freeze_target(0.8f, -0.5f, HOMED, JBOp::ACTIVATE_POSITION_REVS[i]);
    CHECK(t == doctest::Approx(0.8f - 0.25f / 60.0f));
    CHECK(stop_posted(i));
    CHECK(activate_result(i) == ACTIVATE_FAILED);
  }
  CHECK(leg_held_mask() == 0x03);
  cs_set_guard_estop(false);
  REQUIRE(activate_request(JbUdp::RpcArgs::AXIS_ALL) == JbUdp::RpcStatus::OK);
  CHECK(leg_held_mask() == 0);
}

// Owner decision 1 applied to the return: entered on a timeout (no Soft E-stop), a
// Soft E-stop raised DURING the return changes nothing until arrival.
TEST_CASE("a Soft E-stop during the return does not interrupt it") {
  homed(0x03);
  to_monitor(JbUdp::RpcArgs::AXIS_ALL);
  cs_set_mono(s_t_start_us + A_TIMEOUT_US + 1);
  legs_confirmed(0x03, ST_CL, 1.6f, 0.0f);
  activate_step();
  REQUIRE(s_phase == APhase::RETURN);
  cs_set_guard_estop(true);
  for (int k = 0; k < 10; ++k) {
    cs_advance(10000);
    legs_confirmed(0x03, ST_CL, 1.5f - 0.1f * k, -2.5f);
    cs_clear_sent();
    activate_step();
    REQUIRE(activate_active());
    REQUIRE(cs_sent_count() == 0);
  }
  cs_advance(10000);
  legs_confirmed(0x03, ST_CL, 0.0f, 0.0f);
  cs_clear_sent();
  activate_step();
  CHECK_FALSE(activate_active());
  CHECK(n_cmd(ODriveCmd::set_requested_state) == 2);
}

// Mutations caught: the dropped-Leg check removed (the rise carries on); the CL-
// confirmation stamp check removed (the homed Legs' cached IDLE heartbeats, received
// before the CL command, would freeze the rise on its first MONITOR tick).
TEST_CASE("a target Leg that disarms itself mid-rise freezes the others on [seed, target]; FAILED/HELD") {
  homed(0x3F);
  to_monitor(JbUdp::RpcArgs::AXIS_ALL);
  for (uint8_t i = 0; i < NUM_LEGS; ++i) REQUIRE(leg_cl_cmd_us(i) != 0u);
  // The fixture's homed heartbeats (IDLE, staged before the request) are still fresh.
  cs_clear_sent();
  activate_step();
  REQUIRE(activate_active());
  CHECK(cs_sent_count() == 0);

  cs_advance(10000);
  legs_confirmed(0x3F, ST_CL, 1.0f, 2.5f);
  confirmed(2, ST_IDLE, 1.0f, 0.0f);                           // leg 2 disarmed itself
  cs_set_guard_estop(true);                                    // and the Soft E-stop it raised
  cs_clear_sent();
  activate_step();
  CHECK_FALSE(activate_active());
  CHECK(n_cmd(ODriveCmd::set_requested_state) == 0);
  CHECK(n_stops_posted() == 5);                                // FW 57 U3: five lane stops
  CHECK_FALSE(stop_posted(2));
  const float t0 = leg_freeze_target(1.0f, 2.5f, HOMED, JBOp::ACTIVATE_POSITION_REVS[0]);
  CHECK(t0 == doctest::Approx(1.0f + 6.25f / 60.0f));
  for (uint8_t i = 0; i < NUM_LEGS; ++i) CHECK(activate_result(i) == ACTIVATE_FAILED);
  CHECK(leg_held_mask() == 0x3B);
}

// FW 53 audit follow-up (SHOULD-FIX 1): Leg 3's Get_Error (an error or a disarm
// reason) arrives BEFORE its next heartbeat, which still says CLOSED_LOOP, and the
// guard has already raised the Soft E-stop for it. Before the fix the MONITOR tick
// saw no drop, took the Soft E-stop branch and re-targeted all six Legs to Stow with
// Leg 3 free. Now the others freeze in that same tick: no Stow target, no IDLE.
// Mutations caught: the active_errors term dropped from leg_dropped_out (subcase 1);
// the disarm_reason term dropped (subcase 2).
TEST_CASE("audit: a Leg's error before its heartbeat mid-rise freezes the others in the first tick (no return)") {
  homed(0x3F);
  to_monitor(JbUdp::RpcArgs::AXIS_ALL);
  cs_advance(10000);
  legs_confirmed(0x3F, ST_CL, 1.0f, 2.5f);                     // every heartbeat still CLOSED_LOOP
  SUBCASE("active_errors") { axes[3].active_errors = 0x1000; }
  SUBCASE("disarm_reason") { axes[3].disarm_reason = 0x1000; }
  cs_set_guard_estop(true);                                    // the Soft E-stop the error raised
  cs_clear_sent();
  activate_step();
  CHECK_FALSE(activate_active());
  CHECK(n_cmd(ODriveCmd::set_requested_state) == 0);           // no IDLE
  CHECK(n_stops_posted() == 5);                                // five lane stops (FW 57 U3) ...
  CHECK_FALSE(stop_posted(3));                                 // ... none to Leg 3
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    CHECK_FALSE(sent_exact(ODrive::encode_leg_setpoint(i, STOW_OFF_POSE_REV, 0.0f, 0.0f)));
    CHECK(activate_result(i) == ACTIVATE_FAILED);
  }
  CHECK(leg_held_mask() == 0x37);
}

// The same race during the return to Stow (entered on a Soft E-stop from another
// cause): Leg 3's error arrives with its heartbeat still CLOSED_LOOP. Before the
// fix the five carried on descending until Leg 3's next heartbeat. Mutation caught:
// the active_errors term dropped from leg_dropped_out.
TEST_CASE("audit: a Leg's error before its heartbeat during the return freezes the others in the first tick") {
  homed(0x3F);
  to_monitor(JbUdp::RpcArgs::AXIS_ALL);
  abort_mid_rise(0x3F);                                        // RETURN, Stow targets sent
  cs_advance(10000);
  legs_confirmed(0x3F, ST_CL, 1.05f, -1.0f);                   // reversing, all CLOSED_LOOP
  axes[3].active_errors = 0x1000;
  cs_clear_sent();
  activate_step();
  CHECK_FALSE(activate_active());
  CHECK(n_cmd(ODriveCmd::set_requested_state) == 0);
  CHECK(n_stops_posted() == 5);                                // FW 57 U3: lane stops
  CHECK_FALSE(stop_posted(3));
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    CHECK_FALSE(sent_exact(ODrive::encode_leg_setpoint(i, STOW_OFF_POSE_REV, 0.0f, 0.0f)));
    CHECK(activate_result(i) == ACTIVATE_FAILED);
  }
  CHECK(leg_held_mask() == 0x37);
}

// Mutations caught: bus down treated as a Soft E-stop (Stow targets sent) or as FW
// 52 (Leg IDLEs). The ladder ends, so the fault machine's reconnect branch (which
// starts the deferred stow only while !activate_active()) can run.
TEST_CASE("bus down mid-rise and mid-return: nothing reaches a Leg, the ladder ends") {
  homed((uint8_t)(0x3F | HAND_BIT));
  to_monitor(JbUdp::RpcArgs::AXIS_ALL);
  legs_confirmed(0x3F, ST_CL, 1.0f, 2.5f);
  cs_set_can_bus_down(true);
  cs_clear_sent();
  activate_step();
  CHECK_FALSE(activate_active());
  CHECK(n_leg_frames() == 0);
  for (uint8_t i = 0; i < NUM_LEGS; ++i) CHECK(activate_result(i) == ACTIVATE_FAILED);

  homed(0x03);
  to_monitor(JbUdp::RpcArgs::AXIS_ALL);
  abort_mid_rise(0x03);
  cs_set_can_bus_down(true);
  cs_advance(10000);
  cs_clear_sent();
  activate_step();
  CHECK_FALSE(activate_active());
  CHECK(cs_sent_count() == 0);
}

// Mutation caught: the hand-off failure IDLEs every target (FW 52).
TEST_CASE("post-arrival Hand PASSTHROUGH failure: only the Hand is IDLE'd, the Legs are OK") {
  homed((uint8_t)(0x01 | HAND_BIT));
  axes[HAND_AXIS].pos_rev = Homing::HAND_ABS_POS_REV;
  to_monitor(JbUdp::RpcArgs::AXIS_ALL);
  confirmed(0, ST_CL, JBOp::ACTIVATE_POSITION_REVS[0], 0.0f);
  axes[HAND_AXIS].pos_rev = JBOp::HAND_ACTIVATE_POSITION_REV;
  axes[HAND_AXIS].vel_rps = 0.0f;
  cs_set_send_fail_index(0);                                   // the hand-off mode frame
  cs_clear_sent();
  activate_step();
  cs_set_send_fail_index(-1);
  CHECK_FALSE(activate_active());
  CHECK(cs_sent_count() == 1);
  CHECK(sent_exact(ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE)));
  CHECK(activate_result(0) == ACTIVATE_OK);
  CHECK(activate_result(HAND_AXIS) == ACTIVATE_FAILED);
}

// The bench exemption (rig_is_bench, U1b): a mid-rise abort on the one-Leg bench
// IDLEs at once, as FW 52 did. Mutation caught: the MONITOR permitted-branch removed.
TEST_CASE("mid-rise abort on the one-Leg bench IDLEs at once (no return)") {
  homed(0x01);
  rig_note_axis_frame(0, micros64());
  rig_note_bus(true, micros64());
  cs_advance(RIG_BENCH_SETTLE_US);
  confirmed(0, ST_IDLE, HOMED, 0.0f);
  to_monitor(0);
  REQUIRE(rig_is_bench(micros64()));

  confirmed(0, ST_CL, 1.0f, 2.5f);
  cs_set_guard_estop(true);
  cs_clear_sent();
  activate_step();
  CHECK_FALSE(activate_active());
  CHECK(cs_sent_count() == 1);
  CHECK(sent_exact(ODrive::encode_set_state(0, ODriveState::IDLE)));
  CHECK(leg_held_mask() == 0);
}

// ── FW 53 U8: no target to any axis until every target Leg confirms Closed-loop ──
// (owner: no Leg is raised while another is free). COMMAND waits for a heartbeat
// from each target Leg received >= its CLOSED_LOOP command + CL_ENGAGE_SETTLE_US
// reporting CLOSED_LOOP with no error, bounded by CL_CONFIRM_WAIT_US from the last
// Leg's CLOSED_LOOP command; a failure or the expiry is the pre-rise abort. The
// Hand is not in the wait; it keeps the fixed settle.
// Request + step in 10 ms ticks until COMMAND, confirming nothing. Returns the
// test's own clock at the last SETUP tick that configured a Leg (its CL command).
static uint64_t run_to_command(uint8_t axis) {
  REQUIRE(activate_request(axis) == JbUdp::RpcStatus::OK);
  uint64_t t_last_cl = 0;
  for (int k = 0; k < 20 && s_phase != APhase::COMMAND; ++k) {
    const uint64_t t = micros64();
    activate_step();
    if (s_phase == APhase::SETUP && s_setup_idx >= 1 && s_setup_idx - 1 < NUM_LEGS) t_last_cl = t;
    cs_advance(10000);
  }
  REQUIRE(s_phase == APhase::COMMAND);
  return t_last_cl;
}
// FW 57 U3: a Leg's target is a lane goal (posted, not sent); the Hand's a frame.
static size_t n_targets_sent() {
  size_t n = 0;
  for (uint8_t i = 0; i < NUM_LEGS; ++i) if (goal_posted(i, activate_target_rev(i))) ++n;
  const auto f = ODrive::encode_hand_park(activate_target_rev(HAND_AXIS));
  for (size_t k = 0; k < cs_sent_count(); ++k)
    if (cs_sent_at(k).id == f.id && memcmp(cs_sent_at(k).buf, f.buf, 8) == 0) ++n;
  return n;
}

// After Homing every cached heartbeat reads IDLE: it predates the CL command, so it
// neither confirms nor fails. Mutations caught: the confirmation removed (targets
// after the settle alone); the post-CL stamp comparison dropped (the cached IDLE
// fails the ladder at the first COMMAND tick).
TEST_CASE("U8: after Homing, staggered confirmations; no target to any axis until the last Leg confirms") {
  homed((uint8_t)(0x3F | HAND_BIT));
  axes[HAND_AXIS].pos_rev = Homing::HAND_ABS_POS_REV;
  (void)run_to_command(JbUdp::RpcArgs::AXIS_ALL);
  cs_advance(10000);                               // the Hand's settle met
  cs_clear_sent();
  activate_step();                                 // only cached pre-CL IDLE heartbeats: wait
  CHECK(activate_active());
  CHECK(s_phase == APhase::COMMAND);
  cs_advance(10000);
  cl_confirm(0x0F);                                // Legs 0-3
  activate_step();
  cs_advance(10000);
  cl_confirm(0x10);                                // Leg 4
  activate_step();
  CHECK(s_phase == APhase::COMMAND);
  CHECK(cs_sent_count() == 0);                     // nothing to any axis in three ticks
  cs_advance(10000);
  cl_confirm(0x20);                                // Leg 5, the last
  activate_step();
  CHECK(s_phase == APhase::MONITOR);
  CHECK(n_targets_sent() == 7);                    // six Legs and the Hand, one tick
  CHECK(cs_sent_count() == 1);                     // FW 57 U3: the Hand's frame; the Legs' goals are posted
}

// Mutation caught: the error check removed.
TEST_CASE("U8: a Leg with an error after its CL command: no target to any axis; IDLE from Stow, or hold") {
  SUBCASE("after Homing: the gated IDLE from Stow, Hand IDLE, FAILED, not held") {
    homed((uint8_t)(0x3F | HAND_BIT));
    (void)run_to_command(JbUdp::RpcArgs::AXIS_ALL);
    cs_advance(10000);
    cl_confirm(0x37);
    confirmed(3, ST_IDLE, HOMED);                  // re-faulted on engage ...
    axes[3].active_errors = 0x1;                   // ... with its error
    cs_clear_sent();
    activate_step();
    CHECK_FALSE(activate_active());
    CHECK(n_targets_sent() == 0);
    CHECK(n_cmd(ODriveCmd::set_input_pos) == 0);
    CHECK(sent_exact(ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE)));
    for (uint8_t i = 0; i < NUM_LEGS; ++i) CHECK(sent_exact(ODrive::encode_set_state(i, ODriveState::IDLE)));
    for (uint8_t i = 0; i < NUM_AXES; ++i) CHECK(activate_result(i) == ACTIVATE_FAILED);
    CHECK(leg_held_mask() == 0);
  }
  SUBCASE("posed (ACTIVATE_TO, the Level flow), an active error: hold, no frame, HELD") {
    full_reset(0x3F);
    for (uint8_t i = 0; i < NUM_LEGS; ++i)
      cs_stage_leg(i, (uint8_t)ST_CL, JBOp::ACTIVATE_POSITION_REVS[i], 0.0f, FRESH_HB, FRESH_ENC);
    REQUIRE(activate_to_request(JBOp::ACTIVATE_POSITION_REVS) == JbUdp::RpcStatus::OK);
    for (int k = 0; k < 20 && s_phase != APhase::COMMAND; ++k) { activate_step(); cs_advance(10000); }
    REQUIRE(s_phase == APhase::COMMAND);
    cs_advance(10000);
    cl_confirm(0x3F);
    axes[1].active_errors = 0x1;
    cs_clear_sent();
    activate_step();
    CHECK_FALSE(activate_active());
    CHECK(cs_sent_count() == 0);
    for (uint8_t i = 0; i < NUM_LEGS; ++i) CHECK(activate_result(i) == ACTIVATE_FAILED);
    CHECK(leg_held_mask() == 0x3F);
  }
}

// Mutations caught: no expiry; the abort given a fresh 250 ms from `now` (after
// Homing the unconfirmed Leg blocks the IDLE, so it would wait again).
TEST_CASE("U8: the CL_CONFIRM_WAIT_US expiry: no target, Hand IDLE, the unconfirmed Leg holds the rest (HELD)") {
  homed((uint8_t)(0x3F | HAND_BIT));
  const uint64_t t_last_cl = run_to_command(JbUdp::RpcArgs::AXIS_ALL);
  cl_confirm(0x2F);                                // every Leg but Leg 4
  cs_set_mono(t_last_cl + CL_CONFIRM_WAIT_US - 10000);
  cs_clear_sent();
  activate_step();
  CHECK(s_phase == APhase::COMMAND);
  CHECK(cs_sent_count() == 0);
  cs_set_mono(t_last_cl + CL_CONFIRM_WAIT_US + 10000);
  cl_confirm(0x2F);                                // the five stay live (fresh encoder, heartbeat)
  // Leg 4's last heartbeat: received before its CL command + settle (Leg 4's SETUP
  // tick was one tick before t_last_cl), still fresh at the expiry: CL_UNCONFIRMED,
  // not STALE_HB, so a restarted abort window would WAIT.
  cs_stage_leg(4, (uint8_t)axes[4].axis_state, axes[4].pos_rev, 0.0f,
               (int64_t)(micros64() - (t_last_cl - 5000)), 0);
  activate_step();
  CHECK_FALSE(activate_active());
  CHECK(n_targets_sent() == 0);
  CHECK(cs_sent_count() == 1);                     // the Hand IDLE (exempt), nothing to a Leg
  CHECK(sent_exact(ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE)));
  for (uint8_t i = 0; i < NUM_AXES; ++i) CHECK(activate_result(i) == ACTIVATE_FAILED);
  CHECK(leg_held_mask() == 0x3F);
}

// Mutation caught: the bound cut below one lost heartbeat (<= 210 ms).
TEST_CASE("U8: one lost heartbeat still completes the rise") {
  homed(0x3F);
  const uint64_t t_last_cl = run_to_command(JbUdp::RpcArgs::AXIS_ALL);
  cl_confirm(0x1F);                                // Leg 5's first post-CL heartbeat is lost
  cs_set_mono(t_last_cl + 110000);
  activate_step();
  cs_set_mono(t_last_cl + 200000);
  activate_step();
  CHECK(s_phase == APhase::COMMAND);
  cs_set_mono(t_last_cl + 210000);                 // its next one, 100 ms later
  cl_confirm(0x3F);
  cs_clear_sent();
  activate_step();
  CHECK(s_phase == APhase::MONITOR);
  CHECK(n_targets_sent() == 6);
}

// The Hand is configured last and is not in the confirmation: the fixed settle is
// still what separates its CLOSED_LOOP from its target. Mutation caught: the
// settle removed (the Legs' fast confirmation would send the Hand's target 5 ms
// after the COMMAND entry).
TEST_CASE("U8: the Hand keeps the fixed settle; HAND_MOVE_TO has no Legs to wait for") {
  homed((uint8_t)(0x3F | HAND_BIT));
  REQUIRE(activate_request(JbUdp::RpcArgs::AXIS_ALL) == JbUdp::RpcStatus::OK);
  for (int k = 0; k < 20 && s_phase != APhase::COMMAND; ++k) {
    activate_step();
    if (s_phase != APhase::COMMAND) cs_advance(10000);
  }
  REQUIRE(s_phase == APhase::COMMAND);             // entered this tick: the Hand's CL was 10 ms ago
  cs_set_mono(s_t_phase_us + CL_ENGAGE_SETTLE_US / 2);
  cl_confirm(0x3F);
  cs_clear_sent();
  activate_step();
  CHECK(s_phase == APhase::COMMAND);
  CHECK(cs_sent_count() == 0);
  cs_set_mono(s_t_phase_us + CL_ENGAGE_SETTLE_US);
  activate_step();
  CHECK(s_phase == APhase::MONITOR);
  CHECK(n_targets_sent() == 7);
  CHECK(legs_cl_confirm(0x00, micros64()) == ClConfirm::CONFIRMED);   // the Hand alone: nothing to wait for
}

// The one-Leg bench: the same wait for its one Leg; a failed engage IDLEs it where
// it stands (bench exemption), FAILED, not held. Mutation caught: the confirmation
// removed.
TEST_CASE("U8: the one-Leg bench waits for its Leg; a failed engage IDLEs it (bench)") {
  full_reset(0x01);
  rig_note_axis_frame(0, micros64());
  rig_note_bus(true, micros64());
  cs_advance(RIG_BENCH_SETTLE_US);
  confirmed(0, ST_IDLE, 0.4f);                     // a fresh heartbeat before the request
  REQUIRE(rig_is_bench(micros64()));
  (void)run_to_command(0);
  cs_clear_sent();
  activate_step();
  CHECK(s_phase == APhase::COMMAND);
  CHECK(cs_sent_count() == 0);
  cs_advance(10000);
  confirmed(0, ST_IDLE, 0.4f);                     // re-faulted on engage ...
  axes[0].active_errors = 0x1;                     // ... with its error
  activate_step();
  CHECK_FALSE(activate_active());
  CHECK(n_targets_sent() == 0);
  CHECK(sent_exact(ODrive::encode_set_state(0, ODriveState::IDLE)));
  CHECK(activate_result(0) == ACTIVATE_FAILED);
  CHECK(leg_held_mask() == 0);
}

// Defence in depth: a post-CL heartbeat older than CAN_HEARTBEAT_STALE_US is no
// evidence (unreachable while the ladder ticks at 100 Hz, since the 250 ms window
// ends first). Mutation caught: the freshness term removed.
TEST_CASE("U8: legs_cl_confirm, a stale post-CL heartbeat is not a confirmation") {
  homed(0x01);
  REQUIRE(odrive_set_state_tx(0, ODriveState::CLOSED_LOOP, TxCls::OTHER, Who::LADDER) == DeResult::SENT);
  const uint64_t t_cl = micros64();
  cs_advance(CL_ENGAGE_SETTLE_US);
  cl_confirm(0x01);
  CHECK(legs_cl_confirm(0x01, micros64()) == ClConfirm::CONFIRMED);
  CHECK(legs_last_cl_cmd_us(0x01) == t_cl);
  cs_set_mono(t_cl + CL_ENGAGE_SETTLE_US + CAN_HEARTBEAT_STALE_US + 10000);
  CHECK(legs_cl_confirm(0x01, micros64()) == ClConfirm::EXPIRED);
}

// U8 follow-up (orchestrator, 2026-11-26): see the DEACTIVATE twin. After Homing,
// Leg 5 engages slowly (IDLE with no error at +90 ms, CLOSED_LOOP at +288 ms).
// Mutations caught: as the twin.
TEST_CASE("U8: a slow engage (post-settle IDLE, no error) waits; CLOSED_LOOP completes, none expires") {
  homed(0x3F);
  const uint64_t t_last_cl = run_to_command(JbUdp::RpcArgs::AXIS_ALL);
  cl_confirm(0x1F);
  cs_set_mono(t_last_cl + 90000);
  confirmed(5, ST_IDLE, HOMED);                    // engaging: IDLE, no error
  cs_clear_sent();
  activate_step();
  CHECK(s_phase == APhase::COMMAND);
  cs_set_mono(t_last_cl + 260000);
  cl_confirm(0x1F);
  activate_step();
  CHECK(s_phase == APhase::COMMAND);
  CHECK(cs_sent_count() == 0);
  SUBCASE("engages: CLOSED_LOOP at +288 ms, the six rise together") {
    cs_set_mono(t_last_cl + 288000);
    cl_confirm(0x3F);
    activate_step();
    CHECK(s_phase == APhase::MONITOR);
    CHECK(n_targets_sent() == 6);
    CHECK(cs_sent_count() == 0);                   // FW 57 U3: lane goals, no frame
  }
  SUBCASE("never engages: IDLE with no error to the bound, the pre-rise abort IDLEs from Stow, no motion") {
    cs_set_mono(t_last_cl + CL_CONFIRM_WAIT_US + 10000);
    cl_confirm(0x1F);
    confirmed(5, ST_IDLE, HOMED);
    activate_step();
    CHECK_FALSE(activate_active());
    CHECK(n_targets_sent() == 0);
    CHECK(n_cmd(ODriveCmd::set_input_pos) == 0);
    CHECK(n_cmd(ODriveCmd::set_requested_state) == 6);   // the gated IDLEs: at Stow
    for (uint8_t i = 0; i < NUM_LEGS; ++i) CHECK(activate_result(i) == ACTIVATE_FAILED);
    CHECK(leg_held_mask() == 0);
  }
}

// ── I-FW-23 (FEAT-76): the return-to-Stow current limit, ACTIVATE's half ────────
//  ACTIVATE's SETUP sends every Leg the flight current limit (so no rise starts at
//  the Stow limit, even after a bus loss or a bridge reboot left one lowered), and
//  the RETURN after a mid-rise abort descends under the Stow limit, restored by the
//  shared descent monitor. Mutations caught: the SETUP push removed; the RETURN
//  lowering removed; the restore removed from stow_descent_step.
static float lim_curr_of(const CsSentFrame& f) { float c; memcpy(&c, &f.buf[4], 4); return c; }
static int last_lim(uint8_t leg) {
  int r = -1;
  for (size_t k = 0; k < cs_sent_count(); ++k)
    if (cs_sent_at(k).id == ODrive::encode_set_vel_curr_limits(leg, 0.0f, 0.0f).id) r = (int)k;
  return r;
}

TEST_CASE("I-FW-23: ACTIVATE SETUP sends every Leg the flight limit, clearing a stale lowered bit") {
  homed(0x3F);
  cs_record_limits(true);
  for (uint8_t i = 0; i < NUM_LEGS; ++i) REQUIRE(stow_limit_lower_tx(i));   // a descent left them low
  REQUIRE(stow_limit_mask() == 0x3F);
  cs_clear_sent();
  to_monitor(JbUdp::RpcArgs::AXIS_ALL);
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    const int k = last_lim(i);
    REQUIRE(k >= 0);
    CHECK(lim_curr_of(cs_sent_at((size_t)k)) == doctest::Approx(ODriveDefaults::LEG_CURR_LIMIT_A));
    CHECK(n_cmd(ODriveCmd::set_vel_curr_limits, i) == 1);
  }
  CHECK(n_cmd(ODriveCmd::set_vel_curr_limits, HAND_AXIS) == 0);
  CHECK(stow_limit_mask() == 0);
}

TEST_CASE("I-FW-23: the RETURN descends under the Stow limit; arrival restores the flight limit") {
  homed(0x3F);
  cs_record_limits(true);
  to_monitor(JbUdp::RpcArgs::AXIS_ALL);
  abort_mid_rise(0x3F);                                        // RETURN, Stow targets sent
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    const int k = last_lim(i);
    REQUIRE(k >= 0);
    CHECK(lim_curr_of(cs_sent_at((size_t)k)) == doctest::Approx(JBOp::STOW_LEG_CURR_LIMIT_A));
    CHECK(n_cmd(ODriveCmd::set_vel_curr_limits, i) == 1);
  }
  CHECK(stow_limit_mask() == 0x3F);
  cs_advance(10000);
  cs_clear_sent();
  activate_step();                                             // a RUNNING tick: no resend
  CHECK(n_cmd(ODriveCmd::set_vel_curr_limits) == 0);
  cs_set_guard_estop(false);
  cs_advance(10000);
  legs_confirmed(0x3F, ST_CL, STOW_OFF_POSE_REV, 0.0f);       // arrived at Stow
  cs_clear_sent();
  activate_step();
  CHECK_FALSE(activate_active());
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    const int k = last_lim(i);
    REQUIRE(k >= 0);
    CHECK(lim_curr_of(cs_sent_at((size_t)k)) == doctest::Approx(ODriveDefaults::LEG_CURR_LIMIT_A));
  }
  CHECK(stow_limit_mask() == 0);
}

// =============================================================================
//  FW 57 U3: ACTIVATE on the Leg lane (design-fw57 3.1, 3.3, 4). These cases run
//  the REAL 500 Hz ISR (interp_isr, #included leg_interp.cpp) every 2 ms and the
//  ladder every 10 ms, with a plant that tracks each Leg's last Set_Input_Pos
//  exactly (fresh CLOSED_LOOP heartbeat + encoder, the lane's speed), and record
//  every frame on CAN3.
// =============================================================================
static constexpr float LANE_TICK_BOUND = LEG_LANE_SLEW_RPS * (INTERP_PERIOD_US * 1e-6f) + LEG_TX_SLEW_EPS_REV;
static constexpr float LANE_DSTEP_BOUND = 2.0f * LANE_DEC_RPS2 * 4e-6f + 1e-6f;   // landing tick: two brake decrements
struct LegTrace { bool have; float last, last_step, max_step, max_dstep, max_pos; int n; float first; };
static LegTrace g_tr[NUM_LEGS];
static int g_leg_frames = 0, g_leg_trap_modes = 0, g_leg_idles = 0, g_hand_idles = 0;
static uint64_t g_isr_k = 0;
static void trace_reset() {
  for (auto& t : g_tr) t = LegTrace{false, 0.0f, 0.0f, 0.0f, 0.0f, -1e9f, 0, 0.0f};
  g_leg_frames = g_leg_trap_modes = g_leg_idles = g_hand_idles = 0;
  g_isr_k = 0;
}
static void trace_consume() {
  for (size_t k = 0; k < cs_sent_count(); ++k) {
    const CsSentFrame& f = cs_sent_at(k);
    const uint8_t a = ODrive::axis_of(f.id), c = ODrive::cmd_of(f.id);
    if (a == HAND_AXIS && f.id == ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE).id &&
        memcmp(f.buf, ODrive::encode_set_state(HAND_AXIS, ODriveState::IDLE).buf, 8) == 0) ++g_hand_idles;
    if (a >= NUM_LEGS) continue;
    ++g_leg_frames;
    if (c == ODriveCmd::set_controller_mode) {
      uint32_t im; memcpy(&im, &f.buf[4], 4);
      if (im != (uint32_t)ODriveInputMode::PASSTHROUGH) ++g_leg_trap_modes;
    }
    if (c == ODriveCmd::set_requested_state) {
      uint32_t st; memcpy(&st, f.buf, 4);
      if (st == (uint32_t)ODriveState::IDLE) ++g_leg_idles;
    }
    if (c != ODriveCmd::set_input_pos) continue;
    float raw; memcpy(&raw, f.buf, 4);
    const float p = ODrive::leg_sign(a, raw);
    LegTrace& t = g_tr[a];
    if (t.have) {
      const float st = p - t.last;
      if (fabsf(st) > t.max_step) t.max_step = fabsf(st);
      if (t.n >= 2 && fabsf(st - t.last_step) > t.max_dstep) t.max_dstep = fabsf(st - t.last_step);
      t.last_step = st;
    }
    if (p > t.max_pos) t.max_pos = p;
    if (!t.have) t.first = p;
    t.have = true; t.last = p; ++t.n;
  }
  cs_clear_sent();
}
// ms of robot time: the ISR every 2 ms, the ladder every 10 ms. `follow`: Legs whose
// encoder tracks their last frame exactly (CLOSED_LOOP heartbeat, fresh).
static void run_ms(int ms, uint8_t follow) {
  for (int k = 0; k < ms / 2; ++k) {
    cs_advance(2000);
    interp_isr();
    trace_consume();
    for (uint8_t i = 0; i < NUM_LEGS; ++i)
      if ((follow & (1u << i)) && g_tr[i].have)
        cs_stage_leg(i, (uint8_t)ST_CL, g_tr[i].last,
                     (lane_owned_mask() & (1u << i)) ? lane_vel(i) : 0.0f, 0, 0);
    if ((++g_isr_k % 5) == 0) { activate_step(); trace_consume(); }
  }
}
static void lane_start(uint8_t present) {
  homed(present);
  trace_reset();
  REQUIRE(activate_request(JbUdp::RpcArgs::AXIS_ALL) == JbUdp::RpcStatus::OK);
}

TEST_CASE("FW 57 U3: ACTIVATE ramps the Legs on the lane in PASSTHROUGH; OK at arrival, released") {
  lane_start(0x3F);
  run_ms(1600, 0x3F);
  CHECK_FALSE(activate_active());
  CHECK(g_leg_trap_modes == 0);                                // the Legs are never put in TRAP_TRAJ
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    CHECK(activate_result(i) == ACTIVATE_OK);
    CHECK(g_tr[i].max_step <= LANE_TICK_BOUND);                // no frame step above 0.005 rev
    CHECK(g_tr[i].max_dstep <= LANE_DSTEP_BOUND);              // accel and brake at 30 rev/s^2
    CHECK(g_tr[i].last == doctest::Approx(JBOp::ACTIVATE_POSITION_REVS[i]).epsilon(1e-6));
    CHECK(axes[i].input_mode == (uint8_t)ODriveInputMode::PASSTHROUGH);
  }
  CHECK(lane_owned_mask() == 0);                               // released: the stream can have them
  CHECK(interp_leg_lane_slew_clamps() == 0u);
  const int n = g_leg_frames;
  run_ms(100, 0x3F);
  CHECK(g_leg_frames == n);                                    // nothing more to a released Leg
}

// FW 57 Part A: a Leg resting on its stop at -0.10 rev is seeded where it is, and the
// move up to the first goal is a lane ramp: no first-frame jump, no frame step above
// the lane bound anywhere, nothing clipped or clamped.
TEST_CASE("FW 57 A: a Leg at -0.10 rev is seeded at -0.10 and rises by lane ramp, no step") {
  lane_start(0x3F);
  for (uint8_t i = 0; i < NUM_LEGS; ++i) REQUIRE(axes[i].pos_rev == doctest::Approx(-0.10f));
  run_ms(1600, 0x3F);
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    CHECK(fabsf(g_tr[i].first - (-0.10f)) <= LANE_TICK_BOUND);   // first frame = the encoder
    CHECK(g_tr[i].max_step <= LANE_TICK_BOUND);
    CHECK(activate_result(i) == ACTIVATE_OK);
  }
  CHECK(interp_leg_slew_clamps(0) == 0u);
  CHECK(interp_leg_lane_slew_clamps() == 0u);
}

TEST_CASE("FW 57 A: a seed outside the physical range is refused and counted, never clipped") {
  full_reset(0x01);
  const uint32_t r0 = interp_leg_tx_refused(0);
  axes[0].pos_rev = STOW_WINDOW_MIN_REV - 0.05f;
  cs_clear_sent();
  LegTxOutcome o = lane_seed(0);
  CHECK_FALSE(o.sent);
  CHECK(cs_sent_count() == 0);
  CHECK(interp_leg_tx_refused(0) == r0 + 1);
  axes[0].pos_rev = LEG_MOTOR_MAX_POSITION + 0.05f;
  CHECK_FALSE(lane_seed(0).sent);
  axes[0].pos_rev = NAN;
  CHECK_FALSE(lane_seed(0).sent);
  axes[0].pos_rev = STOW_WINDOW_MIN_REV + 0.001f;              // inside the Stow window: sent as is
  CHECK(lane_seed(0).sent);
}

// The 2026-12-07 replay (unit11): ACTIVATE_TO / AXIS_ALL with the Hand stuck at
// 0.0613 rev for the whole 10 s clock. FW 56 timed out and sent six PASSTHROUGH Legs
// a 0.0 target (12 rev/s descent). Now the Legs end OK at their arrival, nothing is
// ever sent to them again, and the Hand alone is IDLEd and FAILED at the clock.
TEST_CASE("FW 57 U3: 2026-12-07 replay, Hand stuck at 0.0613 rev: Legs OK at arrival, no Leg frame after, Hand IDLE") {
  { std::vector<JbUdp::LadderEventPayload> junk; drain_events(junk); }
  lane_start((uint8_t)(0x3F | HAND_BIT));
  CHECK((ladder_active_bits() & 0x01) == 0x01);                // FW 57 U5: ACTIVATE bit up from the first tick
  CHECK((ladder_owned_mask() & HAND_BIT) == HAND_BIT);
  axes[HAND_AXIS].pos_rev = 0.0613f;
  axes[HAND_AXIS].vel_rps = 0.0f;
  run_ms(1600, 0x3F);
  REQUIRE(activate_active());                                  // the Hand keeps the ladder open
  for (uint8_t i = 0; i < NUM_LEGS; ++i) CHECK(activate_result(i) == ACTIVATE_OK);
  CHECK(activate_result(HAND_AXIS) == ACTIVATE_RUNNING);
  CHECK(lane_owned_mask() == 0);
  const int legs_before = g_leg_frames;
  float held[NUM_LEGS];
  for (uint8_t i = 0; i < NUM_LEGS; ++i) held[i] = g_tr[i].last;
  run_ms(9000, 0x3F);                                          // past the 10 s clock
  CHECK_FALSE(activate_active());
  CHECK(activate_result(HAND_AXIS) == ACTIVATE_FAILED);
  CHECK(g_hand_idles == 1);
  CHECK(activate_hand_park_timeouts() == 1u);
  CHECK(g_leg_frames == legs_before);                          // no Leg frame of any kind: no Stow
  // FW 57 U5 (I-FW-25): the end is not silent. One LADDER_EVENT HAND_PARK_TIMEOUT names the Hand
  // (holding mask 0x40, axis 6), its target and its position, in MONITOR, reason TIMEOUT; the flag drops.
  CHECK(ladder_active_bits() == 0);
  CHECK(ladder_owned_mask() == 0);
  std::vector<JbUdp::LadderEventPayload> evs; drain_events(evs);
  REQUIRE(evs.size() == 1u);
  CHECK(evs[0].ladder == JbUdp::LadderId::ACTIVATE);
  CHECK(evs[0].kind == JbUdp::LadderEventKind::HAND_PARK_TIMEOUT);
  CHECK(evs[0].reason == JbUdp::LadderReason::TIMEOUT);
  CHECK(evs[0].phase == (uint8_t)APhase::MONITOR);
  CHECK(evs[0].holding_mask == HAND_BIT);
  CHECK(evs[0].holding_axis == HAND_AXIS);
  CHECK(evs[0].target[HAND_AXIS] == doctest::Approx(JBOp::HAND_ACTIVATE_POSITION_REV));
  CHECK(evs[0].pos[HAND_AXIS] == doctest::Approx(0.0613f));
  CHECK(evs[0].input_mode[HAND_AXIS] == (uint8_t)ODriveInputMode::TRAP_TRAJ);
  CHECK(evs[0].result[0] == ACTIVATE_OK);                      // the Legs finished before the Hand timed out
  CHECK(evs[0].ev_seq >= 1u);
  CHECK(g_leg_frames == legs_before);                          // no Leg frame of any kind: no Stow
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    CHECK(activate_result(i) == ACTIVATE_OK);
    CHECK(g_tr[i].last == held[i]);
  }
  CHECK(leg_held_mask() == 0);
}

TEST_CASE("FW 57 U3: the Hand park band is 0.03 rev for the Hand only (0.02 passes, 0.05 fails)") {
  SUBCASE("0.02 rev") {
    lane_start((uint8_t)(0x3F | HAND_BIT));
    axes[HAND_AXIS].pos_rev = JBOp::HAND_ACTIVATE_POSITION_REV + 0.02f;
    run_ms(1600, 0x3F);
    CHECK_FALSE(activate_active());
    CHECK(activate_result(HAND_AXIS) == ACTIVATE_OK);
    CHECK(axes[HAND_AXIS].input_mode == (uint8_t)ODriveInputMode::PASSTHROUGH);
  }
  SUBCASE("0.05 rev") {
    lane_start((uint8_t)(0x3F | HAND_BIT));
    axes[HAND_AXIS].pos_rev = JBOp::HAND_ACTIVATE_POSITION_REV + 0.05f;
    run_ms(10600, 0x3F);
    CHECK_FALSE(activate_active());
    CHECK(activate_result(HAND_AXIS) == ACTIVATE_FAILED);
    for (uint8_t i = 0; i < NUM_LEGS; ++i) CHECK(activate_result(i) == ACTIVATE_OK);
  }
  static_assert(JBOp::HAND_TARGET_REACHED_POS_TOL_REV == 0.03f, "owner 2026-12-07");
  static_assert(JBOp::TARGET_REACHED_POS_TOL_REV == 0.01f, "the Legs keep 0.01 rev");
}

// An abort mid-rise (Soft E-stop) RETURNs the Legs to Stow on the lane: they brake
// through zero at 30 rev/s^2 (apex never past the Active target), descend at 2.5
// rev/s and land on Stow; no frame steps more than 0.005 rev. The host's commanded
// mode since (the RPC refusal is U5) changes nothing: the lane never sends a far
// target, so PASSTHROUGH and TRAP_TRAJ see the same 0.005 rev frames.
TEST_CASE("FW 57 U3: abort mid-rise returns by a lane ramp, every frame within 0.005 rev, whatever the mode") {
  uint8_t host_mode = (uint8_t)ODriveInputMode::PASSTHROUGH;
  SUBCASE("host left PASSTHROUGH") { host_mode = (uint8_t)ODriveInputMode::PASSTHROUGH; }
  SUBCASE("host left TRAP_TRAJ")   { host_mode = (uint8_t)ODriveInputMode::TRAP_TRAJ; }
  lane_start(0x3F);
  run_ms(500, 0x3F);                                           // mid-rise, cruising
  REQUIRE(s_phase == APhase::MONITOR);
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    REQUIRE(lane_vel(i) == doctest::Approx(LEG_LANE_SLEW_RPS));
    axes[i].input_mode = host_mode;                            // the host's mode record, changed mid-ladder
  }
  cs_set_guard_estop(true);
  run_ms(3000, 0x3F);
  CHECK_FALSE(activate_active());
  CHECK(g_leg_idles == 6);                                     // IDLEd at Stow through the gate
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    CHECK(activate_result(i) == ACTIVATE_FAILED);
    CHECK(g_tr[i].max_step <= LANE_TICK_BOUND);
    CHECK(g_tr[i].max_dstep <= LANE_DSTEP_BOUND);
    CHECK(g_tr[i].max_pos <= JBOp::ACTIVATE_POSITION_REVS[i]);
    CHECK(g_tr[i].last == STOW_OFF_POSE_REV);
  }
  CHECK(lane_owned_mask() == 0);
  CHECK(leg_held_mask() == 0);
  CHECK(interp_leg_lane_slew_clamps() == 0u);
}

// A Leg disarms itself mid-rise: the others are frozen by a lane stop (brake at 30
// onto pos + v|v|/60, then hold and release there), the free Leg leaves the lane at
// once and gets no frame. The ladder ends FAILED/HELD.
TEST_CASE("FW 57 U3: a freeze mid-move brakes at 30 rev/s^2 onto the stopping point, holds, is released") {
  lane_start(0x3F);
  run_ms(500, 0x3F);
  REQUIRE(s_phase == APhase::MONITOR);
  float p0[NUM_LEGS];
  for (uint8_t i = 0; i < NUM_LEGS; ++i) p0[i] = g_tr[i].last;
  const int n2 = g_tr[2].n;
  confirmed(2, ST_IDLE, g_tr[2].last, 0.0f);                   // Leg 2 disarmed itself
  cs_set_guard_estop(true);
  // Up to the next ladder tick the lane keeps rising; the stop is taken then.
  run_ms(400, 0x3B);
  CHECK_FALSE(activate_active());
  CHECK(leg_held_mask() == 0x3B);
  CHECK(g_tr[2].n <= n2 + 5);                                  // at most the ticks before the abort
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    CHECK(activate_result(i) == ACTIVATE_FAILED);
    if (i == 2) continue;
    CHECK(g_tr[i].max_step <= LANE_TICK_BOUND);
    CHECK(g_tr[i].max_dstep <= LANE_DSTEP_BOUND);
    // At most 5 ticks more of cruise, then 0.104 rev of brake.
    CHECK(g_tr[i].last - p0[i] <= 0.025f + 0.105f);
    CHECK(g_tr[i].last - p0[i] >= 0.100f);
  }
  CHECK(lane_owned_mask() == 0);                               // landed and let go
  const int n = g_leg_frames;
  run_ms(100, 0x3B);
  CHECK(g_leg_frames == n);
}

// Every ladder end lets go of the lane (or the stream never reaches those Legs).
TEST_CASE("FW 57 U3: every exit path releases the lane") {
  SUBCASE("pre-rise Soft E-stop in SETUP (HELD from a posed Platform)") {
    full_reset(0x3F);
    for (uint8_t i = 0; i < NUM_LEGS; ++i)
      cs_stage_leg(i, (uint8_t)ST_CL, JBOp::ACTIVATE_POSITION_REVS[i], 0.0f, FRESH_HB, FRESH_ENC);
    trace_reset();
    REQUIRE(activate_to_request(JBOp::ACTIVATE_POSITION_REVS) == JbUdp::RpcStatus::OK);
    run_ms(20, 0x00);
    REQUIRE(lane_owned_mask() != 0);
    cs_set_guard_estop(true);
    run_ms(500, 0x00);
    CHECK_FALSE(activate_active());
    CHECK(lane_owned_mask() == 0);
  }
  SUBCASE("bus down mid-rise: released at once") {
    lane_start(0x3F);
    run_ms(500, 0x3F);
    cs_set_can_bus_down(true);
    run_ms(12, 0x3F);
    CHECK_FALSE(activate_active());
    CHECK(lane_owned_mask() == 0);
  }
  SUBCASE("the return's own timeout: frozen, then released at rest") {
    lane_start(0x03);
    run_ms(500, 0x03);
    cs_set_guard_estop(true);
    run_ms(400, 0x00);                                         // the Legs stop following: blocked
    REQUIRE(s_phase == APhase::RETURN);
    run_ms(10000, 0x00);
    CHECK_FALSE(activate_active());
    CHECK(leg_held_mask() == 0x03);
    run_ms(200, 0x00);
    CHECK(lane_owned_mask() == 0);
  }
  SUBCASE("a Leg's errored SETUP frame (refused seed): pre-rise abort, released") {
    lane_start(0x3F);
    cs_set_send_fail_index(0);                                 // Leg 0's seed frame
    run_ms(200, 0x3F);
    cs_set_send_fail_index(-1);
    run_ms(500, 0x3F);
    CHECK_FALSE(activate_active());
    CHECK(lane_owned_mask() == 0);
  }
}
