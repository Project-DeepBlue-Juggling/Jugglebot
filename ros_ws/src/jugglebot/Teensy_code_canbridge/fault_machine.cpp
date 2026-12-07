// =============================================================================
//  fault_machine.cpp — fault state machine + CAN3 watchdog + deferred stow
// =============================================================================
//  Single enforcement point for fault response on the Teensy. Ports
//  can_node.py:386-483 (_handle_error), :1443-1530 (_watchdog_check), and
//  :1098-1145 (_fault_response / _actuators_intact_and_holding), plus
//  motor_guard.py:843-864 (staleness + overspeed E-STOP).
//
//  The watchdog observes the leg ODrive heartbeats, which arrive on CAN3 (the
//  Jugglebot core bus, per ADR-0013); the logic is bus-agnostic — it reads the
//  per-axis cache, populated by the CAN3 RX decode.
//
//  Deferred-stow invariants (logbook 2026-05-19), preserved EXACTLY:
//    * CAN3 down ⇒ never command the dead bus (output gated off; ODrives hold).
//    * Arm the stow latch at CAN-loss DETECTION (the canonical arm point).
//    * Execute the stow only on CONFIRMED reconnect (fresh leg heartbeats).
//    * Re-arm if the stow half-completes (bus re-drops mid-descent).
//    * Soft-reset attempt cap (= 1) exists because of a real bounce-loop
//      incident — do NOT simplify. One auto-clear, then fatal until an explicit
//      CLEAR_ERRORS resets the budget (mirrors can_node clear_error_flags).
//
//  DELIBERATE per-path axis-scope split — NOT an oversight:
//    * ERROR-EVAL + CLEAR paths iterate NUM_AXES (legs 0-5 + HAND axis 6):
//      evaluate_errors, clear_errors_can's CAN send, clear_disarm_reasons. This is
//      can_node parity — _handle_error evaluates the hand too, so a hand active-error
//      or hand disarm-while-CLOSED_LOOP ESTOPs the whole platform, and a CLEAR clears
//      the hand's caches. (OBSERVABLE BEHAVIOUR CHANGE: a hand fault now E-STOPs the
//      legs; call it out at the next powered re-validation sitting.)
//    * CAN3 WATCHDOG + DEFERRED STOW stay legs-only (NUM_LEGS): any_present_leg_silent,
//      all_present_legs_alive, s_first_leg_hb_seen, the stow-complete IDLE fan-out. The
//      stow is a LEG-only physical retraction to the off pose; the hand is NEVER stowed,
//      so a stale hand heartbeat must NOT arm the leg watchdog/stow. NOTE this is
//      DELIBERATELY TIGHTER than can_node, whose any_heartbeat_stale scans JUGGLEBOT_AXES
//      (legs + hand): for the CAN3 bus-loss event this watchdog is named for the two are
//      behaviourally equivalent (all leg heartbeats go stale together on a bus drop); the
//      only divergence is a silent HAND-only ODrive drop, which can_node would stow but we
//      deliberately do not (there is nothing to stow on the hand).
// =============================================================================
#include "fault_machine.h"

#include <cmath>
#include "canbridge_config.h"
#include "protocol_config.h"     // ODriveState
#include "udp_protocol.h"        // FaultState, GuardMode
#include "axis_state.h"
#include "ball_butler_state.h"
#include "odrive_protocol.h"
#include "can_buses.h"
#include "leg_interp.h"
#include "leg_homing.h"         // homing_active (mutual exclusion with deferred stow)
#include "leg_activate.h"       // activate_active (mutual exclusion with deferred stow)
#include "leg_deactivate.h"     // deactivate_active (mutual exclusion with deferred stow)
#include "udp_link.h"            // udp_last_rx_us (Jetson link health)
#include "leg_stow_gate.h"       // FW 53: leg_idle_permitted, odrive_set_state_tx (STOW), leg_freeze_tx
#include "hardware_config.h"     // JBOp::GENTLE_MOVE_TIMEOUT_S
#include "time_base.h"

namespace CanBridge {

static bool s_fatal_error = false;        // active error / disarm-while-CLOSED_LOOP
static bool s_undervoltage_error = false;
static bool s_fatal_can_error = false;    // CAN3 (Jugglebot core bus) confirmed down
static uint8_t s_soft_reset_attempts = 0;
static bool s_stow_pending = false;       // deferred-stow latch
static bool s_stowing = false;            // a deferred stow is in progress
// FW 53 (I-FW-19) CONFIRM: the descent is COMMANDED complete; the stream keeps
// commanding Stow until the encoders confirm it (leg_idle_permitted), then the
// present Legs are IDLE'd through the gate. Sub-state of s_stowing.
static bool     s_stow_confirming = false;
static uint64_t s_stow_confirm_t0_us = 0;   // commanded-completion tick (CONFIRM's clock)
static uint8_t  s_stow_idled = 0;           // present Legs whose CONFIRM IDLE reached the wire
static const uint64_t STOW_CONFIRM_TIMEOUT_US = (uint64_t)(JBOp::GENTLE_MOVE_TIMEOUT_S * 1.0e6f);
static bool s_first_leg_hb_seen = false;
static volatile bool s_mpc_active = false;
static uint8_t s_guard_mode = JbUdp::GuardMode::DISABLED;
static uint8_t s_fault_state = JbUdp::FaultState::NONE;

// ── Guard E-STOP latch (motor_guard sticky-self.mode semantics) ──
// The three guard E-STOP conditions (MOTOR_OVERSPEED / SETPOINT_STALE / MAX_DEVIATION)
// LATCH once tripped: guard_mode stays ESTOP and 500 Hz output stays gated off until
// an EXPLICIT operator CLEAR_ERRORS (fault_notify_clear_errors) — mirroring
// motor_guard._trigger_estop's sticky self.mode (motor_guard.py:1137-1142), whose
// only exit is an operator disable/enable. PRE-LATCH these auto-cleared the instant
// the transient cleared (vel dropped, a fresh setpoint arrived, deviation shrank) and
// silently re-enabled leg streaming with NO operator ack. Set by the fault task,
// cleared by the RPC task → volatile (matches s_mpc_active / s_reboot_in_progress).
// First-trigger-wins freezes the reported reason. fb_stale is deliberately EXCLUDED
// (motor-feedback staleness is recoverable, not a latched E-STOP).
static volatile bool s_estop_latched = false;
// FW 48 (BUG-123): the Hand lane stall guard (leg_activate.cpp) IDLEd the Hand.
// Its OWN latch, not s_estop_state: on 2026-11-20 MAX_DEVIATION had already
// latched 80 ms into the stall, and the frozen first reason would have hidden
// WHY the Hand went IDLE. Written by the activate task (single byte), read here;
// released only by fault_notify_clear_errors(), like the guard E-STOP.
static volatile bool s_hand_stall_latched = false;
static uint8_t       s_estop_state = JbUdp::FaultState::NONE;  // reason frozen at latch

// ── MAX_DEVIATION latch-event snapshot (2026-07-10 forensics) ──
// Frozen at the instant a MAX_DEVIATION guard E-STOP first LATCHES: which leg
// crossed, its deviation (u0 - encoder), the raw commanded base u0, and the
// encoder at the crossing. The 2026-07-10 runaway could not be pinned because
// the 10 Hz link_status straddled the crossing and no per-leg deviation was
// recorded; this snapshot surfaces the exact trip on HeartbeatT2J → /link_status.
// Persists across a CLEAR_ERRORS (post-mortem value) — a genuine re-latch refreshes
// it; only fault_machine_init() clears it. leg == 0xFF ⇒ no MAX_DEVIATION latch yet.
static uint8_t s_max_dev_latch_leg = 0xFF;
static float   s_max_dev_latch_dev = 0.0f;
static float   s_max_dev_latch_u0  = 0.0f;
static float   s_max_dev_latch_enc = 0.0f;

// ── CAN_BUS_DOWN trip latch (FW 23) ──────────────────────────────────────────
// The 2026-09-15 forensics could not name the leg that tripped CAN_BUS_DOWN:
// nothing on the wire carried per-leg liveness and this file latched nothing for
// this fault (unlike max_dev_leg for MAX_DEVIATION). The fault then self-cleared
// inside one 10 Hz fault tick, so the operator saw nothing at all and the bag
// could not be read. These three fields close that: they are written ONCE at the
// trip and are NOT cleared by the self-clear, so the host can read them long
// after the ≤100 ms window. fault_notify_clear_errors() releases the leg/age
// (the operator has acknowledged) but KEEPS the count — a session's trip census
// must survive an operator clear or a recurring fault reads as a first fault.
static uint8_t  s_can_fault_leg   = 0xFF;   // 0xFF ⇒ no CAN_BUS_DOWN trip since boot
static uint32_t s_can_fault_age_ms = 0;     // that leg's silence age at the trip
static uint16_t s_can_fault_count = 0;      // trips since boot (saturating)

// ── Hand-deviation tick-verdict tracker (FW 17) ──────────────────────────────
// The 500 Hz interp computes the hand residual and counts exceed ticks
// (interp_hand_dev_over_ticks — cumulative, single-writer, never cleared by a
// reader); this 10 Hz task DIFFERENCES it, so a one-tick excursion between
// polls still latches (the census idiom — a read-then-clear flag would race the
// ISR and could drop exactly the tick that mattered). Sampled unconditionally
// every fault tick so a CLEAR_ERRORS never inherits a stale delta.
static uint32_t s_hand_dev_over_prev = 0;

// ── Reboot-in-progress watchdog-suppression latch ──────────────────
// Armed ONLY by fault_notify_reboot_started() (the REBOOT_ODRIVES RPC), so a
// spontaneous CAN loss never sets it and the deferred-stow inversion is preserved.
static volatile bool s_reboot_in_progress = false;   // suppression latch armed
static uint64_t      s_reboot_deadline_us = 0;        // 64-bit; access via atomic_*_u64
static bool          s_reboot_saw_stale   = false;    // legs went stale since arming

// ── Arm-edge stamp (FW 34, BUG-20) ────────────────────────────────────────────
// micros64() at the most recent s_mpc_active false→true edge. The setpoint-
// staleness check measures from max(last setpoint, this stamp), so the first
// fault tick after an arm measures from the ARM and not from the last setpoint
// of an EARLIER stream (s_last_setpoint_us survives across arms — interp_reset()
// has no runtime caller). Pre-FW 34, on a bridge that had streamed before, a
// 10 Hz tick landing in the 16-37 ms between the arm and the first new setpoint
// saw that stream's age and latched SETPOINT_STALE (2026-10-27 P3 Sitting).
// A SEPARATE stamp, not a write to s_last_setpoint_us: that field also means
// "last ACCEPTED setpoint" to interp_on_setpoint's seq re-baseline, which must
// still see a dead prior stream as dead (else a host seq restart is dropped as
// stale and the arm trips anyway). Written by the net task (heartbeat handler)
// BEFORE s_mpc_active, so the fault task never sees mpc_active true beside the
// previous arm's stamp; 64-bit, so atomic_*_u64 on both sides.
static volatile uint64_t s_arm_edge_us = 0;
// Audit finding 3: a refused arm is LATCHED until the host's arm flag drops. The flag
// is a level resent in every J2T heartbeat, so without the latch the first heartbeat
// after the ladder ends armed the firmware by itself, onto a stream the host had
// already decided to undo. Net-task only (the heartbeat handler is the one caller).
static bool s_arm_refused_latch = false;

void fault_set_mpc_active(bool a) {
  if (!a) s_arm_refused_latch = false;                  // the falling edge re-opens the arm
  if (a && !s_mpc_active) {
    if (s_arm_refused_latch) return;                    // still the refused attempt: not counted again
    // FW 57 U5 (I-FW-25): no arm is honoured while a ladder owns the drives. The refusal
    // is counted (HeartbeatT2J.arm_refused_ladder) and posts one ARM_REFUSED LADDER_EVENT
    // per ladder; MPC_ACTIVE (flags bit 3) stays 0, which is what the host already reads
    // as "the arm did not take". An already-armed state is left alone.
    if (ladder_owned_mask() != 0) { s_arm_refused_latch = true; ladder_note_arm_refused(); return; }
    atomic_write_u64(&s_arm_edge_us, micros64());
  }
  s_mpc_active = a;
}

// ── THE ONE AGE PREDICATE: rx_older_than(now, ts, limit) (FW 46, BUG-93) ──────
// Every "has axis i gone quiet?" test in this file goes through it. It lives in
// time_base.h since FW 53, shared with leg_stow_gate.cpp so the Stow predicate
// and the silence/staleness predicates here age a stamp by one rule; the
// rationale (a stamp newer than `now` is age zero, never ~2^64) is written there.

// ── Cache predicates over the leg axes ────────────────────────────────────────
static bool legs_all_closed_loop() {
  for (uint8_t i = 0; i < NUM_LEGS; ++i)
    if (axes[i].axis_state != ODriveState::CLOSED_LOOP) return false;
  return true;
}
static bool legs_clean() {
  for (uint8_t i = 0; i < NUM_LEGS; ++i)
    if (axes[i].active_errors != 0 || axes[i].disarm_reason != 0) return false;
  return true;
}
// _actuators_intact_and_holding: all legs CLOSED_LOOP and error/disarm-free.
static bool actuators_intact_and_holding() { return legs_all_closed_loop() && legs_clean(); }

// ── THE FATAL LIVENESS PREDICATE (FW 23) ─────────────────────────────────────
// A PRESENT leg (leg_present == heartbeat_seen) that has sent NO frame OF ANY
// KIND for CAN_AXIS_SILENCE_TIMEOUT_US is SILENT. Any one silent leg trips
// s_fatal_can_error → output suppressed + deferred stow armed.
//
// WHY LIVENESS AND NOT HEARTBEATS. Until FW 23 this read last_heartbeat_us, so
// the proxy for "the bus is down" was 20 consecutive lost frames of the ONE
// stream an ODrive sends at 10 Hz, out of the ~272 frames/s it broadcasts. An
// ODrive DROPS (never queues) a cyclic frame that finds no free TX mailbox, so
// under the 62 % streaming bus load the sparsest stream is 20× more exposed per
// unit time to a run of consecutive losses than any other — and bus-side
// arbitration priority cannot rescue a frame that never entered a mailbox. On
// 2026-09-15 that stowed the robot twice while the SAME legs' 100 Hz encoder
// streams kept arriving (0 CAN errors, ring leak 0, worst encoder age 95 ms).
// last_rx_us is the union of every stream the node emits, so the same 2.0 s
// window is now ~544 lost frames instead of 20.
//
// WHY ONE SILENT LEG STILL STOWS. Five legs streaming against a dead sixth is
// the hazard this fault exists for: the platform is a closed kinematic chain and
// a leg that stops answering is an actuator loss, not a reporting gap. The
// whole-bus-dark case is simply the all-legs instance of the same predicate, so
// there is ONE predicate and ONE enforcement point, not a special case each.
//
// The age test is rx_older_than (BUG-93): a frame stamped after `now` was
// captured is a LIVE leg, never a silent one.
static bool any_present_leg_silent() {
  const uint64_t now = micros64();   // interval clock — never the steppable wall
  for (uint8_t i = 0; i < NUM_LEGS; ++i)
    if (leg_present(i) &&
        rx_older_than(now, atomic_read_u64(&axes[i].last_rx_us), CAN_AXIS_SILENCE_TIMEOUT_US))
      return true;
  return false;
}
// The FIRST silent present leg and its silence age, for the trip latch. Returns
// 0xFF / 0 when no leg is silent. Separate from the boolean above so the hot
// 10 Hz path stays a plain scan and the latch pays for the age arithmetic only
// at the trip instant.
static uint8_t first_silent_leg(uint32_t* age_ms_out) {
  const uint64_t now = micros64();
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    if (!leg_present(i)) continue;
    const uint64_t ts = atomic_read_u64(&axes[i].last_rx_us);
    if (rx_older_than(now, ts, CAN_AXIS_SILENCE_TIMEOUT_US)) {
      const uint64_t age = now - ts;   // now > ts here, so no wrap
      if (age_ms_out) *age_ms_out = (uint32_t)(age / 1000ULL);
      return i;
    }
  }
  if (age_ms_out) *age_ms_out = 0;
  return 0xFF;
}
// Scoped to PRESENT legs (leg_present == heartbeat_seen). A present leg
// that has gone stale fails the predicate; absent legs (never seen) are skipped.
// This is what lets the deferred-stow reconnect fire on a subset-populated bus
// (the single-leg bench rig — odrv0 only): the prior all-six form dead-locks the
// reconnect branch (legs 1-5 never report fresh), so a stow armed at CAN-loss
// detection could never complete. No-op on the full robot (all six present, so it
// still requires all six fresh). Vacuously true only with zero present legs,
// which cannot co-occur with the fatal_can_error precondition of the sole caller
// (that needs s_first_leg_hb_seen — at least one leg already seen).
// Exactly the complement of any_present_leg_silent over the present legs, through
// the same rx_older_than: a stamp newer than `now` reads ALIVE here (BUG-93).
static bool all_present_legs_alive() {
  const uint64_t now = micros64();   // interval clock — never the steppable wall
  for (uint8_t i = 0; i < NUM_LEGS; ++i)
    if (leg_present(i) &&
        rx_older_than(now, atomic_read_u64(&axes[i].last_rx_us), CAN_AXIS_SILENCE_TIMEOUT_US))
      return false;
  return true;
}

// Reset the soft-reset budget + transient flags (mirror motors.clear_error_flags).
static void clear_error_flags() {
  s_fatal_error = false;
  s_undervoltage_error = false;
  s_soft_reset_attempts = 0;
}
// Zero the per-axis disarm_reason cache (mirror can_node._clear_errors →
// motor_state.clear_disarm_reasons). The disarm_reason cache is written ONLY by the
// Get_Error RX decode, so after a CLEAR a stale nonzero disarm would otherwise persist
// until the next Get_Error frame; during that window evaluate_errors would read the
// stale disarm (any_disarmed=true) and re-enter the soft-reset/fatal branch, re-faulting
// the state the operator just cleared. Kept a SEPARATE function from clear_error_flags()
// to preserve the 1:1 structural mirror of the Python (which calls clear_error_flags()
// and clear_disarm_reasons() as distinct steps). Scoped to NUM_AXES (hand
// parity with can_node, which clears the hand too). Mirrors ONLY disarm_reason, NOT
// active_errors: active_errors self-heals on the next Get_Error, and zeroing it could
// mask a still-active error.
static void clear_disarm_reasons() {
  for (uint8_t i = 0; i < NUM_AXES; ++i) axes[i].disarm_reason = 0;
}
// Send clear_errors to all axes incl. the hand (mirror can_node
// ._clear_errors), only if the bus is up — never command a dead bus. Returns true
// iff it actually sent.
static bool clear_errors_can() {
  if (s_fatal_can_error) return false;
  // TxCls::SAFETY (2026-08-24): the dedicated safety-deferral counter. A deferred
  // safety frame still transmits, in order, and drains in ~0.1-1 ms — so this is a
  // WATCH SIGNAL, not a fault: nothing here retries, and only TxResult::FAILED
  // (which this call site has always ignored) would mean the frame never left.
  for (uint8_t i = 0; i < NUM_AXES; ++i) can_jugglebot_tx(ODrive::encode_clear_errors(i), TxCls::SAFETY);  // NUM_AXES incl. hand (aligns rpc.cpp AXIS_ALL)
  clear_error_flags();
  clear_disarm_reasons();   // mirror can_node._clear_errors → clear_disarm_reasons
  return true;
}

// External CLEAR_ERRORS RPC resets the auto-retry budget (mirrors the operator path)
// AND is the SOLE release path for the guard E-STOP latch. The latch
// reset must live HERE, not in clear_error_flags() — clear_error_flags is also called
// by the internal soft-reset / UV-recovery auto-retry (clear_errors_can), and letting
// those internal paths release the guard E-STOP would defeat the latch (e.g. an ODrive
// UV bounce auto-clearing a motor-overspeed E-STOP with no operator ack).
void fault_notify_clear_errors() {
  clear_error_flags();
  clear_disarm_reasons();   // mirror can_node._clear_errors → clear_disarm_reasons (else the
                            // stale disarm cache re-faults until the next Get_Error frame)
  s_estop_latched = false;
  s_estop_state = JbUdp::FaultState::NONE;
  s_hand_stall_latched = false;   // FW 48: the operator has acknowledged the Hand stall
  // Release the CAN_BUS_DOWN trip identity (the operator has acknowledged it) but
  // KEEP s_can_fault_count — a per-session trip census that an operator clear can
  // zero would make the second trip of a sitting indistinguishable from the first.
  s_can_fault_leg    = 0xFF;
  s_can_fault_age_ms = 0;
}

// FW 52 (BUG-99 D2): see fault_machine.h. One axis's cache, nothing global.
void fault_notify_clear_axis_errors(uint8_t axis) {
  if (axis < NUM_AXES) axes[axis].disarm_reason = 0;
}

// External REBOOT_ODRIVES RPC arms the bounded watchdog-suppression latch:
// the deliberate reboot silence must not be read as a CAN loss. Bounded by
// s_reboot_deadline_us (the blind-spot backstop). Called from the RPC/UDP-RX task; the
// 64-bit deadline is written atomically (read by the fault task's watchdog_and_stow).
// s_reboot_saw_stale is reset here so a fresh reboot cannot inherit a stale "saw" from
// a prior one (which could release the new latch early). s_reboot_in_progress is
// published LAST so the fault task never observes an armed latch with a stale deadline.
void fault_notify_reboot_started() {
  atomic_write_u64(&s_reboot_deadline_us, micros64() + REBOOT_WATCHDOG_SUPPRESS_US);  // interval deadline
  s_reboot_saw_stale = false;
  s_reboot_in_progress = true;
}

// ── Port of _handle_error determination ───────────────────────────────────────
static void evaluate_errors() {
  bool no_active = true, no_disarm = true, any_disarmed = false, any_cl = false;
  bool all_uv_only = true;
  // iterate NUM_AXES (legs 0-5 + HAND axis 6), NOT NUM_LEGS. can_node
  // _handle_error evaluates over states[:len(JUGGLEBOT_AXES)] = 7 (incl. the hand),
  // so a HAND active-error or hand disarm-while-CLOSED_LOOP must set s_fatal_error /
  // ESTOP here too (else the firmware diverges from can_node — the standing hand-gap
  // note). See the DELIBERATE per-path scope split documented at the top of this file.
  for (uint8_t i = 0; i < NUM_AXES; ++i) {
    const uint32_t ae = axes[i].active_errors;
    const uint32_t dr = axes[i].disarm_reason;
    if (ae != 0) no_active = false;
    if (dr != 0) { no_disarm = false; any_disarmed = true; }
    if (axes[i].axis_state == ODriveState::CLOSED_LOOP) any_cl = true;
    if (!(dr == 0 || dr == ERR_DC_BUS_UNDER_VOLTAGE)) all_uv_only = false;
    if (ae & ERR_DC_BUS_UNDER_VOLTAGE) s_undervoltage_error = true;
  }

  // All axes fully clean — safe to clear everything (NB: does NOT reset the
  // soft-reset budget; only an explicit CLEAR_ERRORS does — bounce-loop guard).
  if (no_active && no_disarm) {
    s_fatal_error = false;
    s_undervoltage_error = false;
    return;
  }

  bool is_fatal = false;
  if (!no_active) is_fatal = true;                       // active errors → fatal
  if (any_disarmed && any_cl) is_fatal = true;           // disarmed while CLOSED_LOOP → fatal

  if (any_disarmed && !any_cl) {                         // disarmed, none CLOSED_LOOP → try one clear
    if (s_soft_reset_attempts < MAX_SOFT_RESET_ATTEMPTS) {
      // Only consume the budget if the clear actually went out (bus up).
      // clear_errors_can resets the budget to 0 on success; the +1 then makes it
      // exactly one auto-retry. On a down bus it is a no-op and the budget is
      // preserved (the CAN-down watchdog owns that case).
      if (clear_errors_can()) s_soft_reset_attempts += 1;
    } else {
      is_fatal = true;                                   // budget exhausted → fatal
    }
  }

  // Undervoltage recovery: every disarm is 0-or-undervoltage and there WAS a
  // disarm ⇒ the bus dropped and recovered; clear undervoltage (+ auto-clear if
  // nothing else is fatal).
  if (no_active && all_uv_only && any_disarmed) {
    s_undervoltage_error = false;
    if (!is_fatal) { clear_errors_can(); return; }
  }

  if (is_fatal) s_fatal_error = true;
}

// ── Deferred-stow CONFIRM (FW 53) ─────────────────────────────────────────────
static void end_stow() {
  interp_end_stow();
  // I-FW-23 (FEAT-76): the deferred stow's end restores the flight current limit
  // of every Leg it lowered (after the IDLE or freeze frames of this tick).
  stow_limit_restore_tx((uint8_t)((1u << NUM_LEGS) - 1u));
  s_stowing = false;
  s_stow_pending = false;
  s_stow_confirming = false;
}

// One fault tick of CONFIRM. The interp keeps streaming the Stow target (0 rev,
// v = 0) and output stays enabled (s_stowing), so a lagging Leg keeps closing on
// Stow under its own position loop. A Leg already IDLE (dropped) satisfies the
// predicate and does not block. A guard E-STOP is deliberately not an input: the
// descent to Stow is the safety response (see evaluate_guard).
static void stow_confirm_step(uint64_t now) {
  uint8_t present = 0;
  for (uint8_t i = 0; i < NUM_LEGS; ++i) if (leg_present(i)) present |= (uint8_t)(1u << i);
  if (leg_idle_permitted(now)) {
    for (uint8_t i = 0; i < NUM_LEGS; ++i) {
      const uint8_t bit = (uint8_t)(1u << i);
      if (!(present & bit) || (s_stow_idled & bit)) continue;
      // ARRIVAL_RETRY: the predicate held just above, so a refusal here is a frame
      // landing inside the tick; it is silent (no HELD, no census), not a held Leg.
      if (odrive_set_state_tx(i, ODriveState::IDLE, TxCls::SAFETY, Who::ARRIVAL_RETRY) == DeResult::SENT) {
        s_stow_idled |= bit;
        leg_held_clear(i);   // an earlier HELD (a previous event) must not outlive the IDLE
      }
    }
    // A refused or unsent IDLE (the gate flipped inside the tick, a full TX queue)
    // is asked for again next tick, still under the predicate.
    if ((uint8_t)(present & ~s_stow_idled) == 0) { end_stow(); return; }
  }
  if (now >= s_stow_confirm_t0_us && now - s_stow_confirm_t0_us >= STOW_CONFIRM_TIMEOUT_US) {
    // No confirmation in GENTLE_MOVE_TIMEOUT_S: never IDLE above Stow. End the
    // stream FIRST (a later stream frame would overwrite the hold), then freeze each
    // present Leg not reporting IDLE at its MEASURED position only, clamped to its
    // stroke; leg_freeze_tx sets HELD (and sends nothing on a stale encoder: the Leg
    // then holds the last streamed Stow setpoint).
    // Input mode (FW 53 audit follow-up): the stow stream (leg_interp.cpp
    // interp_begin_stow / the s_stow_active branch of interp_isr, the Leg lane since
    // FW 57 U2) sends 500 Hz
    // set_input_pos(pos, vel_ff) and never sets an input mode, so the Legs are in
    // whatever mode they last had: PASSTHROUGH after the host's lane configure (the
    // Armed case the stream is built for), TRAP_TRAJ after a bare ACTIVATE or
    // DEACTIVATE, or the drive's saved mode after a power cycle. In PASSTHROUGH a
    // set_input_pos is an unprofiled step, so the target carries NO trapezoid
    // stopping distance (stopping_distance = false): the measured position commands
    // no motion in PASSTHROUGH and is a profiled move in TRAP_TRAJ.
    // Clearing the pending stow keeps DEACTIVATE / HOME / REBOOT available.
    interp_end_stow();
    for (uint8_t i = 0; i < NUM_LEGS; ++i) {
      const uint8_t bit = (uint8_t)(1u << i);
      if (!(present & bit) || (s_stow_idled & bit)) continue;
      if (axes[i].axis_state == ODriveState::IDLE) continue;
      (void)leg_freeze_tx(i, STOW_WINDOW_MIN_REV, STROKE_MAX_REV[i], /*stopping_distance=*/false);
    }
    end_stow();
  }
}

// ── CAN3 watchdog + deferred stow ─────────────────────────────────────────────
static void watchdog_and_stow() {
  for (uint8_t i = 0; i < NUM_LEGS; ++i)
    if (axes[i].heartbeat_seen) { s_first_leg_hb_seen = true; break; }

  // Mark per-axis staleness for telemetry.
  const uint64_t now = micros64();   // interval clock — never the steppable wall
  for (uint8_t i = 0; i < NUM_AXES; ++i)
    axes[i].heartbeat_stale = axes[i].heartbeat_seen &&
                              rx_older_than(now, atomic_read_u64(&axes[i].last_heartbeat_us),
                                            CAN_AXIS_SILENCE_TIMEOUT_US);

  // Ball Butler heartbeat staleness (CAN1, BB_HEARTBEAT_TIMEOUT_US = 0.5 s).
  // Information-only — no fault response is triggered by BB silence (the CAN3
  // watchdog below is the safety-relevant one); this just keeps bb_state.
  // heartbeat_stale in sync for the [bb] diag print and upstream HeartbeatT2J.
  bb_state.heartbeat_stale = bb_state.heartbeat_seen &&
      rx_older_than(now, atomic_read_u64(&bb_state.last_heartbeat_us), BB_HEARTBEAT_TIMEOUT_US);
      // ^ atomic (review fix): the last bare last_heartbeat_us read the torn-u64 hardening sweep
      //   missed — the CAN3-decode writer (task_can_rx, prio 5) can preempt this
      //   fault-task (prio 3) read between its two 32-bit loads → a torn u64. Info-only
      //   (BB silence drives no fault/stow), but keep it torn-free like its siblings.

  // Reboot-in-progress latch. A REBOOT_ODRIVES RPC armed a bounded
  // suppression of the CAN-loss detector so the deliberate reboot silence is not read
  // as a real loss. Release on fresh-leg-heartbeats-AFTER-going-stale (the ODrives
  // came back — the common case, far tighter than the deadline) OR at the bounded
  // deadline (the failure-case backstop: a real loss coinciding with a reboot is
  // caught here, at most REBOOT_WATCHDOG_SUPPRESS_US late). The s_reboot_saw_stale
  // gate is essential: a latch armed while the legs are STILL fresh (the reboot
  // frames have not yet silenced them) must not release immediately on that same
  // freshness — only a fresh reading AFTER the legs have actually gone stale proves
  // the reboot completed. Runs BEFORE detection so the AND below sees the released state.
  if (s_reboot_in_progress) {
    if (any_present_leg_silent()) s_reboot_saw_stale = true;
    if ((s_reboot_saw_stale && all_present_legs_alive()) ||
        now >= atomic_read_u64(&s_reboot_deadline_us)) {
      s_reboot_in_progress = false;
    }
  }

  // Detection: CAN3 leg heartbeats went stale → fatal_can_error + arm the stow.
  // ANDs !s_reboot_in_progress so a deliberate reboot's silence does not false-trip
  // a spontaneous loss never arms that latch, so it detects as before.
  if (s_first_leg_hb_seen && any_present_leg_silent() && !s_fatal_can_error
      && !s_reboot_in_progress) {
    s_fatal_can_error = true;
    s_stow_pending = true;            // canonical arm point — independent of any host path
    if (s_stowing) { interp_end_stow(); s_stowing = false; }  // bus re-dropped mid-descent → re-arm
    s_stow_confirming = false; s_stow_idled = 0;   // FW 53: a re-drop in CONFIRM re-arms too
    // Latch WHICH leg and HOW stale, at the trip instant (FW 23). Re-scanned
    // rather than threaded out of the predicate so the predicate stays a pure
    // boolean; the scan runs only on the trip edge (!s_fatal_can_error above).
    uint32_t age_ms = 0;
    const uint8_t silent = first_silent_leg(&age_ms);
    s_can_fault_leg    = silent;
    s_can_fault_age_ms = age_ms;
    if (s_can_fault_count != 0xFFFFu) ++s_can_fault_count;   // saturate, never wrap to "no trips"
  }

  // Confirmed reconnect: leg heartbeats fresh again → clear fatal, run the stow.
  // Mutual exclusion with homing: the homing task drives its own
  // velocity frames on CAN3 (and aborts to IDLE the instant fault_can_bus_down
  // latched, well before this reconnect branch can fire), so in practice homing
  // is already done by here. The !homing_active() guard makes that invariant
  // explicit — never let the position-streamed stow and a homing move co-drive a
  // leg; the stow stays pending and runs the next cycle once homing finishes.
  if (s_fatal_can_error && all_present_legs_alive()) {
    s_fatal_can_error = false;
  }
  // Start the armed stow once the bus is confirmed back and no cold-start move is
  // driving a Leg. FW 53 (U3 Finding 1): this used to be evaluated only inside the
  // reconnect branch above, in the same pass that cleared s_fatal_can_error, so a
  // stow blocked by a move at that tick was never evaluated again: the pending latch
  // then refused HOME / ACTIVATE / DEACTIVATE until a reboot. Evaluated every tick
  // now; an unblocked stow still starts in the reconnect tick (s_stow_pending is set
  // only together with s_fatal_can_error, and cleared when a stow ends).
  if (!s_fatal_can_error && s_stow_pending && !s_stowing && all_present_legs_alive()
      && !homing_active() && !activate_active() && !deactivate_active()) {
    // I-FW-23 (FEAT-76): every present Leg descends under the Stow current limit,
    // put on the wire before the first Stow knot; end_stow restores it. A re-drop
    // mid-descent sends nothing (dead bus) and keeps the bits: the re-armed stow
    // lowers again and its end restores; ACTIVATE's SETUP pushes the flight limit
    // regardless.
    for (uint8_t i = 0; i < NUM_LEGS; ++i)
      if (leg_present(i)) (void)stow_limit_lower_tx(i);
    interp_begin_stow();              // profiled velocity-limited descent to the off pose
    s_stowing = true;
  }

  // Stow progress. FW 53 (I-FW-19, fw53_design.md 3.3): the COMMANDED completion
  // no longer IDLEs the Legs (FW 52 IDLE'd all six here whatever the encoders said,
  // dropping a lagging Leg from wherever it was). It starts CONFIRM, evaluated in
  // this same tick, so a Platform already at Stow is IDLE'd exactly when FW 52 did.
  if (s_stowing) {
    if (!s_stow_confirming && interp_stow_complete()) {
      s_stow_confirming = true;
      s_stow_confirm_t0_us = now;
      s_stow_idled = 0;
    }
    if (s_stow_confirming) stow_confirm_step(now);
  }
}

// ── Guard mode + output gate (port of motor_guard staleness/overspeed) ────────
static bool jetson_link_up() {
  const uint64_t last = udp_last_rx_us();
  if (last == 0) return false;
  // Not rx_older_than, and safe without it: the stamp is read BEFORE the clock,
  // so a preempting writer can only make micros64() later, never `last` newer.
  return (micros64() - last) <= JETSON_LINK_TIMEOUT_US;   // interval: udp_last_rx_us is mono
}

static void evaluate_guard() {
  // E-STOP conditions (motor_guard._check_safety).
  bool estop = false;
  uint8_t state = JbUdp::FaultState::NONE;

  // Motor overspeed. Legs against MAX_MOTOR_VEL_RPS (16.5); the hand against
  // its OWN HAND_MAX_MOTOR_VEL_RPS (345 = 1.15× the 300 rev/s ceiling — FW 17,
  // Phase 0 Decision 4). The leg bound must NEVER be applied to axis 6 (a legacy
  // stroke peaks at 221 rev/s — 16.5 would trip on every hand move), and until
  // this guard the planner cap was the only practical hand overspeed backstop
  // short of the ODrive's own 1200 rev/s trip. Unconditional like the leg check
  // (no mpc_active gate): 345 is above any physically-planned hand speed under
  // EITHER master, so it never false-trips a legacy stroke.
  for (uint8_t i = 0; i < NUM_AXES; ++i) {
    float v = axes[i].vel_rps; if (v < 0) v = -v;
    const float bound = (i == HAND_AXIS) ? HAND_MAX_MOTOR_VEL_RPS : MAX_MOTOR_VEL_RPS;
    if (v > bound) { estop = true; state = JbUdp::FaultState::MOTOR_OVERSPEED; break; }
  }
  // Setpoint staleness (the hard link-fault trigger). The `MPC_` prefix this
  // constant carried until FW 18 was historical: the producer is the trajectory
  // node's 40 Hz Setpoint stream, and has been since the MPC chain was removed.
  // FW 34 (BUG-20): the age runs from max(last setpoint, arm edge). A dead stream
  // after an arm still trips SETPOINT_STALENESS_US after the ARM; a live stream
  // that dies mid-Attempt still trips that long after its last frame. Both stamps
  // are read BEFORE now: a setpoint or arm landing between the reads would
  // otherwise sit after `now` and wrap the u64 age into a false trip.
  const uint64_t last_sp = interp_last_setpoint_us();
  const uint64_t arm_us  = atomic_read_u64(&s_arm_edge_us);
  const uint64_t now_sp  = micros64();
  const uint64_t ref_us  = (last_sp > arm_us) ? last_sp : arm_us;
  const uint64_t age = now_sp - ref_us;   // interval: both stamps mono
  const bool ever_cmd = last_sp != 0;
  // A setpoint has been accepted since the current arm edge. Until one has, the
  // interp's latched base is the PREVIOUS stream's last frame, so the output gate
  // below stays shut rather than enabling onto it; the grace above makes that a
  // hold, not a latch, for one staleness bound. A bridge that has NEVER accepted
  // a setpoint has no previous base (the interp has not latched, so it transmits
  // nothing until a frame lands) and keeps the pre-FW 34 gate: output opens with
  // the guard and the first frame transmits on its own tick.
  const bool sp_since_arm = !ever_cmd || last_sp >= arm_us;
  if (!estop && ever_cmd && s_mpc_active && age > SETPOINT_STALENESS_US) {
    estop = true; state = JbUdp::FaultState::SETPOINT_STALE;
  }
  // Max deviation: the incoming setpoint command (interp base = u0) diverged too far
  // from the encoder — catches stale zeros / sign errors / runaway command
  // sources (motor_guard.py:539-551, checked at command-arrival not per-tick).
  // Capture the crossing (leg/dev/u0/enc) locally; it is frozen into the latch
  // snapshot below ONLY on the first trip (so a later tick can't overwrite it).
  uint8_t md_leg = 0xFF;
  float   md_dev = 0.0f, md_u0 = 0.0f, md_enc = 0.0f;
  if (!estop && s_mpc_active && interp_have_latched()) {
    for (uint8_t i = 0; i < NUM_LEGS; ++i) {
      // Only check present legs. An absent leg reads pos_rev=0; a
      // nonzero u0 broadcast to it (the production MPC sends 6 leg targets) would
      // false-trip the E-STOP. No-op on the full robot.
      if (!leg_present(i)) continue;
      const float u0  = interp_base_pos(i);
      const float enc = axes[i].pos_rev;
      const float dev = u0 - enc;
      if (fabsf(dev) > MAX_DEVIATION_REV) {
        estop = true; state = JbUdp::FaultState::MAX_DEVIATION;
        md_leg = i; md_dev = dev; md_u0 = u0; md_enc = enc;
        break;
      }
    }
  }

  // ── Hand deviation (FW 17, MAX_DEVIATION_HAND_REV — ARMED at boot since FW 21; `hand7 observe` for a bench read) ──────────
  // The residual itself is computed in the 500 Hz interp tick (velocity-
  // compensated both sides: raw interpolated command vs the age-extrapolated
  // encoder — Phase 0 Decision 4; the leg guard's u0-vs-raw-encoder shape would
  // read 2.2–3.5 rev of honest telemetry lag as deviation at 221 rev/s). This
  // task LATCHES off the tick's verdict: the exceed-tick counter advancing
  // since the last poll is the trip. The delta is SAMPLED UNCONDITIONALLY every
  // tick (before any gate) so a disarmed/observing/legacy window can never bank
  // a stale delta that fires on the first armed poll.
  const uint32_t hand_dev_over = interp_hand_dev_over_ticks();
  // STRICTLY GREATER, not `!=` (FW 18). The counter is cumulative and
  // single-writer, so it can only ever RISE — except across the `hand7 reset`
  // console verb, which zeroes it. Under `!=` that zeroing looked exactly like
  // fresh exceed ticks and would have latched a spurious MAX_DEVIATION E-STOP on
  // the next 10 Hz tick whenever the guard was armed. `>` makes any DECREASE
  // (a reset, or the 2^32 wrap that needs 99 days of continuous exceed ticks at
  // 500 Hz) a no-op instead of a trip, and is otherwise identical. `>` alone
  // reopens a one-poll masking window across a reset, though: if s_hand_dev_over_prev
  // (this task's baseline) is P at the moment of `hand7 reset` and k genuine
  // exceed ticks land before the next 10 Hz poll, `k > P` is false whenever
  // k <= P, so no trip fires despite the guard being armed. Closed by having
  // `interp_hand_counters_reset()` call fault_hand_dev_prev_reset() so a reset
  // re-baselines BOTH sides of this comparison atomically, not just the counter.
  const bool hand_dev_new = (hand_dev_over > s_hand_dev_over_prev);
  s_hand_dev_over_prev = hand_dev_over;
  // ARMED BY DEFAULT since FW 21 (skill-stack R1): interp_hand_dev_guard_armed()
  // boots true, so the first tick of the first sitting can already E-STOP.
  // `hand7 observe` lowers it for a bench read of the max residual
  // ([hand7] dev_max=) and `hand7 arm` puts it back. Same latch, same snapshot
  // machinery, same CLEAR_ERRORS-only release as the leg guard — the snapshot's
  // axis is HAND_AXIS (6), its "u0" the raw command and its "enc" the
  // age-extrapolated feedback at the worst-residual tick.
  // The gate is the LANE, not a mastery latch: the bridge is the only hand
  // master, so "the interp is driving the hand under an armed output" is the
  // whole precondition.
  if (!estop && hand_dev_new && interp_hand_dev_guard_armed()
      && s_mpc_active && interp_hand_lane_active()) {
    estop = true; state = JbUdp::FaultState::MAX_DEVIATION;
    md_leg = HAND_AXIS;
    // Trip-dedicated snapshot (2026-09-02 review fix): the residual trio at the
    // exceed tick that fired THIS trip — NOT interp_hand_dev_max(), which is
    // boot-cumulative and can freeze an older, larger observe-block excursion
    // (with its cmd/fb pair) into the latch, misattributing the trip in
    // /link_status and bags.
    md_dev = interp_hand_dev_trip_dev();
    md_u0  = interp_hand_dev_trip_cmd();
    md_enc = interp_hand_dev_trip_fb();
  }

  // Motor feedback staleness (port of motor_guard MOTOR_FB_STALENESS_S=0.15,
  // motor_guard.py:884-891). Suppress output if a PRESENT leg's encoder feedback
  // has gone stale — the fast guard for a frozen feedback loop. MAX_DEVIATION above
  // only catches a freeze while the command is moving AWAY from the frozen encoder;
  // a HOLD freeze (cmd ≈ frozen enc) would otherwise go unnoticed and fly blind.
  // Recoverable, NOT a latched E-STOP: output re-enables when feedback returns,
  // mirroring motor_guard's command suppression. Present-scoped + mpc_active/latched
  // gated exactly like MAX_DEVIATION (so it never false-trips pre-arm, when
  // pos_timestamp_us is still 0). pos_timestamp_us is stamped micros64() on each
  // encoder RX (can_buses.cpp), so this monotonic clock comparison is consistent.
  bool fb_stale = false;
  if (s_mpc_active && interp_have_latched()) {
    const uint64_t now = micros64();   // interval clock — never the steppable wall
    for (uint8_t i = 0; i < NUM_LEGS; ++i) {
      // atomic_read_u64: a naked u64 load is two 32-bit reads on Cortex-M7, and
      // task_can_rx (the writer, higher priority) can preempt between them — a
      // torn timestamp here makes the staleness guard flap in BOTH directions.
      // now > ts guards the ordering half of the hazard: the prio-5 writer can
      // stamp AFTER our `now` capture, and an unclamped subtraction would wrap
      // past the threshold — a false one-tick MOTOR_FB_STALE (~100 ms output
      // suppression) on the live leg path. That guard is rx_older_than (BUG-93
      // made it the one enforcement point for every age test in this file).
      const uint64_t ts = atomic_read_u64(&axes[i].pos_timestamp_us);
      if (leg_present(i) && rx_older_than(now, ts, MOTOR_FB_STALENESS_US)) {
        fb_stale = true; break;
      }
    }
  }
  // ── The hand (axis 6) — FW 27 ──────────────────────────────────────────────
  // The loop above stops at NUM_LEGS, so until FW 26 a hand whose encoder went
  // silent kept streaming on an age-capped extrapolated anchor forever. The
  // hand needs this MORE since FW 27: its deviation guard now ignores exceed
  // ticks on an anchor older than HAND_DEV_FRESH_US (30 ms), so this rule is
  // what bounds that blind window. Same 150 ms threshold, same recoverable
  // suppression, same shared output gate as a leg (interp_set_output_enabled
  // below gates the hand's TX too — leg_interp.cpp `out_en`; there is no
  // separate hand output path to stop). Gated like the hand DEVIATION guard:
  // mpc_active AND the hand lane active (the interp is driving the hand) — a
  // legs-only session never streams the hand, so its feedback age is not a
  // reason to stop the legs. hts == 0 (axis 6 never reported) is skipped: the
  // interp already transmits nothing for an unseen hand (unseen_skips), so
  // there is no hand output to suppress. Same torn-read (atomic_read_u64) and
  // ordering (now > ts) discipline as the leg loop.
  if (!fb_stale && s_mpc_active && interp_hand_lane_active()) {
    const uint64_t now = micros64();
    const uint64_t hts = atomic_read_u64(&axes[HAND_AXIS].pos_timestamp_us);
    if (hts != 0 && rx_older_than(now, hts, MOTOR_FB_STALENESS_US)) fb_stale = true;
  }

  // Latch the guard E-STOP: once any guard condition trips, hold it
  // (sticky guard_mode==ESTOP + output gated off) until fault_notify_clear_errors().
  // The `&& !s_estop_latched` freezes the reported reason at the FIRST trip (mirrors
  // motor_guard._check_safety's early-return pinning self._fault_state). fb_stale is
  // NOT latched — it is deliberately recoverable.
  if (estop && !s_estop_latched) {
    s_estop_latched = true; s_estop_state = state;
    // Freeze the MAX_DEVIATION snapshot at the crossing (only when that is the
    // latching reason; md_leg==0xFF for the overspeed/stale paths).
    if (state == JbUdp::FaultState::MAX_DEVIATION) {
      s_max_dev_latch_leg = md_leg;
      s_max_dev_latch_dev = md_dev;
      s_max_dev_latch_u0  = md_u0;
      s_max_dev_latch_enc = md_enc;
    }
  }

  // Fault-state reporting priority (highest-severity active condition wins).
  if (s_fatal_can_error)        s_fault_state = JbUdp::FaultState::CAN_BUS_DOWN;
  else if (s_fatal_error)       s_fault_state = JbUdp::FaultState::ODRIVE_FATAL;
  else if (s_hand_stall_latched) s_fault_state = JbUdp::FaultState::HAND_STALL;   // FW 48: outranks the frozen guard reason
  else if (s_estop_latched)     s_fault_state = s_estop_state;
  else if (fb_stale)            s_fault_state = JbUdp::FaultState::MOTOR_FB_STALE;
  else if (!jetson_link_up())   s_fault_state = JbUdp::FaultState::LINK_LOST;
  else                          s_fault_state = JbUdp::FaultState::NONE;

  // Guard mode. The latched E-STOP holds ESTOP across ticks (not the instantaneous
  // `estop`) until an operator clear.
  // FW 48: a Hand stall latch holds the Legs exactly as a Hand ODrive fault
  // (ODRIVE_FATAL) does: guard ESTOP, output gated, ODrives hold their setpoint.
  if (s_estop_latched || s_fatal_error || s_hand_stall_latched)
                                                    s_guard_mode = JbUdp::GuardMode::ESTOP;
  else if (s_mpc_active && jetson_link_up() && !s_fatal_can_error)
                                                    s_guard_mode = JbUdp::GuardMode::ENABLED;
  else                                              s_guard_mode = JbUdp::GuardMode::DISABLED;

  // Output gate. NEVER command a dead bus. During a deferred stow, output stays
  // on so the descent reaches CAN3 (stow only runs post-reconnect, so the bus is
  // confirmed up). Otherwise output requires the guard ENABLED and no fatal.
  //
  // Stow vs fatal/E-STOP (DELIBERATE, not an oversight): an in-progress
  // stow is allowed to complete even if s_estop_latched / s_fatal_error trips
  // mid-descent. Aborting the stow (gating output off) would disarm the raised legs
  // → gravity drop — strictly worse than finishing the controlled, velocity-limited
  // descent to the off pose, which IS the safety response. (The velocity limit
  // bounds any overspeed during the descent.) The one condition that legitimately
  // interrupts a stow is a bus RE-DROP, which re-arms it (watchdog_and_stow sets
  // s_stowing=false and re-latches s_stow_pending). A guard E-STOP still latches and
  // holds AFTER the stow completes — it simply does not pre-empt the descent.
  bool allow = false;
  bool hold_flush = false;   // BUG-19 (FW 35): the disable is a MOTOR_FB_STALE suppression ONLY
  if (s_stowing) {
    allow = true;   // stow descent integrates its own position; not encoder-gated
  } else {
    const bool allow_but_fb = (s_guard_mode == JbUdp::GuardMode::ENABLED) && !s_fatal_can_error
            && !s_fatal_error && !s_estop_latched && !s_hand_stall_latched
            && sp_since_arm;   // FW 34: never drive the previous stream's base after an arm
    allow = allow_but_fb && !fb_stale;
    // For the Legs, every other reason output is off forbids the flush frame: an E-STOP latch
    // or fatal transmits nothing new, a dead bus is never commanded, a disarm or
    // link loss is not a suppression. Only "would stream, but feedback is stale"
    // earns the one vel_ff = 0 hold frame per Leg lane (leg_interp.cpp s_hold_flush_ok).
    // FW 49 (BUG-105): this flag now scopes the LEGS only. The Hand's vel_ff is
    // zeroed by the interp on every suppress edge regardless (it stays in
    // Closed-loop on a Soft E-stop, a disarm or a link loss, and its FW 22 tau
    // drain already transmitted there), so nothing here changed.
    hold_flush = allow_but_fb && fb_stale;
  }
  interp_set_output_enabled(allow, hold_flush);
}

void fault_notify_hand_stall() { s_hand_stall_latched = true; }
bool fault_hand_stall_latched() { return s_hand_stall_latched; }

void fault_hand_dev_prev_reset() {
  s_hand_dev_over_prev = 0;
}

void fault_machine_init() {
  s_fatal_error = s_undervoltage_error = s_fatal_can_error = false;
  s_soft_reset_attempts = 0;
  s_stow_pending = s_stowing = s_first_leg_hb_seen = false;
  s_stow_confirming = false; s_stow_confirm_t0_us = 0; s_stow_idled = 0;
  s_estop_latched = false;
  s_estop_state = JbUdp::FaultState::NONE;
  s_hand_stall_latched = false;
  s_max_dev_latch_leg = 0xFF;
  s_max_dev_latch_dev = s_max_dev_latch_u0 = s_max_dev_latch_enc = 0.0f;
  s_can_fault_leg = 0xFF;
  s_can_fault_age_ms = 0;
  s_can_fault_count = 0;
  s_hand_dev_over_prev = 0;
  s_reboot_in_progress = s_reboot_saw_stale = false;
  atomic_write_u64(&s_reboot_deadline_us, 0);
  atomic_write_u64(&s_arm_edge_us, 0);   // FW 34: no arm edge yet (0 ⇒ the pre-FW 34 age)
  s_guard_mode = JbUdp::GuardMode::DISABLED;
  s_fault_state = JbUdp::FaultState::NONE;
  interp_set_output_enabled(false);
}

static void fault_step_impl();
void fault_step() {
  fault_step_impl();
  // FW 57 U5 (I-FW-25): the deferred Stow owns every Leg while it descends.
  ladder_publish(JbUdp::LadderId::DEFERRED_STOW, s_stowing, (uint8_t)((1u << NUM_LEGS) - 1u), 0,
                 s_stowing ? (uint8_t)((1u << NUM_LEGS) - 1u) : (uint8_t)0);
}
static void fault_step_impl() {
  evaluate_errors();
  watchdog_and_stow();
  evaluate_guard();
}

uint8_t fault_state()        { return s_fault_state; }
uint8_t fault_guard_mode()   { return s_guard_mode; }
bool    fault_can_bus_down() { return s_fatal_can_error; }
bool    fault_stow_pending() { return s_stow_pending; }
bool    fault_mpc_active()   { return s_mpc_active; }

// MAX_DEVIATION latch-event snapshot (frozen at the crossing; 0xFF leg ⇒ none).
uint8_t fault_max_dev_leg()   { return s_max_dev_latch_leg; }
float   fault_max_dev_value() { return s_max_dev_latch_dev; }
float   fault_max_dev_u0()    { return s_max_dev_latch_u0; }
float   fault_max_dev_enc()   { return s_max_dev_latch_enc; }
// Per-axis ODrive heartbeat-stale mask (FW 23), bit i = axis i (0-5 legs, 6 hand).
// REPORT-ONLY: uplinked as HeartbeatT2J flags bits 16-22 and read by nothing in
// this firmware. It lives HERE, beside the heartbeat_stale bookkeeping and the
// silence predicate it must not be confused with, so the native harness compiles
// and asserts it — the heartbeat uplink in the .ino is not natively compilable,
// and an untested producer is how the pre-FW-23 per-axis staleness ended up
// computed-and-discarded in the first place.
//
// Threshold is CAN_HEARTBEAT_STALE_US (0.5 s = 5 lost heartbeats), NOT the 2.0 s
// CAN_AXIS_SILENCE_TIMEOUT_US the fatal predicate uses: the dropout worth
// REPORTING is far smaller than the silence worth STOWING for, and the load-gated
// per-leg frame loss this measures lives well below 2 s. An axis that has never
// heartbeated reads 0 (not stale) — presence is the DIAGNOSTIC heartbeat_seen bit.
uint32_t fault_hb_stale_mask() {
  const uint64_t now = micros64();   // interval clock — never the steppable wall
  uint32_t m = 0;
  for (uint8_t i = 0; i < NUM_AXES; ++i)
    if (axes[i].heartbeat_seen &&
        rx_older_than(now, atomic_read_u64(&axes[i].last_heartbeat_us), CAN_HEARTBEAT_STALE_US))
      m |= (1u << i);
  return m;
}
uint8_t  fault_can_fault_leg()    { return s_can_fault_leg; }
uint32_t fault_can_fault_age_ms() { return s_can_fault_age_ms; }
uint16_t fault_can_fault_count()  { return s_can_fault_count; }

}  // namespace CanBridge
