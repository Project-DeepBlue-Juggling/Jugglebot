#pragma once
// =============================================================================
//  fault_machine.h — per-axis fault state machine + CAN3 watchdog + deferred stow
// =============================================================================
//  Ports the Jetson fault logic onto the Teensy:
//    * Per-axis error evaluation + fatal determination + soft-reset attempt
//      limiter + undervoltage gating — can_node.py:386-483 (_handle_error).
//    * CAN3 heartbeat watchdog + deferred-stow latch — can_node.py:1443-1530
//      (_watchdog_check) and 1098-1145 (_fault_response /
//      _actuators_intact_and_holding). The leg heartbeats arrive on CAN3 (the
//      Jugglebot core bus, per ADR-0013).
//    * MPC-staleness + motor-overspeed + max-deviation E-STOP — motor_guard.py:
//      843-864. This E-STOP now LATCHES: once any of the three guard
//      conditions trips, guard_mode stays ESTOP and interp output stays gated off
//      until an EXPLICIT operator CLEAR_ERRORS (fault_notify_clear_errors) — mirroring
//      motor_guard's sticky self.mode (only an operator disable/enable clears it).
//      The prior per-tick recompute auto-cleared the instant the transient cleared
//      and silently re-enabled 500 Hz leg streaming with no operator ack — unsafe.
//      (motor_guard needs disable-then-enable; the can-bridge re-enables once the
//      latch clears AND s_mpc_active/link/no-fatal-can still hold — a deliberate
//      one-step vs two-step difference, mpc_active being the Jetson's guard-ENABLE.)
//
//  The hard-won deferred-stow safety inversion from
//  logbook/2026-05-19-can-loss-fault-response-safety-inversion.md is preserved
//  EXACTLY (see fault_machine.cpp for the invariant comments):
//    1. CAN3 down  ⇒ NEVER command the dead bus (interp output gated off; the
//       leg ODrives autonomously hold their last CLOSED_LOOP setpoint).
//    2. On CAN3 loss detection, ARM the deferred-stow latch.
//    3. Execute the stow ONLY once the bus is CONFIRMED restored (fresh leg
//       heartbeats) — a profiled velocity-limited descent to the off pose.
//    4. If the stow half-completes (bus re-drops), RE-ARM the latch.
//    5. If the bus never returns, the terminal fail-safe is leg IDLE.
//
//  This is the single enforcement point for fault-stow on the Teensy — both the
//  CAN-loss watchdog and any explicit fault route through here.
// =============================================================================

#include <cstdint>

namespace CanBridge {

void fault_machine_init();
// Drive at FAULT_TASK_HZ (10 Hz). Evaluates errors + watchdogs, sets the guard
// mode / interp output gate / stow state, and updates the reported fault_state.
void fault_step();

// Set by the Jetson-heartbeat handler: is the MPC commanding (guard ENABLED on
// the Jetson)? Gates whether the interp output may be enabled.
void fault_set_mpc_active(bool active);

// An explicit operator CLEAR_ERRORS (RPC) resets the soft-reset auto-retry
// budget — mirrors can_node clear_error_flags (the one-shot auto-clear refills) —
// AND is the SOLE release path for the guard E-STOP latch. The internal
// soft-reset/UV auto-retry does NOT release the latch (only clear_error_flags,
// not this hook), so an ODrive bounce can't silently clear a guard E-STOP.
void fault_notify_clear_errors();
// FW 52 (BUG-99 D2): a PER-AXIS CLEAR_ERRORS that reached the wire. Zeroes that
// axis's disarm_reason cache only (the stale-cache re-fault the global clear also
// guards against). Releases NO global latch and does not refill the soft-reset
// budget: only the AXIS_ALL clear (fault_notify_clear_errors) does. No-op for an
// axis >= NUM_AXES.
void fault_notify_clear_axis_errors(uint8_t axis);

// A REBOOT_ODRIVES RPC arms a BOUNDED watchdog-suppression latch: the
// ~2–4 s heartbeat silence of a deliberate ODrive reboot must not be read as a CAN
// loss (which would falsely arm the 2026-05-19 deferred stow on reconnect). Armed
// ONLY here, so a SPONTANEOUS CAN loss (not preceded by a reboot) is completely
// unaffected — the deferred-stow inversion is fully preserved. Released on
// fresh-leg-heartbeats-AFTER-stale (the common case — the ODrives came back) OR at
// the bounded REBOOT_WATCHDOG_SUPPRESS_US deadline (the failure-case backstop, so a
// real loss coinciding with a reboot is still caught, at most one window late).
void fault_notify_reboot_started();

// Re-baseline the hand-deviation exceed-tick counter's fault-task-side
// baseline. Called from interp_hand_counters_reset() (the `hand7 reset`
// console verb) so a reset zeroes BOTH sides of the `>` comparison atomically
// — leg_interp.cpp's s_hand_dev_over_ticks AND this task's s_hand_dev_over_prev
// — instead of only the counter. Without this hook, `k` genuine exceed ticks
// landing in the first 10 Hz poll window after a reset (prev = P, counter now
// k) would be silently swallowed whenever k <= P: `k > P` is false, so no trip
// fires even though the guard is armed and the hand really did exceed. One
// small write, same discipline as the other `hand7` console writes (task
// context, single word, worst case losing or keeping one tick's increment
// across the reset instant).
void fault_hand_dev_prev_reset();

// FW 48 (BUG-123): the Hand lane stall guard (leg_activate.cpp) has commanded the
// Hand IDLE. Latches FaultState::HAND_STALL (reported above the frozen guard
// reason, below CAN_BUS_DOWN / ODRIVE_FATAL), holds guard_mode ESTOP and the
// interp output gate shut until an operator CLEAR_ERRORS. Idempotent.
void fault_notify_hand_stall();
bool fault_hand_stall_latched();

// Reported up via HeartbeatT2J.
uint8_t  fault_state();                  // JbUdp::FaultState
uint8_t  fault_guard_mode();             // JbUdp::GuardMode (ESTOP ⟺ estop || fatal_error)
bool     fault_can_bus_down();           // fatal_can_error (Jugglebot bus)
bool     fault_stow_pending();           // deferred-stow latch armed
bool     fault_mpc_active();             // s_mpc_active (J→T heartbeat bit0 — bench diag)

// MAX_DEVIATION latch-event snapshot, frozen at the crossing (2026-07-10 forensics),
// surfaced on HeartbeatT2J → /link_status. fault_max_dev_leg() == 0xFF ⇒ no
// MAX_DEVIATION latch has occurred since boot; otherwise it is the leg that crossed,
// with fault_max_dev_value()/u0()/enc() the deviation, commanded u0, and encoder at
// the trip. Persists across CLEAR_ERRORS; only fault_machine_init() resets it.
uint8_t  fault_max_dev_leg();
float    fault_max_dev_value();
float    fault_max_dev_u0();
float    fault_max_dev_enc();

// CAN_BUS_DOWN trip latch (FW 23), surfaced on HeartbeatT2J → /link_status.
// fault_can_fault_leg() == 0xFF ⇒ no trip since boot (or since the last operator
// CLEAR_ERRORS); otherwise it is the FIRST present leg found silent at the trip,
// with fault_can_fault_age_ms() its silence age there. fault_can_fault_count() is
// trips since boot and is NOT released by CLEAR_ERRORS. These exist because the
// fault self-clears as soon as any frame from that leg arrives — on 2026-09-15
// within one 10 Hz fault tick — so without a latch the event leaves no trace in
// either the GUI or the bag, which was the real hazard that sitting exposed.
// Per-axis ODrive heartbeat-stale mask (FW 23), bit i = axis i (0-5 legs, 6 hand),
// at the SHARPER CAN_HEARTBEAT_STALE_US (0.5 s). REPORT-ONLY — uplinked on
// HeartbeatT2J flags bits 16-22 and read by no fault path. Heartbeat dropouts are
// a diagnostic at FW 23; the fatal predicate reads axis LIVENESS instead.
uint32_t fault_hb_stale_mask();

uint8_t  fault_can_fault_leg();
uint32_t fault_can_fault_age_ms();
uint16_t fault_can_fault_count();

}  // namespace CanBridge
