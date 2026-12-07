// =============================================================================
//  leg_stow_gate.cpp — no Leg leaves Closed-loop above Stow (FW 53, I-FW-19)
// =============================================================================
//  See leg_stow_gate.h for the contract. Design: fw53_design.md 1.2 and 1.3.
//
//  Why a wrapper and not a frame filter inside can_jugglebot_tx: only the caller
//  knows the alternative to IDLE (freeze on a segment, stay silent, retry) and
//  the caller's intent (the homing Leg); a filter could only drop the frame and
//  the ladder would then report an IDLE it never got. can_jugglebot_tx is also
//  the 500 Hz IRQ-off hot path and is not compiled natively, so a check there
//  would be the one safety check in the system with no native test.
//
//  Concurrency. The wrappers run in several tasks (net/RPC, fault, the ladders'
//  task). The predicate reads only RX-task-written caches: per Leg it reads the
//  heartbeat STAMP first and the state after it. The RX decode writes axis_state
//  BEFORE last_heartbeat_us (can_buses.cpp heartbeat case), so a stamp read here
//  is never paired with an OLDER state than the one it stamped: a fresh stamp
//  cannot certify a stale IDLE. The HELD mask and the census are read-modify-
//  write from several tasks, so they change under a PRIMASK guard.
// =============================================================================

#include "leg_stow_gate.h"
#include "leg_interp.h"       // lane_stop (FW 57 U3: the hold on the Leg lane)

#include <cmath>

#include "canbridge_config.h"
#include "protocol_config.h"    // ODriveState, ODriveCmd
#include "hardware_config.h"    // JBOp::TARGET_REACHED_*, ODriveDefaults::TRAP_DEC_LIMIT_RPS2
#include "axis_state.h"         // axes[], leg_present, snapshot_pos_vel
#include "odrive_protocol.h"    // the encoders this file alone may call
#include "can_buses.h"          // can_jugglebot_tx, tx_reached_the_wire, TxCls
#include "time_base.h"          // micros64, atomic_*_u64, rx_older_than
#include "leg_homing.h"         // homing_axis_in_flight
#include "fault_machine.h"      // fault_can_bus_down (the shared descent monitor)

namespace CanBridge {

// ── State ────────────────────────────────────────────────────────────────────
static volatile uint64_t s_cl_cmd_us[NUM_LEGS] = { 0 };   // atomic_*_u64 only
static volatile uint8_t  s_held_mask = 0;
static volatile uint32_t s_refusals  = 0;
// rig_is_bench witnesses. Written by task_can_rx only (rig_note_*), except the
// robot latch, which any reader may SET (never clear): a single byte, so a race
// can only latch robot sooner.
static volatile uint8_t  s_rig_heard_mask    = 0;     // bit a = axis a noted
static volatile uint64_t s_rig_first_axis_us = 0;     // first axis frame since boot; atomic_*_u64
static volatile uint64_t s_rig_tx_since_us   = 0;     // bus transmittable since; 0 = not at last sample
static volatile bool     s_rig_platform_seen = false;
static volatile bool     s_rig_robot         = false;
// I-FW-23: Legs whose ODrive current limit is lowered to STOW_LEG_CURR_LIMIT_A.
// Read-modify-write from the ladders' task, the fault task and the net task (the
// SET_VEL_CURR_LIMITS RPC reads it), so it changes under a PRIMASK guard.
static volatile uint8_t  s_stow_lim_mask     = 0;

// ═══ FW 57 U5 (I-FW-25): the ladder registry, counters and the LADDER_EVENT ring ═══
// Writers: the ladder task (activate / deactivate / homing steps), the fault task (the
// deferred Stow), the net task (an arm refusal), the 500 Hz ISR (the suppressed-tick
// count, one writer). One byte per field, so a plain volatile store is atomic on the
// Cortex-M7; the ring takes a short critical section on push and pop.
static volatile uint8_t  s_lad_active[6]  = {0};   // index = JbUdp::LadderId (1..5)
static volatile uint8_t  s_lad_owned[6]   = {0};
static volatile uint8_t  s_lad_phase[6]   = {0};
static volatile uint8_t  s_lad_holding[6] = {0};
static volatile uint32_t s_stream_suppressed = 0;
static volatile uint32_t s_arm_refused       = 0;
static volatile uint32_t s_rpc_refused       = 0;
static bool              s_arm_ev_posted     = false;   // one ARM_REFUSED per ladder run
static bool              s_stream_ev_posted  = false;   // one STREAM_SUPPRESSED per ladder run
static constexpr uint8_t LEV_SLOTS = 8;
static JbUdp::LadderEventPayload s_lev[LEV_SLOTS];
static volatile uint8_t  s_lev_head = 0;   // next write
static volatile uint8_t  s_lev_tail = 0;   // next read
static volatile uint32_t s_lev_seq = 0;
static volatile uint32_t s_lev_overflow = 0;

static uint8_t registry_owned_mask();
void ladder_publish(uint8_t id, bool active, uint8_t owned_mask, uint8_t phase, uint8_t holding_mask) {
  if (id < 1 || id > 5) return;
  s_lad_owned[id]   = active ? owned_mask : 0;
  s_lad_phase[id]   = active ? phase : 0;
  s_lad_holding[id] = active ? holding_mask : 0;
  s_lad_active[id]  = active ? 1 : 0;
  if (registry_owned_mask() == 0) { s_arm_ev_posted = false; s_stream_ev_posted = false; }
}
static uint8_t registry_owned_mask() {
  uint8_t m = 0;
  for (uint8_t k = 1; k <= 5; ++k) if (s_lad_active[k]) m |= s_lad_owned[k];
  return m;
}
// Audit finding 2 (I-FW-25): a drive is owned while a ladder holds it OR while the Leg
// lane still drives it. Every abnormal end releases its Legs "at rest", so the lane
// keeps a Leg for up to ~83 ms (braking from a freeze) after the registry has dropped
// the ladder; the RPC gate, the arm refusal, the heartbeat mask and the suppressed-
// stream count all read this one union, so that tail is owned too.
uint8_t ladder_owned_mask() {
  return (uint8_t)(registry_owned_mask() | lane_owned_mask());
}
uint8_t ladder_active_bits() {
  uint8_t b = 0;
  for (uint8_t k = 1; k <= 5; ++k) if (s_lad_active[k]) b |= (uint8_t)(1u << (k - 1));
  return b;
}
void ladder_note_stream_suppressed_tick() { s_stream_suppressed = s_stream_suppressed + 1; }
void ladder_note_rpc_refused() { s_rpc_refused = s_rpc_refused + 1; }
uint32_t ladder_rpc_refused_count() { return s_rpc_refused; }

void ladder_event_info_clear(LadderEventInfo& in) {
  in = LadderEventInfo{};
  for (uint8_t i = 0; i < 7; ++i) in.input_mode[i] = 0xFF;
}

void ladder_event_post(const LadderEventInfo& in) {
  JbUdp::LadderEventPayload p{};
  p.repeat = 0;
  p.ladder = in.ladder; p.kind = in.kind; p.reason = in.reason; p.phase = in.phase;
  p.holding_mask = in.holding_mask;
  p.holding_axis = 0xFF;
  for (uint8_t i = 0; i < 7; ++i)
    if (in.holding_mask & (uint8_t)(1u << i)) { p.holding_axis = i; break; }
  p.owned_mask = ladder_owned_mask();
  p.t_mono_us = micros64();
  p.tx_mono_us = 0;
  p.ladder_tx_fail = in.tx_fail;
  for (uint8_t i = 0; i < 7; ++i) {
    float pos = 0.0f, vel = 0.0f; uint64_t t = 0;
    snapshot_pos_vel(axes[i], pos, vel, t);
    p.target[i] = in.target[i];
    p.pos[i] = pos; p.vel[i] = vel;
    p.input_mode[i] = in.input_mode[i];
    p.axis_state[i] = axes[i].axis_state;
    p.result[i] = in.result[i];
  }
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  p.ev_seq = s_lev_seq + 1; s_lev_seq = p.ev_seq;
  const uint8_t next = (uint8_t)((s_lev_head + 1) % LEV_SLOTS);
  if (next == s_lev_tail) { s_lev_overflow = s_lev_overflow + 1; }   // full: drop the NEW one (its seq is skipped)
  else { s_lev[s_lev_head] = p; s_lev_head = next; }
  __set_PRIMASK(pm);
}

bool ladder_event_pop(JbUdp::LadderEventPayload* out) {
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  const bool have = (s_lev_tail != s_lev_head);
  if (have) { *out = s_lev[s_lev_tail]; s_lev_tail = (uint8_t)((s_lev_tail + 1) % LEV_SLOTS); }
  __set_PRIMASK(pm);
  return have;
}
uint32_t ladder_event_overflow() { return s_lev_overflow; }

void ladder_note_arm_refused() {
  s_arm_refused = s_arm_refused + 1;
  if (s_arm_ev_posted) return;
  s_arm_ev_posted = true;
  LadderEventInfo in; ladder_event_info_clear(in);
  for (uint8_t k = 1; k <= 5; ++k)
    if (s_lad_active[k]) { in.ladder = k; in.phase = s_lad_phase[k]; in.holding_mask = s_lad_holding[k]; break; }
  in.kind = JbUdp::LadderEventKind::ARM_REFUSED;
  in.reason = JbUdp::LadderReason::LADDER_OWNS;
  ladder_event_post(in);
}

void ladder_snapshot(LadderSnapshot& out) {
  out.active_bits = ladder_active_bits();
  out.owned_mask = ladder_owned_mask();
  out.phase = 0; out.holding_mask = 0;
  for (uint8_t k = 1; k <= 5; ++k)
    if (s_lad_active[k]) { out.phase = s_lad_phase[k]; out.holding_mask = s_lad_holding[k]; break; }
  out.stream_suppressed_ticks = s_stream_suppressed;
  out.arm_refused_ladder = s_arm_refused;
  if (out.stream_suppressed_ticks != 0 && !s_stream_ev_posted && out.owned_mask != 0) {
    s_stream_ev_posted = true;
    LadderEventInfo in; ladder_event_info_clear(in);
    for (uint8_t k = 1; k <= 5; ++k) if (s_lad_active[k]) { in.ladder = k; break; }
    in.phase = out.phase; in.holding_mask = out.holding_mask;
    in.kind = JbUdp::LadderEventKind::STREAM_SUPPRESSED;
    in.reason = JbUdp::LadderReason::LADDER_OWNS;
    ladder_event_post(in);
  }
}

void leg_stow_gate_init() {
  for (uint8_t i = 0; i < NUM_LEGS; ++i) atomic_write_u64(&s_cl_cmd_us[i], 0);
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  s_stow_lim_mask = 0;
  s_held_mask = 0;
  s_refusals  = 0;
  s_rig_heard_mask    = 0;
  s_rig_platform_seen = false;
  s_rig_robot         = false;
  for (uint8_t k = 0; k < 6; ++k) { s_lad_active[k] = 0; s_lad_owned[k] = 0; s_lad_phase[k] = 0; s_lad_holding[k] = 0; }
  s_stream_suppressed = 0; s_arm_refused = 0; s_rpc_refused = 0;
  s_arm_ev_posted = false; s_stream_ev_posted = false;
  s_lev_head = 0; s_lev_tail = 0; s_lev_seq = 0; s_lev_overflow = 0;
  __set_PRIMASK(pm);
  atomic_write_u64(&s_rig_first_axis_us, 0);
  atomic_write_u64(&s_rig_tx_since_us, 0);
}

// ── Bench or robot ───────────────────────────────────────────────────────────
// 0 is the "never" sentinel of both stamps; micros64() is nonzero once a frame can
// arrive, and a 0 argument is bumped to 1 so a sentinel can never be written.
void rig_note_axis_frame(uint8_t axis, uint64_t now) {
  if (axis >= NUM_AXES) return;
  // Stamp before the mask bit: a reader that sees the bit always sees an anchor.
  // (A reader that sees the stamp without the bit counts zero axes: not a bench.)
  if (atomic_read_u64(&s_rig_first_axis_us) == 0) atomic_write_u64(&s_rig_first_axis_us, now ? now : 1);
  s_rig_heard_mask = (uint8_t)(s_rig_heard_mask | (uint8_t)(1u << axis));
}
void rig_note_platform_frame() { s_rig_platform_seen = true; }
void rig_note_bus(bool transmittable, uint64_t now) {
  if (!transmittable)                                 atomic_write_u64(&s_rig_tx_since_us, 0);
  else if (atomic_read_u64(&s_rig_tx_since_us) == 0) atomic_write_u64(&s_rig_tx_since_us, now ? now : 1);
}

// The union with heartbeat_seen keeps the count at least as large as the presence
// latch the rest of the firmware uses (leg_present), so no Leg the gate treats as
// present can be missing from the census.
uint8_t rig_axes_heard_mask() {
  uint8_t m = s_rig_heard_mask;
  for (uint8_t a = 0; a < NUM_AXES; ++a)
    if (axes[a].heartbeat_seen) m = (uint8_t)(m | (uint8_t)(1u << a));
  return m;
}
bool rig_platform_seen() { return s_rig_platform_seen; }
bool rig_robot_latched() { return s_rig_robot; }

bool rig_is_bench(uint64_t now) {
  if (s_rig_robot) return false;
  const uint8_t m = rig_axes_heard_mask();
  const bool two_or_more = (m & (uint8_t)(m - 1u)) != 0;
  if (two_or_more || s_rig_platform_seen) { s_rig_robot = true; return false; }
  if (m == 0) return false;                       // nothing heard: no evidence either way
  const uint64_t first = atomic_read_u64(&s_rig_first_axis_us);
  const uint64_t tx    = atomic_read_u64(&s_rig_tx_since_us);
  if (first == 0 || tx == 0) return false;        // no anchor, or the bus is not transmittable
  const uint64_t anchor = first > tx ? first : tx;
  // A stamp newer than `now` (caller captured now first) is not yet settled.
  return now >= anchor && now - anchor >= RIG_BENCH_SETTLE_US;
}

bool leg_idle_permitted(uint64_t now, uint8_t except_leg) {
  return rig_is_bench(now) || platform_at_stow(now, except_leg).ok;
}

// ── Per-Leg freshness ────────────────────────────────────────────────────────
// The heartbeat-derived state of a present Leg, or a refusal reason. Reads the
// stamp FIRST, then the state (see the concurrency note at the top).
static uint8_t fresh_state(uint8_t j, uint64_t now, uint8_t* state_out) {
  const uint64_t hb = atomic_read_u64(&axes[j].last_heartbeat_us);
  if (hb == 0 || rx_older_than(now, hb, CAN_HEARTBEAT_STALE_US)) return StowReason::STALE_HB;
  const uint64_t cl = atomic_read_u64(&s_cl_cmd_us[j]);
  // A heartbeat cached before (or just after) our last CLOSED_LOOP command may
  // still report IDLE for a Leg that is now holding. Direct comparison, no
  // subtraction: nothing here can wrap.
  if (cl != 0 && hb < cl + CL_ENGAGE_SETTLE_US) return StowReason::CL_UNCONFIRMED;
  *state_out = axes[j].axis_state;
  return StowReason::OK;
}

// Clause (b): a Closed-loop Leg at rest inside the Stow window.
static uint8_t closed_loop_at_stow(uint8_t j, uint64_t now) {
  if (axes[j].active_errors != 0) return StowReason::ERRORED;
  float pos = 0.0f, vel = 0.0f; uint64_t ts = 0;
  snapshot_pos_vel(axes[j], pos, vel, ts);
  if (ts == 0 || rx_older_than(now, ts, MOTOR_FB_STALENESS_US)) return StowReason::STALE_ENC;
  // Written so a NaN fails each test (every comparison with NaN is false).
  if (!(pos >= STOW_WINDOW_MIN_REV &&
        pos <= STOW_OFF_POSE_REV + JBOp::TARGET_REACHED_POS_TOL_REV)) return StowReason::NOT_AT_STOW;
  if (!(std::fabs(vel) <= JBOp::TARGET_REACHED_VEL_TOL_RPS)) return StowReason::MOVING;
  return StowReason::OK;
}

// One present Leg's verdict: OK (clause (a) or (b)) or its refusal reason.
static uint8_t leg_stow_reason(uint8_t j, uint64_t now) {
  uint8_t st = 0;
  const uint8_t r = fresh_state(j, now, &st);
  if (r != StowReason::OK) return r;
  if (st == ODriveState::IDLE || st == ODriveState::ENCODER_INDEX_SEARCH) return StowReason::OK;  // (a)
  return (st == ODriveState::CLOSED_LOOP) ? closed_loop_at_stow(j, now)                        // (b)
                                          : StowReason::UNKNOWN_STATE;
}

StowVerdict platform_at_stow(uint64_t now, uint8_t except_leg) {
  for (uint8_t j = 0; j < NUM_LEGS; ++j) {
    if (j == except_leg || !leg_present(j)) continue;
    const uint8_t r = leg_stow_reason(j, now);
    if (r != StowReason::OK) return StowVerdict{ false, j, r };
  }
  return StowVerdict{ true, 0xFF, StowReason::OK };
}

bool platform_blocked_only_by_cl_unconfirmed(uint64_t now) {
  bool any = false;
  for (uint8_t j = 0; j < NUM_LEGS; ++j) {
    if (!leg_present(j)) continue;
    const uint8_t r = leg_stow_reason(j, now);
    if (r == StowReason::OK) continue;
    if (r != StowReason::CL_UNCONFIRMED) return false;
    any = true;
  }
  return any;
}

AbortIdle leg_abort_idle_verdict(uint64_t now, uint64_t t_abort_us) {
  if (leg_idle_permitted(now)) return AbortIdle::SEND;
  // now >= t_abort_us first: an unsigned difference across a stamp newer than now
  // (BUG-93) would read as a huge age and end the wait, which is only the
  // conservative side, but the order keeps the arithmetic honest.
  if (now >= t_abort_us && now - t_abort_us < CL_CONFIRM_WAIT_US &&
      platform_blocked_only_by_cl_unconfirmed(now)) return AbortIdle::WAIT;
  return AbortIdle::HOLD;
}

bool all_present_legs_idle(uint64_t now) {
  for (uint8_t j = 0; j < NUM_LEGS; ++j) {
    if (!leg_present(j)) continue;
    uint8_t st = 0;
    if (fresh_state(j, now, &st) != StowReason::OK) return false;
    if (st != ODriveState::IDLE) return false;
  }
  return true;
}

// ── HELD mask + census ───────────────────────────────────────────────────────
static void set_held(uint8_t leg) {
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  s_held_mask = (uint8_t)(s_held_mask | (uint8_t)(1u << leg));
  __set_PRIMASK(pm);
}
uint8_t leg_held_mask() { return s_held_mask; }
void leg_held_clear(uint8_t leg) {
  if (leg >= NUM_LEGS) return;
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  s_held_mask = (uint8_t)(s_held_mask & (uint8_t)~(1u << leg));
  __set_PRIMASK(pm);
}
void leg_held_clear_all() {
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  s_held_mask = 0;
  __set_PRIMASK(pm);
}
uint32_t leg_deenergise_refusals() { return s_refusals; }
uint64_t leg_cl_cmd_us(uint8_t leg) {
  return leg < NUM_LEGS ? atomic_read_u64(&s_cl_cmd_us[leg]) : 0;
}

static void note_refusal(uint8_t leg, Who who) {
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  s_refusals = s_refusals + 1;
  __set_PRIMASK(pm);
  if (who == Who::LADDER || who == Who::STOW) set_held(leg);
}

// ── The one gate in front of every Leg de-energise ───────────────────────────
// True = the request for `leg` may go out. On false the refusal is recorded.
static bool leg_deenergise_allowed(uint8_t leg, Who who) {
  if (leg_idle_permitted(micros64())) return true;
  if (who == Who::ARRIVAL_RETRY) return false;   // silent: the caller retries next tick
  note_refusal(leg, who);
  return false;
}

static DeResult send(const ODrive::CanFrame& f, uint8_t cls) {
  return tx_reached_the_wire(can_jugglebot_tx(f, cls)) ? DeResult::SENT : DeResult::TX_FAILED;
}

DeResult odrive_set_state_tx(uint8_t axis, uint32_t state, uint8_t cls, Who who) {
  if (axis >= NUM_AXES) return DeResult::REFUSED;
  if (axis == HAND_AXIS) return send(ODrive::encode_set_state(axis, state), cls);   // exempt
  if (state == ODriveState::CLOSED_LOOP) {
    atomic_write_u64(&s_cl_cmd_us[axis], micros64());   // stamp BEFORE the send
    return send(ODrive::encode_set_state(axis, state), cls);
  }
  const bool homing_owner = who == Who::HOMING_OWNER && state == ODriveState::IDLE &&
                            axis == homing_axis_in_flight();
  if (!homing_owner && !leg_deenergise_allowed(axis, who)) return DeResult::REFUSED;
  return send(ODrive::encode_set_state(axis, state), cls);
}

DeResult odrive_reboot_tx(uint8_t axis, uint8_t cls, Who who) {
  if (axis >= NUM_AXES) return DeResult::REFUSED;
  if (axis != HAND_AXIS && !leg_deenergise_allowed(axis, who)) return DeResult::REFUSED;
  return send(ODrive::encode_reboot(axis), cls);
}

DeResult odrive_sdo_write_tx(uint8_t axis, uint16_t endpoint_id, float value, uint8_t cls, Who who) {
  if (axis >= NUM_AXES) return DeResult::REFUSED;
  if (axis != HAND_AXIS && !leg_deenergise_allowed(axis, who)) return DeResult::REFUSED;
  return send(ODrive::encode_sdo_write(axis, endpoint_id, value), cls);
}

// ── The hold ─────────────────────────────────────────────────────────────────
float leg_freeze_target(float pos, float vel, float seg_lo, float seg_hi) {
  const float lo = seg_lo < seg_hi ? seg_lo : seg_hi;
  const float hi = seg_lo < seg_hi ? seg_hi : seg_lo;
  const float t  = pos + vel * std::fabs(vel) / (2.0f * ODriveDefaults::TRAP_DEC_LIMIT_RPS2);
  return t < lo ? lo : (t > hi ? hi : t);
}

bool leg_freeze_tx(uint8_t leg, float seg_lo, float seg_hi, bool stopping_distance) {
  if (leg >= NUM_LEGS) return false;
  set_held(leg);
  // FW 57 U3 (I-FW-24): the hold is a lane stop, never a one-shot target. The lane
  // brakes the Leg at LANE_DEC_RPS2 onto the same point leg_freeze_target computes
  // (from the lane's own command when it owns the Leg, else from the encoder with the
  // measured speed), clamped to the segment, and lets go there at rest. A stale
  // encoder on a Leg the lane does not own is refused in the ISR (nothing sent: the
  // drive holds what it has, as at FW 53).
  if (!std::isfinite(seg_lo) || !std::isfinite(seg_hi)) return false;
  return lane_stop(leg, seg_lo, seg_hi, stopping_distance);
}

// ── I-FW-23: the return-to-Stow current limit (FEAT-76) ──────────────────────
// Homing's mechanism (leg_homing.cpp SETUP / RESTORE): an ODrive Set_Limits frame,
// taken by the drive in any state. Only the current changes; the velocity limit
// sent with it is the shipped one, so the descent's TRAP_TRAJ cruise (2.5 rev/s)
// stays far inside it.
static void lim_mask_set(uint8_t leg, bool on) {
  const uint8_t bit = (uint8_t)(1u << leg);
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  s_stow_lim_mask = on ? (uint8_t)(s_stow_lim_mask | bit) : (uint8_t)(s_stow_lim_mask & (uint8_t)~bit);
  __set_PRIMASK(pm);
}

static bool send_limits(uint8_t leg, float curr_a, uint8_t cls) {
  return tx_reached_the_wire(can_jugglebot_tx(
      ODrive::encode_set_vel_curr_limits(leg, axis_shipped_vel_limit(leg), curr_a), cls));
}

bool stow_limit_lower_tx(uint8_t leg) {
  if (leg >= NUM_LEGS || fault_can_bus_down()) return false;   // never a dead bus (I-FW-13)
  lim_mask_set(leg, true);                                      // before the frame: a restore can never miss it
  // Never RAISE a Leg's limit: an operator override already below the Stow limit stays.
  const float shipped = axis_shipped_curr_limit(leg);
  return send_limits(leg, shipped < JBOp::STOW_LEG_CURR_LIMIT_A ? shipped : JBOp::STOW_LEG_CURR_LIMIT_A,
                     TxCls::OTHER);
}

void stow_limit_restore_tx(uint8_t legs) {
  if (fault_can_bus_down()) return;                             // bits kept for the next restore point
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    if (!(legs & s_stow_lim_mask & (uint8_t)(1u << i))) continue;
    if (send_limits(i, axis_shipped_curr_limit(i), TxCls::SAFETY)) lim_mask_set(i, false);
  }
}

bool stow_limit_flight_tx(uint8_t leg) {
  if (leg >= NUM_LEGS || fault_can_bus_down()) return false;
  const bool ok = send_limits(leg, axis_shipped_curr_limit(leg), TxCls::OTHER);
  if (ok) lim_mask_set(leg, false);
  return ok;
}

uint8_t stow_limit_mask() { return s_stow_lim_mask; }

float stow_limit_wire_curr(uint8_t leg, float requested_a) {
  if (leg >= NUM_LEGS || !(s_stow_lim_mask & (uint8_t)(1u << leg))) return requested_a;
  // Written so a NaN request is not passed through on a lowered Leg.
  return (requested_a < JBOp::STOW_LEG_CURR_LIMIT_A) ? requested_a : JBOp::STOW_LEG_CURR_LIMIT_A;
}

// ── The gated descent to Stow (DEACTIVATE MONITOR, ACTIVATE RETURN) ──────────
bool leg_dropped_out(uint8_t leg, uint64_t now) {
  if (leg >= NUM_LEGS) return false;
  // FW 53 audit follow-up: an error is a drop on its own. The drive's Get_Error
  // frame can arrive before its next heartbeat (up to ~100 ms, ~200 ms with one
  // lost), and in that gap the guard's Soft E-stop would otherwise start a return to
  // Stow (ACTIVATE MONITOR) or the descent would carry on (DEACTIVATE MONITOR) with
  // this Leg free. The cached disarm_reason counts too: every caller runs after
  // legs_cl_confirm, which required it 0 on every target Leg before any motion
  // target, so a non-zero value here came from a Get_Error received during this
  // move (a stale reason from an earlier event cannot reach these phases). A false
  // positive only freezes, the conservative side.
  if (axes[leg].active_errors != 0 || axes[leg].disarm_reason != 0) return true;
  // Stamp read before state (the receive decode writes the state first).
  const uint64_t hb = atomic_read_u64(&axes[leg].last_heartbeat_us);
  if (hb == 0 || rx_older_than(now, hb, CAN_HEARTBEAT_STALE_US)) return false;   // no evidence
  if (hb < leg_cl_cmd_us(leg) + CL_ENGAGE_SETTLE_US) return false;               // pre-CL heartbeat
  return axes[leg].axis_state != ODriveState::CLOSED_LOOP;
}

static constexpr uint8_t LEG_BITS = (uint8_t)((1u << NUM_LEGS) - 1u);

// ── The ladders' Closed-loop confirmation before motion (FW 53 U8) ───────────
uint64_t legs_last_cl_cmd_us(uint8_t legs) {
  uint64_t t = 0;
  for (uint8_t i = 0; i < NUM_LEGS; ++i)
    if (legs & (uint8_t)(1u << i)) { const uint64_t c = leg_cl_cmd_us(i); if (c > t) t = c; }
  return t;
}

ClConfirm legs_cl_confirm(uint8_t legs, uint64_t now) {
  legs = (uint8_t)(legs & LEG_BITS);
  bool all = true;
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    if (!(legs & (uint8_t)(1u << i))) continue;
    // An error (Get_Error: active_errors, or the cached disarm_reason, which
    // CLEAR_ERRORS zeroes) fails the wait at once, whatever the heartbeat says.
    if (axes[i].active_errors != 0 || axes[i].disarm_reason != 0) return ClConfirm::FAILED;
    // Stamp read before state (the receive decode writes the state first).
    const uint64_t cl = leg_cl_cmd_us(i);
    const uint64_t hb = atomic_read_u64(&axes[i].last_heartbeat_us);
    const bool post_cl = cl != 0 && hb != 0 && !rx_older_than(now, hb, CAN_HEARTBEAT_STALE_US) &&
                         hb >= cl + CL_ENGAGE_SETTLE_US;
    // Cached pre-CL, stale or none: no evidence. A post-settle heartbeat that is not
    // yet CLOSED_LOOP, with no error, is a drive still engaging (the engage latency
    // is unmeasured): wait; CL_CONFIRM_WAIT_US ends a Leg that never engages.
    if (!post_cl || axes[i].axis_state != ODriveState::CLOSED_LOOP) { all = false; continue; }
  }
  if (all) return ClConfirm::CONFIRMED;
  const uint64_t t0 = legs_last_cl_cmd_us(legs);
  // A window start newer than `now` (BUG-93 order) is still inside the window.
  if (t0 != 0 && (now < t0 || now - t0 < CL_CONFIRM_WAIT_US)) return ClConfirm::WAIT;
  return ClConfirm::EXPIRED;
}

static inline float min3(float a, float b, float c) { const float m = a < b ? a : b; return m < c ? m : c; }
static inline float max3(float a, float b, float c) { const float m = a > b ? a : b; return m > c ? m : c; }

// Freeze every live target except `skip` on the hull of its two ends and Stow.
static void freeze_live(uint8_t live, uint8_t skip, const float seg_a[], const float seg_b[]) {
  for (uint8_t i = 0; i < NUM_LEGS; ++i)
    if ((live & (uint8_t)(1u << i)) && !(skip & (uint8_t)(1u << i)))
      (void)leg_freeze_tx(i, min3(seg_a[i], seg_b[i], STOW_OFF_POSE_REV),
                             max3(seg_a[i], seg_b[i], STOW_OFF_POSE_REV));
}

// Gated IDLE of every live target; a SENT Leg joins `done` and loses its HELD bit.
// `who`: ARRIVAL_RETRY at arrival (the caller re-asks next tick, so a refusal racing
// the caller's own check is silent: no HELD for the host to read as a failure);
// LADDER at the timeout, which ends the ladder, so a refused Leg stays HELD.
static void gated_idle_into_done(uint8_t live, uint8_t& done, Who who) {
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    if (!(live & (uint8_t)(1u << i))) continue;
    if (odrive_set_state_tx(i, ODriveState::IDLE, TxCls::OTHER, who) == DeResult::SENT) {
      done |= (uint8_t)(1u << i);
      leg_held_clear(i);
    }
  }
}

DescentStep stow_descent_step(uint8_t targets, uint8_t& done,
                              const float seg_a[], const float seg_b[],
                              bool timed_out, uint64_t now) {
  const uint8_t live = (uint8_t)(targets & ~done & LEG_BITS);
  // (1) Bus down: nothing can be sent. The ODrives finish the descent they hold;
  //     the fault machine's deferred stow (armed at the trip) takes over.
  if (fault_can_bus_down()) return DescentStep::BUS_DOWN;
  // (2) A target Leg disarmed itself: never lower the Platform with one Leg free.
  uint8_t dropped = 0;
  for (uint8_t i = 0; i < NUM_LEGS; ++i)
    if ((live & (uint8_t)(1u << i)) && leg_dropped_out(i, now)) dropped |= (uint8_t)(1u << i);
  // I-FW-23: every end of the descent but BUS_DOWN restores the flight current limit
  // of every target, after this tick's freeze or IDLE frames (on the bus the freeze
  // frame, Set_Input_Pos 0x0C, and the IDLE frame, Set_Requested_State 0x07, outrank
  // Set_Limits 0x0F by CAN ID, so they reach the drive first and a frozen Leg is
  // already re-targeted when its limit rises). The frozen Legs then hold with the authority FW 53 has flown.
  if (dropped) {
    freeze_live(live, dropped, seg_a, seg_b);
    stow_limit_restore_tx(targets);
    return DescentStep::DROPPED;
  }
  // (3) Arrival: every live target at Stow AND settled, judged while still CL. The
  //     predicate runs once BEFORE the IDLE loop, so a refusal here (e.g. a stale
  //     heartbeat) is retried next tick without touching the census or HELD.
  bool all_arrived = true;
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    if (!(live & (uint8_t)(1u << i))) continue;
    const float pos = axes[i].pos_rev;   // Jugglebot conv (== STOW_OFF_POSE_REV conv)
    const float vel = axes[i].vel_rps;
    if (fabsf(pos - STOW_OFF_POSE_REV) > JBOp::TARGET_REACHED_POS_TOL_REV ||
        fabsf(vel) > JBOp::TARGET_REACHED_VEL_TOL_RPS) all_arrived = false;
  }
  if (all_arrived && leg_idle_permitted(now)) {
    gated_idle_into_done(live, done, Who::ARRIVAL_RETRY);
    if ((uint8_t)(targets & ~done & LEG_BITS) == 0) {
      stow_limit_restore_tx(targets);
      return DescentStep::ARRIVED;
    }
  }
  // (4) Timeout: IDLE only where permitted (Stow, or the bench), else hold.
  if (timed_out) {
    const uint8_t still = (uint8_t)(targets & ~done & LEG_BITS);
    if (leg_idle_permitted(now)) gated_idle_into_done(still, done, Who::LADDER);
    else                         freeze_live(still, 0, seg_a, seg_b);
    stow_limit_restore_tx(targets);
    return DescentStep::TIMED_OUT;
  }
  return DescentStep::RUNNING;
}

}  // namespace CanBridge
