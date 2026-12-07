// =============================================================================
//  leg_interp.cpp — 500 Hz Hermite/Taylor interpolator (port of motor_guard)
// =============================================================================
//  Line-for-line transcription of the validated Python reference
//    tools/probes/teensy_link_profiling/hermite_xref/teensy_interp.py
//  (which the xref proves matches motor_guard to 0.0 rev). Keep the two in sync:
//  any change here must be mirrored there and re-validated by the xref.
//
//  DELIBERATE DIVERGENCE (2026-07-10 MAX_DEVIATION-runaway forensics): the LEAD
//  CLAMP below no longer mirrors teensy_interp.py / motor_guard. Those still ZERO
//  vel_ff on clamp (the bang-bang that caused the stutter+latch — see the lead-clamp
//  comment). This firmware instead keeps the true interpolated vel_ff (capped) and
//  uses the lower MAX_LEAD_REV. The Jetson-side interp (motor_guard) carries the same
//  latent defect and needs the same fix under a separate, operator-gated change that
//  re-validates the xref; until then the two intentionally differ ONLY in the lead
//  clamp. Every other mode (Hermite/Taylor/decay + stroke clamp) stays a 1:1 port.
//  FW 31 (2026-10-24): the twin now carries THIS file's leg clamp as a MODE
//  (TeensyLegInterp(leg_clamp="firmware")) — 0.10 band, capped vel_ff and the
//  frame-age-aware dead-reckoned anchor below — while its default stays motor_guard's
//  for the xref. tests/firmware/test_leg_clamp_age_aware_twin.py pins the mode.
//
//  DELIBERATE DIVERGENCE (2026-07-11 clear-errors jolt forensics): the RE-ENABLE
//  RECOVERY SLEW below has NO analog in teensy_interp.py / motor_guard, and cannot:
//  the reference interpolator has no output-enable gate, so there is no false→true
//  edge to re-baseline from. It fires ONLY on that edge (a guard clear / arm / stow
//  resumption) to bound the transient when the streamed command has diverged from the
//  drifted encoder during suppression; normal streaming runs the unmodified ladder.
//  This is a Teensy-only safety layer around the guard gate, not a math change — the
//  xref (which drives the ladder with output implicitly always on) is unaffected.
//
//  HAND LANE (FW 17, unified-7dof Phase 3): axis 6 is the 7th interpolated
//  channel — the SAME Hermite/Taylor/decay math, but a SEPARATE block with its
//  OWN latched state, its OWN knot clock and its OWN guard constants
//  (MAX_LEAD_HAND_REV / HAND_VELFF_LIMIT_RPS / MAX_DEVIATION_HAND_REV — the leg
//  constants must NEVER touch axis 6; keeping the lanes in separate loops makes
//  that separation structural rather than a per-line index audit, and keeps the
//  leg path byte-identical to FW 16 for T-R3). The hand lane is NOT in the
//  motor_guard/teensy_interp.py xref scope (motor_guard is 6-lane by contract);
//  its parity anchor is the native harness's identical-knots test — hand lane
//  output == leg lane output for identical inputs, which transfers the leg
//  xref's trust to the shared math.
//
//  SCHEDULED PLAYBACK (FW 22, hand C2 spec 2026-09-14): a HAS_SCHED frame is
//  played on its t_origin_us stamp, not on UDP arrival. See the block above
//  interp_on_setpoint for the queue, the cover, the C2 stop and the resume rule.
//  Legacy frames (no HAS_SCHED) run the unchanged FW 21 ladder bit-for-bit. Twin:
//  teensy_interp.py sched_* (mirrors this file's scheduled path line-for-line).
// =============================================================================
#include "leg_interp.h"

#include <Arduino.h>          // IntervalTimer
#include <cstring>
#include <cstdint>            // INT32_MIN / INT32_MAX (FW 38 rx_age census)
#include <cmath>              // std::isfinite (setpoint trust-boundary drop)
#include <atomic>             // std::atomic_signal_fence (FW 56 (the stall work, formerly called FW 54) STOP_EVENT ring, single core)
#include "canbridge_config.h"
#include "udp_protocol.h"
#include "axis_state.h"
#include "odrive_protocol.h"
#include "can_buses.h"
#include "time_base.h"
#include "leg_homing.h"       // homing_active     (in-progress-move interlock)
#include "leg_activate.h"     // activate_active   (in-progress-move interlock)
#include "leg_deactivate.h"   // deactivate_active (in-progress-move interlock)
#include "fault_machine.h"    // fault_hand_dev_prev_reset (hand7 reset re-baseline)
#include "leg_stow_gate.h"    // FW 57 U5: ladder_owned_mask, ladder_note_stream_suppressed_tick

namespace CanBridge {

// ── Ladder constants (mirror teensy_interp.py / motor_guard) ──────────────────
static constexpr float SEG_T   = SEGMENT_T_S;          // 0.025 (0.010 under BENCH_SYSID_BUILD)
static constexpr float MAXEXT  = MAX_EXTRAP_DT_S;       // 0.05
static constexpr float DECAY   = EXTRAP_DECAY_DT_S;     // 0.06
static constexpr float ALPHA   = JERK_EMA_ALPHA;        // 0.3
static constexpr float LEAD    = MAX_LEAD_REV;          // 0.10 (2026-07-10 forensics)
static constexpr float VELFF_CAP = LEAD_CLAMP_VELFF_LIMIT_RPS;   // 3.5 rev/s vel_ff bound
// torque_ff ingest backstop (2026-07-14 gravity-FF firmware sitting). WIRE-Nm
// (ODrive-Nm, post Kt-prescale). Generated from hardware_config.yaml
// dynamics.torque_ff_firmware_clamp_wire_nm — see the three-layer clamp-chain
// comment there (SetpointPump ±0.145 wire binds first; this backstop catches a
// Jetson-side bug/bypass; the ODrive 10 A current clamp is the last resort).
static constexpr float TORQUE_CLAMP = Dynamics::TORQUE_FF_FIRMWARE_CLAMP_WIRE_NM;  // 0.25

// ── Active latched base state (read by the ISR) ───────────────────────────────
// Widened NUM_LEGS → NUM_AXES at FW 17: index 6 is the hand lane. The leg loops
// below still iterate NUM_LEGS — the hand lane is processed in its own block
// with its own flags/clock (declared after the staging), so index 6 of these
// arrays is written only by a HAS_HAND latch and read only by the hand block.
static float s_base_pos[NUM_AXES];
static float s_base_vel[NUM_AXES];
static float s_base_accel[NUM_AXES];
static float s_base_torque[NUM_AXES];
static float s_jerk[NUM_AXES];
static float s_next_pos[NUM_AXES];
static float s_next2_pos[NUM_AXES];
static float s_v1[NUM_AXES];        // transmitted exact u1-knot velocity (HAS_V1, v6 wire)
static bool  s_has_next = false;
static bool  s_has_next2 = false;
static bool  s_has_v1 = false;      // leg-frame-level: the last accepted frame carried v1
static uint64_t s_base_ts_us = 0;
static bool  s_have_latched = false;

// Jerk history (legs — the hand lane keeps its own, below).
static float s_prev_accel[NUM_LEGS];
static bool  s_have_prev_accel = false;
static uint64_t s_prev_recv_us = 0;

// ── Hand-lane latched state (FW 17) ──────────────────────────────────────────
// The hand has its OWN knot clock and flags: a hand-less frame latches the legs
// and LEAVES these untouched, so the hand's dt keeps growing from its last real
// knot — that aging dt is what drives the normative falling-edge DECAY (see the
// hand block in interp_isr). Written only by latch_from_staging / interp_reset
// (ISR / quiescent), read only by the ISR.
static bool     s_hand_active = false;      // a HAS_HAND frame is latched (the lane's only gate)
static bool     s_hand_has_next = false;
static bool     s_hand_has_next2 = false;
static bool     s_hand_has_v1 = false;
static uint64_t s_hand_ts_us = 0;           // recv of the last HAND-BEARING frame
static float    s_hand_prev_accel = 0.0f;   // hand jerk-EMA history
static bool     s_hand_have_prev_accel = false;
static uint64_t s_hand_prev_recv_us = 0;

// ── Staging (written by net task, consumed by ISR when s_pending) ─────────────
struct Staging {
  float u0[NUM_AXES], u1[NUM_AXES], u2[NUM_AXES];
  float v0[NUM_AXES], accel[NUM_AXES], torque[NUM_AXES];
  float v1[NUM_AXES];
  bool  has_u1, has_u2, has_hand, has_v1;
  uint64_t recv_us;
};
static Staging s_stage;
static volatile bool s_pending = false;

// Last-ACCEPTED SETPOINT sequence — a wrap-safe monotonic drop of stale/duplicate
// frames. Touched ONLY in interp_on_setpoint (net-task context)
// and interp_reset (quiescent), never by the ISR, so no volatile/IRQ guard needed.
static uint16_t s_last_sp_seq = 0;
static bool     s_have_sp_seq = false;

static volatile uint64_t s_last_setpoint_us = 0;
static volatile bool     s_output_enabled = false;   // the fault machine owns this gate
// ── BUG-19 suppress-edge HOLD FLUSH (FW 35) ────────────────────────────────────
// WHY. While output is suppressed the bridge transmits nothing, and the ODrive
// HOLDS its last Set_Input_Pos INCLUDING vel_ff: in POSITION/PASSTHROUGH it
// settles at input_pos + vel_ff/pos_gain (bench 2026-10-27: 0.05 rev past the
// last command at vel_ff -2.0, pos_gain 40; 0.0875 rev at the 3.5 rev/s cap).
// So the suppressed state was not a hold. On the FIRST suppressed tick of a
// MOTOR_FB_STALE suppression, re-send each lane's LAST TRANSMITTED frame once
// with vel_ff = 0: same input_pos (never a new position — the feedback is stale,
// the bridge does not know where the motor is), same torque_ff on the legs
// (gravity FF stays; zeroing it would sag the Platform). The Hand's last tau is
// handled by the FW 22 drain, which then carries vel_ff = 0 too.
// SCOPE, from the fault task (fault_machine.cpp evaluate_guard): s_hold_flush_ok
// is true ONLY when fb_stale is the sole reason output is off — never on an
// E-STOP latch, a fatal / bus-down, a guard DISABLED (disarm, link loss) or the
// FW 34 no-setpoint-since-arm shut. That flag scopes the LEGS' flush only.
// THE HAND (BUG-105, FW 49) flushes on EVERY suppress edge (`!out_en`, any
// reason): it stays in Closed-loop on a Soft E-stop, a disarm or a link loss
// (nothing commands it Idle), so a held vel_ff ran it on to
// input_pos + vel_ff/35 (bench 2026-11-22: 0.284 rev at 10 rev/s; ~8.6 rev at
// the 300 rev/s cap on a ~10.5 rev stroke). Its FW 22 tau drain already
// transmitted on those edges, so the flush adds at most one frame (tau == 0).
// A dead bus is still refused by can_jugglebot_tx's presence gate.
// Never during a cold-start move (those own the ODrives in TRAP_TRAJ), never for
// the deferred Stow (it forces output ON, and its branch clears the leg record below),
// never to a Leg the lane owns (FW 57 U2: its last frame is the lane's).
// ONE EDGE, ONE FRAME per lane: the flush keys off "this lane was on the wire
// LAST tick" (per leg — a leg that turned present mid-session has no record and
// is never flushed from a zero), which is true on exactly one suppressed tick; a re-suppress after
// recovery flushes again, a boot or a disarmed bridge never has a record.
// The flush ticks REPLACE the burst they follow (output is off), so the bus
// load is the qualified 7-frame burst, never more. Written by the fault task
// BEFORE s_output_enabled (interp_set_output_enabled), so an ISR landing
// between the two stores sees either "still enabled" or the final pair.
static volatile bool     s_hold_flush_ok = false;
static uint8_t           s_leg_tx_mask_prev = 0;      // ISR-only: bit i = leg i's frame went out LAST tick
static float             s_leg_tx_pos[NUM_LEGS] = {0, 0, 0, 0, 0, 0};   // ISR-only: last transmitted
static float             s_leg_tx_tor[NUM_LEGS] = {0, 0, 0, 0, 0, 0};   //   input_pos / torque_ff per leg
static volatile uint32_t s_hold_flush_edges = 0;      // census: suppress edges that flushed (any lane; Hand-only edges count since FW 49)
// Deferred-stow descent state (set by the fault machine).
static volatile bool s_stow_active = false;
static volatile bool s_stow_complete = false;
static volatile uint32_t s_deadline_misses = 0;
static volatile uint32_t s_max_jitter_us = 0;
// ── 500 Hz ladder occupancy (FW 11, uplinked on CLOCK_DIAG 0x8F) ─────────────
// The last two telemetry gaps named in the Addendum to
// logbook/2026-07-18-teensy-uptime-tracking-degradation.md: neither the recovery
// slew's duty nor the Mode-2 extrapolation duty left the chip, so "the response
// shape also slows" could never be tested against "the ladder is falling back to
// extrapolation more often".
//
// CUMULATIVE SINCE BOOT and never cleared by a reader — the emitter differences
// two consecutive reads to get a window (profiling.cpp's s_prev_* idiom, and the
// CanErrors / BridgeTxDiag "the consumer differences them" discipline). That is
// what makes them RACE-FREE, and the choice is deliberate: a read-then-zero at
// the emit site would leave a window in which an ISR increment lands between the
// read and the store and is silently lost. At 500 Hz that window is hit often
// enough to matter, and a lost tick in a duty-cycle numerator is indistinguishable
// from a real change in occupancy.
// Each is a single naturally-aligned word, so the ISR's read-modify-write is
// uninterruptible-by-a-second-writer (the ISR is the ONLY writer) and the
// task-side load is atomic on Cortex-M7 — no PRIMASK guard needed, unlike the
// u64 s_last_tick_us above. `volatile` so the ISR cannot cache them in a register
// across ticks and the task cannot hoist its load out of a loop.
// u32 wraps after ~99 days of continuous ticking; the emitter's unsigned
// subtraction is wrap-correct, so the wrap costs a consumer nothing.
static volatile uint32_t s_tick_count         = 0;
static volatile uint32_t s_recover_slew_ticks = 0;
static volatile uint32_t s_extrap_ticks       = 0;
// Monotonic (us) stamp of the most recent 500 Hz tick. Written ONLY by interp_isr
// (and zeroed by interp_reset() when the interp is quiescent). `volatile` since
// 2026-08-09 because interp_last_tick_us() now reads it from TASK context for the
// hand-dispatch phase stamp — the ISR must not keep it in a register across ticks.
// Task-side reads go through atomic_read_u64 (a u64 is two 32-bit accesses on this
// core, so an unmasked read can tear across the ISR's store).
static volatile uint64_t s_last_tick_us = 0;
// Per-leg lead-clamp-engaged flag from the most recent computed tick (bit i = leg i).
// Diagnostic only (surfaced on the 10 Hz HeartbeatT2J): a single naturally-aligned
// byte, written once per tick by the ISR (atomic store on Cortex-M7), read by the
// heartbeat task. 2026-07-10 forensics telemetry.
static volatile uint8_t s_lead_clamp_mask = 0;
// Per-leg torque_ff-ingest-clamp flag from the most recent ACCEPTED setpoint frame
// (bit i = leg i). Diagnostic only (surfaced on the 10 Hz HeartbeatT2J flags,
// bits 8-13): a single naturally-aligned byte, written once per accepted frame by
// the net task (atomic store on Cortex-M7), read by the heartbeat task. Set when
// |torque_ff[i]| exceeded TORQUE_CLAMP at ingest; cleared by the next accepted
// frame whose torque_ff[i] is in bounds. 2026-07-14 gravity-FF observability.
static volatile uint8_t s_torque_clamp_mask = 0;

// ── Leg lead clamp: frame-age-aware anchor (FW 31) ────────────────────────────
// plans/archived/leg-lead-clamp-age-aware.md P1 / logbook 2026-10-24-leg-lead-clamp-
// age-aware-p1-firmware. The leg lead clamp used to anchor to axes[i].pos_rev with
// no regard for the frame's age: through a leg-bus encoder-frame drop (76-108 ms
// measured 2026-10-24, against a healthy 1-10 ms) it pinned the command at the
// STALE reading + MAX_LEAD_REV and jumped 11-12 mm when the next frame landed —
// a ~10 Hz staircase the ODrive chased at the 15 A clamp (legs 1 and 2, both
// planners). The anchor is now DEAD-RECKONED while the frame is aged:
//   anchor = pos_rev + (raw cmd now − raw cmd at the tick the frame landed),
// the shift frozen once the age passes MOTOR_FB_STALENESS_US (the fault task's
// MOTOR_FB_STALE suppression is the terminating arm). A fresh frame resets the
// shift to 0.0f, so at age 0 anchor == pos_rev BIT FOR BIT and the clamp is FW 30.
// Through a gap the clamp's VERDICT is frozen at its last fresh value: a tracking
// leg costs nothing, a leg that BINDS exactly as its frames stop is shoved by the
// gap's command travel (bounded by the cap) and snapped back at the next frame —
// the owner-accepted trade (coast coverage of the frequent gap against the rare
// bind). Chosen over the velocity-extrapolated anchor (the hand lane's fb_ex)
// because the legs ACCELERATE through a gap (42-200 rev/s² at the episodes) and a
// frozen vel_rps left ~75 % of the step in the 2026-10-24 replay; this form needs
// no velocity estimate at all. The three anchor arrays are ISR-ONLY (written and
// read by interp_isr, zeroed by interp_reset while quiescent) so they are plain.
// The two census arrays are the hand-lane counter idiom: ISR-written, task-read
// (telemetry.cpp leg_clamp_diag_uplink_step → LegClampDiag 0x94 at 1 Hz),
// naturally-aligned u32, cumulative since boot, never read-then-cleared.
static uint64_t s_leg_anchor_ts[NUM_LEGS] = {0, 0, 0, 0, 0, 0};   // last pos_timestamp_us seen by the ISR
static float    s_leg_cmd_ref[NUM_LEGS]   = {0, 0, 0, 0, 0, 0};   // raw command at the tick that frame landed
static float    s_leg_dr[NUM_LEGS]        = {0, 0, 0, 0, 0, 0};   // dead-reckoned anchor shift (rev)
static volatile uint32_t s_leg_lead_clamp_ticks[NUM_LEGS]   = {0, 0, 0, 0, 0, 0};   // clamp engaged AND on the wire
static volatile uint32_t s_leg_stale_anchor_ticks[NUM_LEGS] = {0, 0, 0, 0, 0, 0};   // anchor age > LEG_ANCHOR_STALE_US

// THE single enforcement point for the leg lead clamp's anchor (archived
// lead-clamp-content-freshness.md § 6.1: one derivation, several consumers — the
// primary clamp and the recovery-slew re-clamp both read anchor[i] computed ONCE per
// tick, never a second bare pos_rev). ISR discipline: two single-word loads plus
// one atomic_read_u64 (PRIMASK save/disable/restore — ISR-safe, the hand lane's
// accessor since FW 17); NEVER snapshot_pos_vel, whose seqlock retry loop would
// spin forever if this ISR preempted the writer mid-update. A torn pos/age pair
// across a 100 Hz write is a bounded anchor error the band dwarfs. `raw_cmd` is the
// ladder's PRE-clamp output for this tick; `now_mono` the tick's micros64().
// ts == 0 (axis never seen) keeps the shift at 0 and counts nothing: anchor ==
// pos_rev, exactly FW 30 (the CacheDiag seen_mask 'n/a' discipline).
static inline float leg_clamp_anchor(uint8_t i, float raw_cmd, uint64_t now_mono) {
  const uint64_t ts = atomic_read_u64(&axes[i].pos_timestamp_us);
  const float    fb = axes[i].pos_rev;                 // single-word atomic read
  if (ts != s_leg_anchor_ts[i]) {                      // a frame landed since the last tick
    s_leg_anchor_ts[i] = ts;
    s_leg_cmd_ref[i]   = raw_cmd;
    s_leg_dr[i]        = 0.0f;                         // anchor snaps to the live encoder
  }
  if (ts != 0u) {
    const uint64_t age_us = (now_mono > ts) ? (now_mono - ts) : 0u;
    if (age_us <= MOTOR_FB_STALENESS_US) {                                            // coast
      // FW 32: the shift may grow by at most LEG_ANCHOR_SHIFT_SLEW_REV per tick (the
      // drive's vel_limit rate). A legit stream (<= vel_limit) never meets the bound,
      // so this is FW 31 exactly; a command DISCONTINUITY landing in a gap is ramped
      // at vel_limit behind the clamp instead of passing unclamped until the next frame.
      const float target = raw_cmd - s_leg_cmd_ref[i];
      const float lo = s_leg_dr[i] - LEG_ANCHOR_SHIFT_SLEW_REV, hi = s_leg_dr[i] + LEG_ANCHOR_SHIFT_SLEW_REV;
      s_leg_dr[i] = (target > hi) ? hi : ((target < lo) ? lo : target);
    }
    // else: the shift keeps its value at the cap crossing — the band stops following
    if (age_us > LEG_ANCHOR_STALE_US) ++s_leg_stale_anchor_ticks[i];   // census, NOT gated on out_en
  }
  return fb + s_leg_dr[i];
}

// ── I-FW-24: the Leg position choke (FW 57 U1) ────────────────────────────────
// The one place a Leg Set_Input_Pos is encoded (the lint in
// tests/firmware/test_leg_position_choke_lint.py allows encode_leg_setpoint /
// encode_set_input_pos only inside leg_position_tx, plus the ladder sites FW 57
// U2-U4 migrate). Root cause it closes: a far one-shot Leg target, delegated to a
// drive whose input mode nobody reads back, moved the Platform at the drive's
// 12 rev/s on 2026-12-07; a position step is also a P-term kick. The bound is
// against the LAST FRAME SENT to that drive (what the drive is actually holding),
// so a far target becomes a ramp at V_b instead of a step.
// CLAMP AND CONTINUE, never refuse-and-hold: in PASSTHROUGH a refused frame leaves
// the drive on its last target, i.e. a stop at the flight current limit at speed,
// and every later frame would be refused too (the reference does not move). A
// clamp keeps the command continuous at the bound; the counters make it loud.
// STATE: per Leg, ISR-owned (the ISR is the only caller in U1; a task-context
// caller holds PRIMASK). The census counters are the counter idiom above.
// TRANSITION (FW 57 U2): the deferred Stow sends through the choke (the Leg lane,
// below). The ACTIVATE and DEACTIVATE ladders still send their Legs directly until
// U3/U4 (allowlisted in the lint); no per-tick invalidation covers them any more
// (it would make every lane frame measure from the encoder): a ladder runs far
// longer than LEG_TX_GAP_US with the stream suppressed, so the next stream frame is
// measured from the encoder by the gap rule. Known hole until U3: leg_freeze_tx
// (leg_stow_gate.cpp, direct) right after a lane frame leaves a record that is not
// the drive's target for up to LEG_TX_GAP_US.
static float    s_ltx_pos[NUM_LEGS]   = {0, 0, 0, 0, 0, 0};   // last sent, Jugglebot convention, post-clip
static uint64_t s_ltx_us[NUM_LEGS]    = {0, 0, 0, 0, 0, 0};   // its now_us
static bool     s_ltx_valid[NUM_LEGS] = {false, false, false, false, false, false};
static volatile uint32_t s_leg_slew_clamps[NUM_LEGS]     = {0, 0, 0, 0, 0, 0};
static volatile float    s_leg_slew_excess_max[NUM_LEGS] = {0, 0, 0, 0, 0, 0};
static volatile uint32_t s_leg_tx_refused[NUM_LEGS]      = {0, 0, 0, 0, 0, 0};
static volatile uint32_t s_leg_lane_slew_clamps          = 0;
// Audit note 7: a LANE frame clamped while the reference is the encoder (no frame
// within LEG_TX_GAP_US: an ISR or bus gap) is a re-anchor, not a lane bug: the lane
// leads the encoder by its tracking lag and the gap rule's 0.015 rev bound clips that
// lead. Counted here ONLY (not in the slew-clamp counters, whose bench criterion is
// zero); the frame is still clamped and the lane follows it, as before.
static volatile uint32_t s_leg_lane_reanchors            = 0;

// The decision, pure (no state, no I/O) so the native test can pin it directly.
// `have_ref`: a frame was sent to this Leg within LEG_TX_GAP_US and not invalidated;
// `ref_pos`/`dt_us` are then that frame and the time since it. Otherwise the
// reference is `anchor` (the encoder) and dt is the gap cap, and `enc_fresh` must
// hold or nothing is sent. `p` arrives clipped to [0, LEG_MOTOR_MAX_POSITION].
struct LegTxDecision {
  bool  send;      // false: refused (stale or non-finite reference), nothing goes out
  bool  clamped;   // the frame was moved onto the bound
  float pos, vel, tor;
  float excess;    // |p - ref| past the bound (rev), 0 unless clamped
};
static inline LegTxDecision leg_tx_decide(float p, float v, float tor, LegTxWho who, float anchor,
                                          bool enc_fresh, bool have_ref, float ref_pos, uint64_t dt_us) {
  LegTxDecision d{false, false, p, v, tor, 0.0f};
  const float vb = (who == LegTxWho::LANE) ? LEG_LANE_SLEW_RPS : LEG_STREAM_SLEW_RPS;
  if (!have_ref && !enc_fresh) return d;                       // measure from a stale encoder: no
  const float ref = have_ref ? ref_pos : anchor;
  if (!std::isfinite(ref)) return d;                           // nothing sane to measure from
  if (!have_ref || dt_us > LEG_TX_GAP_US) dt_us = LEG_TX_GAP_US;
  if (dt_us < INTERP_PERIOD_US) dt_us = INTERP_PERIOD_US;      // max(dt, T)
  const float dts   = (float)dt_us * 1e-6f;
  const float bound = vb * dts;
  d.send = true;
  if (!std::isfinite(d.vel)) d.vel = 0.0f;                     // defence in depth: the stream
  if (!std::isfinite(d.tor)) d.tor = 0.0f;                     // sanitises upstream already
  if (!std::isfinite(p)) {                                     // hold the reference, count it
    d.pos = ref; d.vel = 0.0f; d.clamped = true;
    return d;
  }
  const float dev = p - ref;
  const float adev = std::fabs(dev);
  if (adev <= bound + LEG_TX_SLEW_EPS_REV) return d;           // rule 1: inside the bound, bit for bit
  if (who == LegTxWho::STREAM) {                               // rule 3: toward the encoder, in the band
    // Admitted only when p lies between the last frame and the encoder (same side
    // of the anchor as ref, or on it). Without the side test a frame at anchor-0.10
    // after one at anchor+0.10 passed: a 0.20 rev reversal across the encoder in one
    // tick (audit finding 1). A crossing frame falls through to rule 4.
    const float pa = std::fabs(p - anchor);
    if (pa <= MAX_LEAD_REV && pa <= std::fabs(ref - anchor)
        && (p - anchor) * (ref - anchor) >= 0.0f) return d;
  }
  const float step = (dev > 0.0f) ? bound : -bound;            // rule 4: onto the bound
  d.pos = ref + step;
  d.vel = step / dts;                                          // == +-vb
  d.clamped = true;
  d.excess = adev - bound;
  return d;
}

// FW 57 (Part A): the range of a Leg position on the wire. Every producer but the
// lane keeps [0, max]. The lane's floor is the Stow window's minimum, because a Leg
// resting on its stop after Homing reads about -0.10 rev and a seed or a hold there
// must be sent where the Leg IS: clipping it to 0 was an unprofiled pull of up to
// 0.10 rev (7 mm) at the drive's speed limit. GOALS keep their protection: a goal
// below the window is clipped onto its floor, above max onto max.
static inline float floor_for(LegTxWho who) { return (who == LegTxWho::LANE) ? STOW_WINDOW_MIN_REV : 0.0f; }
static inline float clip_for(uint8_t i, float p, LegTxWho who) { return ODrive::clip_position(i, p, floor_for(who)); }
static inline float lane_clip(uint8_t i, float p) { return ODrive::clip_position(i, p, STOW_WINDOW_MIN_REV); }

void leg_position_tx_invalidate(uint8_t i) {
  if (i < NUM_LEGS) s_ltx_valid[i] = false;
}

LegTxOutcome leg_position_tx(uint8_t i, float p, float v, float tor, LegTxWho who,
                             float anchor, uint64_t now_us) {
  LegTxOutcome o{TxResult::FAILED, false, false, p, v};
  if (i >= NUM_LEGS) return o;                                 // the Hand: encode_hand_setpoint
  p = clip_for(i, p, who);                                     // the encoder's own clip, first
  const bool have_ref = s_ltx_valid[i] && now_us >= s_ltx_us[i]
                        && (now_us - s_ltx_us[i]) <= LEG_TX_GAP_US;
  const uint64_t dt_us = have_ref ? (now_us - s_ltx_us[i]) : (uint64_t)LEG_TX_GAP_US;
  // ts == 0 (no encoder frame since boot) follows leg_clamp_anchor's convention: the
  // anchor is pos_rev and nothing is aged. On the robot such a Leg streams at most
  // until the next 10 Hz fault-task pass, whose MOTOR_FB_STALE check reads ts == 0 as
  // stale and suppresses output (as at FW 56); the native harness streams with ts == 0.
  const uint64_t ts = atomic_read_u64(&axes[i].pos_timestamp_us);
  const bool enc_fresh = (ts == 0u) || !rx_older_than(now_us, ts, MOTOR_FB_STALENESS_US);
  LegTxDecision d = leg_tx_decide(p, v, tor, who, anchor, enc_fresh, have_ref, s_ltx_pos[i], dt_us);
  if (!d.send) { ++s_leg_tx_refused[i]; return o; }
  if (d.clamped) {
    d.pos = clip_for(i, d.pos, who);                           // an out-of-range encoder reference
    if (who == LegTxWho::LANE && !have_ref) {
      ++s_leg_lane_reanchors;                                  // note 7: the gap rule, not a lane bug
    } else {
      ++s_leg_slew_clamps[i];
      if (d.excess > s_leg_slew_excess_max[i]) s_leg_slew_excess_max[i] = d.excess;
      if (who == LegTxWho::LANE) ++s_leg_lane_slew_clamps;
    }
  }
  o.r = can_jugglebot_tx(ODrive::encode_leg_setpoint(i, d.pos, d.vel, d.tor, floor_for(who)), TxCls::LEGS);
  if (o.r != TxResult::FAILED) { s_ltx_pos[i] = d.pos; s_ltx_us[i] = now_us; s_ltx_valid[i] = true; }
  o.sent = true; o.clamped = d.clamped; o.pos = d.pos; o.vel = d.vel;
  return o;
}

uint32_t interp_leg_slew_clamps(uint8_t i)     { return (i < NUM_LEGS) ? s_leg_slew_clamps[i] : 0u; }
float    interp_leg_slew_excess_max(uint8_t i) { return (i < NUM_LEGS) ? s_leg_slew_excess_max[i] : 0.0f; }
uint32_t interp_leg_tx_refused(uint8_t i)      { return (i < NUM_LEGS) ? s_leg_tx_refused[i] : 0u; }
uint32_t interp_leg_lane_slew_clamps()         { return s_leg_lane_slew_clamps; }
uint32_t interp_leg_lane_reanchors()           { return s_leg_lane_reanchors; }

// ── THE LEG LANE (FW 57 U2): bridge-generated Leg ramps ──────────────────────
// Root cause it serves: the choke (above) makes a far one-shot Leg target
// impossible, so every Leg move the bridge owns (the deferred Stow now; ACTIVATE,
// its RETURN, DEACTIVATE and the freeze from U3/U4) is a 500 Hz ramp generated
// here, sent through the choke as LegTxWho::LANE. The input mode stops being
// safety-bearing: in PASSTHROUGH the drive follows the ramp; nothing is delegated.
// PROFILE, per Leg, per tick (dt = the measured ISR interval, capped at
// LEG_TX_GAP_US): with d the distance to the goal and vd the speed TOWARD it,
//   v_brake = the largest speed from which the discrete brake (decrements of
//             LANE_DEC_RPS2 x dt per tick) still stops within d
//           = A (-dt/2 + sqrt(dt^2/4 + 2 d / A)),  A = LANE_DEC_RPS2
//   vd'     = max(vd - A dt, min(vd + a dt, LEG_LANE_SLEW_RPS, v_brake))
//             (a = the goal's acceleration, or A while still moving AWAY from
//             the goal: a reversal brakes first, it never steps)
//   pos'    = pos + dir x vd' x dt;  |vd'| <= LEG_LANE_SLEW_RPS, so the frame step
//             is at most 2.5 rev/s x dt, which is the choke's lane bound exactly.
// Arrival: when this tick's step would reach the goal from a speed of at most
// LANE_ARRIVE_DV_TICKS braking decrements, the lane lands ON the goal at rest; a
// faster arrival (a goal moved inside the stopping distance) overshoots at the
// brake rate and comes back. From 2.5 rev/s the brake takes 0.102 rev in 82 ms
// (continuous 0.104 rev / 83 ms; the discrete profile reaches the goal one tick
// of braking earlier).
// STATE: the per-Leg profile arrays are ISR-only (plain); the three masks are
// single bytes the ISR writes and task context reads; the mailbox is written by
// task context under PRIMASK (lane_goal / lane_release) and consumed by the ISR
// at the top of its tick (the s_start_req idiom: an ISR cannot be preempted by a
// task, and a PRIMASK writer cannot be preempted by the ISR).
static float    s_lane_pos[NUM_LEGS]  = {0, 0, 0, 0, 0, 0};   // commanded position (Jugglebot conv)
static float    s_lane_vel[NUM_LEGS]  = {0, 0, 0, 0, 0, 0};   // signed speed (rev/s)
static float    s_lane_goal[NUM_LEGS] = {0, 0, 0, 0, 0, 0};
static float    s_lane_acc[NUM_LEGS]  = {0, 0, 0, 0, 0, 0};   // the goal's acceleration (rev/s^2)
static uint64_t s_lane_last_us = 0;                            // previous ISR tick (the lane's dt)
static volatile uint8_t s_lane_owned   = 0;                    // bit i: the lane owns Leg i
static volatile uint8_t s_lane_at_goal = 0;                    // bit i: owned, on its goal, at rest
static volatile uint8_t s_lane_refused = 0;                    // bit i: the latest start was refused
static volatile uint32_t s_lane_start_refused[NUM_LEGS] = {0, 0, 0, 0, 0, 0};
static float    s_lane_req_goal[NUM_LEGS] = {0, 0, 0, 0, 0, 0};   // mailbox (PRIMASK writer)
static float    s_lane_req_acc[NUM_LEGS]  = {0, 0, 0, 0, 0, 0};
static volatile uint8_t s_lane_req_mask = 0;
static volatile uint8_t s_lane_rel_mask = 0;
// FW 57 U3: the stop (the ladders' freeze) and the release at rest.
static float    s_lane_stop_lo[NUM_LEGS] = {0, 0, 0, 0, 0, 0};    // mailbox: the stop's segment
static float    s_lane_stop_hi[NUM_LEGS] = {0, 0, 0, 0, 0, 0};
static volatile uint8_t s_lane_stop_mask = 0;                  // mailbox: a stop request per Leg
static volatile uint8_t s_lane_stop_sd   = 0;                  // bit i: the stop brakes over its stopping distance
static volatile uint8_t s_lane_rest_req  = 0;                  // mailbox: release once at rest on the goal
static volatile uint8_t s_lane_rel_rest  = 0;                  // ISR: owned Legs let go on the tick they land

// One profile step, pure (no state, no I/O) so the native test can pin it.
struct LaneStep { float pos, vel; bool at_goal; };
static inline LaneStep lane_profile_step(float pos, float vel, float goal, float acc, float dt) {
  const float d = goal - pos;
  if (d == 0.0f && vel == 0.0f) return {goal, 0.0f, true};
  // Direction toward the goal; ON the goal but moving counts as moving away.
  const float dir = (d > 0.0f) ? 1.0f : ((d < 0.0f) ? -1.0f : ((vel > 0.0f) ? -1.0f : 1.0f));
  const float ad  = std::fabs(d);
  const float vd  = vel * dir;
  const float A   = LANE_DEC_RPS2;
  const float v_brake = A * (-0.5f * dt + std::sqrt(0.25f * dt * dt + 2.0f * ad / A));
  float up = vd + ((vd < 0.0f) ? A : acc) * dt;
  if (up > LEG_LANE_SLEW_RPS) up = LEG_LANE_SLEW_RPS;
  if (up > v_brake) up = v_brake;
  const float down = vd - A * dt;
  const float vn = (up > down) ? up : down;
  if (vn >= 0.0f && vn * dt >= ad && vn <= LANE_ARRIVE_DV_TICKS * A * dt) return {goal, 0.0f, true};
  return {pos + dir * vn * dt, dir * vn, false};
}

// Take (or re-goal) Leg i. ISR context. A Leg not yet owned starts AT REST from the
// drive's current target: the last frame the choke sent it if within the gap (so
// the first lane frame is inside the bound by rule 1), else its encoder. Refused
// (nothing owned, counted, refused bit) on a non-present Leg, a stale or
// non-finite encoder, a non-finite goal or a non-positive acceleration.
static bool lane_take_goal(uint8_t i, float goal, float acc, uint64_t now) {
  const uint8_t bit = (uint8_t)(1u << i);
  const uint64_t ts = atomic_read_u64(&axes[i].pos_timestamp_us);
  const float enc = axes[i].pos_rev;
  // ts == 0 (no encoder frame since boot) follows the choke's convention (fresh).
  const bool fresh = (ts == 0u) || !rx_older_than(now, ts, MOTOR_FB_STALENESS_US);
  if (!leg_present(i) || !std::isfinite(goal) || !(acc > 0.0f) || !std::isfinite(acc)
      || (!(s_lane_owned & bit) && (!fresh || !std::isfinite(enc)))) {
    s_lane_refused = (uint8_t)(s_lane_refused | bit);
    ++s_lane_start_refused[i];
    return false;
  }
  if (!(s_lane_owned & bit)) {
    const bool rec = s_ltx_valid[i] && now >= s_ltx_us[i] && (now - s_ltx_us[i]) <= LEG_TX_GAP_US;
    s_lane_pos[i] = rec ? s_ltx_pos[i] : lane_clip(i, enc);
    s_lane_vel[i] = 0.0f;
    s_lane_owned = (uint8_t)(s_lane_owned | bit);
  }
  s_lane_refused = (uint8_t)(s_lane_refused & ~bit);
  s_lane_rel_rest = (uint8_t)(s_lane_rel_rest & ~bit);   // a new goal cancels a pending release at rest
  s_lane_goal[i] = lane_clip(i, goal);   // the wire's own range: never chase a clipped goal
  s_lane_acc[i]  = acc;
  s_lane_at_goal = (uint8_t)(s_lane_at_goal & ~bit);
  return true;
}

// FW 57 U3: stop Leg i inside [lo, hi] and let it go once it rests there. ISR
// context. The freeze of FW 53 (leg_freeze_tx) as a lane move: no far target, no
// step, whatever input mode the drive is in.
//   * Owned Leg: the lane keeps its own position and speed; with the stopping
//     distance the goal is pos + v|v|/(2 LANE_DEC_RPS2) (the lane brakes onto it at
//     30 rev/s^2, the FW 53 formula on the lane's own state, so it is reached with no
//     overshoot), without it the goal is the measured position (fresh encoder; else
//     the lane's own position).
//   * Leg not owned (a drive moving under another commander): taken like a goal,
//     starting from the choke's record or the encoder, but WITH the measured speed
//     (capped at the lane's 2.5 rev/s) when the stopping distance applies, so a Leg
//     descending at 2.5 rev/s is braked, not stopped dead.
//   The goal is clamped to the segment, then to the wire's range. Refused (counted,
//   refused bit) on a non-present Leg or, when not owned, a stale encoder.
static bool lane_take_stop(uint8_t i, float lo, float hi, bool sd, uint64_t now) {
  const uint8_t bit = (uint8_t)(1u << i);
  const uint64_t ts = atomic_read_u64(&axes[i].pos_timestamp_us);
  const float enc = axes[i].pos_rev;
  const bool enc_ok = ((ts == 0u) || !rx_older_than(now, ts, MOTOR_FB_STALENESS_US)) && std::isfinite(enc);
  const bool owned = (s_lane_owned & bit) != 0;
  if (!leg_present(i) || (!owned && !enc_ok)) {
    s_lane_refused = (uint8_t)(s_lane_refused | bit);
    ++s_lane_start_refused[i];
    return false;
  }
  float pos = s_lane_pos[i], vel = s_lane_vel[i];
  if (!owned) {
    const bool rec = s_ltx_valid[i] && now >= s_ltx_us[i] && (now - s_ltx_us[i]) <= LEG_TX_GAP_US;
    pos = rec ? s_ltx_pos[i] : lane_clip(i, enc);
    float mv = sd ? axes[i].vel_rps : 0.0f;
    if (!std::isfinite(mv)) mv = 0.0f;
    if (mv >  LEG_LANE_SLEW_RPS) mv =  LEG_LANE_SLEW_RPS;
    if (mv < -LEG_LANE_SLEW_RPS) mv = -LEG_LANE_SLEW_RPS;
    vel = mv;
  }
  float g = sd ? pos + vel * std::fabs(vel) / (2.0f * LANE_DEC_RPS2) : (enc_ok ? enc : pos);
  const float a = lo < hi ? lo : hi, b = lo < hi ? hi : lo;
  g = g < a ? a : (g > b ? b : g);
  s_lane_pos[i]  = pos;
  s_lane_vel[i]  = vel;
  s_lane_goal[i] = lane_clip(i, g);
  s_lane_acc[i]  = LANE_DEC_RPS2;
  s_lane_owned   = (uint8_t)(s_lane_owned | bit);
  s_lane_refused = (uint8_t)(s_lane_refused & ~bit);
  s_lane_at_goal = (uint8_t)(s_lane_at_goal & ~bit);
  s_lane_rel_rest = (uint8_t)(s_lane_rel_rest | bit);
  return true;
}

// The lane's tick. ISR context, every tick (cheap when nothing is owned). Consumes
// the mailbox (releases first, then goals), steps every owned Leg and sends its
// frame through the choke. `tx_ok` false (the deferred Stow while output is off)
// freezes the lane instead of integrating a descent nobody receives.
static void lane_tick(uint64_t now, bool tx_ok) {
  uint64_t dt_us = (s_lane_last_us != 0u && now > s_lane_last_us) ? (now - s_lane_last_us)
                                                                    : (uint64_t)INTERP_PERIOD_US;
  if (dt_us > LEG_TX_GAP_US) dt_us = LEG_TX_GAP_US;
  s_lane_last_us = now;
  const uint8_t rel = s_lane_rel_mask, req = s_lane_req_mask;
  const uint8_t stp = s_lane_stop_mask, rst = s_lane_rest_req;
  if (rel | req | stp | rst) {
    // Order: releases, goals, stops, then the releases at rest (the task side keeps
    // at most one of release / goal / stop pending per Leg, the later call winning).
    s_lane_rel_mask = 0; s_lane_req_mask = 0; s_lane_stop_mask = 0; s_lane_rest_req = 0;
    s_lane_owned    = (uint8_t)(s_lane_owned & ~rel);
    s_lane_at_goal  = (uint8_t)(s_lane_at_goal & ~rel);
    s_lane_rel_rest = (uint8_t)(s_lane_rel_rest & ~rel);
    for (uint8_t i = 0; i < NUM_LEGS; ++i)
      if (req & (1u << i)) (void)lane_take_goal(i, s_lane_req_goal[i], s_lane_req_acc[i], now);
    for (uint8_t i = 0; i < NUM_LEGS; ++i)
      if (stp & (1u << i))
        (void)lane_take_stop(i, s_lane_stop_lo[i], s_lane_stop_hi[i], (s_lane_stop_sd & (1u << i)) != 0, now);
    s_lane_rel_rest = (uint8_t)(s_lane_rel_rest | (rst & s_lane_owned));
  }
  const uint8_t owned = s_lane_owned;
  if (owned == 0u) return;
  const float dt = (float)dt_us * 1e-6f;   // the choke's own expression: cruise lands ON its bound
  uint8_t at = 0;
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    const uint8_t bit = (uint8_t)(1u << i);
    if (!(owned & bit)) continue;
    if (tx_ok) {
      const LaneStep s = lane_profile_step(s_lane_pos[i], s_lane_vel[i], s_lane_goal[i], s_lane_acc[i], dt);
      // The anchor is the encoder: a lane frame never uses rule 3, and the anchor is
      // the reference only after a gap. NOT leg_clamp_anchor (it steps the stream's
      // dead-reckoning state, once per tick, in the stream path).
      const LegTxOutcome o = leg_position_tx(i, s.pos, s.vel, 0.0f, LegTxWho::LANE, axes[i].pos_rev, now);
      if (o.sent) {
        s_lane_pos[i] = o.clamped ? o.pos : s.pos;   // a clamp (a bug by construction) is followed, counted
        s_lane_vel[i] = s.vel;
      } else {
        s_lane_vel[i] = 0.0f;                         // refused (stale encoder after a gap): hold
      }
    }
    if (s_lane_pos[i] == s_lane_goal[i] && s_lane_vel[i] == 0.0f) at = (uint8_t)(at | bit);
    axes[i].target_pos_rev   = s_lane_pos[i];        // telemetry: the lane's command
    axes[i].target_vel_rps   = s_lane_vel[i];
    axes[i].target_torque_Nm = 0.0f;
  }
  s_lane_at_goal = at;
  // FW 57 U3: a Leg released at rest lets go on the tick its landing frame went out;
  // the drive holds that frame (the goal), as it holds the last stream frame.
  const uint8_t land = (uint8_t)(at & s_lane_rel_rest);
  if (land) {
    s_lane_owned    = (uint8_t)(s_lane_owned & ~land);
    s_lane_at_goal  = (uint8_t)(s_lane_at_goal & ~land);
    s_lane_rel_rest = (uint8_t)(s_lane_rel_rest & ~land);
  }
}

void lane_goal(uint8_t mask, const float goal[NUM_LEGS], float acc_rps2) {
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  for (uint8_t i = 0; i < NUM_LEGS; ++i)
    if (mask & (1u << i)) { s_lane_req_goal[i] = goal[i]; s_lane_req_acc[i] = acc_rps2; }
  mask &= (uint8_t)((1u << NUM_LEGS) - 1u);
  s_lane_rel_mask  = (uint8_t)(s_lane_rel_mask & ~mask);   // the later call wins
  s_lane_stop_mask = (uint8_t)(s_lane_stop_mask & ~mask);
  s_lane_rest_req  = (uint8_t)(s_lane_rest_req & ~mask);
  s_lane_req_mask  = (uint8_t)(s_lane_req_mask | mask);
  __set_PRIMASK(pm);
}
void lane_release(uint8_t mask) {
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  mask &= (uint8_t)((1u << NUM_LEGS) - 1u);
  s_lane_req_mask  = (uint8_t)(s_lane_req_mask & ~mask);
  s_lane_stop_mask = (uint8_t)(s_lane_stop_mask & ~mask);
  s_lane_rest_req  = (uint8_t)(s_lane_rest_req & ~mask);
  s_lane_rel_mask  = (uint8_t)(s_lane_rel_mask | mask);
  __set_PRIMASK(pm);
}
void lane_release_at_rest(uint8_t mask) {
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  mask &= (uint8_t)((1u << NUM_LEGS) - 1u);
  s_lane_rel_mask = (uint8_t)(s_lane_rel_mask & ~mask);   // a pending goal or stop is kept and finished
  s_lane_rest_req = (uint8_t)(s_lane_rest_req | mask);
  __set_PRIMASK(pm);
}
bool lane_stop(uint8_t i, float seg_lo, float seg_hi, bool stopping_distance) {
  if (i >= NUM_LEGS || !std::isfinite(seg_lo) || !std::isfinite(seg_hi)) return false;
  const uint8_t bit = (uint8_t)(1u << i);
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  s_lane_stop_lo[i] = seg_lo;
  s_lane_stop_hi[i] = seg_hi;
  s_lane_stop_sd   = stopping_distance ? (uint8_t)(s_lane_stop_sd | bit) : (uint8_t)(s_lane_stop_sd & ~bit);
  s_lane_req_mask  = (uint8_t)(s_lane_req_mask & ~bit);    // the later call wins
  s_lane_rel_mask  = (uint8_t)(s_lane_rel_mask & ~bit);
  s_lane_stop_mask = (uint8_t)(s_lane_stop_mask | bit);
  __set_PRIMASK(pm);
  return true;
}
static constexpr float SEED_RANGE_TOL_REV = 0.01f;   // a seed this far outside the range is clipped; beyond, refused
LegTxOutcome lane_seed(uint8_t i) {
  LegTxOutcome o{TxResult::FAILED, false, false, 0.0f, 0.0f};
  if (i >= NUM_LEGS) return o;
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  // The record is forgotten first: the drive is about to (re)enter CLOSED_LOOP, so
  // the frame that matters is the encoder, never the last one sent before the ladder.
  leg_position_tx_invalidate(i);
  // The seed is the Leg's measured position, unclipped inside the physical range: a
  // Leg resting on its stop after Homing (-0.10 rev) is held exactly where it is.
  // An encoder outside [Stow window minimum, max] by more than SEED_RANGE_TOL_REV is
  // not a position the Platform can be in: refused and counted, never clipped.
  const float enc = axes[i].pos_rev;
  if (!std::isfinite(enc) || enc < STOW_WINDOW_MIN_REV - SEED_RANGE_TOL_REV
      || enc > LEG_MOTOR_MAX_POSITION + SEED_RANGE_TOL_REV) {
    ++s_leg_tx_refused[i];
    __set_PRIMASK(pm);
    return o;
  }
  o = leg_position_tx(i, enc, 0.0f, 0.0f, LegTxWho::LANE, enc, micros64());
  __set_PRIMASK(pm);
  return o;
}
uint8_t  lane_owned_mask()   { return s_lane_owned; }
uint8_t  lane_at_goal_mask() { return s_lane_at_goal; }
uint8_t  lane_refused_mask() { return s_lane_refused; }
float    lane_pos(uint8_t i) { return (i < NUM_LEGS) ? s_lane_pos[i] : 0.0f; }
float    lane_vel(uint8_t i) { return (i < NUM_LEGS) ? s_lane_vel[i] : 0.0f; }
uint32_t interp_lane_start_refused(uint8_t i) { return (i < NUM_LEGS) ? s_lane_start_refused[i] : 0u; }

// ── Hand-lane counters + deviation-guard state (FW 17) ────────────────────────
// CONCURRENCY, matching this file's existing discipline. The counters are
// written ONLY by their single writer (the ISR for tick counters; the net task
// for the LEGACY discard) and read from task context — each a naturally-aligned
// u32/float, atomic on Cortex-M7, cumulative-since-boot (the census idiom: the
// consumer differences two reads, nothing is ever read-then-cleared).
// s_hand_dev_guard_armed is written from TASK context (the hand7 console
// handler) and read by the fault task — one volatile byte, the
// s_output_enabled idiom. The dev snapshot trio (last/max/cmd/fb) is
// ISR-written, task-read; a torn multi-field read is harmless for a 1 Hz
// console line and the 10 Hz fault poll keys off the COUNTER, never the floats.
static volatile uint32_t s_hand_sent             = 0;   // hand set_input_pos frames transmitted
static volatile uint32_t s_hand_unseen_skips     = 0;   // lane active but axis 6 never seen → skip, never guess
static volatile uint32_t s_hand_stale_holds      = 0;   // ticks whose clamp-anchor age hit the staleness cap
static volatile uint32_t s_hand_lead_clamp_ticks = 0;   // THE lead-duty counter (nonzero in a throw ⇒ abort sitting)
static volatile uint32_t s_hand_dev_over_ticks   = 0;   // ticks with |residual| > MAX_DEVIATION_HAND_REV
// FW 27: exceed ticks NOT counted above because the encoder anchor was older
// than HAND_DEV_FRESH_US (a stale-anchor residual is extrapolation error, not
// deviation — canbridge_config.h). Same single-writer census idiom and the same
// out_en && !coldstart counter gate as dev_over, so the two partition every
// counted exceed tick: a non-zero dev_stale is the frame-drop class landing in a
// stroke, which the guard deliberately did not trip on.
static volatile uint32_t s_hand_dev_stale_skips  = 0;
static volatile float    s_hand_dev_last         = 0.0f;
static volatile float    s_hand_dev_max          = 0.0f;   // residual (signed) at the worst |residual| tick
static volatile float    s_hand_dev_snap_cmd     = 0.0f;   // raw command at that tick
static volatile float    s_hand_dev_snap_fb      = 0.0f;   // age-extrapolated fb at that tick
// Trip-dedicated snapshot (adversarial-review fix, 2026-09-02): the residual
// trio at the most recent EXCEED tick (|dev| > MAX_DEVIATION_HAND_REV). The
// fault machine reports THESE at an armed latch, never the boot-cumulative
// s_hand_dev_max above — an observe-block excursion must not be frozen into a
// later armed trip's /link_status snapshot (misattribution). Same single-writer
// discipline as the counters: ISR-written, task-read; a torn multi-field read
// is bounded and the 10 Hz latch keys off the COUNTER, never these floats.
static volatile float    s_hand_dev_trip_dev     = 0.0f;
static volatile float    s_hand_dev_trip_cmd     = 0.0f;
static volatile float    s_hand_dev_trip_fb      = 0.0f;
static volatile bool     s_hand_dev_guard_armed  = true;   // ARMED is the power-on value (FW 21); `hand7 observe` lowers it

// ── Re-enable recovery slew (2026-07-11 clear-errors jolt forensics) ──────────
// State for the output-enable-edge slew (see the file header + canbridge_config.h
// RECOVER_SLEW_*). All four are written AND read ONLY by the 500 Hz ISR, so no
// volatile/IRQ guard is needed (unlike the stow statics, which the fault task fills):
// s_output_enabled itself is the volatile the fault task owns, and the ISR only reads
// it. s_recover_pos holds the per-leg slewed command; s_recover_speed is the shared
// accel-ramped slew speed (same trapezoidal idiom as the stow descent).
static bool  s_recover_slewing      = false;   // LEG-group slew (adversarial-review fix: per-axis-group done)
static bool  s_output_enabled_prev  = false;   // ISR-local edge tracker for s_output_enabled
static float s_recover_pos[NUM_AXES];          // [6] = the hand lane (FW 17); captured at every
                                               // edge/pin regardless of lane state so a mid-slew
                                               // hand activation never slews from a stale base
static float s_recover_speed         = 0.0f;
// Hand-lane slew state (2026-09-02 per-axis-group fix): the hand converges on
// its OWN flag and its OWN accel-ramped speed, so a 2.0 rev hand excursion no
// longer holds the six legs in the FF-less slew (vel_ff/torque_ff zeroed) for
// up to ~2 s — the legs hand back the moment the LEG set converges. The speed
// cap stays the shared RECOVER_SLEW_VEL_RPS (bounded and safe for the hand's
// 2.0 rev band; a hand-specific speed constant is a later tunable, not needed
// for correctness). ISR-only state, like the leg slew statics above.
static bool  s_hand_recover_slewing  = false;
static float s_hand_recover_speed    = 0.0f;

// ═══ FW 22 — SCHEDULED (STAMPED) PLAYBACK ════════════════════════════════════
// WHY. Two measured C2 breaks were in the STREAM, not the plan: every frame's
// clock started at UDP ARRIVAL (1 ms of arrival jitter ≈ 122 rev/s² of hand
// acceleration step), and a late frame fell into Mode 2 with a0 = 0. Here a
// stamped frame is played at t_start = its t_origin_us mapped onto micros64():
//   t_start_local = micros64() + (t_origin_us − now_wall_us())   (read adjacently)
// COVER. An active frame of N knots (FW 56: frame_knots, N = 3 before) covers
// [t_start, t_start+(N-1)T) with one Hermite span per adjacent knot pair,
// Hermite(u_k,v_k,u_k+1,v_k+1) over [t_start+kT, t_start+(k+1)T), k = 0..N-2.
// Consecutive knot-aligned frames therefore hand over on the SAME cubic: the
// promotion is exact, and one lost or late frame costs nothing (the previous
// frame still covers). Every cover, grace, exhaustion and expiry instant below
// is the PLAYING (or queued) frame's own: (N-1)T, read through sched_cover_us().
// QUEUE. The net task inserts by t_start under PRIMASK (the ISR cannot run
// inside that window); the ISR promotes the NEWEST due frame (t_start <= now),
// evaluates it at its true phase (a late frame is not restarted at s = 0),
// drops frames whose 2T cover is already gone (counted), and never promotes a
// frame older than the one playing (no double play).
// GRACE. Past t_start+(N-1)T the last span's cubic simply continues (s > 1) for
// the group's grace, SCHED_GRACE_LEG_S 30 ms / SCHED_GRACE_HAND_S 20 ms since FW 44
// (canbridge_config.h: at emit lead 0 a dropped knot is routine,
// and a stop started at 2T would refuse the next, barely-late frame). FW 37: the
// hand group's grace is cut to HAND_C1_STOP_GRACE_US when the Hand is still moving
// up fast there (the C1 stop below).
// C2 STOP. If the grace also runs out with no newer frame, the lane runs a cubic-in-
// velocity stop from the exact extended span-2 state (p, v, a) to rest:
//   v(τ) = v0(1−3τ²+2τ³) + a0·D(τ−2τ²+τ³),  τ = t/D
//   a(τ) = (v0/D)(6τ²−6τ) + a0(1−4τ+3τ²)      (a(0) = a0, a(1) = 0: C2 both ends)
//   j(τ) = [(12τ−6)v0/D + (6τ−4)a0]/D          (bounded, steps only at the ends)
// a(τ) is a quadratic, so its peak over [0,1] is exact in closed form (τ=0 and
// the vertex). Peak |a| and peak |j| are both non-increasing in D (the peak is
// convex in v0/D with its minimum at v0/D = 0), so the SMALLEST D meeting
// |a| <= max(A_stop, |a0|) and |j| <= J_stop is found by bisection, once per
// stop, all axes of a group together (one D ⇒ the group stops in unison). The
// max(·, |a0|) is forced: a C2 stop starts AT its entry acceleration. Then HOLD.
// RESUME RULE (latched hold). Out of STOP/HOLD a promotion is accepted only if it
// is continuous with the held curve within the RESUME tolerances (looser than
// the diagnostic ones, canbridge_config.h): the benign cases — a rest-terminal
// plan that was stationary through the gap, or a same-plan frame landing a tick
// or two into the stop. While the
// output is ENABLED a discontinuous promotion is REFUSED: the group stays held and
// LATCHED (counted, HeartbeatT2J bit 15), because accepting it would be exactly
// the position step the stop exists to prevent, and no firmware-side blend can
// rejoin a moving plan without inventing a trajectory. It fails LOUD, not silent:
// a refused frame still becomes the group's base command (s_base_pos), so the
// leg MAX_DEVIATION guard (u0 vs encoder) and the hand deviation guard (which
// reads the refused command while latched) trip as the plan walks away, and
// SETPOINT_STALE still nets a dead stream. The latch clears when the output is
// DISABLED (nothing reaches the wire, so a discontinuous frame is accepted) and
// the next arm edge re-enters through the recovery slew — the same door every
// stream start uses. Resuming a moving plan in firmware was rejected: it needs a
// C2 rejoin planner in the ISR, and a wrong rejoin is a jerk into the hardware.
// Knot k of axis i is p[k][i] / v[k][i]; only k < nk is defined (ingest fills
// exactly nk knots, every reader stops at nk).
struct SchedFrame {
  int64_t t_start_us;
  float   p[SCHED_MAX_FRAME_KNOTS][NUM_AXES], v[SCHED_MAX_FRAME_KNOTS][NUM_AXES];
  float   torque[NUM_AXES], accel[NUM_AXES];
  float   hand_ff_gain;
  uint8_t nk;                 // frame_knots, [SCHED_MIN_FRAME_KNOTS, SCHED_FRAME_KNOTS_ACCEPT_MAX (= SCHED_MAX_FRAME_KNOTS)]
  uint8_t ck;                 // committed_knots: read by the promotion rule (I-FW-20, sched_apply)
  bool    has_hand;
};
static SchedFrame s_sq[SCHED_QUEUE_LEN];   // ordered by t_start (index 0 = oldest stamp)
static volatile uint8_t s_sq_n = 0;        // net task writes under PRIMASK; the ISR pops

enum : uint8_t { SCHED_PLAY = 0, SCHED_STOP = 1, SCHED_HOLD = 2 };
struct SchedGroup {
  bool     active;            // a stamped frame (or its stop/hold) owns this group
  uint8_t  phase;             // SCHED_PLAY / SCHED_STOP / SCHED_HOLD
  bool     latched;           // a discontinuous resume was refused while armed
  bool     restart;           // legs: the next promotion is a stream start (set at the arm edge from a stop/hold)
  int64_t  t0_us;             // PLAY: u0 play time; STOP: stop entry time
  int64_t  frame_t_start_us;  // t_start of the last loaded frame (stale-order guard)
  float    stop_D;            // C2 stop duration (s); for a C1 stop its total duration
  bool     c1_stop;           // STOP is the FW 37 hand C1 stop (BUG-55), not the C2 stop
  float    p[SCHED_MAX_FRAME_KNOTS][NUM_AXES], v[SCHED_MAX_FRAME_KNOTS][NUM_AXES];   // the playing frame's knots (k < nk)
  uint8_t  nk = SCHED_MIN_FRAME_KNOTS, ck = SCHED_MIN_FRAME_KNOTS;   // the playing frame's frame_knots / committed_knots (valid in PLAY)
  float    ep[NUM_AXES], ev[NUM_AXES], ea[NUM_AXES];   // STOP entry state; HOLD position in ep
  float    hand_ff_gain;
  float    dp_max, dv_max, da_max;                     // promotion continuity, this armed session
  uint32_t promo_over;                                 // over-tolerance promotions (cumulative)
  uint32_t promo_step;      // FW 56 (F2): PLAY promotions ACCEPTED beyond the RESUME tolerances (committed region; count only)
  uint32_t tent_refused;    // FW 56 (I-FW-20): promotions refused in the tentative region (a subset of s_sched_refused)
};
static SchedGroup s_sg[2];
static constexpr uint8_t SG_LEGS = 0, SG_HAND = 1;
static constexpr int64_t SCHED_SEG_US   = (int64_t)(SEGMENT_T_S * 1e6f + 0.5f);
// FW 56: a frame's own cover is (nk-1) spans. The *_US constants below are the
// 3-knot (FW 53) values: the rx_age wire edges and the 3-knot tests read them;
// the scheduler itself reads only the nk-parameterised functions.
static constexpr int64_t sched_cover_us(uint8_t nk) { return (int64_t)(nk - 1) * SCHED_SEG_US; }
static constexpr int64_t SCHED_COVER_US = sched_cover_us(SCHED_MIN_FRAME_KNOTS);         // the 3-knot frame's cover
// FW 44: the grace is per group (canbridge_config.h SCHED_GRACE_LEG_S / _HAND_S).
// Every read goes through sched_exhaust_us / sched_s_max with the group's first
// axis, so a group can never run out on the other group's clock.
static constexpr int64_t SCHED_GRACE_LEG_US    = (int64_t)(SCHED_GRACE_LEG_S * 1e6f + 0.5f);
static constexpr int64_t SCHED_GRACE_HAND_US   = (int64_t)(SCHED_GRACE_HAND_S * 1e6f + 0.5f);
static constexpr int64_t SCHED_EXHAUST_LEG_US  = SCHED_COVER_US + SCHED_GRACE_LEG_US;   // 3-knot leg cover + grace
static constexpr int64_t SCHED_EXHAUST_HAND_US = SCHED_COVER_US + SCHED_GRACE_HAND_US;  // 3-knot hand cover + grace
static constexpr float   SCHED_S_MAX_LEG  = 1.0f + SCHED_GRACE_LEG_S / SEGMENT_T_S;     // last-span s at exhaustion (any nk)
static constexpr float   SCHED_S_MAX_HAND = 1.0f + SCHED_GRACE_HAND_S / SEGMENT_T_S;
static_assert(HAND_AXIS == NUM_LEGS, "the Hand group is the axes from HAND_AXIS up; every leg axis is below it");
// `first_or_axis` = the group's first axis (sched_advance / sched_apply) or any of
// its axes (sched_eval_axis): the Hand group owns HAND_AXIS..NUM_AXES-1.
static constexpr int64_t sched_exhaust_us(uint8_t first_or_axis, uint8_t nk) {
  return sched_cover_us(nk) + ((first_or_axis >= HAND_AXIS) ? SCHED_GRACE_HAND_US : SCHED_GRACE_LEG_US);
}
static constexpr float sched_s_max(uint8_t first_or_axis) {
  return (first_or_axis >= HAND_AXIS) ? SCHED_S_MAX_HAND : SCHED_S_MAX_LEG;
}
// FW 56 (I-FW-20): the end of the playing frame's COMMITTED region plus the
// group's grace, (ck-1)T + grace. Before it a successor is promoted exactly as FW
// 53 promotes one (no continuity test); from it on, a successor must pass the
// RESUME test. Read only when ck < nk: a frame whose knots are all committed (3/3,
// FW 53's frame) has no tentative region, so FW 53's rule holds bit for bit.
static constexpr int64_t sched_committed_end_us(uint8_t first_or_axis, uint8_t ck) {
  return sched_cover_us(ck) + ((first_or_axis >= HAND_AXIS) ? SCHED_GRACE_HAND_US : SCHED_GRACE_LEG_US);
}
static constexpr int64_t hand_c1_decide_us(uint8_t nk) { return sched_cover_us(nk) + (int64_t)HAND_C1_STOP_GRACE_US; }   // cover + short grace
static constexpr int64_t HAND_C1_DECIDE_US = hand_c1_decide_us(SCHED_MIN_FRAME_KNOTS);   // the 3-knot frame's (64 ms)
static constexpr float   HAND_C1_S = 1.0f + ((float)HAND_C1_STOP_GRACE_US * 1e-6f) / SEGMENT_T_S;  // last-span s there (any nk)
// The 3-knot instants are FW 53's exactly (behaviour identity at frame_knots = 3).
static_assert(sched_exhaust_us(HAND_AXIS, 3) == SCHED_EXHAUST_HAND_US && sched_exhaust_us(0, 3) == SCHED_EXHAUST_LEG_US &&
              sched_exhaust_us(HAND_AXIS, 3) == 70'000 && sched_exhaust_us(0, 3) == 80'000 &&
              hand_c1_decide_us(3) == 64'000 && sched_cover_us(7) == 150'000 &&
              sched_committed_end_us(HAND_AXIS, 4) == 95'000 && sched_committed_end_us(0, 4) == 105'000 &&
              sched_committed_end_us(HAND_AXIS, 3) == sched_exhaust_us(HAND_AXIS, 3),
              "FW 56 cover arithmetic: 3 knots = FW 53's 50/70/80/64 ms; 7 knots = 150 ms of plan");

// Counters (census idiom: cumulative, single writer, consumer differences).
static volatile uint32_t s_sched_frames       = 0;   // net task: accepted as scheduled
// FW 40 (FEAT-41) downlink accounting, net task, cumulative. With udp_link's
// rx_setpoints these close the ledger from datagram to schedule queue:
// rx_setpoints = seq drops + NaN drops + legacy plays + future drops + sched_frames.
static volatile uint32_t s_sp_seq_drops       = 0;   // stale or duplicate seq, dropped by the monotonic guard
static volatile uint32_t s_sp_no_hand         = 0;   // parsed with HAS_HAND clear (a hand-less plan, or a lost flag)
static volatile uint32_t s_sp_no_sched        = 0;   // parsed with HAS_SCHED clear (played with arrival semantics)
static volatile uint32_t s_sched_demoted      = 0;   // net task: HAS_SCHED played as legacy
static volatile uint32_t s_sched_future_drops = 0;   // net task: stamp out of range (> SCHED_MAX_FUTURE_US ahead, or FW 50 > ±SCHED_STAMP_RANGE_US off the wall)
static volatile uint32_t s_sched_q_overflow   = 0;   // net task: queue full, oldest stamp dropped
// FW 50 (BUG-99 row 1): scheduled <-> legacy lane transitions while output is
// enabled, ISR, cumulative, CONSOLE ONLY ([hand7] xfer=; not uplinked, no wire
// change). A mid-stream scheduled -> legacy demotion (time_synced() falling, or a
// frame without HAS_SCHED) steps the command by about v x the frame's lead, and
// nothing else counts it as a transition. Counted once per frame that changes a
// lane's mode: sched -> legacy in latch_from_staging, legacy -> sched in sched_apply.
static volatile uint32_t s_sched_mode_xfers   = 0;
// FW 52 (BUG-99 D3): HAS_SCHED frames mapped with the HELD wall offset after
// time_synced() fell (net task, cumulative, console only, [hand7] held=).
static volatile uint32_t s_sched_held_offset  = 0;
// FW 52 (BUG-99 D3): the legacy command each lane group played on its last tick
// (pre-clamp, pre-slew; ISR-written, ISR-read), the reference a legacy ->
// scheduled entry is checked against. Valid only while that group was legacy on
// that tick and the values were finite; stale after LEGACY_REC_MAX_AGE_US.
static float   s_lg_p[NUM_AXES], s_lg_v[NUM_AXES];
static int64_t s_lg_t[2]     = {0, 0};
static bool    s_lg_valid[2] = {false, false};
static constexpr int64_t LEGACY_REC_MAX_AGE_US = 4 * (int64_t)INTERP_PERIOD_US;
static volatile uint32_t s_sched_expired      = 0;   // ISR: 2T cover gone at promotion
static volatile uint32_t s_sched_superseded   = 0;   // ISR: a newer due frame won the same tick
static volatile uint32_t s_sched_stale        = 0;   // ISR: older than the playing frame
static volatile uint32_t s_sched_stops        = 0;   // ISR: cover exhaustions
static volatile uint32_t s_sched_stop_capped  = 0;   // ISR: the stop hit SCHED_STOP_MAX_S
static volatile uint32_t s_sched_hand_c1_stops = 0;  // ISR: FW 37 hand C1 stops (subset of s_sched_stops)
static volatile uint32_t s_sched_refused      = 0;   // ISR: discontinuous resume refused while armed
static volatile uint32_t s_sched_resumes      = 0;   // ISR: continuous resume out of a stop/hold
static volatile uint32_t s_sched_slew_rearms  = 0;   // ISR: leg stream restart re-armed the recovery slew

// FW 38 (BUG-58): per-heartbeat-WINDOW frame-age census. rx_age = micros64() −
// the frame's t_start at queue entry (net task, inside the queue's IRQ-off
// section, so the heartbeat task's read-and-reset cannot tear it). Edges 25 / 50
// / 70 ms: ≤ 25 one knot of lead eaten, ≤ 50 still promotable, ≤ 70 already past
// the 2T cover (counted sched_expired at promotion), > 70 past the HAND group's
// cover + grace at ARRIVAL (the Hand's playing frame has run out). Uplinked on
// HeartbeatT2J (v11). FW 44 split the grace per group: the 70 ms edge stays the
// Hand's cover + grace (the earlier of the two, so > 70 still means "a group
// had run out"); the legs' 80 ms is not an edge, and a 70-80 ms arrival lands in
// > 70 while the legs could still promote it. The edges are wire-named
// (rx_age_le70 / rx_age_gt70): re-edging means renaming them with a PROTOCOL bump.
static constexpr int64_t RX_AGE_EDGE_US[3] = { 25'000, 50'000, 70'000 };
static_assert(SCHED_COVER_US == 50'000 && SCHED_EXHAUST_HAND_US == 70'000 && SCHED_EXHAUST_LEG_US >= SCHED_EXHAUST_HAND_US,
              "HeartbeatT2J rx_age bucket edges document the 2T cover (50 ms) and the Hand's cover + grace (70 ms, the earliest group run-out); re-edge the buckets and the wire docs with them");
static int32_t  s_rx_age_max_us = INT32_MIN;          // window max (INT32_MIN = no stamped frame)
static uint16_t s_rx_age_bucket[4] = { 0, 0, 0, 0 };  // ≤25, ≤50, ≤70, >70 ms (saturating)

// Net task, IRQs already off (the queue insertion section): O(1).
static inline void rx_age_note(int64_t age_us) {
  const int32_t a = (age_us > INT32_MAX) ? INT32_MAX : (age_us < INT32_MIN + 1) ? (INT32_MIN + 1) : (int32_t)age_us;
  if (a > s_rx_age_max_us) s_rx_age_max_us = a;
  const uint8_t b = (age_us <= RX_AGE_EDGE_US[0]) ? 0 : (age_us <= RX_AGE_EDGE_US[1]) ? 1
                  : (age_us <= RX_AGE_EDGE_US[2]) ? 2 : 3;
  if (s_rx_age_bucket[b] != 0xFFFFu) ++s_rx_age_bucket[b];
}
// ═══ FW 42 (FEAT-46) STOP RECORD — why a scheduler cover ended ═══════════════
// WHY. At the 2026-11-07 Sitting 20 of 23 STOPs had a clean host stream, frames
// at most 35.7 ms old on arrival, no lost downlink and every drop counter at 0.
// The cover runs from each frame's t_start (its stamp mapped through the wall
// offset at queueing), so on-time frames and a STOP leave three candidates: a
// stamp gap (successive t_origin_us more than a knot apart), a mapping step (the
// offset moved, so an on-time frame maps elsewhere) or a due frame that sat in
// the queue unpromoted. The record keeps, per group, what tells them apart.
// COST. The net task notes each queued frame into a 4-entry ring per group
// inside the queue's existing IRQ-off section (three stores, O(1)) and fills a
// pending record's next-frame part there; the ISR builds a record only on the
// tick a STOP is declared (a 4-deep queue scan + a 4-entry ring copy, no
// allocation, no call that blocks); the heartbeat task copies a slot under
// PRIMASK. Nothing in any lane reads any of it: observability only.
// ENCODING. int32 us relative to the STOP entry, saturated to
// [INT32_MIN+1, INT32_MAX-1] (INT32_MAX in q_head_rel = nothing queued), so a
// value is exact within ±35.8 min of the STOP. The ring holds the last four
// frames queued at the ISR's capture; a frame queued between the entry instant
// and that tick (≤ one 2 ms tick) shows as a ring entry with arrive_rel > 0, and
// "next" is the first frame queued after the capture.
struct SrNote { uint64_t origin_us; int64_t start_us; int64_t arrive_us; };
static SrNote           s_sr_ring[2][STOP_REC_RING];
static uint8_t          s_sr_ring_head[2]    = { 0, 0 };   // next write index
static uint8_t          s_sr_ring_cnt[2]     = { 0, 0 };
static InterpStopRecord s_sr[2];
static int64_t          s_sr_entry_mono[2]   = { 0, 0 };
static bool             s_sr_pending_next[2] = { false, false };
static bool             s_sr_uplinked[2]     = { true, true };
static uint32_t         s_sr_seq             = 0;

static inline int32_t sr_sat32(int64_t v) {
  return (v > (int64_t)INT32_MAX - 1) ? (INT32_MAX - 1) : (v < (int64_t)INT32_MIN + 1) ? (INT32_MIN + 1) : (int32_t)v;
}

// Net task, IRQs already off (the queue insertion section): O(1).
static inline void sr_note_frame(uint8_t gi, uint64_t origin, int64_t t_start, int64_t arrive) {
  SrNote& n = s_sr_ring[gi][s_sr_ring_head[gi]];
  n.origin_us = origin; n.start_us = t_start; n.arrive_us = arrive;
  s_sr_ring_head[gi] = (uint8_t)((s_sr_ring_head[gi] + 1u) % STOP_REC_RING);
  if (s_sr_ring_cnt[gi] < STOP_REC_RING) ++s_sr_ring_cnt[gi];
  if (s_sr_pending_next[gi]) {
    InterpStopRecord& r = s_sr[gi];
    const int64_t e = s_sr_entry_mono[gi];
    r.next_origin_rel_us = sr_sat32((int64_t)(origin - r.entry_wall_us));
    r.next_start_rel_us  = sr_sat32(t_start - e);
    r.next_arrive_rel_us = sr_sat32(arrive - e);
    r.flags |= STOP_REC_NEXT_VALID;
    s_sr_pending_next[gi] = false;
  }
}

// ISR, on the tick a STOP is declared. `entry` = the STOP entry instant (the
// playing frame's t_start + cover + grace, or + the C1 decision time).
static void sr_capture(uint8_t gi, bool c1, int64_t entry, int64_t play_t_start) {
  InterpStopRecord& r = s_sr[gi];
  uint32_t ow = r.overwritten;
  if (r.seq != 0 && !s_sr_uplinked[gi]) ++ow;
  const int64_t off = (int64_t)now_wall_us() - (int64_t)micros64();   // adjacent: the wall offset now
  r = InterpStopRecord{};
  r.overwritten = ow;
  if (++s_sr_seq == 0) s_sr_seq = 1;   // 0 means "no record"
  r.seq = s_sr_seq;
  r.entry_wall_us = (uint64_t)(entry + off);
  r.play_start_rel_us = sr_sat32(play_t_start - entry);
  r.flags = c1 ? STOP_REC_HAND_C1 : 0;
  uint8_t depth = 0;
  int64_t head = INT64_MAX;
  const uint8_t n = s_sq_n;
  for (uint8_t k = 0; k < n; ++k) {
    if (gi == SG_LEGS || s_sq[k].has_hand) {
      ++depth;
      if (s_sq[k].t_start_us < head) head = s_sq[k].t_start_us;
    }
  }
  r.q_depth = depth;
  r.q_head_rel_us = depth ? sr_sat32(head - entry) : INT32_MAX;
  const uint8_t cnt = s_sr_ring_cnt[gi];
  r.ring_n = cnt;
  for (uint8_t j = 0; j < cnt; ++j) {
    const SrNote& nt = s_sr_ring[gi][(uint8_t)((s_sr_ring_head[gi] + STOP_REC_RING - 1u - j) % STOP_REC_RING)];
    r.ring_origin_rel_us[j] = sr_sat32((int64_t)(nt.origin_us - r.entry_wall_us));
    r.ring_start_rel_us[j]  = sr_sat32(nt.start_us - entry);
    r.ring_arrive_rel_us[j] = sr_sat32(nt.arrive_us - entry);
  }
  uint64_t tb_t = 0;
  int64_t  tb_d = 0;
  if (time_base_last_jump(&tb_t, &tb_d)) {
    r.tb_rel_us   = sr_sat32((int64_t)tb_t - entry);
    r.tb_delta_us = sr_sat32(tb_d);
    r.flags |= STOP_REC_TB_VALID;
  }
  s_sr_entry_mono[gi]   = entry;
  s_sr_pending_next[gi] = true;
  s_sr_uplinked[gi]     = false;
}

// a_cmd (U2b's input): ISR-written once per tick.
static volatile float    s_hand_a_cmd         = 0.0f;
static float             s_leg_a_cmd[NUM_LEGS];

// ── FW 22 hand acceleration torque feedforward (unit U2b) ────────────────────
//   tau = fade * sat(Ks * J_HAND * 2pi * a_cmd + bias)       (N m, per 500 Hz tick)
// computed from the curve the lane ACTUALLY emits (a_cmd above), so a late,
// dropped or stopped stream feeds forward what the hand is being told to do,
// not what the plan wanted. Every term is rate-bounded (no torque step):
//   Ks   slews toward the promoted frame's hand_ff_gain at HAND_FF_GAIN_SLEW_PER_S;
//        legacy/idle target 0, so a pure FW 21 session transmits tau == 0.0 exactly;
//   bias = torque_ff[6] of the scheduled frame, clamped ±HAND_TORQUE_BIAS_CLAMP_NM
//        and rate-limited (the Jetson sends 0 today);
//   sat  = ±HAND_TORQUE_FF_CLAMP_NM on the SUM (0.85 × the drive's 0.2757 N m),
//        latched for heartbeat bit 14;
//   fade ramps 1→0 (and back) at HAND_TORQUE_FADE_PER_S while the lead clamp,
//        the stroke clip, the recovery slew or the NaN backstop owns the command
//        — feedforward of a curve the hand is not following fights the loop.
// Off the wire (output disabled, cold-start move, lane idle, axis absent) the
// state resets to 0, so every re-enable ramps up from zero behind the slew.
static float             s_hand_ff_ks   = 0.0f;
static float             s_hand_ff_fade = 0.0f;
static float             s_hand_ff_bias = 0.0f;
static volatile float    s_hand_tau_cmd = 0.0f;            // tau on the wire this tick
static volatile float    s_hand_tau_max_abs = 0.0f;        // |tau| session max (hand7 reset)
static volatile uint8_t  s_hand_tau_clamp_pending = 0;     // sat since the last heartbeat take
static volatile uint32_t s_hand_tau_clamp_ticks = 0;       // on-wire ticks that saturated
static volatile uint32_t s_hand_tau_fade_ticks  = 0;       // on-wire ticks with a fade request
// Drain (the ODrive watchdog is OFF and it keeps its last input_torque): the
// tick the hand frame stops reaching the wire, re-send the LAST transmitted
// frame with torque 0 for HAND_TORQUE_DRAIN_TICKS ticks. pos and vel_ff are
// bit-identical to that last frame, so the only command change is tau → 0 —
// except on a MOTOR_FB_STALE suppress edge (BUG-19, FW 35), where the hold flush
// zeroes the record's vel_ff first and the drain frames carry vel_ff = 0.
static bool              s_hand_tx_prev = false;
static float             s_hand_tx_pos = 0.0f, s_hand_tx_vel = 0.0f, s_hand_tx_tau = 0.0f;
static uint8_t           s_hand_drain_left = 0;
static volatile uint32_t s_hand_drain_frames = 0;

static inline float fabs32(float x) { return (x < 0.0f) ? -x : x; }

// One Hermite span in DIFFERENCE form — the same cubic as the legacy basis
// (h00 + h01 = 1), written so acceleration does not cancel two ~10 rev terms
// in float32. s in [0,1].
static void span_eval(float P0, float V0, float P1, float V1, float s,
                      float& p, float& v, float& a) {
  const float T = SEG_T, invT = 1.0f / SEG_T;
  const float d = P1 - P0;
  const float s2 = s * s, s3 = s2 * s;
  p = P0 + (s3 - 2.0f * s2 + s) * (T * V0) + (-2.0f * s3 + 3.0f * s2) * d + (s3 - s2) * (T * V1);
  v = (-6.0f * s2 + 6.0f * s) * (d * invT) + (3.0f * s2 - 4.0f * s + 1.0f) * V0 + (3.0f * s2 - 2.0f * s) * V1;
  a = ((6.0f - 12.0f * s) * (d * invT) + (6.0f * s - 4.0f) * V0 + (6.0f * s - 2.0f) * V1) * invT;
}

// A frame's (nk-1)T cover evaluated at `now` for axis i (t clamped to
// [0, (nk-1)T + the group's grace]; s_max = sched_s_max(the group)). Span k
// (0 <= k <= nk-2) is Hermite(P[k],V[k],P[k+1],V[k+1]) over [kT, (k+1)T); the
// LAST span (k = nk-2) alone continues past s = 1 into the grace. At nk = 3 this
// is FW 53's two-span play_eval operation for operation: the span test is
// t < 1*SEG_T, span 0 uses s = t/SEG_T and span 1 s = (t - 1*SEG_T)/SEG_T, and
// (float)1 * SEG_T == SEG_T exactly, so the result is bit-identical.
static void play_eval(int64_t t0, const float (*P)[NUM_AXES], const float (*V)[NUM_AXES], uint8_t nk,
                      uint8_t i, float s_max, int64_t now, float& p, float& v, float& a) {
  float t = (float)((double)(now - t0) * 1e-6);
  if (t < 0.0f) t = 0.0f;
  const uint8_t last = (uint8_t)(nk - 2);    // the last span's index
  uint8_t k = 0;
  while (k < last && !(t < (float)(k + 1) * SEG_T)) ++k;
  if (k == 0 && k < last) { span_eval(P[0][i], V[0][i], P[1][i], V[1][i], t / SEG_T, p, v, a); return; }
  float s = (t - (float)k * SEG_T) / SEG_T;
  if (k == last && s > s_max) s = s_max;     // s in (1, s_max]: the grace continuation of the same cubic
  span_eval(P[k][i], V[k][i], P[k + 1][i], V[k + 1][i], s, p, v, a);
}
template <typename FrameOrGroup>
static inline void play_eval_at(const FrameOrGroup& x, int64_t t0, uint8_t i, float s_max, int64_t now,
                                float& p, float& v, float& a) {
  play_eval(t0, x.p, x.v, x.nk, i, s_max, now, p, v, a);
}

// Exact peak |a| and |jerk| of the C2 stop over τ in [0,1] for duration D.
static void stop_peaks(float v0, float a0, float D, float& apk, float& jpk) {
  const float x  = v0 / D;
  const float c0 = a0, c1 = -6.0f * x - 4.0f * a0, c2 = 6.0f * x + 3.0f * a0;   // a(τ) = c2τ² + c1τ + c0
  apk = fabs32(c0);                                  // τ = 0 (τ = 1 is 0 by construction)
  if (c2 != 0.0f) {
    const float ts = -c1 / (2.0f * c2);
    if (ts > 0.0f && ts < 1.0f) {
      const float av = fabs32(c0 - c1 * c1 / (4.0f * c2));
      if (av > apk) apk = av;
    }
  }
  const float j0 = fabs32(c1), j1 = fabs32(2.0f * c2 + c1);   // jerk is linear in τ
  jpk = ((j0 > j1) ? j0 : j1) / D;
}

static bool stop_feasible(const SchedGroup& g, uint8_t first, uint8_t last, float D, float A, float J) {
  for (uint8_t i = first; i < last; ++i) {
    float apk, jpk;
    stop_peaks(g.ev[i], g.ea[i], D, apk, jpk);
    const float ae   = fabs32(g.ea[i]);
    const float alim = ((A > ae) ? A : ae) * (1.0f + SCHED_STOP_REL_EPS);
    if (!(apk <= alim) || !(jpk <= J)) return false;
  }
  return true;
}

// Smallest D meeting both bounds (bisection; peaks are monotone in D). Runs once
// per stop — ≤ ~30 feasibility evaluations × the group's axes, no FreeRTOS.
static float stop_duration(const SchedGroup& g, uint8_t first, uint8_t last, float A, float J, bool& capped) {
  capped = false;
  bool moving = false;
  for (uint8_t i = first; i < last; ++i) if (g.ev[i] != 0.0f || g.ea[i] != 0.0f) moving = true;
  if (!moving) return 0.0f;
  float hi = SCHED_STOP_BRACKET_S;
  while (!stop_feasible(g, first, last, hi, A, J)) {
    hi *= 2.0f;
    if (hi >= SCHED_STOP_MAX_S) {
      capped = !stop_feasible(g, first, last, SCHED_STOP_MAX_S, A, J);
      return SCHED_STOP_MAX_S;
    }
  }
  float lo = 0.0f;
  for (uint8_t it = 0; it < SCHED_STOP_BISECT_ITERS; ++it) {
    const float mid = 0.5f * (lo + hi);
    if (stop_feasible(g, first, last, mid, A, J)) hi = mid; else lo = mid;
  }
  return hi;
}

static void stop_eval(float P, float V, float A, float D, float t, float& p, float& v, float& a) {
  if (D <= 0.0f || t >= D) {
    p = P + D * (V * 0.5f + A * D / 12.0f); v = 0.0f; a = 0.0f;
    return;
  }
  if (t < 0.0f) t = 0.0f;
  const float u = t / D, u2 = u * u, u3 = u2 * u, u4 = u3 * u;
  v = V * (1.0f - 3.0f * u2 + 2.0f * u3) + A * D * (u - 2.0f * u2 + u3);
  a = V * (6.0f * u2 - 6.0f * u) / D + A * (1.0f - 4.0f * u + 3.0f * u2);
  p = P + D * (V * (u - u3 + 0.5f * u4) + A * D * (0.5f * u2 - (2.0f / 3.0f) * u3 + 0.25f * u4));
}

// ═══ FW 37 — HAND C1 STOP (BUG-55) ═══════════════════════════════════════════
// INVARIANT. A hand cover that ends with no newer frame while the Hand moves UP
// faster than HAND_C1_STOP_MIN_UP_VEL_RPS must stop inside the stroke. The grace
// (20 ms of the span's own cubic, ~3 rev at 150 rev/s; the Hand group's grace,
// which FW 44 deliberately left at 20 ms when the legs' went to 30) plus a C2 stop that cannot
// start below its entry acceleration carried the Hand to 13-16 rev against the
// 10.501 rev clip (tools/probes/hand_stall_stop.py; option 2 --grace-ms 6 there was
// FW 37's code, release-knot stop 8.30 / 9.79 rev at Apex 1.05 / 1.42 step). So, for
// the HAND group only: a SHORT grace (HAND_C1_STOP_GRACE_US: 6 ms at FW 37, 14 ms
// since FW 39 with no derivation against the clip at that value — see its comment
// in canbridge_config.h — the same
// continuation of the last span's cubic, so a frame landing inside it is promoted
// exactly as in the full grace), then, if the continued velocity is upward above
// the threshold, the stop starts there from the continued state (p, v) — position
// and velocity continuous (C1), acceleration stepping to -A with A the existing hand
// stop authority SCHED_STOP_ACCEL_HAND_RPS2 — held until v = v_r = A^2/(2J), then
// a ramp-out at jerk J = SCHED_STOP_JERK_HAND_RPS3 to a = 0 exactly at v = 0 (no
// second step at the stroke top; costs A^3/(24 J^2) = 0.03 rev). Final position
// P + V^2/(2A) + A^3/(24 J^2). The ramp-IN is a step on purpose: a jerk-limited
// ramp-in fails Apex 1.42 by 0.07 rev in the probe. The decision is taken on the
// CONTINUED velocity (> HAND_C1_STOP_MIN_UP_VEL_RPS > A^2/(2J), so the profile is
// always well formed); a Hand that is slow or downward there keeps the rest of the
// grace and the C2 stop, as does every leg lane. A frame landing after this stop
// has started (more than HAND_C1_STOP_GRACE_US past the cover end) meets it in sched_apply and is
// refused while armed (the latched hold) — the accepted price of shortening the
// grace (logbook 2026-11-03-jb145-hand-stall-stop-options).
static void hand_c1_stop_eval(float P, float V, float A, float J, float t, float& p, float& v, float& a) {
  const float vr = A * A / (2.0f * J);           // ramp-out entry speed (static_assert: V > vr)
  const float t1 = (V - vr) / A;                 // constant-deceleration phase
  const float t2 = A / J;                        // ramp-out
  if (t < 0.0f) t = 0.0f;
  if (t < t1) {
    p = P + t * (V - 0.5f * A * t); v = V - A * t; a = -A;
    return;
  }
  const float p1 = P + t1 * (V - 0.5f * A * t1);
  if (t < t1 + t2) {
    const float r = t - t1;
    p = p1 + r * (vr - 0.5f * A * r + J * r * r / 6.0f);
    v = vr - A * r + 0.5f * J * r * r;
    a = -A + J * r;
    return;
  }
  p = p1 + A * A * A / (6.0f * J * J); v = 0.0f; a = 0.0f;
}
static float hand_c1_stop_duration(float V, float A, float J) { return (V - A * A / (2.0f * J)) / A + A / J; }

static void sched_eval_axis(const SchedGroup& g, uint8_t i, int64_t now, float& p, float& v, float& a) {
  if (g.phase == SCHED_PLAY) {
    play_eval_at(g, g.t0_us, i, sched_s_max(i), now, p, v, a);
  } else if (g.phase == SCHED_STOP && g.c1_stop) {
    hand_c1_stop_eval(g.ep[i], g.ev[i], SCHED_STOP_ACCEL_HAND_RPS2, SCHED_STOP_JERK_HAND_RPS3,
                      (float)((double)(now - g.t0_us) * 1e-6), p, v, a);
  } else if (g.phase == SCHED_STOP) {
    stop_eval(g.ep[i], g.ev[i], g.ea[i], g.stop_D, (float)((double)(now - g.t0_us) * 1e-6), p, v, a);
  } else {
    p = g.ep[i]; v = 0.0f; a = 0.0f;
  }
}

// ═══ FW 56 (U5) — STOP_EVENT edge capture (I-FW-22, proposed) ════════════════
// INVARIANT (proposed I-FW-22). Every STOP, refusal and resume edge of a lane
// group is sent on PORT_EVENT within 2 ms of the ISR tick that takes it,
// carrying the stop's final position. WHY: the 10 Hz HeartbeatT2J told the host
// of a STOP 0-100 ms late (80-340 ms end to end), and every frame the host kept
// sending meanwhile was refused into the latched Hand guard's reference until
// the 2.5 rev band filled (first exceed tick 64-88 ms after the STOP at
// ~59 rev/s). The event lets the forwarder stop sending walking frames and hold
// the group at final_p. Nothing here changes what the scheduler, the stop
// curves, the refusal rule or any guard does: the record is written beside the
// existing counters and read by nobody in the firmware but the net task.
// EDGES. A stop entry (C1, C2, the I-FW-20 tentative-refusal stop, the FW 52
// legacy-entry refusal stop), the FIRST refusal of a stop (the latch's
// false -> true transition; at 40 Hz every later refused frame would be one
// more event per 25 ms saying nothing new, and once the forwarder holds, its
// own hold frames are refused through the STOP phase by design: per-frame
// events would be noise on exactly the path that must stay quiet. Every refused
// frame still counts in g_refused / sched_refused, carried by every event and
// the heartbeat), and a resume (STOP/HOLD -> PLAY). STOP -> HOLD is not an
// edge: it is the curve reaching final_p at D, which the event already carries.
// CURVE. Every event carries the curve the group is on at the edge: its entry
// instant / state, D and the C1 flag, so final_p = the curve at D, evaluated
// here with the scheduler's own stop_eval / hand_c1_stop_eval (the exact
// arithmetic sched_advance runs at D). A refusal or resume carries the same
// curve as its stop, so any one event of a stop suffices.
// RING. Single producer (this ISR), single consumer (the net task,
// interp_stop_event_pop). The ISR only writes slot head % N while
// head - tail < N and publishes head after the slot; the net task only reads
// slot tail % N while tail != head and publishes tail after the copy. One core,
// so a compiler fence orders it. Full ring: the edge is dropped, its ev_seq is
// still consumed (a gap the host sees) and ev_overflow counts it.
// COST (ISR, per edge): one fixed-size record of ~180 B, the curve at D for at
// most 6 axes (closed form, no loop beyond the axes, no bisection: D was
// already found by the stop), one now_wall_us() (a PRIMASK'd 64-bit read, as
// sr_capture) and one time_synced(). No allocation, no call that blocks. At
// most two edges per group per tick.
struct StopEvRec {
  uint32_t seq;
  uint8_t  group, kind, flags;
  int64_t  entry_mono, isr_mono, wall_off;
  int64_t  play_t_start, frame_t_start;   // monotonic (t_start) domain
  float    D;
  float    ep[NUM_AXES], ev[NUM_AXES], ea[NUM_AXES], fp[NUM_AXES];
  uint32_t stops, c1_stops, refused, g_stops, g_refused, g_resumes, g_tent;
};
static constexpr uint8_t STOP_EV_RING = 8;
static StopEvRec         s_ev_ring[STOP_EV_RING];
static volatile uint32_t s_ev_head     = 0;   // ISR writes
static volatile uint32_t s_ev_tail     = 0;   // net task writes
static volatile uint32_t s_ev_overflow = 0;   // ISR: edges dropped on a full ring
static uint32_t          s_ev_seq      = 0;   // ISR: last ev_seq issued (0 = none)
static uint32_t          s_ev_g_stops[2]   = { 0, 0 };
static uint32_t          s_ev_g_refused[2] = { 0, 0 };
static uint32_t          s_ev_g_resumes[2] = { 0, 0 };

// ISR. `g` is in STOP or HOLD (every edge kind leaves or finds it there; a
// RESUME is captured before the promotion overwrites it). `frame_t_start` is the
// refused / resuming frame's t_start, `frame_valid` says whether there is one.
// READING THE EVENT (FW 56 audit fix 8; the wire is unchanged, the generated
// udp_protocol.h flag comment is terse):
//  * STOP_CAPPED means the C2 stop's DURATION D reached SCHED_STOP_MAX_S (0.5 s,
//    stop_duration's cap), never that a position reached the stroke clip; the C1
//    curve and a HOLD never set it.
//  * final_p is the SCHEDULER's hold position (stop_eval / hand_c1_stop_eval at D),
//    UNCLIPPED. The Hand output path clamps every command to the stroke clip
//    [0, HAND_MOTOR_MAX_POSITION = 10.501 rev] at TX, so where final_p[6] lies past it
//    the Hand is actually commanded to (and holds) the clip, less than final_p.
//    Leg outputs are clamped to STROKE_MIN/MAX_REV likewise.
static void ev_emit(uint8_t gi, uint8_t kind, const SchedGroup& g, int64_t now,
                    bool frame_valid, int64_t frame_t_start, bool play_valid) {
  if (++s_ev_seq == 0) s_ev_seq = 1;
  const uint32_t h = s_ev_head;
  if ((uint32_t)(h - s_ev_tail) >= STOP_EV_RING) { s_ev_overflow = s_ev_overflow + 1; return; }
  StopEvRec& r = s_ev_ring[h % STOP_EV_RING];
  const uint8_t first = (gi == SG_HAND) ? HAND_AXIS : 0, last = (gi == SG_HAND) ? NUM_AXES : NUM_LEGS;
  const bool hold = (g.phase == SCHED_HOLD);
  const bool c1   = !hold && g.c1_stop;
  uint8_t fl = 0;
  if (kind != JbUdp::StopEventKind::RESUME && g.latched) fl |= JbUdp::StopEventFlags::LATCHED;
  if (s_output_enabled) fl |= JbUdp::StopEventFlags::OUTPUT_ENABLED;
  if (c1)               fl |= JbUdp::StopEventFlags::C1_CURVE;
  if (hold)             fl |= JbUdp::StopEventFlags::IN_HOLD;
  if (!hold && !c1 && g.stop_D >= SCHED_STOP_MAX_S) fl |= JbUdp::StopEventFlags::STOP_CAPPED;
  if (time_synced())    fl |= JbUdp::StopEventFlags::TIME_SYNCED;
  if (play_valid)       fl |= JbUdp::StopEventFlags::PLAY_VALID;
  if (frame_valid)      fl |= JbUdp::StopEventFlags::FRAME_VALID;
  r.seq = s_ev_seq; r.group = gi; r.kind = kind; r.flags = fl;
  r.entry_mono = g.t0_us;
  r.isr_mono = now;
  r.wall_off = (int64_t)now_wall_us() - (int64_t)micros64();   // adjacent, as sr_capture
  r.play_t_start = play_valid ? g.frame_t_start_us : 0;
  r.frame_t_start = frame_valid ? frame_t_start : 0;
  r.D = hold ? 0.0f : g.stop_D;
  for (uint8_t i = 0; i < NUM_AXES; ++i) {
    if (i < first || i >= last) { r.ep[i] = r.ev[i] = r.ea[i] = r.fp[i] = 0.0f; continue; }
    float p = g.ep[i], v = 0.0f, a = 0.0f;
    if (hold) {
      r.ep[i] = g.ep[i]; r.ev[i] = 0.0f; r.ea[i] = 0.0f;
    } else {
      r.ep[i] = g.ep[i]; r.ev[i] = g.ev[i]; r.ea[i] = g.ea[i];
      if (c1) hand_c1_stop_eval(g.ep[i], g.ev[i], SCHED_STOP_ACCEL_HAND_RPS2, SCHED_STOP_JERK_HAND_RPS3,
                                g.stop_D, p, v, a);
      else    stop_eval(g.ep[i], g.ev[i], g.ea[i], g.stop_D, g.stop_D, p, v, a);
    }
    r.fp[i] = p;
  }
  r.stops = s_sched_stops; r.c1_stops = s_sched_hand_c1_stops; r.refused = s_sched_refused;
  r.g_stops = s_ev_g_stops[gi]; r.g_refused = s_ev_g_refused[gi]; r.g_resumes = s_ev_g_resumes[gi];
  r.g_tent = g.tent_refused;
  std::atomic_signal_fence(std::memory_order_seq_cst);   // the slot before the publish
  s_ev_head = h + 1;
}

// PLAY → STOP at cover exhaustion (entry state = the LAST span's continued state,
// exactly, at t_start + (nk-1)T + grace — not at the tick that noticed), STOP →
// HOLD at D. FW 56: every instant is the playing frame's own (g.nk knots), and
// the C1 decision reads the LAST span (knots nk-2, nk-1), never an earlier one,
// so a deep frame's committed spans are played through unjudged. FW 37: the hand
// group whose continued cubic, at cover end + HAND_C1_STOP_GRACE_US, moves up
// faster than HAND_C1_STOP_MIN_UP_VEL_RPS enters the C1 stop at that instant
// instead (see hand_c1_stop_eval). The check repeats each tick until exhaustion
// but reads the same fixed instant, so its answer cannot change.
// FW 56 (I-FW-21, proposed amendment of I-FW-2): the LEG MAX_DEVIATION reference
// (s_base_pos[0..5] = interp_base_pos(), read by fault_machine.cpp's leg guard)
// follows the playing frame: while span k is played it is knot max(k-1, 0) of the
// frame, i.e. u0 through spans 0 and 1 (FW 53's whole 3-knot cover, grace and
// stop), then the start knot of the span BEFORE the one being played. It stays
// "a knot of the incoming plan against the encoder", and its staleness behind the
// command never exceeds FW 53's own (one span start + up to 2T + grace of play:
// at most 80 ms on the legs, the same instant FW 53's u0 reaches at 3-knot
// exhaustion). At frame_knots = 3 the index is always 0, so the reference is the
// promoted u0 at every instant, bit-identical to FW 53 (on-time or late).
// Why not the start knot of the span being played (the design's A.3 wording):
// at 3/3 it moves the reference from u0 to u1 during a late successor (span 1 and
// the grace), which loosens the guard by |u1-u0| (v x 25 ms) against a Leg running
// AHEAD of its plan; the lag-one index never differs from FW 53 at 3/3. In STOP /
// HOLD the reference stays where PLAY left it; a refusal overwrites it with the
// refused frame's sched_guard_ref_knot (its u0 for a 3-knot frame; audit fix 2,
// sched_set_refused_ref), a promotion with the new u0. Legs only: the
// Hand guard reads the interpolated command (and the refused u0 while latched).
// The knot I-FW-21 reads for a frame of nk knots, el us after its stamp: max(span-1, 0)
// of the span being played (the grace continues the last span). 0 for every instant
// of a 3-knot frame. Behind the plan at el by less than 2T (50 ms) whenever el < (nk-1)T.
static inline uint8_t sched_guard_ref_knot(uint8_t nk, int64_t el) {
  if (el < 0) el = 0;
  int64_t span = el / SCHED_SEG_US;
  if (span > (int64_t)nk - 2) span = (int64_t)nk - 2;
  return (span >= 1) ? (uint8_t)(span - 1) : (uint8_t)0;
}
static void leg_guard_ref_follow(const SchedGroup& g, int64_t now) {
  const uint8_t r = sched_guard_ref_knot(g.nk, now - g.t0_us);
  for (uint8_t i = 0; i < NUM_LEGS; ++i) s_base_pos[i] = g.p[r][i];
}
// FW 56 audit fix 2: the base command a REFUSAL leaves (the latched-hold rule: the
// guards see the plan the host is streaming walk away). FW 53 wrote the refused u0,
// at most 2T old (a 3-knot frame expires at 2T). A deep frame is promotable until
// its own (nk-1)T, so its u0 could be 150 ms old and false-trip MAX_DEVIATION on a
// fast group; the reference is the refused frame's knot sched_guard_ref_knot(nk, now
// - t_start) instead, the knot I-FW-21 would read were that frame playing: less than
// 2T behind the plan at `now`, FW 53's own bound, and u0 at every instant of a 3-knot
// frame (3/3 bit-identical to FW 53).
static void sched_set_refused_ref(const SchedFrame& f, uint8_t first, uint8_t last, int64_t now) {
  const uint8_t r = sched_guard_ref_knot(f.nk, now - f.t_start_us);
  for (uint8_t i = first; i < last; ++i) s_base_pos[i] = f.p[r][i];
}

// The Hand C1 decision (BUG-55), at the playing frame's FIXED instant
// t0 + hand_c1_decide_us(nk) on the continued LAST span (knots nk-2, nk-1): every
// hand axis moving up faster than HAND_C1_STOP_MIN_UP_VEL_RPS there. One function
// for the exhaustion path (sched_advance) and the tentative refusal (sched_apply,
// FW 56 audit fix 1), so both read the same instant and the same state.
static bool hand_c1_fast_up(const SchedGroup& g, uint8_t first, uint8_t last) {
  const uint8_t L = (uint8_t)(g.nk - 2);
  bool fast_up = true;
  for (uint8_t i = first; i < last; ++i) {
    float pc, vc, ac;
    span_eval(g.p[L][i], g.v[L][i], g.p[L + 1][i], g.v[L + 1][i], HAND_C1_S, pc, vc, ac);
    if (!(vc > HAND_C1_STOP_MIN_UP_VEL_RPS)) fast_up = false;
  }
  return fast_up;
}
// Enter the C1 stop at exactly t0 + hand_c1_decide_us(nk) from the continued
// last-span state there (ea: observability only). Counters are the caller's.
static void hand_c1_enter(SchedGroup& g, uint8_t first, uint8_t last) {
  const uint8_t L = (uint8_t)(g.nk - 2);
  float D = 0.0f;
  for (uint8_t i = first; i < last; ++i) {
    span_eval(g.p[L][i], g.v[L][i], g.p[L + 1][i], g.v[L + 1][i], HAND_C1_S, g.ep[i], g.ev[i], g.ea[i]);
    const float Di = hand_c1_stop_duration(g.ev[i], SCHED_STOP_ACCEL_HAND_RPS2, SCHED_STOP_JERK_HAND_RPS3);
    if (Di > D) D = Di;
  }
  g.stop_D = D;
  g.c1_stop = true;
  g.t0_us += hand_c1_decide_us(g.nk);
  g.phase = SCHED_STOP;
}

static void sched_advance(SchedGroup& g, uint8_t first, uint8_t last, int64_t now, float A, float J) {
  const uint8_t L = (uint8_t)(g.nk - 2);   // the playing frame's last span: knots L, L+1
  if (first == 0 && g.phase == SCHED_PLAY) leg_guard_ref_follow(g, now);   // I-FW-21 (before any exhaustion below)
  if (first == HAND_AXIS && g.phase == SCHED_PLAY && (now - g.t0_us) >= hand_c1_decide_us(g.nk) &&
      hand_c1_fast_up(g, first, last)) {
    hand_c1_enter(g, first, last);
    ++s_sched_stops;
    ++s_sched_hand_c1_stops;
    sr_capture(SG_HAND, true, g.t0_us, g.frame_t_start_us);   // FW 42 STOP record
    ++s_ev_g_stops[SG_HAND];
    ev_emit(SG_HAND, JbUdp::StopEventKind::C1_STOP, g, now, false, 0, true);   // FW 56 (I-FW-22)
  }
  const int64_t exhaust_us = sched_exhaust_us(first, g.nk);   // FW 44: this group's grace; FW 56: this frame's cover
  if (g.phase == SCHED_PLAY && (now - g.t0_us) >= exhaust_us) {
    for (uint8_t i = first; i < last; ++i)
      span_eval(g.p[L][i], g.v[L][i], g.p[L + 1][i], g.v[L + 1][i], sched_s_max(first), g.ep[i], g.ev[i], g.ea[i]);
    bool capped = false;
    g.stop_D = stop_duration(g, first, last, A, J, capped);
    if (capped) ++s_sched_stop_capped;
    g.c1_stop = false;
    g.t0_us += exhaust_us;
    g.phase = SCHED_STOP;
    ++s_sched_stops;
    sr_capture(first == HAND_AXIS ? SG_HAND : SG_LEGS, false, g.t0_us, g.frame_t_start_us);   // FW 42 STOP record
    ++s_ev_g_stops[first == HAND_AXIS ? SG_HAND : SG_LEGS];
    ev_emit(first == HAND_AXIS ? SG_HAND : SG_LEGS, JbUdp::StopEventKind::C2_STOP, g, now, false, 0, true);   // FW 56 (I-FW-22)
  }
  if (g.phase == SCHED_STOP && (float)((double)(now - g.t0_us) * 1e-6) >= g.stop_D) {
    for (uint8_t i = first; i < last; ++i) {
      float p, v, a;
      if (g.c1_stop) hand_c1_stop_eval(g.ep[i], g.ev[i], SCHED_STOP_ACCEL_HAND_RPS2, SCHED_STOP_JERK_HAND_RPS3,
                                       g.stop_D, p, v, a);
      else           stop_eval(g.ep[i], g.ev[i], g.ea[i], g.stop_D, g.stop_D, p, v, a);
      g.ep[i] = p; g.ev[i] = 0.0f; g.ea[i] = 0.0f;
    }
    g.phase = SCHED_HOLD;
  }
}

// FW 56 (I-FW-20): a promotion refused in the TENTATIVE region stops the PLAYING
// group at once, from the playing frame's own state at t_e (the handover instant
// sched_apply measured against), with the stop the group would take at
// exhaustion: the Hand's C1 stop when every hand axis there moves up faster than
// HAND_C1_STOP_MIN_UP_VEL_RPS (the BUG-55 rule, judged on the state the stop
// starts from), else the C2 stop. Not an exhaustion, so s_sched_stops and the
// STOP record do not move; the caller counts the refusal. allow_c1 false forces
// the C2 stop (a Hand past its C1 decision instant that was NOT fast up there:
// the C1 choice is made once, at that instant, as on the exhaustion path).
static void sched_stop_now(SchedGroup& g, uint8_t first, uint8_t last, int64_t t_e, bool allow_c1) {
  for (uint8_t i = first; i < last; ++i) sched_eval_axis(g, i, t_e, g.ep[i], g.ev[i], g.ea[i]);
  bool fast_up = allow_c1 && (first == HAND_AXIS);
  for (uint8_t i = first; i < last && fast_up; ++i) if (!(g.ev[i] > HAND_C1_STOP_MIN_UP_VEL_RPS)) fast_up = false;
  if (fast_up) {
    float D = 0.0f;
    for (uint8_t i = first; i < last; ++i) {
      const float Di = hand_c1_stop_duration(g.ev[i], SCHED_STOP_ACCEL_HAND_RPS2, SCHED_STOP_JERK_HAND_RPS3);
      if (Di > D) D = Di;
    }
    g.stop_D = D;
    g.c1_stop = true;
  } else {
    const bool hand = (first == HAND_AXIS);
    bool capped = false;
    g.stop_D = stop_duration(g, first, last,
                             hand ? SCHED_STOP_ACCEL_HAND_RPS2 : SCHED_STOP_ACCEL_LEG_RPS2,
                             hand ? SCHED_STOP_JERK_HAND_RPS3 : SCHED_STOP_JERK_LEG_RPS3, capped);
    if (capped) ++s_sched_stop_capped;
    g.c1_stop = false;
  }
  g.t0_us = t_e;
  g.phase = SCHED_STOP;
}

static void sched_apply(SchedGroup& g, const SchedFrame& f, uint8_t first, uint8_t last,
                        int64_t now, bool out_en, bool counts,
                        float tol_p, float tol_v, float tol_a,
                        float rtol_p, float rtol_v, float rtol_a) {
  if (g.active && f.t_start_us < g.frame_t_start_us) { ++s_sched_stale; return; }   // no double play
  const uint8_t egi = (first == 0) ? SG_LEGS : SG_HAND;   // FW 56 STOP_EVENT group index
  // FW 50 (BUG-99 row 1), observability only: was this lane playing a LEGACY frame?
  const bool was_legacy = !g.active && ((first == 0) ? s_have_latched : s_hand_active);
  // FW 52 (BUG-99 D3): a legacy -> scheduled ENTRY while the output reaches the
  // wire is a RESUME: compared with the legacy command the lane played last tick
  // (p + v dt; legacy carries no reliable acceleration, so position and velocity
  // only) against the RESUME tolerances. Discontinuous: refused into a LATCHED C2
  // stop from the legacy state, the refused frame as the base command (the guards
  // see the plan walk away), exactly the latched-hold rule above; later frames meet
  // that rule. Skipped (accepted as before) while a recovery slew owns continuity,
  // or with no fresh finite legacy record.
  if (was_legacy && counts) {
    const uint8_t gi = (first == 0) ? SG_LEGS : SG_HAND;
    const bool slewing = (first == 0) ? s_recover_slewing : s_hand_recover_slewing;
    const int64_t rec_age = now - s_lg_t[gi];
    if (s_lg_valid[gi] && !slewing && rec_age >= 0 && rec_age <= LEGACY_REC_MAX_AGE_US) {
      const float dt = (float)((double)rec_age * 1e-6);
      float dp = 0.0f, dv = 0.0f;
      for (uint8_t i = first; i < last; ++i) {
        float pn, vn, an;
        play_eval_at(f, f.t_start_us, i, sched_s_max(first), now, pn, vn, an);
        const float ep_ = fabs32(pn - (s_lg_p[i] + s_lg_v[i] * dt)), ev_ = fabs32(vn - s_lg_v[i]);
        if (!(ep_ <= dp)) dp = ep_;   // NaN-safe: a NaN difference makes dp NaN, refused below
        if (!(ev_ <= dv)) dv = ev_;
      }
      if (!((dp <= rtol_p) && (dv <= rtol_v))) {
        for (uint8_t i = first; i < last; ++i) {
          g.ep[i] = s_lg_p[i] + s_lg_v[i] * dt; g.ev[i] = s_lg_v[i]; g.ea[i] = 0.0f;
        }
        sched_set_refused_ref(f, first, last, now);   // audit fix 2 (u0 for a 3-knot frame)
        bool capped = false;
        const bool hand = (first == HAND_AXIS);
        g.stop_D = stop_duration(g, first, last,
                                 hand ? SCHED_STOP_ACCEL_HAND_RPS2 : SCHED_STOP_ACCEL_LEG_RPS2,
                                 hand ? SCHED_STOP_JERK_HAND_RPS3 : SCHED_STOP_JERK_LEG_RPS3, capped);
        if (capped) ++s_sched_stop_capped;
        g.c1_stop = false;
        g.t0_us = now;
        g.frame_t_start_us = f.t_start_us;
        g.phase = SCHED_STOP;
        g.active = true;
        g.latched = true;
        g.restart = false;
        ++s_sched_refused;
        ++s_sched_mode_xfers;   // the lane IS now scheduled (stopping), so it is a transition
        ++s_ev_g_stops[gi]; ++s_ev_g_refused[gi];
        ev_emit(gi, JbUdp::StopEventKind::ENTRY_REFUSAL_STOP, g, now, true, f.t_start_us, false);   // FW 56 (I-FW-22)
        return;
      }
    }
  }
  if (g.active && !g.restart) {
    // The handover instant. Promotion runs BEFORE sched_advance, so a playing
    // group whose cover ended inside this tick has not entered its stop yet: the
    // two curves hand over at the cover end, not at `now` (a frame stamped at
    // the cover end is on time, and must be measured — and accepted — as such).
    const int64_t exhaust_us = sched_exhaust_us(first, g.nk);   // FW 44: this group's grace; FW 56: the PLAYING frame's cover
    const int64_t t_cmp = (g.phase == SCHED_PLAY && (now - g.t0_us) > exhaust_us)
                              ? (g.t0_us + exhaust_us) : now;
    float dp = 0.0f, dv = 0.0f, da = 0.0f;
    for (uint8_t i = first; i < last; ++i) {
      float po, vo, ao, pn, vn, an;
      sched_eval_axis(g, i, t_cmp, po, vo, ao);
      play_eval_at(f, f.t_start_us, i, sched_s_max(first), t_cmp, pn, vn, an);
      const float ep_ = fabs32(pn - po), ev_ = fabs32(vn - vo), ea_ = fabs32(an - ao);
      if (ep_ > dp) dp = ep_;
      if (ev_ > dv) dv = ev_;
      if (ea_ > da) da = ea_;
    }
    const bool over      = (dp > tol_p) || (dv > tol_v) || (da > tol_a);          // diagnostic (counted)
    const bool resume_ok = (dp <= rtol_p) && (dv <= rtol_v) && (da <= rtol_a);   // accept out of stop/hold
    // FW 56 (I-FW-20) PROMOTION RULE. While the playing frame is inside its
    // committed region plus grace (t_cmp - t0 < (ck-1)T + grace) a successor is
    // promoted as FW 53 promotes one. From there on (its tentative spans and the
    // final grace) the plan the frame plays may no longer be the planner's, so a
    // successor must pass the RESUME test; one that does not stops the group at
    // once from its current state and LATCHES with the FW 53 refusal semantics
    // (s_base_pos = the refused frame's guard knot, sched_set_refused_ref: its u0 at
    // 3 knots; heartbeat bit 15, s_sched_refused), exactly as
    // if it had met a stop. ck == nk (every 3/3 frame) never enters this branch.
    const bool tentative = (g.phase == SCHED_PLAY) && (g.ck < g.nk) &&
                           (t_cmp - g.t0_us) >= sched_committed_end_us(first, g.ck);
    if (tentative && !resume_ok && out_en) {
      // FW 56 audit fix 1: promotion runs before sched_advance, so in the tick where
      // the elapsed time first reaches the Hand's C1 decision instant the group is
      // still in PLAY. Past that instant the stop is the one exhaustion would take:
      // fast up there -> the C1 stop at EXACTLY t0 + hand_c1_decide_us(nk) (never
      // from the continued cubic up to 2 ms later); else the C2 stop from t_cmp.
      if (first == HAND_AXIS && (t_cmp - g.t0_us) >= hand_c1_decide_us(g.nk)) {
        if (hand_c1_fast_up(g, first, last)) hand_c1_enter(g, first, last);
        else                                 sched_stop_now(g, first, last, t_cmp, false);
      } else {
        sched_stop_now(g, first, last, t_cmp, true);
      }
      g.latched = true;
      ++s_sched_refused;
      ++g.tent_refused;
      sched_set_refused_ref(f, first, last, now);   // audit fix 2 (u0 for a 3-knot frame)
      ++s_ev_g_stops[egi]; ++s_ev_g_refused[egi];
      ev_emit(egi, JbUdp::StopEventKind::TENT_REFUSAL_STOP, g, now, true, f.t_start_us, true);   // FW 56 (I-FW-22)
      return;
    }
    if (g.phase != SCHED_PLAY && !resume_ok && out_en) {
      // The latched hold (see the block comment): keep holding, stay loud.
      const bool was_latched = g.latched;
      g.latched = true;
      ++s_sched_refused;
      sched_set_refused_ref(f, first, last, now);   // audit fix 2 (u0 for a 3-knot frame)
      ++s_ev_g_refused[egi];
      if (!was_latched) ev_emit(egi, JbUdp::StopEventKind::REFUSAL, g, now, true, f.t_start_us, true);   // FW 56: the latch edge only
      return;
    }
    if (counts) {
      if (dp > g.dp_max) g.dp_max = dp;
      if (dv > g.dv_max) g.dv_max = dv;
      if (da > g.da_max) g.da_max = da;
      if (over) ++g.promo_over;
      // FW 56 (F2): a PLAY promotion accepted although it fails the RESUME test,
      // i.e. a spliced successor promoted with a step inside the committed region
      // plus grace (FW 53 accepts these too). Count only: behaviour is unchanged.
      if (g.phase == SCHED_PLAY && !resume_ok) ++g.promo_step;
    }
    if (g.phase != SCHED_PLAY) {
      ++s_sched_resumes;
      ++s_ev_g_resumes[egi];
      ev_emit(egi, JbUdp::StopEventKind::RESUME, g, now, true, f.t_start_us, true);   // FW 56: before the overwrite below
    }
  } else if (g.active && g.restart && first == 0 && counts) {
    // Leg stream restart after a disarm/arm out of a stop/hold: behave like the
    // arm edge — slew from the live encoder, never step onto the new stream.
    for (uint8_t i = 0; i < NUM_LEGS; ++i) s_recover_pos[i] = axes[i].pos_rev;
    s_recover_speed = 0.0f;
    s_recover_slewing = true;
    ++s_sched_slew_rearms;
  }
  // FW 56 audit fix 4: EVERY edge out of STOP/HOLD into PLAY is a RESUME edge
  // (I-FW-22), not only the continuous resume above: the Legs' arm-edge restart
  // (with or without the slew re-arm), and a group the arm edge (Hand) or a legacy
  // latch deactivated while it was stopped, which falls through to the install
  // below. Captured before the overwrite, as above; the heartbeat's s_sched_resumes
  // still counts only continuous resumes (the event's g_resumes counts every edge).
  if (!(g.active && !g.restart) && g.phase != SCHED_PLAY) {
    ++s_ev_g_resumes[egi];
    ev_emit(egi, JbUdp::StopEventKind::RESUME, g, now, true, f.t_start_us, g.active);
  }
  for (uint8_t i = first; i < last; ++i) {
    for (uint8_t k = 0; k < f.nk; ++k) { g.p[k][i] = f.p[k][i]; g.v[k][i] = f.v[k][i]; }
    s_base_pos[i]    = f.p[0][i];     // the incoming command — interp_base_pos() / the guard (u0; F3: U2b moves it)
    s_base_vel[i]    = f.v[0][i];
    s_base_accel[i]  = f.accel[i];    // accel[6] = plan hand accel at u0 (observability only)
    s_base_torque[i] = f.torque[i];   // legs: the ZOH torque_ff, as FW 21; hand: hard-zeroed at TX
  }
  g.nk = f.nk;
  g.ck = f.ck;
  g.t0_us = g.frame_t_start_us = f.t_start_us;
  g.phase = SCHED_PLAY;
  g.active = true;
  g.latched = false;
  g.restart = false;
  g.hand_ff_gain = f.hand_ff_gain;
  if (was_legacy && out_en) ++s_sched_mode_xfers;   // FW 50: count only, legacy -> sched
  if (first == 0) s_have_latched = true;
  else            s_hand_active  = true;
}

// Once per ISR tick, before any lane is evaluated: promote the newest due frame
// FIRST, then advance both groups. The order matters: advancing first would
// start the C2 stop whenever a cover end falls between two ticks, and the frame
// stamped at exactly that cover end — on time — would then be compared against
// the stop and refused (a latched hold on a healthy stream). Promoting first, the
// comparison uses the cover-end handover instant (sched_apply), and exhaustion is
// only declared when no due frame took over.
static void sched_advance_groups(int64_t now) {
  if (s_sg[SG_LEGS].active)
    sched_advance(s_sg[SG_LEGS], 0, NUM_LEGS, now, SCHED_STOP_ACCEL_LEG_RPS2, SCHED_STOP_JERK_LEG_RPS3);
  if (s_sg[SG_HAND].active)
    sched_advance(s_sg[SG_HAND], HAND_AXIS, NUM_AXES, now, SCHED_STOP_ACCEL_HAND_RPS2, SCHED_STOP_JERK_HAND_RPS3);
}

static void sched_tick_begin(int64_t now, bool out_en, bool counts) {
  const uint8_t n = s_sq_n;
  if (n == 0 || s_sq[0].t_start_us > now) { sched_advance_groups(now); return; }
  int8_t  cand = -1;
  uint8_t k = 0;
  while (k < n && s_sq[k].t_start_us <= now) {
    if ((now - s_sq[k].t_start_us) >= sched_cover_us(s_sq[k].nk)) ++s_sched_expired;   // FW 56: its own (nk-1)T
    else { if (cand >= 0) ++s_sched_superseded; cand = (int8_t)k; }
    ++k;
  }
  static SchedFrame f;   // ISR-only scratch (keeps the ~470 B frame off the ISR stack)
  if (cand >= 0) f = s_sq[cand];
  for (uint8_t j = k; j < n; ++j) s_sq[j - k] = s_sq[j];
  s_sq_n = (uint8_t)(n - k);
  if (cand >= 0) {
    sched_apply(s_sg[SG_LEGS], f, 0, NUM_LEGS, now, out_en, counts,
                SCHED_PROMO_TOL_POS_LEG_REV, SCHED_PROMO_TOL_VEL_LEG_RPS, SCHED_PROMO_TOL_ACC_LEG_RPS2,
                SCHED_RESUME_TOL_POS_LEG_REV, SCHED_RESUME_TOL_VEL_LEG_RPS, SCHED_RESUME_TOL_ACC_LEG_RPS2);
    if (f.has_hand)
      sched_apply(s_sg[SG_HAND], f, HAND_AXIS, NUM_AXES, now, out_en, counts,
                  SCHED_PROMO_TOL_POS_HAND_REV, SCHED_PROMO_TOL_VEL_HAND_RPS, SCHED_PROMO_TOL_ACC_HAND_RPS2,
                  SCHED_RESUME_TOL_POS_HAND_REV, SCHED_RESUME_TOL_VEL_HAND_RPS, SCHED_RESUME_TOL_ACC_HAND_RPS2);
  }
  sched_advance_groups(now);
}

static IntervalTimer s_timer;

// Deadline-miss threshold: a tick later than period + 25% is "missed".
static constexpr uint32_t JITTER_MISS_US = INTERP_PERIOD_US / 4;   // 500 us

// ── Setpoint handler (net task context) ───────────────────────────────────────
// FW 52 (BUG-99 D3): which lane a HAS_SCHED frame plays on. Synced: scheduled.
// Unsynced while a scheduled group is ACTIVE and the output is ENABLED: stay
// scheduled on the HELD offset (no demotion, so no v x lead step) until the
// anchor is TIME_OFFSET_HOLD_MAX_US old, then DROP (the group stops on its own
// C2 stop and SETPOINT_STALE trips: loud). Otherwise (output off, or no group
// active: nothing scheduled is playing) demote to legacy as FW 22-51 did; the
// next arm edge enters through the recovery slew. A frame missing the knot set
// is legacy (host downgrade).
enum : uint8_t { SCHED_LANE_SCHED = 0, SCHED_LANE_LEGACY = 1, SCHED_LANE_DROP = 2 };
static uint8_t sched_lane_for(bool full, bool synced, bool out_en, bool group_active, uint64_t anchor_age_us) {
  if (!full) return SCHED_LANE_LEGACY;
  if (synced) return SCHED_LANE_SCHED;
  if (!(out_en && group_active)) return SCHED_LANE_LEGACY;
  return (anchor_age_us < TIME_OFFSET_HOLD_MAX_US) ? SCHED_LANE_SCHED : SCHED_LANE_DROP;
}

// ── FW 56 (PROTOCOL 15) frame depth ──────────────────────────────────────────
// The wire carries knot k as its own named array (u0..u6, v0..v6); these map
// a knot index onto it. k must be < SCHED_MAX_FRAME_KNOTS.
static inline const float* sp_knot_u(const JbUdp::SetpointPayload& sp, uint8_t k) {
  switch (k) {
    case 0: return sp.u0; case 1: return sp.u1; case 2: return sp.u2; case 3: return sp.u3;
    case 4: return sp.u4; case 5: return sp.u5; default: return sp.u6;
  }
}
static inline const float* sp_knot_v(const JbUdp::SetpointPayload& sp, uint8_t k) {
  switch (k) {
    case 0: return sp.v0; case 1: return sp.v1; case 2: return sp.v2; case 3: return sp.v3;
    case 4: return sp.v4; case 5: return sp.v5; default: return sp.v6;
  }
}
// Structural validity of a frame's declared depth (the wire contract, PROTOCOL
// 15): frame_knots in [3, 7], committed_knots in [2, frame_knots], and a frame
// deeper than FW 53's three knots carries the full HAS_U1|HAS_U2|HAS_V1|HAS_V2
// set (its u1/u2/v1/v2 are knots of the same plan as u3..). The ACCEPTED depth is
// a separate, tighter gate (SCHED_FRAME_KNOTS_ACCEPT_MAX, see interp_on_setpoint).
static inline bool sched_depth_valid(uint8_t nk, uint8_t ck, uint32_t flags) {
  if (nk < SCHED_MIN_FRAME_KNOTS || nk > SCHED_MAX_FRAME_KNOTS) return false;
  if (ck < SCHED_MIN_COMMITTED_KNOTS || ck > nk) return false;
  if (nk > SCHED_MIN_FRAME_KNOTS && (flags & SCHED_REQUIRED_FLAGS) != SCHED_REQUIRED_FLAGS) return false;
  return true;
}
// The scheduled queue entry for a validated payload: exactly sp.frame_knots
// knots (k >= nk is left untouched and never read).
static void sched_frame_fill(SchedFrame& f, const JbUdp::SetpointPayload& sp, int64_t t_start,
                             float hand_k, bool has_hand) {
  f.t_start_us = t_start;
  f.nk = sp.frame_knots;
  f.ck = sp.committed_knots;
  for (uint8_t k = 0; k < f.nk; ++k) {
    const float* u = sp_knot_u(sp, k);
    const float* v = sp_knot_v(sp, k);
    for (uint8_t i = 0; i < NUM_AXES; ++i) { f.p[k][i] = u[i]; f.v[k][i] = v[i]; }
  }
  for (uint8_t i = 0; i < NUM_AXES; ++i) { f.torque[i] = sp.torque_ff[i]; f.accel[i] = sp.accel[i]; }
  f.hand_ff_gain = hand_k;
  f.has_hand = has_hand;
}

void interp_on_setpoint(uint16_t seq, const uint8_t* payload, uint16_t len) {
  if (len < JbUdp::SETPOINT_SIZE) return;

  // ── Session/stream-gap re-baseline (adversarial-review fix, before the seq guard) ─
  // The seq high-water (s_last_sp_seq) persists for the whole Teensy uptime
  // (interp_reset() has no runtime caller, and the Jetson-5V-powered can-bridge
  // OUTLIVES run_mpc). But the host resets its SHARED _tx_seq_stream counter to 0 on
  // every TeensyLinkClient construction (a routine bridge-node/ROS2 restart). Without
  // this reset, after ~50% of restarts the guard below would drop EVERY setpoint until
  // the counter climbed past the stale high-water — up to ~32767 frames (~13 min) — a
  // phantom, self-re-latching SETPOINT_STALE E-STOP with the link showing up. If the last
  // ACCEPTED setpoint is already older than the staleness bound, the prior stream is
  // DEAD (a restart, or a >250 ms gap): there is no in-flight reordering left to
  // protect, so forget the high-water and re-baseline on the next frame. A live 40 Hz
  // stream (~25 ms gaps) never crosses SETPOINT_STALENESS_US, so this never
  // false-resets within a session.
  if (s_have_sp_seq &&
      (micros64() - atomic_read_u64(&s_last_setpoint_us)) > SETPOINT_STALENESS_US)
    s_have_sp_seq = false;

  // ── Wrap-safe monotonic-seq guard ──────────────────────────────────────────
  // Drop a stale or duplicate setpoint (out-of-order UDP delivery / a re-sent
  // frame). CRITICAL PARITY TRAP: SETPOINT and HEARTBEAT_J2T SHARE the host's
  // _tx_seq_stream counter (controller/teensy_link/client.py send_stream), so
  // setpoint seqs are strictly MONOTONIC but NOT contiguous — a heartbeat between
  // two setpoints consumes an intervening seq value. A `seq == last+1` guard would
  // therefore false-drop EVERY setpoint that follows a heartbeat. The test MUST be
  // strictly-greater via a SIGNED int16 wrap difference, tracking the last-ACCEPTED
  // setpoint seq only: (int16_t)(seq - s_last_sp_seq) <= 0 ⇒ stale/dup ⇒ drop.
  if (s_have_sp_seq && (int16_t)(seq - s_last_sp_seq) <= 0) { ++s_sp_seq_drops; return; }

  JbUdp::SetpointPayload sp;
  memcpy(&sp, payload, sizeof(sp));

  const bool has_v1_flag   = (sp.flags & 0x8u) != 0;   // HAS_V1 (v6 wire, bit 3)
  const bool has_hand_flag = (sp.flags & 0x4u) != 0;   // HAS_HAND (v6 wire, bit 2)
  const bool has_v2_flag    = (sp.flags & SP_FLAG_HAS_V2) != 0;      // HAS_V2 (v8, bit 4)
  const bool has_sched_flag = (sp.flags & SP_FLAG_HAS_SCHED) != 0;   // HAS_SCHED (v8, bit 5)
  if (!has_hand_flag)  ++s_sp_no_hand;    // FW 40 census (FEAT-41), counted before any drop below
  if (!has_sched_flag) ++s_sp_no_sched;

  // ── FW 56 depth gate (PROTOCOL 15) ──────────────────────────────────────────
  // Every frame declares frame_knots and committed_knots, legacy or scheduled.
  // An out-of-range declaration is a malformed frame: DROPPED WHOLE exactly like
  // the non-finite frame below (no counter beyond the rx ledger's remainder; does
  // NOT feed the staleness clock or the seq high-water). So is a frame deeper
  // than this image accepts (SCHED_FRAME_KNOTS_ACCEPT_MAX, canbridge_config.h;
  // SCHED_MAX_FRAME_KNOTS since U2b, so today this second test cannot fire: it
  // stays as the one place a future lower cap would act, starving a stream of
  // too-deep frames into SETPOINT_STALE loudly rather than playing 3 knots).
  const uint8_t nk = sp.frame_knots;
  if (!sched_depth_valid(nk, sp.committed_knots, sp.flags)) return;
  if (nk > SCHED_FRAME_KNOTS_ACCEPT_MAX) return;
  // FW 56 audit fix: the committed count is capped too (SCHED_COMMITTED_KNOTS_ACCEPT_MAX,
  // canbridge_config.h): a 7/7 frame would accept stepped successors untested to 170/180 ms.
  if (sp.committed_knots > SCHED_COMMITTED_KNOTS_ACCEPT_MAX) return;

  // ── isfinite trust-boundary drop ────────────────────────────────────────────
  // A NaN/Inf field survives BOTH the lead clamp and the stroke clamp (a NaN fails
  // every comparison, so no clamp branch fires) and would reach encode_leg_setpoint
  // → the CAN wire. DROP the whole frame like a lost UDP frame — do NOT sanitize to
  // zero (a zeroed setpoint could trip MAX_DEVIATION or lurch a leg). CRITICAL: a
  // dropped frame does NOT advance s_last_setpoint_us below, so a stream of all-NaN
  // frames still eventually trips SETPOINT_STALE (the staleness watchdog fires as if the
  // link went quiet), and does NOT advance s_last_sp_seq (only an accepted frame does).
  // Scope: legs always; v1 lanes only when HAS_V1; the hand lane's fields only
  // when HAS_HAND survives the interlock above — with it clear the firmware
  // IGNORES index 6 by contract, so garbage there must not kill the leg stream.
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    if (!(std::isfinite(sp.u0[i]) && std::isfinite(sp.u1[i]) && std::isfinite(sp.u2[i]) &&
          std::isfinite(sp.v0[i]) && std::isfinite(sp.accel[i]) && std::isfinite(sp.torque_ff[i])))
      return;
    if (has_v1_flag && !std::isfinite(sp.v1[i])) return;
    if (has_v2_flag && !std::isfinite(sp.v2[i])) return;
    for (uint8_t k = SCHED_MIN_FRAME_KNOTS; k < nk; ++k)   // FW 56: the deep knots this frame declares
      if (!(std::isfinite(sp_knot_u(sp, k)[i]) && std::isfinite(sp_knot_v(sp, k)[i]))) return;
  }
  if (has_hand_flag) {
    const uint8_t h = HAND_AXIS;
    if (!(std::isfinite(sp.u0[h]) && std::isfinite(sp.u1[h]) && std::isfinite(sp.u2[h]) &&
          std::isfinite(sp.v0[h]) && std::isfinite(sp.accel[h]) && std::isfinite(sp.torque_ff[h])))
      return;
    if (has_v1_flag && !std::isfinite(sp.v1[h])) return;
    if (has_v2_flag && !std::isfinite(sp.v2[h])) return;
    for (uint8_t k = SCHED_MIN_FRAME_KNOTS; k < nk; ++k)
      if (!(std::isfinite(sp_knot_u(sp, k)[h]) && std::isfinite(sp_knot_v(sp, k)[h]))) return;
  }
  // K is a gain, but a non-finite one is still garbage: drop like any NaN field.
  if (!std::isfinite(sp.hand_ff_gain)) return;
  float hand_k = sp.hand_ff_gain;
  if (hand_k < 0.0f) hand_k = 0.0f;
  else if (hand_k > HAND_FF_GAIN_MAX) hand_k = HAND_FF_GAIN_MAX;

  // ── torque_ff ingest clamp (2026-07-14 gravity-FF firmware backstop) ────────
  // Bound |torque_ff[i]| to TORQUE_CLAMP (wire-Nm) BEFORE staging. CLAMP, DON'T
  // REJECT: an oversized torque with valid pos/vel is a torque-path bug — dropping
  // the whole frame would starve the interp into the SETPOINT_STALE E-STOP, converting
  // a torque bug into a position-control outage mid-motion. (A NaN torque still
  // drops the whole frame above — NaN means the frame is garbage.) Without this,
  // the only firmware bound is int16 saturation at ±3.2767 wire-Nm ≈ 59 A of
  // demand; the ODrive ADDS input_torque to the velocity loop's output BEFORE its
  // torque limit, so ≥ ~0.55 wire-Nm consumes the whole 10 A budget and the
  // position loop loses all authority. The engagement mask is published per leg
  // for the 10 Hz heartbeat (mirrors s_lead_clamp_mask).
  uint8_t tq_mask = 0;
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    if (sp.torque_ff[i] > TORQUE_CLAMP) {
      sp.torque_ff[i] = TORQUE_CLAMP;
      tq_mask |= (uint8_t)(1u << i);
    } else if (sp.torque_ff[i] < -TORQUE_CLAMP) {
      sp.torque_ff[i] = -TORQUE_CLAMP;
      tq_mask |= (uint8_t)(1u << i);
    }
  }

  const uint64_t recv = micros64();   // monotonic: feeds s_base_ts_us / s_last_setpoint_us / jerk dt,
                                      // all read against micros64() — a wall step must not corrupt the trajectory phase

  // Publish the staging atomically. The interp ISR runs ABOVE the FreeRTOS
  // syscall ceiling and can preempt this net-task write at any instruction; if
  // a second setpoint were written field-by-field while s_pending is still set
  // from a first, the ISR could latch a half-written mix. Disabling IRQs around
  // the fill + flag (PRIMASK save/restore) makes the publish a single atomic,
  // fully-ordered step (also serves as the compiler/memory barrier the seqlock
  // would otherwise provide). ~65 words copied (7 lanes + v1 since v6) → a few
  // µs of IRQ-off, same order as before the widening.
  // ── FW 22: scheduled or legacy? ─────────────────────────────────────────────
  bool sched = false;
  if (has_sched_flag) {
    // FW 52 (BUG-99 D3): sched_lane_for is the one decision (see its comment).
    const bool synced = time_synced();
    const uint8_t lane = sched_lane_for((sp.flags & SCHED_REQUIRED_FLAGS) == SCHED_REQUIRED_FLAGS, synced,
                                        s_output_enabled, s_sg[SG_LEGS].active || s_sg[SG_HAND].active,
                                        synced ? 0u : time_anchor_age_us());
    if (lane == SCHED_LANE_SCHED) {
      sched = true;
      if (!synced) ++s_sched_held_offset;
    } else if (lane == SCHED_LANE_DROP) {
      ++s_sched_future_drops;   // unmappable: counted with the out-of-range stamps (ledger closes)
      return;                   // does NOT feed the staleness clock: the stream starves loudly
    } else {
      ++s_sched_demoted;   // counted, then played with FW 21 arrival semantics
    }
  }
  if (sched) {
    const int64_t mono = (int64_t)micros64();      // adjacent reads: the offset, not two clocks
    const uint64_t wall = now_wall_us();
    // FW 50 (BUG-99 A1): stamp − wall in UNSIGNED arithmetic (defined wrap), then
    // bounded to ±SCHED_STAMP_RANGE_US before any signed sum. FW 49's
    // mono + ((int64)t_origin − wall) overflowed for a stamp near 2^63 + wall and
    // let it through the future check to be promoted. With |d| <= 2^31 every sum
    // below stays far inside int64. Counted as a future drop ("stamp out of
    // range"); like the future drop it does NOT feed the staleness clock.
    const int64_t d = (int64_t)(sp.t_origin_us - wall);
    if (d > SCHED_STAMP_RANGE_US || d < -SCHED_STAMP_RANGE_US) { ++s_sched_future_drops; return; }
    const int64_t t_start = mono + d;
    if (t_start - (int64_t)recv > SCHED_MAX_FUTURE_US) { ++s_sched_future_drops; return; }
    // FW 56 audit fix 5: STATIC net-task scratch, keeping the ~470 B frame off the
    // 4 KB task_net stack (STACK_UDP_RX) beside the 466 B payload copy above. Safe:
    // interp_on_setpoint has ONE caller, udp_link_service (udp_link.cpp, via the
    // s_h_setpoint handler) run only by task_net (Teensy_code_canbridge.ino), so it
    // never re-enters; the ISR reads s_sq, never this scratch (copied in under PRIMASK).
    static SchedFrame f;
    sched_frame_fill(f, sp, t_start, hand_k, has_hand_flag);
    const uint32_t pmq = __get_PRIMASK(); __disable_irq();
    rx_age_note(mono - t_start);   // FW 38 frame-age census (BUG-58)
    uint8_t n = s_sq_n;
    bool placed = false;
    for (uint8_t k = 0; k < n; ++k)
      if (s_sq[k].t_start_us == t_start) { s_sq[k] = f; placed = true; break; }   // same knot, newer seq: replace
    if (!placed) {
      bool drop_incoming = false;
      if (n == SCHED_QUEUE_LEN) {
        ++s_sched_q_overflow;
        if (t_start < s_sq[0].t_start_us) drop_incoming = true;
        else { for (uint8_t k = 1; k < n; ++k) s_sq[k - 1] = s_sq[k]; --n; }
      }
      if (!drop_incoming) {
        uint8_t pos = n;
        while (pos > 0 && s_sq[pos - 1].t_start_us > t_start) { s_sq[pos] = s_sq[pos - 1]; --pos; }
        s_sq[pos] = f;
        ++n;
        placed = true;
      }
    }
    if (placed) {   // FW 42 STOP record: the per-group ring of queued frames (+ a pending next)
      sr_note_frame(SG_LEGS, sp.t_origin_us, t_start, mono);
      if (has_hand_flag) sr_note_frame(SG_HAND, sp.t_origin_us, t_start, mono);
    }
    s_sq_n = n;
    __set_PRIMASK(pmq);
    ++s_sched_frames;
  } else {
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  for (uint8_t i = 0; i < NUM_AXES; ++i) {
    s_stage.u0[i]     = sp.u0[i];
    s_stage.u1[i]     = sp.u1[i];
    s_stage.u2[i]     = sp.u2[i];
    s_stage.v0[i]     = sp.v0[i];
    s_stage.accel[i]  = sp.accel[i];
    s_stage.torque[i] = sp.torque_ff[i];
    s_stage.v1[i]     = sp.v1[i];
  }
  s_stage.has_u1   = (sp.flags & 0x1u) != 0;
  s_stage.has_u2   = (sp.flags & 0x2u) != 0;
  s_stage.has_hand = has_hand_flag;   // post-interlock: LEGACY already discarded above
  s_stage.has_v1   = has_v1_flag;
  s_stage.recv_us = recv;
  s_pending = true;
  __set_PRIMASK(pm);
  }

  // Only an ACCEPTED frame advances the seq high-water mark + the staleness clock
  // (and, likewise, publishes the torque-clamp mask — a dropped frame leaves it).
  s_torque_clamp_mask = tq_mask;   // single-store publish for telemetry
  s_last_sp_seq = seq;
  s_have_sp_seq = true;
  atomic_write_u64(&s_last_setpoint_us, recv);   // 64-bit; read by the fault task
}

// ── Latch (consume staging) — port of teensy_interp.latch_setpoint ────────────
static void latch_from_staging() {
  // FW 50 (BUG-99 row 1), observability only: a legacy frame taking a lane back
  // from a playing scheduled group while output is enabled is a transition.
  if (s_output_enabled && (s_sg[SG_LEGS].active || (s_stage.has_hand && s_sg[SG_HAND].active)))
    ++s_sched_mode_xfers;
  // FW 22: a legacy frame takes the lanes back from a scheduled stream.
  s_sg[SG_LEGS].active = false; s_sg[SG_LEGS].latched = false; s_sg[SG_LEGS].restart = false;
  // Jerk EMA from consecutive accelerations (legs).
  if (s_have_prev_accel) {
    const float dt_mpc = (float)((double)(s_stage.recv_us - s_prev_recv_us) * 1e-6);
    if (dt_mpc > 1e-6f) {
      for (uint8_t i = 0; i < NUM_LEGS; ++i) {
        const float raw = (s_stage.accel[i] - s_prev_accel[i]) / dt_mpc;
        s_jerk[i] = ALPHA * raw + (1.0f - ALPHA) * s_jerk[i];
      }
    }
  } else {
    for (uint8_t i = 0; i < NUM_LEGS; ++i) s_jerk[i] = 0.0f;
  }

  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    s_base_pos[i]    = s_stage.u0[i];
    s_base_vel[i]    = s_stage.v0[i];
    s_base_accel[i]  = s_stage.accel[i];
    s_base_torque[i] = s_stage.torque[i];
    s_next_pos[i]    = s_stage.u1[i];
    s_next2_pos[i]   = s_stage.u2[i];
    s_v1[i]          = s_stage.v1[i];
    s_prev_accel[i]  = s_stage.accel[i];
  }
  s_has_next  = s_stage.has_u1;
  s_has_next2 = s_stage.has_u2 && s_stage.has_u1;
  s_has_v1    = s_stage.has_v1 && s_stage.has_u1;   // v1 is the u1-knot velocity — meaningless without u1
  s_base_ts_us = s_stage.recv_us;
  s_prev_recv_us = s_stage.recv_us;
  s_have_prev_accel = true;
  s_have_latched = true;

  // ── Hand lane (FW 17): latch ONLY on a hand-bearing frame ──────────────────
  // A hand-less frame leaves every [HAND_AXIS] slot and the hand knot clock
  // untouched, so the hand lane keeps aging from its last real knot. That aging
  // is load-bearing: it is what drives the hand block's Mode-1 → extrapolate →
  // DECAY continuation on a HAS_HAND falling edge (the normative rule), instead
  // of a fresh leg frame silently re-zeroing the hand's trajectory phase.
  if (s_stage.has_hand) {
    const uint8_t h = HAND_AXIS;
    s_sg[SG_HAND].active = false; s_sg[SG_HAND].latched = false; s_sg[SG_HAND].restart = false;
    if (s_hand_have_prev_accel) {
      const float dt_h = (float)((double)(s_stage.recv_us - s_hand_prev_recv_us) * 1e-6);
      if (dt_h > 1e-6f) {
        const float raw = (s_stage.accel[h] - s_hand_prev_accel) / dt_h;
        s_jerk[h] = ALPHA * raw + (1.0f - ALPHA) * s_jerk[h];
      }
    } else {
      s_jerk[h] = 0.0f;
    }
    s_base_pos[h]    = s_stage.u0[h];
    s_base_vel[h]    = s_stage.v0[h];
    s_base_accel[h]  = s_stage.accel[h];
    s_base_torque[h] = s_stage.torque[h];   // latched for completeness; the hand TX hard-zeros torque (see the hand block)
    s_next_pos[h]    = s_stage.u1[h];
    s_next2_pos[h]   = s_stage.u2[h];
    s_v1[h]          = s_stage.v1[h];
    s_hand_has_next  = s_stage.has_u1;
    s_hand_has_next2 = s_stage.has_u2 && s_stage.has_u1;
    s_hand_has_v1    = s_stage.has_v1 && s_stage.has_u1;
    s_hand_prev_accel = s_stage.accel[h];
    s_hand_have_prev_accel = true;
    s_hand_prev_recv_us = s_stage.recv_us;
    s_hand_ts_us     = s_stage.recv_us;
    s_hand_active    = true;
  }
}

// ── 500 Hz ISR — port of teensy_interp.tick + CAN TX ──────────────────────────
static void interp_isr() {
  const uint64_t now_mono = micros64();
  // Occupancy denominator, counted at the very TOP so it covers every entry
  // including the ones that return early below (deferred stow, or before the
  // first setpoint is latched). That makes it a true tick census — it should
  // equal 500 x window_seconds, and a shortfall is ISR starvation, which is a
  // second and independent read on the health interp_deadline_misses reports.
  ++s_tick_count;
  // Jitter / deadline-miss accounting.
  if (s_last_tick_us != 0) {
    const uint32_t dt_tick = (uint32_t)(now_mono - s_last_tick_us);
    const uint32_t jit = (dt_tick > INTERP_PERIOD_US)
                         ? (dt_tick - INTERP_PERIOD_US) : (INTERP_PERIOD_US - dt_tick);
    if (jit > s_max_jitter_us) s_max_jitter_us = jit;
    if (dt_tick > INTERP_PERIOD_US + JITTER_MISS_US) s_deadline_misses++;
  }
  s_last_tick_us = now_mono;

  // ── Hand-lane latch clear on the arm edge (adversarial-review fix, 2026-09-02) ─
  // interp_reset() has no runtime caller, so without this the hand-lane latch
  // (s_hand_active + its knot state) would persist across armed SESSIONS: a
  // later hand-less armed session whose source latch still reads STREAMED would
  // find the ancient latch alive, replay its decayed hold as a live 7th frame
  // (and drag the powered hand up to MAX_LEAD_HAND_REV toward a target no
  // producer commands via the recovery slew), or spuriously feed the deviation
  // guard. A fresh HAS_HAND latch is REQUIRED per armed session: clear the lane
  // on the s_output_enabled false→true edge, BEFORE the staging consume below —
  // so a hand-bearing frame already staged by the live stream-then-arm stream
  // re-latches the lane in this same tick (nothing is lost on the happy path).
  // ISR-context-safe: plain stores to ISR-owned statics; `out_en` is read ONCE
  // here and reused by the slew edge below (tasks cannot preempt this ISR, so
  // one read serves the whole tick). s_output_enabled_prev (the slew's edge
  // tracker) is deliberately NOT updated here — during a deferred-stow or
  // pre-first-latch early return the clear simply re-fires idempotently.
  const bool out_en = s_output_enabled;   // volatile read (fault-task owned)
  if (out_en && !s_output_enabled_prev) {
    s_hand_active = false;
    s_hand_has_next = s_hand_has_next2 = s_hand_has_v1 = false;
    s_hand_have_prev_accel = false;   // jerk history dies with the session
                                      // (a fresh latch then zeroes s_jerk[6])
    // FW 22: the scheduled hand group dies with the session for the same reason;
    // a leg group caught in a stop/hold restarts on its next frame behind the
    // slew; the promotion-continuity maxima are per armed session.
    s_sg[SG_HAND].active = false; s_sg[SG_HAND].latched = false; s_sg[SG_HAND].restart = false;
    s_lg_valid[SG_HAND] = false;   // FW 52: the Hand's legacy record dies with the session
    if (s_sg[SG_LEGS].active && s_sg[SG_LEGS].phase != SCHED_PLAY) s_sg[SG_LEGS].restart = true;
    s_sg[SG_LEGS].latched = false;
    for (uint8_t gi = 0; gi < 2; ++gi) s_sg[gi].dp_max = s_sg[gi].dv_max = s_sg[gi].da_max = 0.0f;
  }

  if (s_pending) { latch_from_staging(); s_pending = false; }

  // ── In-progress-move interlock ──────────────────────────────────────────────
  // A cold-start move (firmware homing / activate / deactivate) drives the SAME leg
  // ODrives this ISR streams to; if both TX at once they co-drive the legs (a fight
  // that can jerk the platform). The fault-task (FAULT_TASK_HZ = 10 Hz) is too slow
  // to gate this — up to 100 ms of co-driving — so suppress the leg TX HERE, at the
  // 500 Hz ISR (zero latency). These predicates make NO FreeRTOS calls (preserving the
  // ISR's above-syscall-ceiling contract): each reads a single-word file-static
  // (s_start_req volatile, s_phase a naturally-aligned enum → an atomic load on
  // Cortex-M7) via a CROSS-TU function call — declared in leg_*.h, defined in the
  // .cpp, so with the shipping -O2/no-LTO build the compiler cannot inline/hoist them
  // and the call itself is the reload barrier, so the ISR sees each phase transition
  // within one tick. (Were LTO ever enabled, s_phase should be marked volatile to
  // match s_start_req — see leg_homing/activate/deactivate.cpp.) The target cache
  // writes below stay UNCONDITIONAL (telemetry must keep flowing during a move).
  const bool coldstart = homing_active() || activate_active() || deactivate_active();
  // FW 57 U5 (I-FW-25 backstop): the stream is enabled while a ladder owns a Leg. With the
  // arm refused this stays 0; a non-zero count is the 2026-12-07 shape (8.6 s of it).
  // Audit finding 2: ownership is the registry OR the lane, so a Leg the lane still
  // drives after its ladder ended (the stream skips it below) is counted as well. The
  // deferred Stow is excluded: it owns the Legs by design with output forced on.
  if (out_en && !s_stow_active && (ladder_owned_mask() & (uint8_t)((1u << NUM_LEGS) - 1u)) != 0
      && (coldstart || (s_lane_owned & (uint8_t)((1u << NUM_LEGS) - 1u)) != 0))
    ladder_note_stream_suppressed_tick();

  // ── The Leg lane, and the deferred Stow as its client (FW 57 U2) ──
  // The Stow (armed by the fault machine on a confirmed CAN3 reconnect) moves every
  // present Leg to the off pose (0.0 rev = fully retracted) on the lane: it (re)takes
  // each present Leg every tick until the lane owns it (a start refused on a stale
  // encoder is retried; the Stow cannot complete without that Leg), accelerating at
  // STOW_ACCEL_RPS2 (10 rev/s^2, unchanged, owner Q3), cruising at 2.5 rev/s and,
  // new at FW 57, braking at LANE_DEC_RPS2 (30) onto the off pose instead of stepping
  // from 2.5 rev/s to rest. It mirrors _gently_move_to_setpoint(0.0).
  // NOT `!coldstart`-gated (adversarial-review fix): a cold-start move can never
  // co-occur with a stow (the stow-BEGIN is guarded against active moves in
  // fault_machine.cpp, and a HOME/ACTIVATE/DEACTIVATE request is rejected while
  // fault_stow_pending()). Gating the descent TX on `!coldstart` while still marking
  // s_stow_complete would let the watchdog IDLE the legs on a virtual
  // (never-transmitted) descent → an unarmed gravity drop. The Stow's frames need
  // output enabled (the fault machine forces it on while stowing); while it is off
  // the lane holds still rather than integrating a descent nobody receives.
  // TxCls::LEGS inside the choke (2026-08-24): latest-wins, a deferral is counted
  // and never retried.
  if (s_stow_active) {
    for (uint8_t i = 0; i < NUM_LEGS; ++i) {
      const uint8_t bit = (uint8_t)(1u << i);
      if (leg_present(i) && (!(s_lane_owned & bit) || s_lane_goal[i] != STOW_OFF_POSE_REV))
        (void)lane_take_goal(i, STOW_OFF_POSE_REV, STOW_ACCEL_RPS2, now_mono);
    }
  }
  lane_tick(now_mono, !s_stow_active || s_output_enabled);
  if (s_stow_active) {
    uint8_t present = 0;
    for (uint8_t i = 0; i < NUM_LEGS; ++i) if (leg_present(i)) present = (uint8_t)(present | (1u << i));
    s_stow_complete = (s_lane_at_goal & present) == present;
    s_leg_tx_mask_prev = 0;   // BUG-19: the Stow owns the legs; the stream's hold-flush record is dead
    return;
  }

  // ── FW 22 scheduled playback: advance both groups, then promote the newest due
  //    frame (counts gate = the TX gate, like the hand counters).
  const int64_t now_i64 = (int64_t)now_mono;
  sched_tick_begin(now_i64, out_en, out_en && !coldstart);

  if (!s_have_latched) return;

  // Trajectory-phase dt — THE most control-critical interval. micros64():
  // s_base_ts_us was stamped with micros64() at recv; a wall STEP here would jump the
  // 500 Hz phase → a commanded-position discontinuity/jerk into the legs. Also makes
  // this consistent with the micros64() the jitter accounting already uses above.
  const float dt = (float)((double)(micros64() - s_base_ts_us) * 1e-6);
  float cmd_pos[NUM_LEGS], cmd_vel[NUM_LEGS], cmd_tor[NUM_LEGS];
  float cmd_acc[NUM_LEGS] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};   // analytic accel (scheduled mode)

  if (s_sg[SG_LEGS].active) {
    // FW 22 scheduled playback — the frame's stamped clock, not arrival.
    for (uint8_t i = 0; i < NUM_LEGS; ++i)
      sched_eval_axis(s_sg[SG_LEGS], i, now_i64, cmd_pos[i], cmd_vel[i], cmd_acc[i]);
  } else if (s_has_next) {
    // Mode 1: cubic Hermite between u0 and u1.
    float s = dt / SEG_T;
    if (s > 1.0f) s = 1.0f;
    const float s2 = s * s, s3 = s2 * s;
    const float h00 = 2.0f * s3 - 3.0f * s2 + 1.0f;
    const float h10 = s3 - 2.0f * s2 + s;
    const float h01 = -2.0f * s3 + 3.0f * s2;
    const float h11 = s3 - s2;
    const float invT = 1.0f / SEG_T;
    const float dh00 = (6.0f * s2 - 6.0f * s) * invT;
    const float dh10 = 3.0f * s2 - 4.0f * s + 1.0f;
    const float dh01 = (-6.0f * s2 + 6.0f * s) * invT;
    const float dh11 = 3.0f * s2 - 2.0f * s;
    for (uint8_t i = 0; i < NUM_LEGS; ++i) {
      const float p0 = s_base_pos[i], p1 = s_next_pos[i], v0 = s_base_vel[i];
      // u1-knot endpoint velocity: the TRANSMITTED v1 when the frame carried it
      // (HAS_V1, v6 wire — exact reconstruction for knot-aligned cubics, Phase 0
      // decision 2); else the flown (u2−u1)/SEG_T forward difference, with
      // (u1−u0)/SEG_T when no u2 lookahead exists either.
      const float v1 = s_has_v1   ? s_v1[i]
                     : s_has_next2 ? (s_next2_pos[i] - p1) / SEG_T
                                   : (p1 - p0) / SEG_T;
      cmd_pos[i] = h00 * p0 + h10 * (SEG_T * v0) + h01 * p1 + h11 * (SEG_T * v1);
      cmd_vel[i] = dh00 * p0 + dh10 * v0 + dh01 * p1 + dh11 * v1;
    }
  } else if (dt <= MAXEXT) {
    // Mode 2: cubic Taylor extrapolation.
    ++s_extrap_ticks;   // occupancy: this tick ran open-loop off the last knot
    const float dt2 = dt * dt;
    for (uint8_t i = 0; i < NUM_LEGS; ++i) {
      cmd_pos[i] = s_base_pos[i] + s_base_vel[i] * dt
                   + 0.5f * s_base_accel[i] * dt2
                   + (1.0f / 6.0f) * s_jerk[i] * (dt2 * dt);
      cmd_vel[i] = s_base_vel[i] + s_base_accel[i] * dt + 0.5f * s_jerk[i] * dt2;
    }
  } else {
    // Mode 3: velocity decay to zero.
    const float dt_b2 = MAXEXT * MAXEXT;
    const float dt_over = dt - MAXEXT;
    float decay = 1.0f - dt_over / DECAY;
    if (decay < 0.0f) decay = 0.0f;
    for (uint8_t i = 0; i < NUM_LEGS; ++i) {
      const float vel_b = s_base_vel[i] + s_base_accel[i] * MAXEXT + 0.5f * s_jerk[i] * dt_b2;
      const float pos_b = s_base_pos[i] + s_base_vel[i] * MAXEXT
                          + 0.5f * s_base_accel[i] * dt_b2
                          + (1.0f / 6.0f) * s_jerk[i] * (dt_b2 * MAXEXT);
      const float extra = (dt_over >= DECAY)
          ? vel_b * (DECAY * 0.5f)
          : vel_b * dt_over * (1.0f - dt_over / (2.0f * DECAY));
      cmd_pos[i] = pos_b + extra;
      cmd_vel[i] = vel_b * decay;
    }
  }

  // FW 52 (BUG-99 D3): record the legacy Leg command (pre-clamp) for the entry check.
  if (!s_sg[SG_LEGS].active) {
    bool fin = true;
    for (uint8_t i = 0; i < NUM_LEGS; ++i) {
      s_lg_p[i] = cmd_pos[i]; s_lg_v[i] = cmd_vel[i];
      if (!std::isfinite(cmd_pos[i]) || !std::isfinite(cmd_vel[i])) fin = false;
    }
    s_lg_t[SG_LEGS] = now_i64; s_lg_valid[SG_LEGS] = fin;
  } else {
    s_lg_valid[SG_LEGS] = false;
  }

  for (uint8_t i = 0; i < NUM_LEGS; ++i) cmd_tor[i] = s_base_torque[i];

  // Lead clamp (never run more than LEAD ahead of the encoder).
  // 2026-07-10 MAX_DEVIATION-runaway forensics — two changes break the stutter:
  //   * LEAD is now 0.10 (was 0.15) so pos_gain(40)*LEAD = 4.0 no longer exceeds the
  //     leg vel_limit — see canbridge_config.h MAX_LEAD_REV. (2026-07-16: vel_limit
  //     raised 4.0 → 6.0 → 12.0, so 4.0 sits well BELOW it and the clamp-engaged
  //     setpoint is bounded by 4.0 + VELFF_CAP instead; through 2026-07-15 it sat
  //     exactly AT the limit.)
  //   * Do NOT zero vel_ff when the clamp engages. Zeroing manufactured a
  //     discontinuous feedforward (and, with the old 0.15, a vel_limit-saturating
  //     P-term sprint) that seeded a ~6 Hz limit cycle. Instead pass the TRUE
  //     interpolated vel_ff through, bounded to ±VELFF_CAP (3.5 rev/s, kept below the
  //     drive vel_limit) so a runaway command cannot inject an over-limit feedforward.
  // (This deliberately diverges from teensy_interp.py/motor_guard — see the file
  //  header. The stroke clamp below still zeros vel_ff, correctly: a physical backstop
  //  hit means "hold at the limit", where feedforward is meaningless.)
  // FW 31: the anchor is leg_clamp_anchor() — the live encoder when the frame is
  // fresh (bit-identical to FW 30), dead-reckoned along the raw command while it is
  // aged (see the state block above). Computed ONCE per leg here into anchor[] and
  // re-used by the recovery-slew re-clamp below. The engaged-tick census is gated
  // exactly like the hand lane's lead-duty counter (FW 18: out_en && !coldstart),
  // so an aborted or suppressed stage leaves it at zero and an absolute read means
  // something; the mask bit is NOT gated (it reports the verdict, as before).
  const bool leg_counts = out_en && !coldstart;
  float anchor[NUM_LEGS];
  uint8_t clamp_mask = 0;
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    anchor[i] = leg_clamp_anchor(i, cmd_pos[i], now_mono);
    float dev = cmd_pos[i] - anchor[i];
    if (dev > LEAD)       { dev = LEAD;  clamp_mask |= (uint8_t)(1u << i); if (leg_counts) ++s_leg_lead_clamp_ticks[i]; }
    else if (dev < -LEAD) { dev = -LEAD; clamp_mask |= (uint8_t)(1u << i); if (leg_counts) ++s_leg_lead_clamp_ticks[i]; }
    cmd_pos[i] = anchor[i] + dev;
    // Bound the feedforward magnitude (applies whether or not the clamp engaged).
    if (cmd_vel[i] > VELFF_CAP)       cmd_vel[i] = VELFF_CAP;
    else if (cmd_vel[i] < -VELFF_CAP) cmd_vel[i] = -VELFF_CAP;
  }
  // (clamp_mask is published below, after the hand lane has had the chance to
  //  set bit 6 — one single-store publish per tick, as before.)
  // Stroke clamp (physical backstop).
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    const float pre = cmd_pos[i];
    // Defense-in-depth NaN/Inf sanitization: a non-finite command
    // fails BOTH comparisons below (NaN compares false to everything), so it would
    // pass the clamp untouched and reach the wire. The interp_on_setpoint isfinite
    // drop is the PRIMARY guard; this is the backstop should the extrapolation math
    // itself ever produce a non-finite value. Hold the current encoder position (no
    // lurch); if even that is non-finite, fall back to the retracted stroke min.
    if (!std::isfinite(cmd_pos[i])) {
      const float fb = axes[i].pos_rev;
      cmd_pos[i] = std::isfinite(fb) ? fb : STROKE_MIN_REV[i];
    }
    if (cmd_pos[i] < STROKE_MIN_REV[i]) cmd_pos[i] = STROKE_MIN_REV[i];
    else if (cmd_pos[i] > STROKE_MAX_REV[i]) cmd_pos[i] = STROKE_MAX_REV[i];
    if (cmd_pos[i] != pre) { cmd_vel[i] = 0.0f; cmd_tor[i] = 0.0f; }
  }

  // ═══ Hand lane (axis 6) — unified-7dof FW 17 ═══════════════════════════════
  // A SEPARATE block, not a widened leg loop: the hand carries its own guard
  // constants (MAX_LEAD_HAND_REV 2.0 / HAND_VELFF_LIMIT_RPS 300 / clip
  // [0, HAND_MOTOR_MAX_POSITION]) and its own knot clock, and the leg constants
  // (MAX_LEAD_REV 0.10, LEAD_CLAMP_VELFF_LIMIT_RPS 3.5, STROKE_*_REV) must
  // NEVER touch axis 6 — separate loops make that structural. Active whenever
  // a HAS_HAND frame has latched: since FW 21 there is no mastery latch to
  // consult, because there is only one master.
  bool  hand_tx = false;              // computed + clamped this tick → publish/TX
  bool  h_clipped = false, h_nonfinite = false;   // FW 22 torque-fade inputs
  float h_pos = 0.0f, h_vel = 0.0f, h_acc = 0.0f;   // h_acc = a_cmd (analytic)
  // The ONLY gate is the latched lane state (I-HAND-4: set by a HAS_HAND
  // frame, cleared on the arm edge). There is no second master to interlock
  // against — the Platform stroke engine and its 0x6D0 conduit are gone — so a
  // mastery check here would be a mode that cannot differ from the lane.
  if (s_hand_active) {
    const uint8_t h = HAND_AXIS;
    // The hand's own trajectory phase — dt from the last HAND-BEARING knot, not
    // from the last leg frame. This is what implements the NORMATIVE falling-
    // edge rule: when HAS_HAND falls while leg frames continue (host gap, a
    // backstop freeze to a hand-less HoldPlan, plan expiry), this dt keeps
    // growing, so the lane runs its Hermite segment to the u1 endpoint, then
    // Taylor-extrapolates ≤ MAX_EXTRAP_DT_S from the (u1, v1) endpoint state,
    // then DECAYS the velocity to zero over EXTRAP_DECAY_DT_S — exactly a leg's
    // Mode-2/3 wind-down. It must NEVER hold Mode 1's s = 1 endpoint forever:
    // that would keep commanding the endpoint with vel_ff = v1 — hold-at-last-
    // command from up to 200 rev/s, the precise hazard the rule forbids.
    const float hdt = (float)((double)(now_mono - s_hand_ts_us) * 1e-6);
    const float p0 = s_base_pos[h], v0 = s_base_vel[h];
    const float a0 = s_base_accel[h], jk = s_jerk[h];
    float endp = 0.0f, endv = 0.0f;   // state the post-segment extrapolation continues from
    float over;                       // time past the covered segment (< 0 ⇒ still inside Mode 1)
    if (s_hand_has_next) {
      const float p1 = s_next_pos[h];
      const float v1 = s_hand_has_v1   ? s_v1[h]
                     : s_hand_has_next2 ? (s_next2_pos[h] - p1) / SEG_T
                                        : (p1 - p0) / SEG_T;
      if (hdt <= SEG_T) {
        // Mode 1 — the same cubic Hermite as the legs (same basis, same v1 rule).
        const float s = hdt / SEG_T;
        const float s2 = s * s, s3 = s2 * s;
        const float invT = 1.0f / SEG_T;
        h_pos = (2.0f * s3 - 3.0f * s2 + 1.0f) * p0
              + (s3 - 2.0f * s2 + s) * (SEG_T * v0)
              + (-2.0f * s3 + 3.0f * s2) * p1
              + (s3 - s2) * (SEG_T * v1);
        h_vel = ((6.0f * s2 - 6.0f * s) * invT) * p0
              + (3.0f * s2 - 4.0f * s + 1.0f) * v0
              + ((-6.0f * s2 + 6.0f * s) * invT) * p1
              + (3.0f * s2 - 2.0f * s) * v1;
        h_acc = ((6.0f - 12.0f * s) * (p1 - p0) * invT + (6.0f * s - 4.0f) * v0
                 + (6.0f * s - 2.0f) * v1) * invT;   // d²/dt² of the Hermite above
        over = -1.0f;
      } else {
        endp = p1; endv = v1; over = hdt - SEG_T;   // segment complete — continue from its endpoint
      }
    } else {
      endp = p0; endv = v0; over = hdt;             // no u1 knot — a leg's Mode-2 base
    }
    if (over >= 0.0f) {   // past the covered segment (or no u1 knot at all)
      if (over <= MAXEXT) {
        // Mode 2 — cubic Taylor from the endpoint state (continuous with Mode 1
        // at over = 0: pos = endp, vel = endv by construction).
        const float o2 = over * over;
        h_pos = endp + endv * over + 0.5f * a0 * o2 + (1.0f / 6.0f) * jk * (o2 * over);
        h_vel = endv + a0 * over + 0.5f * jk * o2;
        h_acc = a0 + jk * over;
      } else {
        // Mode 3 — velocity decay to zero (the leg formula, endpoint-based).
        const float dt_b2 = MAXEXT * MAXEXT;
        const float dt_over = over - MAXEXT;
        float decay = 1.0f - dt_over / DECAY;
        if (decay < 0.0f) decay = 0.0f;
        const float vel_b = endv + a0 * MAXEXT + 0.5f * jk * dt_b2;
        const float pos_b = endp + endv * MAXEXT + 0.5f * a0 * dt_b2
                            + (1.0f / 6.0f) * jk * (dt_b2 * MAXEXT);
        const float extra = (dt_over >= DECAY)
            ? vel_b * (DECAY * 0.5f)
            : vel_b * dt_over * (1.0f - dt_over / (2.0f * DECAY));
        h_pos = pos_b + extra;
        h_vel = vel_b * decay;
        h_acc = (dt_over < DECAY) ? -vel_b / DECAY : 0.0f;
      }
    }

    // FW 22: a scheduled hand group supersedes the legacy ladder above (which ran
    // on stale legacy state and is discarded — kept unconditional so the legacy
    // path stays textually FW 21).
    if (s_sg[SG_HAND].active) {
      sched_eval_axis(s_sg[SG_HAND], h, now_i64, h_pos, h_vel, h_acc);
      s_lg_valid[SG_HAND] = false;
    } else {
      // FW 52 (BUG-99 D3): record the legacy Hand command (pre-clamp) for the entry check.
      s_lg_p[h] = h_pos; s_lg_v[h] = h_vel; s_lg_t[SG_HAND] = now_i64;
      s_lg_valid[SG_HAND] = std::isfinite(h_pos) && std::isfinite(h_vel);
    }

    // ── Feedback anchor: freshness-aware, never a guess ──────────────────────
    // Individual atomic loads, NOT snapshot_pos_vel: the seqlock's retry loop
    // spins while the writer (task_can_rx) is mid-update, and this ISR PREEMPTS
    // that writer — a retry here could spin forever. A torn pos/vel pair across
    // a 100 Hz update is a bounded, continuous-value error in a clamp ANCHOR,
    // which the clamp band dwarfs. (Same discipline as the leg lead clamp's
    // single-word fb read.)
    const uint64_t hts = atomic_read_u64(&hand_axis().pos_timestamp_us);
    if (hts == 0) {
      // Axis 6 has NEVER reported an encoder position: 0.0 rev is a real,
      // reachable, WRONG position, so commanding anything would be a guess.
      // Skip (no target publish, no TX) and say so — the bench7 unseen-skip
      // lesson, kept from the retired probe because it is the single most
      // likely way a sitting measures 6 frames while claiming 7.
      ++s_hand_unseen_skips;
    } else {
      // Age-extrapolated encoder (fb + vel·age) — the freshness-aware anchor
      // Phase 0 Decision 4 requires: a freshness-blind clamp either needs a
      // 5.0 rev band (46 % of stroke — not a guard) or re-creates the S1/S2
      // stale-anchor commanded-stop at 13× leg speed. Age is CAPPED at
      // MOTOR_FB_STALENESS_US and the cap is COUNTED (stale_holds): past the
      // cap the anchor stops following a possibly-dead extrapolation, the
      // frame still transmits, and the counter makes the telemetry gap loud.
      // FW 27: keep the RAW (pre-cap) age — the deviation guard's freshness
      // gate below reads it; the cap only bounds how far the anchor runs.
      const uint64_t raw_age_us = (now_mono > hts) ? (now_mono - hts) : 0u;
      uint64_t age_us = raw_age_us;
      if (age_us > MOTOR_FB_STALENESS_US) { age_us = MOTOR_FB_STALENESS_US; ++s_hand_stale_holds; }
      const float fb    = hand_axis().pos_rev;   // single-word atomic reads
      const float fbv   = hand_axis().vel_rps;
      const float fb_ex = fb + fbv * (float)((double)age_us * 1e-6);

      // NaN/Inf backstop (mirror of the leg stroke-clamp backstop): a non-
      // finite command fails every clamp comparison and would reach the wire.
      if (!std::isfinite(h_pos)) {
        h_pos = std::isfinite(fb) ? fb : 0.0f;   // hold; 0.0 = retract as last resort
        h_vel = 0.0f;
        h_acc = 0.0f;
        h_nonfinite = true;
      }

      // ── MAX_DEVIATION_HAND_REV residual — the 500 Hz tick's verdict ────────
      // Velocity-compensated BOTH sides: the RAW interpolated command (pre-
      // clamp) against the age-extrapolated encoder. The fault task differences
      // the exceed-tick counter at 10 Hz and (unless a bench `hand7 observe`
      // has lowered the switch — it boots ARMED) latches the E-STOP off it; the
      // max-residual snapshot is the observe read.
      const float dev_cmd = h_pos - fb_ex;   // the transmitted command's residual (lead-clamp input)
      // FW 22 latched scheduled hold: the guard reads the REFUSED incoming command
      // (s_base_pos[6]) — the leg guard's u0-vs-encoder semantics — so a plan that
      // walks away from a held hand trips MAX_DEVIATION instead of going quiet.
      const float dev = (s_sg[SG_HAND].active && s_sg[SG_HAND].latched) ? (s_base_pos[h] - fb_ex) : dev_cmd;
      s_hand_dev_last = dev;
      const float adev = (dev < 0.0f) ? -dev : dev;
      const float amax = (s_hand_dev_max < 0.0f) ? -s_hand_dev_max : s_hand_dev_max;
      if (adev > amax) {
        s_hand_dev_max      = dev;
        s_hand_dev_snap_cmd = h_pos;
        s_hand_dev_snap_fb  = fb_ex;
      }
      // ── The counter gate (FW 18) ──────────────────────────────────────────
      // The two CUMULATIVE counters below (dev_over, lead) count only ticks
      // whose command ACTUALLY REACHED THE WIRE — the same
      // `s_output_enabled && !coldstart` gate the TX itself uses further down.
      // Until FW 18 they were ungated, so every tick of a suppressed lane (a
      // guard-latched E-STOP, a firmware homing/activate/deactivate move, an
      // aborted bench stage) counted a clamp on a frame nobody sent. Once
      // non-zero they stayed non-zero, which made the runbook's "non-zero lead
      // during a throw ⇒ hard-abort the sitting" rule UNFALSIFIABLE and forced
      // every reading to be differenced across a stage. Gated, an aborted stage
      // leaves them at zero and an absolute read is meaningful again.
      // The residual itself (dev_last / dev_max / the snapshot trio) is NOT
      // gated: it is an observation of the interpolator's own output and is
      // exactly what a `hand7 observe` bench read wants during a suppressed lane.
      // The CLAMPS are not gated either — only the counting is.
      const bool hand_counts = out_en && !coldstart;
      if (hand_counts && adev > MAX_DEVIATION_HAND_REV) {
        // FW 27 FRESHNESS GATE (canbridge_config.h HAND_DEV_FRESH_US): an
        // exceed counts toward the MAX_DEVIATION latch only when the encoder
        // anchor is fresh. Past 30 ms of age fb_ex is extrapolated on a frozen
        // velocity and its error alone (½·a·age²) can fill the 2.5 rev band
        // mid-stroke — R5 sitting 4 attempt 2 latched on a 99.9 ms-old anchor
        // with a ~0.4–1.4 rev true residual. Such a tick is counted as a
        // stale skip instead, and neither the counter the fault task
        // differences nor the trip snapshot moves. A blind window longer than
        // MOTOR_FB_STALENESS_US is the fault task's MOTOR_FB_STALE output
        // suppression's job (axis 6 covered since FW 27). dev_last / dev_max
        // above stay UNGATED observations, as before.
        if (raw_age_us <= HAND_DEV_FRESH_US) {
          ++s_hand_dev_over_ticks;
          // The trip's OWN excursion (most recent exceed tick) — what the fault
          // machine freezes into the MAX_DEVIATION latch snapshot. Multiple
          // exceed ticks inside one 10 Hz poll window are the same excursion;
          // last-writer-wins is the honest per-trip read (2026-09-02 fix).
          s_hand_dev_trip_dev = dev;
          s_hand_dev_trip_cmd = h_pos;
          s_hand_dev_trip_fb  = fb_ex;
        } else {
          ++s_hand_dev_stale_skips;
        }
      }

      // ── Hand lead clamp (MAX_LEAD_HAND_REV, against fb_ex) + lead-duty ─────
      float d = dev_cmd;
      if (d > MAX_LEAD_HAND_REV)       { d = MAX_LEAD_HAND_REV;  clamp_mask |= 0x40u; if (hand_counts) ++s_hand_lead_clamp_ticks; }
      else if (d < -MAX_LEAD_HAND_REV) { d = -MAX_LEAD_HAND_REV; clamp_mask |= 0x40u; if (hand_counts) ++s_hand_lead_clamp_ticks; }
      h_pos = fb_ex + d;
      // vel_ff bound: HAND_VELFF_LIMIT_RPS (300) — NEVER the legs' 3.5 (a 51× cut).
      if (h_vel > HAND_VELFF_LIMIT_RPS)       h_vel = HAND_VELFF_LIMIT_RPS;
      else if (h_vel < -HAND_VELFF_LIMIT_RPS) h_vel = -HAND_VELFF_LIMIT_RPS;
      // ── Stroke clip [0, HAND_MOTOR_MAX_POSITION] — the metal ───────────────
      // encode_leg_setpoint's clip_position() is the backstop; clipping HERE
      // too is what zeroes the feedforward at the stop (a backstop hit means
      // "hold at the limit", where feedforward is meaningless — the leg rule).
      const float pre = h_pos;
      if (h_pos < 0.0f)                       h_pos = 0.0f;
      else if (h_pos > HAND_MOTOR_MAX_POSITION) h_pos = HAND_MOTOR_MAX_POSITION;
      if (h_pos != pre) { h_vel = 0.0f; h_clipped = true; }
      hand_tx = true;
    }
  }
  s_lead_clamp_mask = clamp_mask;   // single-store publish (bits 0-5 legs, bit 6 hand)

  // ── Re-enable recovery slew (2026-07-11 clear-errors jolt forensics) ─────────
  // Detect the s_output_enabled false→true edge (a guard clear / arm / fb-stale or
  // stow resumption). On it, re-baseline the transmitted command to the LIVE ENCODER
  // and, while the slew is active, override cmd with a bounded velocity+accel ramp
  // toward the streamed (already lead+stroke-clamped) command in cmd_pos[]. Root
  // cause: during suppression the ODrive holds enc_freeze+lead while the leg drifts
  // onto the encoder, so at re-enable the streamed command can sit a full lead clamp
  // (0.10 rev) below the encoder — commanding it directly is a pos_gain × lead ≈
  // 4 rev/s kick to the current rail. The slew starts AT the encoder (dev 0, zero
  // P-kick) with vel_ff 0, so the first re-enabled frame is a no-op step, then ramps.
  // Because the streamed target is itself within ±lead of the encoder, the slewed
  // command stays inside the lead-clamp band the whole time (never runs the clamp).
  // (out_en was read once at the top of the ISR — same value, tasks cannot
  //  preempt an ISR mid-tick; the hand-lane latch clear above used it too.)
  if (out_en && !s_output_enabled_prev) {
    for (uint8_t i = 0; i < NUM_AXES; ++i) s_recover_pos[i] = axes[i].pos_rev;  // start at the live encoder (legs + hand)
    s_recover_speed = 0.0f;               // ramp the slew speed up from rest (no vel step at the edge)
    s_recover_slewing = true;
    // Per-axis-group slew (adversarial-review fix, 2026-09-02): the hand
    // converges on its OWN flag + clock, so the legs are not held FF-less for
    // the up-to-2 s a 2.0 rev hand excursion takes at the shared slew speed.
    s_hand_recover_speed = 0.0f;
    s_hand_recover_slewing = true;
  }
  s_output_enabled_prev = out_en;

  if (coldstart) {
    // Cold-start gate (2026-07-11 F2 fix). A firmware home/activate/deactivate move
    // drives the legs FASTER than RECOVER_SLEW_VEL_RPS (1.0 rev/s) while the MPC leg TX
    // is suppressed below. If the slew kept running here, s_recover_pos would slew
    // toward the lead-clamped command at only 1 rev/s while the ENCODER raced past it —
    // lagging by more than MAX_LEAD — and at move-end the un-re-clamped emit would kick
    // the leg. Instead HOLD s_recover_pos pinned to the LIVE ENCODER every tick
    // (mirroring the stow's mandatory output-off / clean-edge idiom) and skip the slew,
    // so when the move ends the slew resumes from a zero-deviation baseline on the
    // encoder. s_recover_slewing is intentionally left as-is: if it was armed, it
    // resumes (a benign one-tick no-op) when coldstart falls; if not, it stays off.
    for (uint8_t i = 0; i < NUM_AXES; ++i) s_recover_pos[i] = axes[i].pos_rev;
    s_recover_speed = 0.0f;
    s_hand_recover_speed = 0.0f;
    // FW 57 U2: the U1 per-tick record invalidation is gone (it would make every lane
    // frame measure from the encoder). A ladder that still sends its Legs directly
    // (until U3/U4) runs for far longer than LEG_TX_GAP_US with the stream TX
    // suppressed, so the stream's first frame after it is measured from the encoder
    // by the gap rule alone.
  } else {
   if (s_recover_slewing) {
    // Occupancy counted HERE, at the override, not at the flag. During a
    // cold-start move (the branch above) the flag can stay armed while the ramp
    // is pinned to the live encoder and skipped — those ticks emit the
    // cold-start move's commands, not the ramp's, so counting them would
    // overstate the answer to the only question this counter is asked: how often
    // did the transmitted command come from the recovery ramp instead of the
    // trajectory. (Leg-group semantics kept after the 2026-09-02 per-axis-group
    // split: the counter answers for the LEG stream, its historical consumer.)
    ++s_recover_slew_ticks;
    const float dt_tick = INTERP_PERIOD_US * 1e-6f;
    s_recover_speed += RECOVER_SLEW_ACCEL_RPS2 * dt_tick;
    if (s_recover_speed > RECOVER_SLEW_VEL_RPS) s_recover_speed = RECOVER_SLEW_VEL_RPS;
    const float step = s_recover_speed * dt_tick;
    bool all_done = true;
    for (uint8_t i = 0; i < NUM_LEGS; ++i) {
      const float tgt = cmd_pos[i];       // the normal streamed command for this tick
      float p = s_recover_pos[i];
      const float d = tgt - p;
      const float ad = (d < 0.0f) ? -d : d;
      float v = 0.0f;
      if (ad > RECOVER_SLEW_DONE_EPS_REV) {
        // Only present legs gate hand-back — an absent leg never streams, so its slew
        // state must not hold the whole robot in recovery (mirror the stow present-gate).
        if (leg_present(i)) all_done = false;
        if (ad <= step) { p = tgt; }      // final approach — snap onto the command, no overshoot
        else            { p += (d > 0.0f ? step : -step); v = (d > 0.0f ? s_recover_speed : -s_recover_speed); }
      } else {
        p = tgt;                          // already converged (the /recover happy path is a one-tick no-op)
      }
      // Re-run the lead clamp on the slewed command (2026-07-11 F2 fix). Normally p
      // stays within ±LEAD of the encoder (it starts on the encoder and tgt is itself
      // lead-clamped), so this is a no-op on the happy path. But it GUARANTEES the
      // EMITTED command can never exceed encoder±MAX_LEAD even if the slew state ever
      // lagged a fast-moving encoder — a defense-in-depth backstop mirroring the primary
      // lead clamp above. The clamped value is stored back into s_recover_pos so the
      // slew state itself can never run away either.
      // FW 31: against the SAME anchor[i] the primary clamp derived this tick (one
      // derivation per tick), not a second bare pos_rev read — a bare read here
      // would re-pin, through a frame gap, the command the primary clamp just let
      // coast (archived lead-clamp-content-freshness.md § 5.2, site 3).
      float dev = p - anchor[i];
      if (dev > LEAD)       dev = LEAD;
      else if (dev < -LEAD) dev = -LEAD;
      p = anchor[i] + dev;
      s_recover_pos[i] = p;
      cmd_pos[i] = p;                     // transmit the slewed command in place of the streamed one
      cmd_vel[i] = v;                     // vel_ff = the slew velocity (0 at the edge, ≤ RECOVER_SLEW_VEL_RPS)
      cmd_tor[i] = 0.0f;                  // no torque feedforward during the recovery ramp
      cmd_acc[i] = 0.0f;
    }
    if (all_done) s_recover_slewing = false;   // LEG set converged → legs resume normal
                                               // streaming (full vel/torque FF) even while
                                               // the hand is still slewing (2026-09-02 fix)
   }
    // ── Hand lane slews on its OWN flag + clock (FW 17; per-axis-group 2026-09-02) ─
    // Same bounded ramp shape, but the re-clamp band is the hand's OWN
    // MAX_LEAD_HAND_REV — the legs' 0.10 rev here would pin a re-enabled hand
    // 2 s of slew away from a command it is allowed to be 2.0 rev from — and
    // the done-flag is the hand's own: pre-split, the hand shared the legs'
    // `all_done`, so every output-enable edge held ALL SIX LEGS at vel_ff =
    // torque_ff = 0 for the up-to-~2 s a 2.0 rev hand excursion takes at
    // 1 rev/s (was ~0.1 s legs-only). Runs only when the lane produced a
    // clamped command this tick (hand_tx); the slew base was captured for
    // axis 6 at the edge regardless, so a lane that activates mid-slew starts
    // from the real encoder, not a stale zero.
    if (s_hand_recover_slewing && hand_tx) {
      const uint8_t h = HAND_AXIS;
      const float dt_tick = INTERP_PERIOD_US * 1e-6f;
      const float hspeed_before = s_hand_recover_speed;
      s_hand_recover_speed += RECOVER_SLEW_ACCEL_RPS2 * dt_tick;
      if (s_hand_recover_speed > RECOVER_SLEW_VEL_RPS) s_hand_recover_speed = RECOVER_SLEW_VEL_RPS;
      const float hstep = s_hand_recover_speed * dt_tick;
      float p = s_recover_pos[h];
      const float d0 = h_pos - p;
      const float ad = (d0 < 0.0f) ? -d0 : d0;
      float v = 0.0f;
      bool hand_done = false;
      if (ad > RECOVER_SLEW_DONE_EPS_REV) {
        if (ad <= hstep) { p = h_pos; }   // final approach — snap on (done detected next tick,
                                          // AFTER the re-clamp below has had its say — leg parity)
        else { p += (d0 > 0.0f ? hstep : -hstep); v = (d0 > 0.0f ? s_hand_recover_speed : -s_hand_recover_speed); }
      } else {
        p = h_pos;
        hand_done = true;                 // already converged (happy path: one-tick no-op)
      }
      const float fb = hand_axis().pos_rev;   // single-word atomic read
      float dev = p - fb;
      if (dev > MAX_LEAD_HAND_REV)       dev = MAX_LEAD_HAND_REV;
      else if (dev < -MAX_LEAD_HAND_REV) dev = -MAX_LEAD_HAND_REV;
      p = fb + dev;
      s_recover_pos[h] = p;
      h_pos = p;
      h_vel = v;
      // a_cmd of the slew profile: the ramp accel while speeding up, else 0 (the
      // slew is trapezoidal, NOT C2 — a listed residual).
      h_acc = (v == 0.0f || hspeed_before >= RECOVER_SLEW_VEL_RPS) ? 0.0f
            : ((v > 0.0f) ? RECOVER_SLEW_ACCEL_RPS2 : -RECOVER_SLEW_ACCEL_RPS2);
      if (hand_done) s_hand_recover_slewing = false;   // hand converged on its own clock
    }
  }

  // ── FW 22 hand torque feedforward (U2b) — after the slew, before publish ────
  // hand_wire is EXACTLY the hand TX predicate below (s_output_enabled == out_en
  // within a tick), so the state only integrates on ticks whose tau is sent.
  const bool hand_wire = hand_tx && out_en && !coldstart && leg_present(HAND_AXIS);
  float h_tau = 0.0f;
  if (hand_wire) {
    const float dt = INTERP_PERIOD_US * 1e-6f;
    const float kstep = HAND_FF_GAIN_SLEW_PER_S * dt;
    float dk = interp_hand_ff_gain_target() - s_hand_ff_ks;   // 0 target on legacy / idle
    if (dk > kstep) dk = kstep; else if (dk < -kstep) dk = -kstep;
    s_hand_ff_ks += dk;
    float bt = s_sg[SG_HAND].active ? s_base_torque[HAND_AXIS] : 0.0f;   // legacy bias target 0
    if (!std::isfinite(bt)) bt = 0.0f;
    if (bt > HAND_TORQUE_BIAS_CLAMP_NM) bt = HAND_TORQUE_BIAS_CLAMP_NM;
    else if (bt < -HAND_TORQUE_BIAS_CLAMP_NM) bt = -HAND_TORQUE_BIAS_CLAMP_NM;
    const float bstep = HAND_TORQUE_BIAS_RATE_NM_PER_S * dt;
    float db = bt - s_hand_ff_bias;
    if (db > bstep) db = bstep; else if (db < -bstep) db = -bstep;
    s_hand_ff_bias += db;
    const bool fade_req = ((clamp_mask & 0x40u) != 0u) || h_clipped || h_nonfinite || s_hand_recover_slewing;
    const float fstep = HAND_TORQUE_FADE_PER_S * dt;
    if (fade_req) { s_hand_ff_fade -= fstep; if (s_hand_ff_fade < 0.0f) s_hand_ff_fade = 0.0f; ++s_hand_tau_fade_ticks; }
    else          { s_hand_ff_fade += fstep; if (s_hand_ff_fade > 1.0f) s_hand_ff_fade = 1.0f; }
    float raw = s_hand_ff_ks * HAND_TORQUE_FF_J_2PI * h_acc + s_hand_ff_bias;
    if (!std::isfinite(raw)) raw = 0.0f;
    bool sat = false;
    if (raw > HAND_TORQUE_FF_CLAMP_NM)       { raw = HAND_TORQUE_FF_CLAMP_NM;  sat = true; }
    else if (raw < -HAND_TORQUE_FF_CLAMP_NM) { raw = -HAND_TORQUE_FF_CLAMP_NM; sat = true; }
    h_tau = s_hand_ff_fade * raw;
    if (sat && s_hand_ff_fade > 0.0f) { s_hand_tau_clamp_pending = 1; ++s_hand_tau_clamp_ticks; }
    const float at = (h_tau < 0.0f) ? -h_tau : h_tau;
    if (at > s_hand_tau_max_abs) s_hand_tau_max_abs = at;
  } else {
    s_hand_ff_ks = 0.0f; s_hand_ff_fade = 0.0f; s_hand_ff_bias = 0.0f;
  }
  s_hand_tau_cmd = h_tau;

  // Publish targets into the cache (for telemetry) and transmit to CAN3.
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    s_leg_a_cmd[i] = cmd_acc[i];
    if (s_lane_owned & (1u << i)) continue;   // FW 57 U2: lane_tick published the lane's command
    axes[i].target_pos_rev   = cmd_pos[i];
    axes[i].target_vel_rps   = cmd_vel[i];
    axes[i].target_torque_Nm = cmd_tor[i];
  }
  s_hand_a_cmd = hand_tx ? h_acc : 0.0f;   // FW 22: U2b's a_cmd (0 while the lane is idle/unseen)
  if (hand_tx) {
    // The hand target cache is also HAND_CMD_ECHO's source while STREAMED
    // (telemetry.cpp re-sources the echo from here — the bridge's own TX is
    // invisible to the CAN sniff under SRX_DIS). torque_ff is the FW 22 hand
    // acceleration feedforward h_tau (0 off the wire; ≡ 0 on a legacy session),
    // so HAND_CMD_ECHO carries the transmitted torque bytes too.
    hand_axis().target_pos_rev   = h_pos;
    hand_axis().target_vel_rps   = h_vel;
    hand_axis().target_torque_Nm = h_tau;
  }
  // The hand frame (stream OR drain) leaves through ONE encode site below —
  // the single-producer contract (tests/firmware/test_hand_single_master.py).
  bool  hand_emit = false;
  float hand_emit_pos = 0.0f, hand_emit_vel = 0.0f, hand_emit_tau = 0.0f;
  // Cold-start interlock: suppress the whole streamed leg TX while a
  // firmware homing/activate/deactivate move is driving the same ODrives (see the
  // interlock note above). The target cache was written for all legs regardless.
  uint8_t leg_tx_mask = 0;   // BUG-19: legs whose frame goes out THIS tick
  if (s_output_enabled && !coldstart) {
    for (uint8_t i = 0; i < NUM_LEGS; ++i) {
      // Present-axis gate: never stream a 500 Hz setpoint to a node
      // that isn't on the bus. No-op on the full robot (all six present); on the
      // single-leg bench rig this drops the 5 phantom frames/tick to absent
      // nodes 1-5. The target cache above is written for all legs regardless.
      // FW 57 U2: a lane-owned Leg is the lane's (lane_tick sent its frame this
      // tick and wrote its target cache); the stream never co-drives it.
      if ((s_lane_owned & (1u << i)) != 0u) continue;
      if (leg_present(i)) {
        // FW 57 I-FW-24: through the choke (TxCls::LEGS inside: latest-wins, deferral
        // counted, never retried). In-bound frames go out bit for bit; a frame past the
        // 9.25 rev/s backstop is clamped onto it and counted. The target cache above
        // keeps the stream's own (lead- and stroke-clamped) command, as at FW 56; the
        // hold-flush record carries what was actually SENT. A refusal (the reference
        // had to be a stale encoder) sends nothing and leaves no record.
        const LegTxOutcome o =
            leg_position_tx(i, cmd_pos[i], cmd_vel[i], cmd_tor[i], LegTxWho::STREAM, anchor[i], now_mono);
        if (o.sent) {
          s_leg_tx_pos[i] = o.pos; s_leg_tx_tor[i] = cmd_tor[i];   // BUG-19: the record the hold flush re-sends
          leg_tx_mask |= (uint8_t)(1u << i);
        }
      }
    }
    // ── The 7th frame — the hand lane's set_input_pos (FW 17) ─────────────────
    // Inside the SAME `s_output_enabled && !coldstart` gate as the legs, on the
    // same two counts the retired bench probe argued: safety (the cold-start
    // interlock exists because a firmware homing/activate/deactivate move
    // drives the same ODrives — axis 6 homes on that very machine — so a hand
    // frame outside the gate would be the one producer that ignores it) and
    // burst integrity (the 7-frame burst the bus was qualified on 2026-08-30 is
    // one co-resident burst per tick, one gate).
    //
    // encode_hand_setpoint (== encode_leg_setpoint(HAND_AXIS, …)) is the verified axis-6 path: wire
    // scales 100/100, NO sign flip (leg_sign is identity for axis 6), and
    // clip_position() bounds the value to [0, HAND_MOTOR_MAX_POSITION] as the
    // final backstop behind the clip already applied above. torque = h_tau at
    // HAND_TOR_SCALE (1000 counts/N m since FW 22). TxCls::LEGS — this IS the seventh interpolated
    // axis of the streaming burst, and TxCls::LEGS is now its ONLY class
    // (TxCls::HAND went with the hand_ops conduit at FW 21).
    //
    // ISR COST: identical to the flown bench probe's frame (one PRIMASK-guarded
    // u64 read + single-word float reads + one can_jugglebot_tx) plus the lane
    // math above — measured 2026-08-30 at ≤ 2 µs added jitter for the burst.
    // No FreeRTOS call anywhere, so leg_interp_init()'s above-syscall-ceiling
    // contract still holds.
    if (hand_tx && leg_present(HAND_AXIS)) {
      hand_emit = true; hand_emit_pos = h_pos; hand_emit_vel = h_vel; hand_emit_tau = h_tau;
      ++s_hand_sent;
      s_hand_tx_pos = h_pos; s_hand_tx_vel = h_vel; s_hand_tx_tau = h_tau;
    }
  }
  // ── FW 22 hand torque DRAIN ──────────────────────────────────────────────────
  // The hand ODrive runs with its CAN watchdog OFF and HOLDS its last
  // input_torque, so the instant the hand frame stops reaching the wire (output
  // disabled by the fault machine: E-STOP latch, guard DISABLED on disarm or
  // link loss, fb-stale; or the lane going idle) a nonzero feedforward would be
  // left applied indefinitely. Re-send the last frame with torque 0 for
  // HAND_TORQUE_DRAIN_TICKS ticks (repeats are idempotent; a DEFERRED frame is
  // still sent in order). pos is the last frame's, bit-identical; vel_ff is the
  // last frame's on a lane-idle drain and 0 on a suppress-edge drain (BUG-105,
  // FW 49, below), so this removes feedforward and commands nothing new. Only when that last tau != 0,
  // so a legacy (tau ≡ 0) session keeps FW 21's TX pattern, except for the one
  // BUG-105 hold frame (vel_ff 0, tau 0) on a suppress edge. Never during
  // a cold-start move (those own the ODrives in their own input mode; they are
  // refused while mpc_active, so this is belt and braces); a dead bus refuses the
  // frame inside can_jugglebot_tx's presence gate.
  // ── BUG-19 hold flush (FW 35) — see s_hold_flush_ok. Legs: the last frame,
  // vel_ff 0, torque_ff kept, on a MOTOR_FB_STALE suppress edge ONLY.
  // ── BUG-105 (FW 49): the Hand flushes on EVERY suppress edge. Hand: the
  // record's vel_ff is zeroed, so the drain below (tau != 0) carries the hold;
  // on a tau == 0 session one hold frame goes out here through the single hand
  // encode site. Keyed off `!out_en`, never off the lane going idle: a lane gap
  // with output still enabled must not put a vel_ff = 0 frame on the wire
  // mid-stroke. Never during a cold-start move; nothing without a record
  // (s_hand_tx_prev false: boot, disarmed bridge, the FW 34 arm shut).
  const bool hold_flush = !out_en && s_hold_flush_ok && !coldstart;
  const bool hand_flush = !out_en && !coldstart;   // BUG-105: every suppress reason
  bool flushed = false;
  if (hold_flush && s_leg_tx_mask_prev != 0u) {
    for (uint8_t i = 0; i < NUM_LEGS; ++i)
      if ((s_leg_tx_mask_prev & (1u << i)) && !(s_lane_owned & (1u << i)) && leg_present(i))
        // FW 57: through the choke; the last frame sent, so inside the bound by rule 1.
        leg_position_tx(i, s_leg_tx_pos[i], 0.0f, s_leg_tx_tor[i], LegTxWho::STREAM, anchor[i], now_mono);
    flushed = true;
  }
  s_leg_tx_mask_prev = leg_tx_mask;
  if (!hand_wire && s_hand_tx_prev && hand_flush) {
    s_hand_tx_vel = 0.0f;
    if (s_hand_tx_tau == 0.0f && leg_present(HAND_AXIS)) {
      hand_emit = true; hand_emit_pos = s_hand_tx_pos; hand_emit_vel = 0.0f; hand_emit_tau = 0.0f;
    }
    flushed = true;
  }
  if (flushed) ++s_hold_flush_edges;
  if (hand_wire) {
    s_hand_drain_left = 0;
  } else {
    if (s_hand_tx_prev && s_hand_tx_tau != 0.0f) s_hand_drain_left = HAND_TORQUE_DRAIN_TICKS;
    if (s_hand_drain_left != 0u) {
      if (coldstart) {
        s_hand_drain_left = 0;
      } else {
        if (leg_present(HAND_AXIS)) {
          hand_emit = true; hand_emit_pos = s_hand_tx_pos; hand_emit_vel = s_hand_tx_vel; hand_emit_tau = 0.0f;
          ++s_hand_drain_frames;
        }
        --s_hand_drain_left;
      }
    }
  }
  s_hand_tx_prev = hand_wire;
  if (hand_emit)   // TxCls::LEGS — the 7th interpolated axis of the burst (stream) or its tau=0 drain
    can_jugglebot_tx(ODrive::encode_hand_setpoint(hand_emit_pos, hand_emit_vel, hand_emit_tau), TxCls::LEGS);
}

// Reset every interpolator file-static to its power-on value. Two callers:
//   (a) the native test harness, to isolate interp statics between cases (the
//       fault-machine test binary links leg_interp.o and must reset it too);
//   (b) on-target re-arm, to return the interp to a known state before a fresh
//       cold-start (analogous to fault_machine_init()).
// Call only when the interp is quiescent (output disabled / not mid-tick) — it is
// NOT ISR-safe (it races the 500 Hz interp_isr's reads/writes of these statics).
void interp_reset() {
  for (uint8_t i = 0; i < NUM_AXES; ++i) {
    s_base_pos[i] = s_base_vel[i] = s_base_accel[i] = s_base_torque[i] = 0.0f;
    s_jerk[i] = s_next_pos[i] = s_next2_pos[i] = 0.0f;
    s_v1[i] = 0.0f;
    s_recover_pos[i] = 0.0f;
    if (i < NUM_LEGS) {
      s_prev_accel[i] = 0.0f;   // leg-only arrays (the hand keeps scalar history below)
      s_lane_pos[i] = s_lane_vel[i] = s_lane_goal[i] = s_lane_acc[i] = 0.0f;   // FW 57 U2 lane
      s_lane_req_goal[i] = s_lane_req_acc[i] = 0.0f; s_lane_start_refused[i] = 0;
    }
  }
  s_has_next = s_has_next2 = s_has_v1 = false;
  s_hand_active = false;
  s_hand_has_next = s_hand_has_next2 = s_hand_has_v1 = false;
  s_hand_ts_us = 0;
  s_hand_prev_accel = 0.0f;
  s_hand_have_prev_accel = false;
  s_hand_prev_recv_us = 0;
  s_hand_sent = 0;
  s_hand_unseen_skips = 0;
  s_hand_stale_holds = 0;
  s_hand_lead_clamp_ticks = 0;
  s_hand_dev_over_ticks = 0;
  s_hand_dev_stale_skips = 0;   // FW 27 — zeroed with its sibling
  s_hand_dev_last = s_hand_dev_max = 0.0f;
  s_hand_dev_snap_cmd = s_hand_dev_snap_fb = 0.0f;
  s_hand_dev_trip_dev = s_hand_dev_trip_cmd = s_hand_dev_trip_fb = 0.0f;
  // The observe/arm switch returns to its power-on value like every other
  // static here — and since FW 21 (skill-stack R1, owner 2026-09-11) that value
  // is ARMED: with one master and no stroke-engine prelude an observing guard
  // is no guard, `hand7 observe` is a bench-diagnosis verb, and an arm edge
  // returns the switch to ARMED so a bench session can never leave the guard
  // off for the next one.
  s_hand_dev_guard_armed = true;
  s_base_ts_us = 0;
  s_have_latched = false;
  s_have_prev_accel = false;
  s_prev_recv_us = 0;
  s_stage = Staging{};
  s_pending = false;
  s_last_sp_seq = 0;
  s_have_sp_seq = false;
  s_last_setpoint_us = 0;
  s_output_enabled = false;
  s_hold_flush_ok = false;
  s_leg_tx_mask_prev = 0;
  for (uint8_t i = 0; i < NUM_LEGS; ++i) s_leg_tx_pos[i] = s_leg_tx_tor[i] = 0.0f;
  s_hold_flush_edges = 0;
  s_stow_active = false;
  s_stow_complete = false;
  s_lane_last_us = 0; s_lane_owned = 0; s_lane_at_goal = 0; s_lane_refused = 0;
  s_lane_req_mask = 0; s_lane_rel_mask = 0;
  s_lane_stop_mask = 0; s_lane_stop_sd = 0; s_lane_rest_req = 0; s_lane_rel_rest = 0;
  s_recover_slewing = false;
  s_output_enabled_prev = false;
  s_recover_speed = 0.0f;
  s_hand_recover_slewing = false;
  s_hand_recover_speed = 0.0f;
  s_deadline_misses = 0;
  s_max_jitter_us = 0;
  s_tick_count = 0;
  s_recover_slew_ticks = 0;
  s_extrap_ticks = 0;
  s_last_tick_us = 0;
  s_lead_clamp_mask = 0;
  s_torque_clamp_mask = 0;
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {   // FW 31 frame-age-aware anchor + census
    s_leg_anchor_ts[i] = 0; s_leg_cmd_ref[i] = 0.0f; s_leg_dr[i] = 0.0f;
    s_leg_lead_clamp_ticks[i] = 0; s_leg_stale_anchor_ticks[i] = 0;
    s_ltx_pos[i] = 0.0f; s_ltx_us[i] = 0; s_ltx_valid[i] = false;   // FW 57 I-FW-24 choke
    s_leg_slew_clamps[i] = 0; s_leg_slew_excess_max[i] = 0.0f; s_leg_tx_refused[i] = 0;
  }
  s_leg_lane_slew_clamps = 0;
  s_leg_lane_reanchors = 0;
  // FW 22 scheduled playback
  s_sq_n = 0;
  for (uint8_t gi = 0; gi < 2; ++gi) s_sg[gi] = SchedGroup{};
  s_sched_frames = 0; s_sched_demoted = 0; s_sched_future_drops = 0; s_sched_q_overflow = 0;
  s_sched_mode_xfers = 0;   // FW 50 (BUG-99 row 1)
  s_sched_held_offset = 0;  // FW 52 (BUG-99 D3)
  s_lg_valid[0] = s_lg_valid[1] = false;
  s_sp_seq_drops = 0; s_sp_no_hand = 0; s_sp_no_sched = 0;
  s_sched_expired = 0; s_sched_superseded = 0; s_sched_stale = 0; s_sched_stops = 0; s_sched_hand_c1_stops = 0;
  s_sched_stop_capped = 0; s_sched_refused = 0; s_sched_resumes = 0; s_sched_slew_rearms = 0;
  s_rx_age_max_us = INT32_MIN;
  s_rx_age_bucket[0] = s_rx_age_bucket[1] = s_rx_age_bucket[2] = s_rx_age_bucket[3] = 0;
  for (uint8_t gi = 0; gi < 2; ++gi) {   // FW 42 STOP record
    s_sr[gi] = InterpStopRecord{};
    s_sr_ring_head[gi] = 0; s_sr_ring_cnt[gi] = 0;
    s_sr_entry_mono[gi] = 0; s_sr_pending_next[gi] = false; s_sr_uplinked[gi] = true;
  }
  s_sr_seq = 0;
  s_ev_head = 0; s_ev_tail = 0; s_ev_overflow = 0; s_ev_seq = 0;   // FW 56 STOP_EVENT ring
  for (uint8_t gi = 0; gi < 2; ++gi) { s_ev_g_stops[gi] = 0; s_ev_g_refused[gi] = 0; s_ev_g_resumes[gi] = 0; }
  s_hand_a_cmd = 0.0f;
  s_hand_ff_ks = s_hand_ff_fade = s_hand_ff_bias = 0.0f;
  s_hand_tau_cmd = 0.0f; s_hand_tau_max_abs = 0.0f;
  s_hand_tau_clamp_pending = 0; s_hand_tau_clamp_ticks = 0; s_hand_tau_fade_ticks = 0;
  s_hand_tx_prev = false; s_hand_tx_pos = s_hand_tx_vel = s_hand_tx_tau = 0.0f;
  s_hand_drain_left = 0; s_hand_drain_frames = 0;
  for (uint8_t i = 0; i < NUM_LEGS; ++i) s_leg_a_cmd[i] = 0.0f;
}

void leg_interp_init() {
  // Begin the 500 Hz tick. priority(): lower value = more urgent on the Cortex-M7
  // NVIC (this core uses the top 4 of 8 priority bits → 16 levels, steps of 16).
  //
  // FreeRTOS enforces its syscall ceiling by raising BASEPRI to
  // configMAX_SYSCALL_INTERRUPT_PRIORITY inside every critical section. On this
  // stack that ceiling is 32 (0x20): configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY=2
  // in .pio/libdeps/teensy41/freertos-teensy/src/FreeRTOSConfig.h, shifted by
  // (8 - configPRIO_BITS)=(8-4)=4 → 2<<4 = 32. BASEPRI masks any interrupt whose
  // priority VALUE is >= BASEPRI, so the old priority(32) sat EXACTLY AT the ceiling
  // → it was MASKED by every RTOS critical section and inherited their jitter (the
  // opposite of the comment's claim). priority(16) (0x10) is one NVIC level BELOW the
  // 0x20 ceiling (16 < 32), so the interp ISR runs ABOVE the syscall ceiling and no
  // RTOS critical section can delay it.
  //
  // HARD INVARIANT (audited): because interp_isr runs above the syscall
  // ceiling, interp_isr AND EVERYTHING IT CALLS make ZERO FreeRTOS API calls — any
  // FreeRTOS call from above the ceiling is undefined behaviour. The full call tree
  // is FreeRTOS-free: micros64() (PRIMASK-guarded + Arduino micros()),
  // latch_from_staging() (pure float math + file-statics), can_jugglebot_tx()
  // (PRIMASK-guarded FlexCAN_T4::write mailbox register write, NOT a mutex),
  // homing_active()/activate_active()/deactivate_active()/leg_present() (single-word
  // reads via non-inline cross-TU calls under -O2/no-LTO — the call is the barrier),
  // and the ODrive encoders (pure). Keep it that way.
  s_timer.begin(interp_isr, INTERP_PERIOD_US);
  s_timer.priority(16);
}

uint64_t interp_last_setpoint_us() { return atomic_read_u64(&s_last_setpoint_us); }
// Torn-load guard is mandatory here: s_last_tick_us is written by interp_isr, and
// this accessor runs in TASK context (telemetry, on task_net). Without the mask the
// two 32-bit loads can straddle the ISR's store and produce a nonsense u64 — which
// in the phase stamp would look like a wild phase value, i.e. exactly the kind of
// artefact that would falsely refute the phase-quantisation model.
uint64_t interp_last_tick_us() { return atomic_read_u64(&s_last_tick_us); }
float interp_base_pos(uint8_t i) { return (i < NUM_AXES) ? s_base_pos[i] : 0.0f; }
bool  interp_have_latched() { return s_have_latched; }
// The hand deviation guard's DISARM edge (FW 21): `hand7 observe` lowers the
// guard for ONE armed session — the session it is typed before or during — and
// the true→false output-enable edge that ends that session returns the switch to
// its power-on value, ARMED. So a bench read can never leave the guard off for
// the next session, and no operator step is needed to restore it. TASK context
// (fault_machine), single volatile byte, same class as the console writes.
void interp_set_output_enabled(bool en, bool hold_flush) {
  s_hold_flush_ok = !en && hold_flush;   // BUG-19: FIRST, so the ISR never pairs a stale flag with the new gate
  if (!en && s_output_enabled) s_hand_dev_guard_armed = true;   // disarm edge re-arms
  s_output_enabled = en;
}
uint32_t interp_hold_flush_edges() { return s_hold_flush_edges; }
bool interp_output_enabled() { return s_output_enabled; }
uint32_t interp_deadline_misses() { return s_deadline_misses; }
uint32_t interp_max_jitter_us() { return s_max_jitter_us; }
void interp_reset_jitter() { s_max_jitter_us = 0; }
// Cumulative-since-boot occupancy census. No PRIMASK guard: each is a single
// naturally-aligned 32-bit word, so the load is atomic on Cortex-M7 (the u64
// interp_last_tick_us above is the case that genuinely needs the mask).
uint32_t interp_tick_count() { return s_tick_count; }
uint32_t interp_recover_slew_ticks() { return s_recover_slew_ticks; }
uint32_t interp_extrap_ticks() { return s_extrap_ticks; }
uint8_t interp_lead_clamp_mask() { return s_lead_clamp_mask; }
uint8_t interp_torque_clamp_mask() { return s_torque_clamp_mask; }
// FW 31 per-leg lead-clamp census (LegClampDiag 0x94). Single-word volatile reads of
// ISR-written u32s; out-of-range legs read 0 (an absent leg is 'n/a', never a fault).
uint32_t interp_leg_lead_clamp_ticks(uint8_t i)   { return (i < NUM_LEGS) ? s_leg_lead_clamp_ticks[i]   : 0u; }
uint32_t interp_leg_stale_anchor_ticks(uint8_t i) { return (i < NUM_LEGS) ? s_leg_stale_anchor_ticks[i] : 0u; }

void interp_begin_stow() {
  // PRIMASK-publish (mirror interp_on_setpoint's exemplar above). The 500 Hz
  // interp_isr runs ABOVE the FreeRTOS syscall ceiling (raised it to
  // priority(16)) and can preempt this fault-task write at ANY instruction, so the
  // flag pair is published as one step. FW 57 U2: nothing else is captured here;
  // the ISR's Stow client hands every present Leg to the lane on its next tick, and
  // the lane starts each from the drive's current target (the choke's last frame if
  // within LEG_TX_GAP_US, else the live encoder) at rest, as the old descent started
  // from the encoder with its speed ramped from zero.
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  s_stow_complete = false;
  s_stow_active = true;
  __set_PRIMASK(pm);
}
// Ends the descent: the lane releases every Leg it owns at the next tick (nothing
// more is sent; the drives hold the last Stow frame). The deferred Stow is the
// lane's only client until FW 57 U3, and it cannot co-run with a ladder.
void interp_end_stow() {
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  s_stow_active = false;
  // Every Leg is let go, except one a freeze (lane_stop, the CONFIRM timeout) has
  // claimed since its last ISR tick: that stop is the newer instruction and is kept,
  // whichever of the fault machine's two end-of-Stow calls comes after it.
  s_lane_req_mask = 0; s_lane_rest_req = 0;
  s_lane_rel_mask = (uint8_t)(((1u << NUM_LEGS) - 1u) & ~s_lane_stop_mask);
  __set_PRIMASK(pm);
}
bool interp_stow_active() { return s_stow_active; }
bool interp_stow_complete() { return s_stow_complete; }

// ── Hand-lane accessors (FW 17) — single-word atomic loads, census idiom ─────
bool     interp_hand_lane_active()      { return s_hand_active; }
uint32_t interp_hand_lead_clamp_ticks() { return s_hand_lead_clamp_ticks; }
uint32_t interp_hand_sent()             { return s_hand_sent; }
uint32_t interp_hand_unseen_skips()     { return s_hand_unseen_skips; }
uint32_t interp_hand_stale_holds()      { return s_hand_stale_holds; }
uint32_t interp_hand_dev_over_ticks()   { return s_hand_dev_over_ticks; }
uint32_t interp_hand_dev_stale_skips()  { return s_hand_dev_stale_skips; }   // FW 27
float    interp_hand_dev_last()         { return s_hand_dev_last; }
float    interp_hand_dev_max()          { return s_hand_dev_max; }
float    interp_hand_dev_snap_cmd()     { return s_hand_dev_snap_cmd; }
float    interp_hand_dev_snap_fb()      { return s_hand_dev_snap_fb; }
// Trip-dedicated snapshot (most recent EXCEED tick) — the fault machine's
// latch read; the boot-cumulative dev_max trio above stays the console's
// `hand7 observe` read (2026-09-02 fix).
float    interp_hand_dev_trip_dev()     { return s_hand_dev_trip_dev; }
float    interp_hand_dev_trip_cmd()     { return s_hand_dev_trip_cmd; }
float    interp_hand_dev_trip_fb()      { return s_hand_dev_trip_fb; }
bool     interp_hand_dev_guard_armed()  { return s_hand_dev_guard_armed; }
void     interp_set_hand_dev_guard_armed(bool armed) { s_hand_dev_guard_armed = armed; }

// ── hand7 console + 1 Hz status (task_diag) — the gpio_poll console idiom ────
// One status line shared by the handler and the 1 Hz step so a scrollback never
// carries two formats. Counters are BOOT-CUMULATIVE ([cantx] idiom): difference
// two reads across a block, never read an absolute as a block's value. This is
// the REQUIRED lead-duty read (lead=; non-zero during a throw ⇒ hard-abort the
// sitting) and the console's dev_max=/dev_over= deviation read (available in either guard state).
static const char* sched_phase_name(const SchedGroup& g) {
  if (!g.active) return "off";
  if (g.latched) return "HOLD-LATCHED";
  return (g.phase == SCHED_PLAY) ? "play" : ((g.phase == SCHED_STOP) ? "stop" : "hold");
}

static void hand7_print_status() {
  Serial.printf("[hand7] guard=%s lane=%s sent=%lu unseen=%lu"
                " stale=%lu lead=%lu dev_over=%lu dev_stale=%lu dev_last=%.4f dev_max=%.4f"
                " dev_cmd=%.4f dev_fb=%.4f"
                " sched=%s promo_dp=%.5f promo_dv=%.4f promo_da=%.3f promo_over=%lu"
                " stops=%lu refused=%lu expired=%lu demoted=%lu xfer=%lu held=%lu"
                " tau=%.4f tau_max=%.4f ks=%.3f fade=%.2f tclamp=%lu tfade=%lu drain=%lu"
                " pstep=%lu/%lu tref=%lu/%lu\n",
                s_hand_dev_guard_armed ? "ARMED" : "observe",
                s_hand_active ? "active" : "idle",
                (unsigned long)s_hand_sent,
                (unsigned long)s_hand_unseen_skips,
                (unsigned long)s_hand_stale_holds,
                (unsigned long)s_hand_lead_clamp_ticks,
                (unsigned long)s_hand_dev_over_ticks,
                (unsigned long)s_hand_dev_stale_skips,   // FW 27: exceeds skipped on a stale anchor
                (double)s_hand_dev_last,
                (double)s_hand_dev_max,
                (double)s_hand_dev_snap_cmd,
                (double)s_hand_dev_snap_fb,
                sched_phase_name(s_sg[SG_HAND]),
                (double)s_sg[SG_HAND].dp_max, (double)s_sg[SG_HAND].dv_max, (double)s_sg[SG_HAND].da_max,
                (unsigned long)s_sg[SG_HAND].promo_over,
                (unsigned long)s_sched_stops, (unsigned long)s_sched_refused,
                (unsigned long)s_sched_expired, (unsigned long)s_sched_demoted,
                (unsigned long)s_sched_mode_xfers,   // FW 50 (BUG-99 row 1)
                (unsigned long)s_sched_held_offset,  // FW 52 (BUG-99 D3)
                (double)s_hand_tau_cmd, (double)s_hand_tau_max_abs, (double)s_hand_ff_ks,
                (double)s_hand_ff_fade, (unsigned long)s_hand_tau_clamp_ticks,
                (unsigned long)s_hand_tau_fade_ticks, (unsigned long)s_hand_drain_frames,
                // FW 56, hand/legs: F2 steps accepted in the committed region; I-FW-20 tentative refusals
                (unsigned long)s_sg[SG_HAND].promo_step, (unsigned long)s_sg[SG_LEGS].promo_step,
                (unsigned long)s_sg[SG_HAND].tent_refused, (unsigned long)s_sg[SG_LEGS].tent_refused);
}

// Zero every counter and residual the [hand7] line prints, so a stage can be
// read as an absolute instead of a difference — without the Teensy reboot that
// was the only alternative before FW 18. DELIBERATELY NOT reset: the observe/arm
// switch (a reset must never arm or disarm the guard),
// s_hand_active and the lane's knot state (resetting those would be a control
// action dressed up as a diagnostic one). Plain volatile writes from task
// context, like the console's existing arm/observe writes: each is a single
// word, the 500 Hz ISR is the only other writer, and the worst case is losing or
// keeping one tick's increment across the reset instant — which is exactly the
// precision a counter-zeroing verb has anyway.
void interp_hand_counters_reset() {
  s_hand_sent             = 0;
  s_hand_unseen_skips     = 0;
  s_hand_stale_holds      = 0;
  s_hand_lead_clamp_ticks = 0;
  s_hand_dev_over_ticks   = 0;
  s_hand_dev_stale_skips  = 0;   // FW 27 — printed on [hand7], so `hand7 reset` zeroes it
  s_hand_dev_last         = 0.0f;
  s_hand_dev_max          = 0.0f;
  s_hand_dev_snap_cmd     = 0.0f;
  s_hand_dev_snap_fb      = 0.0f;
  s_hand_dev_trip_dev     = 0.0f;
  s_hand_dev_trip_cmd     = 0.0f;
  s_hand_dev_trip_fb      = 0.0f;
  // FW 22: the scheduled-playback fields the [hand7] line prints.
  s_sg[SG_HAND].dp_max = 0.0f; s_sg[SG_HAND].dv_max = 0.0f; s_sg[SG_HAND].da_max = 0.0f;
  s_sg[SG_HAND].promo_over = 0;
  for (uint8_t gi = 0; gi < 2; ++gi) { s_sg[gi].promo_step = 0; s_sg[gi].tent_refused = 0; }   // FW 56: printed on [hand7]
  s_sched_stops = 0; s_sched_hand_c1_stops = 0; s_sched_refused = 0; s_sched_expired = 0; s_sched_demoted = 0;
  s_sched_mode_xfers = 0;   // FW 50: printed on [hand7], so `hand7 reset` zeroes it
  s_sched_held_offset = 0;  // FW 52: printed on [hand7] too
  s_hand_tau_max_abs = 0.0f; s_hand_tau_clamp_ticks = 0; s_hand_tau_fade_ticks = 0; s_hand_drain_frames = 0;
  // Re-baseline the fault task's own copy of this counter ATOMICALLY with the
  // zeroing above, so a reset can never open a one-poll masking window where
  // genuine post-reset exceed ticks read as "not yet past the old baseline"
  // (fault_machine.cpp's s_hand_dev_over_prev, `>` comparison — see its
  // comment for the mechanism).
  fault_hand_dev_prev_reset();
}

bool interp_hand7_console(const char* line) {
  if (line == nullptr || strncmp(line, "hand7", 5) != 0) return false;
  const char* arg = line + 5;
  while (*arg == ' ') ++arg;
  if      (strcmp(arg, "arm")     == 0) s_hand_dev_guard_armed = true;   // back to the power-on value step
  else if (strcmp(arg, "observe") == 0) s_hand_dev_guard_armed = false;
  else if (strcmp(arg, "reset")   == 0) interp_hand_counters_reset();    // counters only — never the arm state
  else if (*arg != '\0')                return false;   // not this command after all
  hand7_print_status();
  return true;
}

void interp_hand7_diag_step() { hand7_print_status(); }

// ── FW 22 scheduled-playback accessors (single-word loads; task context) ─────
uint8_t  interp_sched_phase(uint8_t g) {
  if (g > 1 || !s_sg[g].active) return 0;
  return (uint8_t)(s_sg[g].phase + 1u);
}
bool     interp_sched_hold_latched() { return s_sg[SG_LEGS].latched || s_sg[SG_HAND].latched; }
void     interp_sched_promo_max(uint8_t g, float* dp, float* dv, float* da) {
  const uint8_t k = (g > 1) ? 1 : g;
  if (dp) *dp = s_sg[k].dp_max;
  if (dv) *dv = s_sg[k].dv_max;
  if (da) *da = s_sg[k].da_max;
}
uint32_t interp_sched_promo_over(uint8_t g) { return s_sg[(g > 1) ? 1 : g].promo_over; }
uint32_t interp_sched_promo_step(uint8_t g) { return s_sg[(g > 1) ? 1 : g].promo_step; }
uint32_t interp_sched_tent_refused(uint8_t g) { return s_sg[(g > 1) ? 1 : g].tent_refused; }
uint32_t interp_sched_frames()   { return s_sched_frames; }
uint32_t interp_sp_seq_drops()   { return s_sp_seq_drops; }
uint32_t interp_sp_no_hand()     { return s_sp_no_hand; }
uint32_t interp_sp_no_sched()    { return s_sp_no_sched; }
uint32_t interp_sched_demoted()  { return s_sched_demoted; }
uint32_t interp_sched_expired()  { return s_sched_expired; }
uint32_t interp_sched_stops()    { return s_sched_stops; }
uint32_t interp_sched_hand_c1_stops() { return s_sched_hand_c1_stops; }
uint32_t interp_sched_refused()  { return s_sched_refused; }
uint32_t interp_sched_superseded()   { return s_sched_superseded; }
uint32_t interp_sched_stale()        { return s_sched_stale; }
uint32_t interp_sched_future_drops() { return s_sched_future_drops; }
uint32_t interp_sched_q_overflow()   { return s_sched_q_overflow; }
uint32_t interp_sched_mode_xfers()   { return s_sched_mode_xfers; }
uint32_t interp_sched_held_offset()  { return s_sched_held_offset; }
void interp_stop_record_take(uint8_t group, InterpStopRecord* out) {
  const uint8_t gi = group ? SG_HAND : SG_LEGS;
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  *out = s_sr[gi];
  if (s_sr[gi].seq != 0) s_sr_uplinked[gi] = true;
  __set_PRIMASK(pm);
}
// FW 56 (U5): the consumer half of the STOP_EVENT ring (see ev_emit). Net task.
bool interp_stop_event_pop(JbUdp::StopEventPayload* out) {
  const uint32_t t = s_ev_tail;
  if (t == s_ev_head) return false;
  std::atomic_signal_fence(std::memory_order_seq_cst);   // head before the slot
  const StopEvRec& r = s_ev_ring[t % STOP_EV_RING];
  JbUdp::StopEventPayload p;
  memset(&p, 0, sizeof(p));
  p.ev_seq = r.seq; p.group = r.group; p.kind = r.kind; p.flags = r.flags; p.repeat = 0;
  p.entry_wall_us = (uint64_t)(r.entry_mono + r.wall_off);
  p.entry_mono_us = (uint64_t)r.entry_mono;
  p.isr_mono_us   = (uint64_t)r.isr_mono;
  p.stop_d_s = r.D;
  p.play_t_start_wall_us       = (r.flags & JbUdp::StopEventFlags::PLAY_VALID)  ? (uint64_t)(r.play_t_start + r.wall_off) : 0;
  p.edge_frame_t_start_wall_us = (r.flags & JbUdp::StopEventFlags::FRAME_VALID) ? (uint64_t)(r.frame_t_start + r.wall_off) : 0;
  for (uint8_t i = 0; i < NUM_AXES; ++i) { p.entry_p[i] = r.ep[i]; p.entry_v[i] = r.ev[i]; p.entry_a[i] = r.ea[i]; p.final_p[i] = r.fp[i]; }
  p.sched_stops = r.stops; p.sched_hand_c1_stops = r.c1_stops; p.sched_refused = r.refused;
  p.g_stops = r.g_stops; p.g_refused = r.g_refused; p.g_resumes = r.g_resumes; p.g_tent_refused = r.g_tent;
  p.ev_overflow = s_ev_overflow;
  std::atomic_signal_fence(std::memory_order_seq_cst);   // the copy before the release
  s_ev_tail = t + 1;
  *out = p;
  return true;
}
uint32_t interp_stop_event_overflow() { return s_ev_overflow; }
void interp_sched_rx_age_take(int32_t* max_us, uint16_t* buckets4) {
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  const int32_t m = s_rx_age_max_us;
  uint16_t b[4] = { s_rx_age_bucket[0], s_rx_age_bucket[1], s_rx_age_bucket[2], s_rx_age_bucket[3] };
  s_rx_age_max_us = INT32_MIN;
  s_rx_age_bucket[0] = s_rx_age_bucket[1] = s_rx_age_bucket[2] = s_rx_age_bucket[3] = 0;
  __set_PRIMASK(pm);
  if (max_us) *max_us = m;
  if (buckets4) for (uint8_t i = 0; i < 4; ++i) buckets4[i] = b[i];
}
float    interp_hand_a_cmd()     { return s_hand_a_cmd; }
float    interp_leg_a_cmd(uint8_t i) { return (i < NUM_LEGS) ? s_leg_a_cmd[i] : 0.0f; }
float    interp_hand_ff_gain_target() { return s_sg[SG_HAND].active ? s_sg[SG_HAND].hand_ff_gain : 0.0f; }

// ── FW 22 hand torque feedforward accessors (U2b) ────────────────────────────
float    interp_hand_tau_cmd()        { return s_hand_tau_cmd; }
float    interp_hand_ff_ks()          { return s_hand_ff_ks; }
float    interp_hand_ff_fade()        { return s_hand_ff_fade; }
uint32_t interp_hand_tau_clamp_ticks(){ return s_hand_tau_clamp_ticks; }
uint32_t interp_hand_drain_frames()   { return s_hand_drain_frames; }
// Read-and-clear under PRIMASK: the ISR can set the flag between a plain read
// and the clear, and that saturation would never reach a heartbeat.
bool     interp_hand_torque_clamp_take() {
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  const bool v = (s_hand_tau_clamp_pending != 0u);
  s_hand_tau_clamp_pending = 0;
  __set_PRIMASK(pm);
  return v;
}

}  // namespace CanBridge
