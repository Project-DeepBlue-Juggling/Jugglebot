#pragma once
// =============================================================================
//  leg_interp.h — 500 Hz Hermite/Taylor interpolator (port of motor_guard)
// =============================================================================
//  Port of motor_guard.py:894-1048 — the Hermite → Taylor → velocity-decay
//  ladder + lead-clamp + stroke-clamp. The math mirrors, line-for-line, the
//  validated Python reference
//    tools/probes/teensy_link_profiling/hermite_xref/teensy_interp.py
//  which the xref harness proves matches the real motor_guard to 0.0 rev in
//  float64 across all three modes + clamps over recorded data. On the Teensy
//  the math runs in float32 (single-precision FPU) — the only expected residual
//  is float32-vs-float64 rounding, a bench-validation item.
//
//  Runs in a 500 Hz IntervalTimer ISR at a hardware priority ABOVE the FreeRTOS
//  syscall ceiling, so nothing the RTOS does can preempt it (the entire point of
//  moving off Linux). The ISR therefore makes NO
//  FreeRTOS calls; the setpoint hand-off uses a plain volatile pending flag.
// =============================================================================

#include <cstdint>
#include "canbridge_config.h"   // NUM_LEGS/NUM_AXES + the hand-lane guard constants
#include "udp_protocol.h"      // JbUdp::StopEventPayload (FW 56 (the stall work, formerly called FW 54) STOP_EVENT ring)
                                // (can_buses.h pulls the same header for BUS_PARTNER_STALENESS_US)
#include "can_buses.h"          // TxResult (leg_position_tx, FW 57)

namespace CanBridge {

void leg_interp_init();   // start the 500 Hz IntervalTimer

// Reset every interpolator file-static to its power-on value. For (a) the native
// test harness (isolate interp statics between cases) and (b) on-target re-arm.
// NOT ISR-safe — call only when the interp is quiescent (output disabled).
void interp_reset();

// udp_link setpoint handler (runs in the net task): stages the new waypoints.
void interp_on_setpoint(uint16_t seq, const uint8_t* payload, uint16_t len);

// Wall-clock (us) of the last setpoint received — for the staleness watchdog.
uint64_t interp_last_setpoint_us();

// Monotonic (us) of the most recent 500 Hz interp tick. Torn-load-guarded, so it is
// safe to call from a FreeRTOS task even though the ISR is the only writer.
// Diagnostic use: `micros64() - interp_last_tick_us()` is the caller's PHASE within
// the 2 ms interp cycle. It also age-corrects the HAND_CMD_ECHO wall stamp
// (telemetry.cpp) so the stamp dates the SAMPLE, not the emit. Returns 0 until
// the first tick (and after interp_reset()), so a stamp taken before the interp is
// running is meaningless, not merely large.
uint64_t interp_last_tick_us();

// Latched interpolation base (= the incoming setpoint command u0) for axis i
// (legs 0-5 + the hand lane at 6), and whether any setpoint has been latched —
// used by the fault machine's max-deviation E-STOP (motor_guard.py:539-551,
// incoming-command vs encoder) and the [guard] diag line.
float interp_base_pos(uint8_t i);
bool  interp_have_latched();

// Enable/disable command output (the fault state machine / guard-mode gate).
// When false the ISR computes but does not transmit to CAN3.
// hold_flush (BUG-19, FW 35): true ONLY when the disable is a MOTOR_FB_STALE
// suppression and nothing else (no E-STOP latch, fatal, bus-down, guard
// DISABLED or FW 34 arm shut). On the first suppressed tick the ISR then
// re-sends each lane's last transmitted frame once with vel_ff = 0 (same
// input_pos, legs keep torque_ff) so the ODrive holds AT the last command
// instead of input_pos + vel_ff/pos_gain. Ignored when en is true.
// Since FW 49 (BUG-105) this flag scopes the LEGS' flush only: the Hand's
// vel_ff is zeroed on EVERY suppress edge (any en == false), whatever hold_flush says.
void interp_set_output_enabled(bool en, bool hold_flush = false);
// Census: suppress edges on which the hold flush put a frame out (any lane;
// Hand-only edges on a non-fb-stale suppress count since FW 49).
uint32_t interp_hold_flush_edges();
bool interp_output_enabled();

// Profiling counters.
uint32_t interp_deadline_misses();
uint32_t interp_max_jitter_us();
void     interp_reset_jitter();

// ── 500 Hz ladder occupancy census (FW 11 → CLOCK_DIAG 0x8F) ─────────────────
// CUMULATIVE SINCE BOOT — the caller differences two consecutive reads to get a
// window count, exactly as profiling.cpp does with the CAN frame counters. There
// is deliberately NO reset entry point: a read-then-clear at the emit site would
// silently drop any ISR increment that landed between the two, and at 500 Hz that
// loss is indistinguishable from a real change in occupancy. u32 wrap (~99 days)
// is harmless because unsigned subtraction is wrap-correct.
//   interp_tick_count()        — EVERY ISR entry, including early returns (stow,
//                                pre-first-latch). The duty-cycle denominator and
//                                a tick-census cross-check of interp_deadline_misses.
//   interp_recover_slew_ticks()— ticks where the re-enable recovery ramp actually
//                                OVERRODE the streamed command (not merely armed).
//   interp_extrap_ticks()      — ticks that took the Mode-2 cubic-Taylor branch,
//                                i.e. ran open-loop with no u1 knot available.
uint32_t interp_tick_count();
uint32_t interp_recover_slew_ticks();
uint32_t interp_extrap_ticks();

// Per-axis lead-clamp-engaged bitmask from the most recent computed 500 Hz tick
// (bits 0-5 = legs, bit 6 = the hand lane since FW 17). Diagnostic telemetry
// (surfaced on HeartbeatT2J) for the 2026-07-10 stutter/lead diagnosis and the
// FW 17 hand lead-duty read.
uint8_t  interp_lead_clamp_mask();

// ── FW 31 per-leg lead-clamp census (LegClampDiag 0x94, 1 Hz from task_telem) ───
// CUMULATIVE SINCE BOOT, the same contract as the occupancy census above: the
// consumer differences two reads, there is no reset entry point (a read-then-clear
// at the emit site would swallow ISR increments). plans/archived/leg-lead-clamp-age-
// aware.md P1.
//   interp_leg_lead_clamp_ticks(i)   — ticks on which leg i's lead clamp engaged AND
//                                      the command reached the wire (out_en &&
//                                      !coldstart, the FW 18 hand-lane gate).
//   interp_leg_stale_anchor_ticks(i) — ticks on which leg i's encoder anchor age
//                                      exceeded LEG_ANCHOR_STALE_US (30 ms); NOT
//                                      gated — a frame gap is a fact about the bus.
//                                      A never-seen axis (pos_timestamp_us == 0)
//                                      counts nothing.
// Read together: stale ticks WITHOUT clamp ticks is the frame-age-aware anchor
// coasting through a gap (the design working); both advancing is the residue.
uint32_t interp_leg_lead_clamp_ticks(uint8_t i);
uint32_t interp_leg_stale_anchor_ticks(uint8_t i);

// ── I-FW-24: the Leg position choke (FW 57 U1) ───────────────────────────────
// leg_position_tx() is the ONE place a Leg Set_Input_Pos is encoded (lint:
// tests/firmware/test_leg_position_choke_lint.py). It bounds the frame against
// the last one sent to that Leg (canbridge_config.h LEG_STREAM_SLEW_RPS /
// LEG_LANE_SLEW_RPS, LEG_TX_GAP_US), clamps a frame past the bound onto it and
// counts it, and refuses (sends nothing, counts) only when it must measure from
// the encoder and the encoder is stale. `anchor` is the caller's clamp anchor for
// this Leg (the ISR's leg_clamp_anchor() value for the tick; a task-context caller
// passes the encoder estimate); `now_us` is micros64(). The outcome carries the
// values actually encoded. Per-Leg state is ISR-owned: a task-context
// caller (FW 57 U3's lane seed) must call it with PRIMASK held.
enum class LegTxWho : uint8_t { STREAM = 0, LANE = 1 };
struct LegTxOutcome {
  TxResult r;      // the send's result; FAILED when refused (sent == false) or not a Leg
  bool     sent;   // a frame was handed to can_jugglebot_tx
  bool     clamped;// it was moved onto the bound (counted)
  float    pos;    // what was encoded (Jugglebot convention, clipped), when sent
  float    vel;
};
LegTxOutcome leg_position_tx(uint8_t i, float p, float v, float tor, LegTxWho who,
                             float anchor, uint64_t now_us);
// Forget leg i's last-sent record: its next frame is measured from the encoder.
// For a reference change the choke cannot see (a state change, SET_ABSOLUTE_POSITION,
// Homing end). Same PRIMASK rule as leg_position_tx from task context.
void leg_position_tx_invalidate(uint8_t i);
// Census (cumulative since boot, ISR-written, task-read; the counter idiom above):
//   interp_leg_slew_clamps(i)      : frames clamped onto the bound (any writer)
//   interp_leg_slew_excess_max(i)  : the largest |overshoot past the bound| (rev)
//   interp_leg_tx_refused(i)       : frames not sent: encoder stale or non-finite
//                                    while the reference had to be the encoder
//   interp_leg_lane_slew_clamps()  : clamps of LegTxWho::LANE frames, all Legs (a
//                                    lane clamp is a firmware bug by construction;
//                                    FW 57 U5 posts it as LADDER_EVENT SLEW_CLAMP)
uint32_t interp_leg_slew_clamps(uint8_t i);
float    interp_leg_slew_excess_max(uint8_t i);
uint32_t interp_leg_tx_refused(uint8_t i);
uint32_t interp_leg_lane_slew_clamps();
uint32_t interp_leg_lane_reanchors();         // audit note 7: lane frames clamped by the gap rule (encoder reference)

// Per-leg torque_ff-ingest-clamp bitmask from the most recent ACCEPTED setpoint
// frame (bit i = leg i; set when |torque_ff[i]| was clamped to
// Dynamics::TORQUE_FF_FIRMWARE_CLAMP_WIRE_NM at UDP ingest). Diagnostic telemetry
// (surfaced on HeartbeatT2J flags bits 8-13, mirroring interp_lead_clamp_mask).
uint8_t  interp_torque_clamp_mask();

// ── The Leg lane (FW 57 U2): bridge-generated Leg ramps ──────────────────────
// Per Leg, the 500 Hz ISR moves a commanded position toward a goal: speed toward
// the goal rises at the goal's acceleration to LEG_LANE_SLEW_RPS (2.5 rev/s) and
// falls at LANE_DEC_RPS2 (30 rev/s^2) so the Leg arrives at rest; a goal behind
// the Leg, or a goal changed mid-move, is reached by braking at LANE_DEC_RPS2
// first (no step, no reversal faster than the brake). Every frame leaves through
// the choke as LegTxWho::LANE (bound 0.005 rev per tick), velocity feedforward =
// the lane's speed, torque feedforward 0, TxCls::LEGS. A lane-owned Leg is never
// sent a stream frame (nor a hold flush); at release the drive holds the last lane
// frame, as it holds the last stream frame today.
// Task context (the ladders, from FW 57 U3): every call below takes PRIMASK
// itself; goals land in a mailbox the ISR reads at the top of its next tick.
//   lane_goal(mask, goal, acc): each Leg in `mask` gets goal[i] (rev, Jugglebot
//     convention) reached with acceleration acc_rps2. A Leg not yet owned is taken
//     at the next tick, starting AT REST from the last frame the choke sent it (if
//     within LEG_TX_GAP_US) or else from its encoder; if that encoder is stale
//     (older than MOTOR_FB_STALENESS_US) or non-finite the Leg is NOT taken: its
//     bit is set in lane_refused_mask() and interp_lane_start_refused(i) counts. A
//     Leg already owned keeps its position and speed and turns toward the new goal.
//     All Legs of one call start on the same tick.
//   lane_release(mask): ownership ends at the next tick; nothing more is sent.
//   lane_at_goal_mask(): owned Legs whose lane sits on its goal at rest.
void lane_goal(uint8_t mask, const float goal[NUM_LEGS], float acc_rps2);
void lane_release(uint8_t mask);
// FW 57 U3 (task context, PRIMASK taken inside, mailbox like lane_goal):
//   lane_release_at_rest(mask): ownership ends on the tick each Leg's lane lands on
//     its goal at rest (at once if it is there); a pending goal or stop is finished
//     first, so a ladder end never cuts a ramp mid-move. Every ladder end that leaves
//     a Leg energised uses it; lane_release (immediate) is for Legs IDLEd or a dead bus.
//   lane_stop(i, lo, hi, stopping_distance): the freeze (leg_freeze_tx). The Leg is
//     braked at LANE_DEC_RPS2 onto its stopping point (or, without the stopping
//     distance, moved to its measured position), clamped to [lo, hi], and released
//     there at rest. A Leg the lane does not own is taken from its record or encoder
//     with its measured speed (capped at 2.5 rev/s). Returns false only on a bad Leg
//     index or a non-finite segment (the ISR's refusals show in lane_refused_mask).
//   lane_seed(i): one frame at Leg i's encoder through the choke, NOW, from task
//     context, after forgetting the choke's record: the ladder SETUP's seed, queued
//     ahead of the mode and CLOSED_LOOP frames. Clipped to the wire's range by the
//     choke. Refused (outcome.sent false, counted) on a stale encoder.
void lane_release_at_rest(uint8_t mask);
bool lane_stop(uint8_t i, float seg_lo, float seg_hi, bool stopping_distance);
LegTxOutcome lane_seed(uint8_t i);
uint8_t lane_owned_mask();
uint8_t lane_at_goal_mask();
uint8_t lane_refused_mask();            // Legs whose latest start was refused (cleared by a new goal)
float   lane_pos(uint8_t i);            // the lane's commanded position / speed (telemetry, tests)
float   lane_vel(uint8_t i);
uint32_t interp_lane_start_refused(uint8_t i);   // census: refused starts (stale encoder)

// ── Deferred-stow profiled descent (driven by the fault machine) ──────────────
// When stow is active the 500 Hz ISR ignores the MPC ladder and moves every
// present Leg to the off pose (0.0 rev) on the Leg lane (FW 57 U2): accelerate at
// STOW_ACCEL_RPS2 (10), cruise at 2.5 rev/s, brake at LANE_DEC_RPS2 (30), so the
// descent now ends at rest instead of stepping from 2.5 rev/s to 0. A Leg whose
// encoder is stale at the start is retried every tick (the Stow cannot complete
// without it). This is the Teensy analog of can_node's
// _gently_move_to_setpoint(0.0, deactivating=True).
void interp_begin_stow();    // start the descent (the lane takes each present Leg from where it is)
void interp_end_stow();      // stop the descent (back to MPC ladder / hold)
bool interp_stow_active();
bool interp_stow_complete();  // true once every present Leg's lane sits on the off pose at rest

// ── Hand lane (axis 6) — unified-7dof FW 17 ──────────────────────────────────
// The 7th interpolated channel, and the ONLY hand master since FW 21. Active
// while a latched setpoint carried HAS_HAND; inert otherwise.
// Counters are CUMULATIVE SINCE BOOT (the interp census idiom above — the
// consumer differences two reads; interp_reset() zeroes them with the rest).

// True iff the hand lane holds latched state (a HAS_HAND frame was accepted
// while STREAMED). The fault task gates its hand-deviation read on this.
bool interp_hand_lane_active();

// Ticks whose transmitted hand command engaged the MAX_LEAD_HAND_REV clamp —
// THE REQUIRED lead-duty counter (Phase 0 Decision 4): non-zero duty during a
// throw is a hard-abort-the-sitting signal (FW 14 clamp-duty-0 precedent).
// Live per-tick engagement also rides interp_lead_clamp_mask() bit 6.
uint32_t interp_hand_lead_clamp_ticks();

// 7th-frame TX census, carried over from the retired UNIFIED7_BENCH_BUILD
// probe because the real lane needs the same honesty: sent = hand frames
// actually transmitted; unseen_skips = ticks the lane was active but axis 6's
// encoder has NEVER been seen (commanding anything would be a guess — skip and
// say so, never silently); stale_holds = ticks whose lead-clamp anchor age was
// capped at MOTOR_FB_STALENESS_US because the axis-6 feedback went stale (the
// frame still transmits; the counter is what makes the gap visible).
uint32_t interp_hand_sent();
uint32_t interp_hand_unseen_skips();
uint32_t interp_hand_stale_holds();

// ── Hand deviation guard (MAX_DEVIATION_HAND_REV, ARMED at power-on) ────────
// The residual is computed EVERY 500 Hz tick while the lane is active:
//   dev = (raw interpolated hand command, pre-clamp) − (fb + fb_vel·age)
// (velocity-compensated both sides — Phase 0 Decision 4). The tick's verdict
// is a cumulative exceed-tick counter the 10 Hz fault task differences (race-
// free single-writer census — no read-then-clear); the max |residual| and the
// worst-tick snapshot are the bench `hand7 observe` read.
uint32_t interp_hand_dev_over_ticks();   // ticks with |dev| > MAX_DEVIATION_HAND_REV (fresh anchor only, FW 27)
// FW 27: exceed ticks NOT counted above because the raw encoder-anchor age was
// > HAND_DEV_FRESH_US — the extrapolated anchor's own error, not a deviation
// (canbridge_config.h). Same counter gate as dev_over; [hand7] dev_stale=.
uint32_t interp_hand_dev_stale_skips();
float    interp_hand_dev_last();         // most recent tick's residual (rev)
float    interp_hand_dev_max();          // max |residual| since boot/reset (signed value at the max)
float    interp_hand_dev_snap_cmd();     // raw command at the worst-residual tick
float    interp_hand_dev_snap_fb();      // age-extrapolated fb at that tick
// Trip-dedicated snapshot (2026-09-02 review fix): the residual trio at the
// most recent EXCEED tick (|dev| > MAX_DEVIATION_HAND_REV). The fault machine
// freezes THESE into an armed MAX_DEVIATION latch — never the boot-cumulative
// dev_max trio above, whose worst tick can predate the trip by a whole observe
// block and misattribute the excursion in /link_status and bags.
float    interp_hand_dev_trip_dev();     // residual at the most recent exceed tick
float    interp_hand_dev_trip_cmd();     // raw command at that tick
float    interp_hand_dev_trip_fb();      // age-extrapolated fb at that tick
// Observe→arm switch. Boots TRUE (ARMED) since FW 21 (skill-stack R1, owner
// 2026-09-11): with one hand master and no stroke-engine prelude an observing
// guard is no guard. `hand7 observe` lowers it for a bench read of the residual
// and `hand7 arm` puts it back early; otherwise the DISARM edge that ends the
// armed session (interp_set_output_enabled true→false) returns it to ARMED, so
// a bench read lasts one session and can never leave the guard off for the next.
// Runtime, not a build flag, so a bench read needs no reflash.
bool interp_hand_dev_guard_armed();
void interp_set_hand_dev_guard_armed(bool armed);

// Console handler + 1 Hz status line (task_diag), the gpio_poll idiom: owns the
// `hand7` prefix, prints its own status, returns false for anything else.
//   hand7            → status line only
//   hand7 arm        → arm the hand deviation E-STOP (second-sitting step)
//   hand7 observe    → back to observe-only (the boot default)
//   hand7 reset      → zero every [hand7] counter + residual, then print
//
// `hand7 reset` (FW 18) exists so a stage can be read as an ABSOLUTE — before it,
// the only way to zero these was a Teensy reboot, which also destroys the uptime
// state a sitting is often there to interrogate, so every reading had to be
// differenced across the stage by hand. It clears counters and observations
// ONLY: the observe/arm switch and the lane's knot state
// are untouched, so a reset can neither arm nor disarm the guard. The armed
// MAX_DEVIATION census tolerates it because the fault machine trips on a
// counter INCREASE, never on a change (fault_machine.cpp).
void interp_hand_counters_reset();
bool interp_hand7_console(const char* line);
void interp_hand7_diag_step();

// ── FW 22 scheduled (stamped) playback ────────────────────────────────────────
// Group index: 0 = legs (axes 0-5), 1 = hand (axis 6). Phase: 0 off, 1 play,
// 2 C2 stop, 3 hold. See leg_interp.cpp's scheduled-playback block.
uint8_t  interp_sched_phase(uint8_t group);
bool     interp_sched_hold_latched();            // either group refusing a discontinuous resume
void     interp_sched_promo_max(uint8_t group, float* dp, float* dv, float* da);   // session max
uint32_t interp_sched_promo_over(uint8_t group);
uint32_t interp_sched_promo_step(uint8_t group);     // FW 56 (F2): PLAY promotions accepted beyond the RESUME tolerances (cumulative; console only)
uint32_t interp_sched_tent_refused(uint8_t group);   // FW 56 (I-FW-20): tentative-region refusals (cumulative; subset of interp_sched_refused)
uint32_t interp_sched_frames();      // accepted as scheduled (cumulative)
uint32_t interp_sp_seq_drops();      // FW 40: setpoints dropped by the monotonic-seq guard (cumulative)
uint32_t interp_sp_no_hand();        // FW 40: setpoints parsed with HAS_HAND clear (cumulative)
uint32_t interp_sp_no_sched();       // FW 40: setpoints parsed with HAS_SCHED clear (cumulative)
uint32_t interp_sched_demoted();     // HAS_SCHED played as legacy
uint32_t interp_sched_expired();     // cover already over at promotion
uint32_t interp_sched_stops();       // cover exhaustions (C2 stop or FW 37 hand C1 stop)
uint32_t interp_sched_hand_c1_stops();   // FW 37 hand C1 stops (BUG-55), a subset of the above
uint32_t interp_sched_refused();     // discontinuous resumes refused while armed
uint32_t interp_sched_superseded();  // due frames beaten by a newer due frame in the same tick
uint32_t interp_sched_stale();       // frames older than the playing frame, not played
uint32_t interp_sched_future_drops(); // stamps out of range (beyond SCHED_MAX_FUTURE_US, or FW 50 beyond ±SCHED_STAMP_RANGE_US of the wall), dropped at receipt
uint32_t interp_sched_q_overflow();  // queue full, oldest stamp dropped
uint32_t interp_sched_held_offset(); // FW 52: HAS_SCHED frames mapped on the held offset after time_synced() fell (console only)
uint32_t interp_sched_mode_xfers();  // FW 50: scheduled <-> legacy lane transitions while output enabled (console only)
// FW 38 (BUG-58): read-and-reset the per-heartbeat-window frame-age census
// (rx_age = now − t_start at queue entry): window max (INT32_MIN = no stamped
// frame this window) and counts at ≤25 / ≤50 / ≤70 / >70 ms. Heartbeat task only.
void     interp_sched_rx_age_take(int32_t* max_us, uint16_t* buckets4);
// FW 42 (FEAT-46): the STOP record — why a scheduler cover ended. One slot per
// group (0 legs, 1 hand), overwritten by each STOP of that group; the net task
// fills the next-frame part when the group's next frame is queued. Relative
// times are int32 us, saturated: *_start_rel / *_arrive_rel / tb_rel against
// the STOP entry (micros64 domain), *_origin_rel = t_origin_us − entry_wall_us.
constexpr uint8_t STOP_REC_RING = 4;
constexpr uint8_t STOP_REC_HAND_C1    = 0x01;   // == JbUdp::StopRecordFlags::HAND_C1
constexpr uint8_t STOP_REC_NEXT_VALID = 0x02;   // == JbUdp::StopRecordFlags::NEXT_VALID
constexpr uint8_t STOP_REC_TB_VALID   = 0x04;   // == JbUdp::StopRecordFlags::TB_VALID
struct InterpStopRecord {
  uint32_t seq;            // 0 = no record since boot (one counter across both groups)
  uint32_t overwritten;    // records replaced before any take() saw them (cumulative)
  uint64_t entry_wall_us;  // the STOP entry mapped to the wall clock at the STOP
  int32_t  play_start_rel_us;
  int32_t  q_head_rel_us;  // INT32_MAX = nothing queued for the group
  int32_t  ring_origin_rel_us[STOP_REC_RING];   // newest first
  int32_t  ring_start_rel_us[STOP_REC_RING];
  int32_t  ring_arrive_rel_us[STOP_REC_RING];
  int32_t  next_origin_rel_us, next_start_rel_us, next_arrive_rel_us;
  int32_t  tb_rel_us, tb_delta_us;
  uint8_t  flags, ring_n, q_depth;
};
// Copy the group's latest record (PRIMASK) and mark it uplinked. Heartbeat task.
void interp_stop_record_take(uint8_t group, InterpStopRecord* out);
// FW 56 (U5, I-FW-22 proposed): the STOP_EVENT edge ring. The interp ISR
// captures each lane-group STOP / refusal / resume edge (with the stop curve
// evaluated at its duration); the net task pops the oldest one (false = none)
// as a complete StopEventPayload with repeat = 0, tx_mono_us = 0 and the link
// fields (dn_port*) zero, which the sender fills. Net task only.
bool     interp_stop_event_pop(JbUdp::StopEventPayload* out);
uint32_t interp_stop_event_overflow();   // edges dropped on a full ring (cumulative)
// a_cmd — the ANALYTIC acceleration (rev/s^2) of the hand curve the lane emitted
// on the last tick: span Hermite, C2 stop, recovery slew profile, 0 at hold /
// NaN backstop / lane idle. Written once per tick by the ISR (single float).
// The U2b torque path consumes it: tau = fade * sat(Ks * J * 2pi * a_cmd) + bias.
float    interp_hand_a_cmd();
float    interp_leg_a_cmd(uint8_t i);   // same, legs (scheduled mode only; 0 on legacy)
// K the hand lane targets: the promoted scheduled frame's hand_ff_gain, 0 when
// the hand plays a legacy frame or is idle (spec: legacy frames target 0).
float    interp_hand_ff_gain_target();
// FW 22 hand torque feedforward (U2b): tau on the wire this tick (N m, 0 off the
// wire), the slewed gain, the fade factor, cumulative saturated / drain counts,
// and the heartbeat bit-14 latch (read-and-clear, task context).
float    interp_hand_tau_cmd();
float    interp_hand_ff_ks();
float    interp_hand_ff_fade();
uint32_t interp_hand_tau_clamp_ticks();
uint32_t interp_hand_drain_frames();
bool     interp_hand_torque_clamp_take();

}  // namespace CanBridge
