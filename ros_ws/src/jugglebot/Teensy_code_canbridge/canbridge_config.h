#pragma once
// =============================================================================
//  canbridge_config.h — firmware-wide configuration for the can-bridge Teensy
// =============================================================================
//  Hand-authored (NOT codegen). Pulls protocol/hardware constants from the
//  generated headers and adds firmware-only configuration: pin map, FreeRTOS
//  task table, and the control/safety constants ported 1:1 from the Jetson
//  Python (motor_guard.py / can_node.py) so behaviour is identical.
//
//  Single source of truth for any value that also lives in Python is the
//  generated config; values mirrored here from Python source files are marked
//  with their origin so a future codegen pass can hoist them.
// =============================================================================

#include <cstdint>
#include "protocol_config.h"   // CAN protocol: CanBus, ODriveCmd, NodeId, SharedCanId, InputScale...
#include "hardware_config.h"   // Geometry, ODrive limits, operational constants
#include "udp_protocol.h"      // JbUdp:: wire protocol (ports, IPs, framing)

// ── BENCH_SYSID_BUILD — one-off bench-measurement variant (NEVER production) ──
// DEFAULT OFF. A dedicated compile-time flag that lifts three measurement blind
// spots for on-wire gain-ladder / system-ID runs on the single-leg bench rig:
//   * 250 Hz telemetry (was 100), so a pos_gain-90 loop (~14 Hz closed-loop BW)
//     is not telemetry-aliased;
//   * 100 Hz knots (SEGMENT_T_S 0.010, was 0.025) — the honest chirp ceiling is
//     otherwise KNOT-bound at 8 Hz (knot_stream_top_freq = knot_hz/5); the Jetson
//     harness MUST then run --knot-hz 100 to match this segment duration;
//   * a 250 Hz forced DIAGNOSTIC on axis 0, so iq_measured (only carried by the
//     on-change-gated DIAGNOSTIC) is observable at rate for the current-rail and
//     vel_gain-buzz ceilings the on-change gate hides.
// It changes CADENCE and internal timing ONLY — ZERO wire-format changes (no
// struct/field/protocol-version edit). With the flag OFF the binary is IDENTICAL
// to production (every use sits behind #if BENCH_SYSID_BUILD). Build the variant
// with `pio run -e teensy41_bench_sysid` (platformio.ini adds -DBENCH_SYSID_BUILD=1);
// DO NOT flash it to the assembled robot.
#ifndef BENCH_SYSID_BUILD
#define BENCH_SYSID_BUILD 0
#endif

// ── UNIFIED7_BENCH_BUILD — RETIRED at FW 17 (2026-09-02) ─────────────────────
// The Phase 0 probe-3 bench variant (a runtime-toggled 7th hold frame, console
// `bench7`, unseen_skip/stale_hold accounting) is SUPERSEDED by the real hand
// lane below: FW 17 emits the 7th frame as a first-class interpolated channel,
// and the probe's stale-cache accounting ideas live on in the real lane's
// unseen-skip / stale-hold counters ([hand7] console line). The variant flew
// once (2026-08-30, tests/hardware/session_unified7_bus_headroom.md — results
// recorded there); if arms C/D of that runbook are ever authorised, rebuild the
// variant from git history (last present at the FW 16 tree) rather than
// resurrecting a second 7th-frame producer beside the real one.

namespace CanBridge {

// ── Identity ────────────────────────────────────────────────────────────────
constexpr char     FW_NAME[]    = "jugglebot-canbridge";
constexpr uint16_t FW_VERSION   = 57;         // bump on behavioural change (1→2: 2026-07-16 MAX_DEVIATION_REV 0.5→1.0 guard raise; 2→3: 2026-07-24 Diagnostic bus_current + heartbeat_seen, UDP PROTOCOL_VERSION 4; 3→4: 2026-07-29 gpio_poll hand ball sensor — CAN3 get_gpio_states poll on task_homing + serial console; 4→5: 2026-07-29 CAN3 command gate keys on SUSTAINED error-passive confinement (classify_command_gate, CAN_PASSIVE_SUSTAIN_US) + additive CanErrors uplink 0x8C; 5→6: 2026-07-31 TEMP gpio_poll boots OFF — runtime default only — for the CAN3 wire-error isolation experiment; 6→7: 2026-07-31 experiment closed (root cause: bridge CAN3 analog drive path, load-dependent): gpio_poll boots ON again, jugglebot↔cone controller swap becomes the OPERATING CONFIG (jugglebot role on CAN2, cone on CAN3 — see can_buses.cpp) until the CAN3 path is repaired, cone BusHealth added to HeartbeatT2J.flags bits 4-5; 7→8: 2026-07-31 Profile gains wire slot 3 = cone role traffic (can3_rx/tx/util_x100, appended — UDP PROTOCOL_VERSION 4→5, Jetson must run the matching checkout); 8→9: 2026-08-02 ERR_TIMEOUT attribution — additive BridgeTxDiag 0x8D (per-bus tx_deferred/tx_q_hwm + hand_ops per-stage exit counters) and BridgeIdentity 0x8E (this constant, finally on the wire); PROTOCOL_VERSION stays 5; 9→10: 2026-08-09 ERR_TIMEOUT FIX — can_jugglebot setMaxMB 16→24, i.e. 8→16 TX mailboxes (the 6-frame 500 Hz leg burst no longer starves a hand dispatch of a free mailbox; bench-measured 15/40 → expected 0/40), plus a console-only [handphase] interp-phase-stamp diagnostic on HAND_TRAJ_CMD and the corrected NVIC-priority comment in can_buses.cpp. NO WIRE CHANGE — no MsgType, no payload, PROTOCOL_VERSION stays 5, so an FW 9 board and an FW 10 board are wire-identical and the skew is purely behavioural; 10→11: 2026-08-11 bridge-temporal-trustworthiness P1 — ADDITIVE ClockDiag uplink 0x8F, one frame per accepted time-of-day anchor (~30 s steady state, 500 ms during the pre-first-anchor fast retry) carrying (a) the per-anchor clock-discipline sample time_base.cpp::set_wall_anchor has always computed and DISCARDED — pre-slew offset error, the exchange RTT, and the implied crystal frequency error in ppb from consecutive measurements, with STEPPED/FIRST_ANCHOR/FREQ_VALID flags so a non-crystal interval can never be read as a rate — and (b) the 500 Hz interp ladder occupancy census (total ticks, recover-slew ticks, Mode-2 cubic-Taylor extrapolation ticks) differenced over the window since the previous emit, which are the last two telemetry gaps named in the Addendum to logbook/2026-07-18-teensy-uptime-tracking-degradation.md. Existing frames are BYTE-IDENTICAL and PROTOCOL_VERSION stays 5, so an FW 10 board and an FW 11 board remain wire-compatible in both directions — which means, exactly as with 9→10, a healthy link is NOT evidence this build is aboard: confirm the flash on the BRIDGE_IDENTITY frame (link_status/bridge_fw_version), never by inference. DELIBERATELY WRITTEN AND COMMITTED UNFLASHED: a flash reboots the Teensy and destroys the aged uptime state the S1 isolation experiment exists to interrogate, so the flash window opens at S1's Arm C ('plans/archived/bridge-temporal-trustworthiness.md', archived 2026-08-15, owner decision 3); 11→12: 2026-08-12 bridge-temporal-trustworthiness — ADDITIVE CacheDiag uplink 0x91, 1 Hz, the CONFIRMATION INSTRUMENT for the one question S1 left open. S1 localized the uptime command-latency drift to the Teensy (63 h uptime: 290-340 ms end-to-end leg lag, lead clamp pinning the executed command at fb+MAX_LEAD_REV on 44-74 % of ticks vs 5.8 % fresh, while udp_rtt_us stayed flat at 1-3 ms, interp_deadline_misses 0, heap flat, CAN throughput flat, ODrives and the Jetson-side link exonerated), leaving exactly two survivors: the encoder cache (axes[i].pos_rev / pos_timestamp_us, written by can_buses.cpp decode_into_cache) is going STALE with uptime, or the leg genuinely trails. /robot_state and /leg_cmd_executed both read that same cache, so no frame on the wire today can separate them. This one can: per-axis cache-age MINIMUM and MAXIMUM over each 1 s window (the age is sampled every 100 Hz telemetry tick through axis_state.h's existing snapshot_pos_vel seqlock and reduced task-side — a FLOOR, not a lucky instant), plus seen_mask, the window length and sample count, plus the rxBuffer depth_hwm / drain cap_hits per bus and the decode_short / decode_bad_axis discards, all of which have been computed on-chip since 2026-06-04 / 2026-07-05 and were NEVER uplinked (CanErrors 0x8C deliberately carries only wire-error and fault-confinement fields), plus a NEW per-axis get_encoder_estimate frame counter (enc_frames[7], cumulative, incremented in can_buses.cpp decode_into_cache AFTER write_pos_vel so that "counter advanced ⇒ that axis's cache write completed"). The counter is the one field that is not merely a promotion of existing on-chip state, and it earns its place: the S1 bag forensics found the per-axis cache VALUE stalling 30-500 ms in a fat tail (9-18 % of refresh intervals > 30 ms aged vs 4.3 % fresh) while every AGGREGATE RX counter stayed flat — which is not a contradiction, because an aggregate cannot see ONE axis of seven go quiet. Differenced across a stall: still advancing ⇒ frames arrived and the decode ran (a stale estimate came in over the wire); paused ⇒ nothing arrived (the ODrive's broadcast or a per-axis bus loss). Different faults, different owners, no other field separates them. The CacheDiag work is INSTRUMENTATION ONLY — no new ISR work, no new IRQ-off window (the seqlock does not mask interrupts), every WINDOW accumulator written and read solely by task_telem (the promoted RX counters keep their existing single-writer task_can_rx discipline), and nothing in the firmware reads a single field of it. The FW 12 image ALSO carries one control-path fix, separate commit: fault_machine.cpp's MOTOR_FB_STALE guard read pos_timestamp_us with a naked (tearable) u64 load and no now>ts ordering guard — both halves could flap the guard (false ~100 ms output suppression, or a one-tick missed real freeze); now atomic_read_u64 + ordering-guarded, matching the file's heartbeat-guard reads on the atomic half (their ordering half is a flagged follow-up). Existing frames are BYTE-IDENTICAL and PROTOCOL_VERSION stays 5, so an FW 11 board and an FW 12 board remain wire-compatible in both directions — which means, exactly as with 9→10 and 10→11, a healthy link is NOT evidence this build is aboard: confirm the flash on the BRIDGE_IDENTITY frame (link_status/bridge_fw_version), never by inference. 0x91 opens a NEW uplink id block above RpcResponse 0x90 because the 0x81-0x8F block is full; nothing was renumbered, and nothing anywhere routes on a MsgType range; 12→13: 2026-08-14 bridge-temporal — ADDITIVE RingDiag uplink 0x92, 1 Hz, the CONVICTION INSTRUMENT for the FlexCAN_T4 RX-ring `_available` leak, which is the surviving candidate mechanism after S2 (2026-08-13) killed the cache-AGE hypothesis (cache age was FRESHER at 28 h than at 1.3 h; the real signature is ~100-150 ms bit-identical per-axis telemetry freezes that the freshness-blind lead clamp amplifies). THE DEFECT, assembly-verified 2026-08-14 against this toolchain and recorded in lib/FlexCAN_T4/PROVENANCE.md: FlexCAN_T4::events() pops the RX ring BEFORE its NVIC_DISABLE_IRQ guard, and Circular_Buffer's `_available` is read-modify-written non-atomically by BOTH the CAN ISR (increment on push) and that unguarded task-side pop (decrement). The race is ONE-DIRECTIONAL — the ISR preempts the task, never the reverse — so ISR increments are swallowed and `_available` monotonically UNDER-counts. can_buses.cpp's drain loop (do { events(); } while (++n < 32 && rx_remaining)) then exits believing the ring is empty while a residue D is stranded, and from that point every frame it delivers is D frames old. D ratchets with uptime and caps at one ring depth — 256 slots, ~114-135 ms at jugglebot-bus rates — which is the right order for both the 290-340 ms lag S1 measured at 63 h and the ~100-150 ms freezes S2 measured directly. WHY A NEW FRAME WAS UNAVOIDABLE: getRXQueueCount() returns `_available`, so depth_hwm and cap_hits (uplinked since FW 12) are computed FROM the corrupted number and are blind to this failure by construction — they read healthy through a fully-leaked ring. The frame carries, per bus and per 1 s window: TRUE occupancy from the ring's head/tail probed immediately AFTER the drain loop (where `_available` is 0 by definition, so the residue IS the leak), the `_available` reading at that same probe, the leak's high-water mark over every 1 kHz service tick, and the hardware FIFO overflow/warning counts that upstream FlexCAN_T4 clears without counting; plus two independent cross-checks on the jugglebot bus — a delivery lag derived from the FlexCAN HARDWARE capture timestamp (16-bit, unwrapped into a 64-bit arrival clock, reseeded rather than silently corrupted when a gap erodes the wrap margin) and the hand ball-sensor SDO round-trip floor, which must grow by exactly the ring delay. A leak of D moves all three together; a bus or ODrive fault does not. TWO VENDORED-LIBRARY PATCHES ship with it (P1 read-only true-occupancy accessors, P2 ISR-side FIFO overflow/warning counters), both minimal, both marked `// JUGGLEBOT PATCH` at the site and listed in PROVENANCE.md. THE LEAK ITSELF IS DELIBERATELY NOT FIXED HERE: the fix waits on the occupancy number so it can be judged against a measurement rather than a theory. NO CONTROL-PATH CHANGE — nothing in the firmware reads any field or accumulator introduced for this frame, every reduction happens where the data already lives, and no new IRQ-off window is opened on any hot path. Existing frames are BYTE-IDENTICAL and PROTOCOL_VERSION stays 5, so an FW 12 board and an FW 13 board remain wire-compatible in both directions — which means, exactly as with 9→10, 10→11 and 11→12, a healthy link is NOT evidence this build is aboard: confirm the flash on the BRIDGE_IDENTITY frame (link_status/bridge_fw_version), never by inference; 13→14: 2026-08-14 bridge-temporal — THE FIX. FW 13's RING_DIAG CONVICTED the FlexCAN_T4 RX-ring `_available` leak on hardware: on a 4.03 h board /ring_diag read leak_jb = 247-248 (true_depth 247-248 against avail_reported 0; hwm 249, i.e. ~97 % of one full 256-slot lap) on the 500 Hz-loaded jugglebot bus, against 1 on bb and 0 on cone — exactly the arrival × pop rate ordering the mechanism predicts, and matching the predicted ~90 slots/h ratchet — while end-to-end leg lag on the same board read 19.9 ms fresh and 252.2 ms at 3.80 h. That is a measurement, not a theory, so the fix that FW 13 deliberately withheld now lands. TWO VENDORED-LIBRARY PATCHES, both in lib/FlexCAN_T4/FlexCAN_T4.tpp events(), both marked `// JUGGLEBOT PATCH` at the site and listed with full rationale in lib/FlexCAN_T4/PROVENANCE.md. P3 — THE LEAK, FIXED AT THE POP: the RX pop (the payload memmove out of _cabuf[head], the `head` advance and the `_available--`, all non-atomic RMWs) now runs inside a NVIC_DISABLE_IRQ(nvicIrq) / NVIC_ENABLE_IRQ(nvicIrq) window with `dsb; isb` after the mask write, so the CAN ISR's mirror-image `_available++` can no longer be swallowed by a collision with it. Masking the WHOLE pop rather than only the two bookkeeping RMWs is deliberate on two counts: a narrower guard would have to live in Circular_Buffer::read()/readBytes(), which are shared with busESR1/busECR and every other Circular_Buffer instance and have no idea which NVIC line to mask (the narrower-looking guard is the wider blast radius), and it would leave the payload memmove racing the ISR's overwrite-oldest push — the ring-full frame TEAR that was secondary find 1 of the same audit. One guard closes the leak and the tear. IRQ-OFF COST, bounded: ~24-byte memmove plus two 16-bit RMWs, under 0.1 us at 600 MHz, at most 32 such disjoint windows per 1 kHz drain tick (CAN_RX_DRAIN_BUDGET) — a few us per ms of THAT BUS's OWN CAN IRQ masked, against a 6-deep hardware RX FIFO that tolerates ~690 us of ISR latency at 1 Mbit/s before it can overflow; and the pre-existing TX window immediately below already masks the same line for longer. Dispatch order is unchanged — mbCallbacks still runs outside every mask and still before the TX section. After the patch `head` and `_available` still have two writers each but are MUTUALLY EXCLUDED (the ISR cannot preempt the masked window; task context can never preempt the ISR), which is the property that matters; the ISR-side write() needs no patch, and the full-ring `head` advance is covered by the same window. P4 — the library's OTHER confirmed defect, the events() `mb == -1` TX-deferral refill loop's missing `break` (one peeked deferred frame written into EVERY free TX mailbox while pop_front discards the next queued frames unsent): one `break;`, disarming a mine rather than changing behaviour — every bus runs tx_deferred == 0 (jugglebot since the FW 10 setMaxMB raise, bb/cone never), so the branch is currently UNREACHABLE and this patch CANNOT alter live behaviour. It is fixed now because the FW 10 mailbox raise DOUBLED its blast radius (8 → 16 mailboxes) and because the path re-opens the instant any future TX producer re-introduces deferral; can_buses.cpp's standing "must fix the vendored loop" warning is thereby discharged. RING_DIAG (0x92) IS RETAINED UNCHANGED — it is the fix's own proof, and post-fix acceptance is leak ≡ 0 on all three buses at any uptime, read by the same instrument that convicted the defect (the leak criterion only — full FW 14 acceptance, incl. aged-soak e2e lag ≤ 20 ms and the two S3 residual reconciliations, is plan § S3 RESULTS). NO WIRE CHANGE of any kind — RingDiag, CacheDiag and ClockDiag are byte-identical, no MsgType and no payload moves, PROTOCOL_VERSION stays 5 — so an FW 13 board and an FW 14 board are wire-identical and the skew is purely behavioural, which means, exactly as with 9→10, 10→11, 11→12 and 12→13, a healthy link is NOT evidence this build is aboard: confirm the flash on the BRIDGE_IDENTITY frame (link_status/bridge_fw_version), never by inference; 14→15: 2026-08-18 hand END-STOP correction — BEHAVIOURAL, safety clamp. Geometry::HAND_MOTOR_HARD_STOP_REVS (was HAND_MOTOR_MAX_POSITION_REVS) 11.1 → 10.8 rev, the operator-measured metal contact on the sensorised hand. This board consumes it as HAND_MOTOR_MAX_POSITION (canbridge_config.h) → odrive_protocol.h::clip_position, so the hand setpoint clamp tightens from [0, 11.1] to [0, 10.8] rev: an FW 14 board will pass commanded setpoints up to 0.3 rev (9.5 mm) PAST metal, an FW 15 board will not. NO WIRE CHANGE — no MsgType, no payload, PROTOCOL_VERSION stays 5 — so an FW 14 board and an FW 15 board are wire-identical and the skew is purely behavioural; a healthy link is NOT evidence this build is aboard, confirm on the BRIDGE_IDENTITY frame. See logbook/2026-08-18-hand-end-stop-corrected.md. FLASHED ~2026-08-20 — the board has self-reported bridge_fw_version 15 on the BRIDGE_IDENTITY frame ever since, so 15 IS the image aboard and 15 IS THE END-STOP CLAMP ALONE; nothing else folds into it; 15→16: 2026-08-24 hand ball-sensor POLLER CADENCE + TRI-STATE TX ACCOUNTING — BEHAVIOURAL, no wire change, WRITTEN AND COMMITTED UNFLASHED. This change-set was briefly folded into 15 (commit 2995855) on the false premise that 15 was still unflashed; it is not, so the poller/tri-state image takes its own number and bridge_fw_version can once again discriminate the two. (a) the hand ball-sensor poller finally reaches its configured 50 Hz. Two independent causes, both in gpio_poll_step: the AWAIT branch consumed a reply and then RETURNED, so closing a round trip cost a whole task_homing tick before the next request could be considered; and the interval restarted from `now` (post-wake-jitter) against a >= compare that sits exactly on the 2-tick boundary, so a negative wake jitter promoted a 20 ms cycle to 30 ms. Transfer function was C = 10*max(2, ceil(RTT/10)+1) ms; measured distinct-sample cadence on the healthy plant was 20 ms p50 / 30 ms p95, ~42 Hz against the configured 50, with ~38 % of cycles taking the 30 ms mode. The fix is consume-and-send in the same tick PLUS an absolute schedule (advance from the previous DUE time, with a catch-up guard that re-bases rather than replaying a backlog) PLUS a half-task-period early-fire band, which is what actually removes the boundary mode — the absolute grid alone leaves the due instants landing exactly ON nominal tick instants. Still at most ONE CAN3 TX per tick. NO SIGNAL SEMANTICS CHANGE: the tri-state verdict, the miss_count freeze, the debounce asymmetry, timeout-is-not-a-miss, REPLY_TIMEOUT_US/REPLY_STALE_US and the RTT instrument`s stamp-BEFORE-send ordering are all untouched, so no ball_held verdict and no arming gate moves as a result — only how often a fresh sample lands. (b) TRI-STATE TX ACCOUNTING. Every send used to end in `bus.write(m) > 0`. FlexCAN_T4::write(const CAN_message_t&) returns +1 (hardware mailbox) or -1 (QUEUED into the 64-slot software txBuffer, transmitted in order by the TX-complete ISR) and NEVER 0, so every caller in this firmware has been reading `queued, will transmit` as `failed` — the mechanism behind the 2026-08-09 lying-ack. Replaced by TxResult{FAILED, MAILBOX, DEFERRED}: FAILED is now ONLY the bus-partner presence gate refusing, i.e. the one outcome in which no frame exists. Per-caller rulings (owner-delegated): poller DEFERRED arms AWAIT and keeps the RTT armed (queue latency IS round-trip latency); leg setpoints DEFERRED = sent, counted, NEVER retried (latest-wins, a retry would put a stale setpoint behind a fresher one); hand traj + RPC-acked dispatch DEFERRED = sent and acked truthfully, with NO blind re-dispatch and the existing hand ladders / _MAX_ARM_DISPATCHES cap retained untouched; version sweep + RPC replies DEFERRED = sent; fault machine, CLEAR_ERRORS/REBOOT and platform relay ops DEFERRED = sent but counted on a DEDICATED safety-deferral counter, with retry still only on FAILED; time-sync beacons LEFT AT TODAY`S BEHAVIOUR (result discarded) and flagged OPEN — the 0x7DD payload is stamped BEFORE the write and the slaves` handleSyncFrame does a hard step then an unfiltered 1/8 slew with no outlier rejection, so a deferred beacon is genuinely absorbed; bounded and self-healing, but the mitigation is a three-firmware decision and is not taken here. Instrument: per-class deferral counters (poller/legs/hand/rpc/safety/timesync/coldstart) on the 1 Hz [cantx] console line. NO WIRE CHANGE of any kind — no MsgType, no payload, PROTOCOL_VERSION stays 5 — so an FW 15 board and an FW 16 board are wire-identical (as both are to FW 14) and the skew is purely behavioural, which means, exactly as with 9→10 through 14→15, a healthy link is NOT evidence this build is aboard: confirm the flash on the BRIDGE_IDENTITY frame, never by inference. EXPECTED_BRIDGE_FW_VERSION moves 15 → 16 in the same commit (the bump-at-commit precedent of 3760daa): until the flash, the live board reporting 15 raises the BRIDGE_FW_CHECK skew alarm on every launch, and that is the POINT — it is advisory only (logged, never enforced, no gate), and it is the standing reminder that the image on the bench is not the image in the tree. See logbook/2026-08-24-poller-cadence-and-tristate-tx.md; 16→17: 2026-09-02 UNIFIED-7DOF HAND LANE (plans/archived/unified-7dof-planner.md Phase 3) — the first INCOMPATIBLE WIRE CHANGE since 4→5: Setpoint decodes the v6 208 B payload (UDP PROTOCOL_VERSION 5→6 — all six f32 arrays widen 6→7 with index 6 = the hand, plus the v1[7] exact-knot-velocity array behind flag bit 3 HAS_V1; bit 2 HAS_HAND gates index 6), so an FW ≤ 16 board and the v6 host tree are in TOTAL LINK DARKNESS in both directions until the lockstep flash sitting (decode_frame hard-rejects on version — loud and fail-closed by design; rollback = reflash FW 16 + the pre-v6 host checkout, a half-rollback is loud not silent). The 500 Hz interp gains the 7th (hand) lane: the same Hermite/Taylor/decay ladder, Mode 1 endpoint velocity from the TRANSMITTED v1 when HAS_V1 (exact reconstruction, Phase 0 decision 2; the (u2-u1)/SEG_T forward difference when clear), gated on HAS_HAND && hand_source == STREAMED, TX = a 7th set_input_pos (0x0CC via encode_leg_setpoint's existing axis-6 path — wire scales 100/100, no sign flip) inside the same burst and the same s_output_enabled && !coldstart gate, hand setpoint clipped to [0, HAND_MOTOR_MAX_POSITION]. NORMATIVE falling-edge rule: when HAS_HAND falls while leg frames continue (host gap, backstop freeze to a hand-less plan, plan expiry), the hand lane DECAYS — Mode-2/3-style off its OWN knot age — and never holds-at-last-command from up to 200 rev/s. Hand guards carry their OWN constants (the leg numbers MAX_DEVIATION_REV 1.0 / MAX_LEAD_REV 0.10 / MAX_MOTOR_VEL_RPS 16.5 must NEVER touch axis 6): MAX_DEVIATION_HAND_REV 2.5 velocity-compensated both sides, residual computed in the 500 Hz interp tick with the 10 Hz fault task latching the E-STOP off the tick's verdict, shipped OBSERVE-FIRST (console `hand7 arm` is the explicit observe→arm switch; boot default observe, arming is the second sitting's step); MAX_LEAD_HAND_REV 2.0 clamped against the AGE-EXTRAPOLATED encoder (fb + vel·age, freshness-aware) with the REQUIRED hand lead-duty counter beside it ([hand7] console + lead_clamp_mask bit 6 — non-zero duty during a throw = hard-abort-the-sitting, the FW 14 clamp-duty-0 precedent); HAND_VELFF_LIMIT_RPS 300 (the legs' 3.5 applied to axis 6 would be a silent 51× feedforward cut); and a fault_machine hand overspeed guard at 345 rev/s = 1.15× the 300 rev/s ceiling. The hand_source interlock latch lands (hand_source.cpp, plan § 2.4): LEGACY_STROKE (boot default) | STREAMED, switchable ONLY via the ADDITIVE HAND_SOURCE_SET RPC (additive RpcMethod — no MsgType, no further PROTOCOL_VERSION bump) accepted only while !mpc_active and the hand is settled at a rest position; while STREAMED hand_ops::hand_traj_cmd returns the new ERR_HAND_SOURCE and HAND_CMD_ECHO re-sources from axes[6].target_* (the bridge's own TX is invisible to the sniff under SRX_DIS); while LEGACY the interp DISCARDS Setpoint index 6 on a counted, [hand7]-visible counter and 0x6D0 forwarding works as today; the latch rides HeartbeatT2J flags bit 6 (HAND_SOURCE_STREAMED) for /link_status. The UNIFIED7_BENCH_BUILD probe variant is RETIRED (superseded by the real lane — see its tombstone block above). This flash also discharges FW 16's pending first flash: 16's poller-cadence + tri-state-TX content is carried forward in full. EXPECTED_BRIDGE_FW_VERSION moves 16 → 17 in the same commit; until the lockstep sitting the live board reporting ≤ 16 raises the BRIDGE_FW_CHECK skew advisory on every launch — advisory only, never enforced, and CORRECT: the tree has FW 17, the board does not; 17→18: 2026-09-06 FW 18 BUNDLE (plans/archived/unified-7dof-planner.md § 'FW 18 bundle') — BEHAVIOURAL, NO WIRE CHANGE. Four fixes plus a rename, all on the hand lane the FW 17 sitting exercised. (1) THE HAND CLIP STANDS OFF THE METAL. HAND_MOTOR_MAX_POSITION was a ZERO-margin alias of Geometry::HAND_MOTOR_HARD_STOP_REVS, and that stop itself read 0.099 rev high, so the clip sat 3.2 mm PAST the metal. No firmware guard can see a stall in that gap: MAX_DEVIATION_HAND_REV compares command to encoder and the two AGREE once the slider is jammed at the clip, and the MAX_LEAD_HAND_REV clamp anchors the setpoint TO the encoder, so it re-issues the jam rather than refusing it. The YAML stop is now the operator's 2026-09-06 re-measurement (bottom -0.107 rev, top 10.701 rev, 352 mm stroke) and the clip is stop - Geometry::HAND_CLIP_MARGIN_REV (a NEW YAML key, 0.2 rev) = 10.501 rev. Commanded hand setpoints between 10.501 and 10.701 are now refused where FW 17 passed them; nothing legitimate goes near it (catch prime 9.959, retract 0.0). The stop move also drops every DERIVED host ceiling by 0.099 rev — smooth-move and throw-envelope alike — and rebuilds the Platform-Teensy / CatchingCone hardware_config.h; those are the host follow-up's, not this image's. (2) HOMING RESTORES THE AXIS-6 MODE AND LIMITS. leg_homing's SETUP puts an axis in VELOCITY/VEL_RAMP on the homing limits and, until now, nothing put it back; the next thing to command CLOSED_LOOP inherited VELOCITY, where an ODrive SWALLOWS set_input_pos - the whole streamed lane accepted on the wire and silently inert. leg_activate masked that for the legs; nothing did for the hand. SET_REF now sends POSITION/PASSTHROUGH plus the shipped vel/curr limits (axis_shipped_*_limit(): the live SET_VEL_CURR_LIMITS override if one was pushed this session, else the per-axis generated default - the hand's 1000 rev/s / 50 A, NEVER the legs' 12 / 10) and FAILS THE HOME if either send fails. It was also unobservable: axes[].controller_mode / input_mode were written by nothing and read 0 forever, so every mode-commanding site (homing, activate, deactivate, hand_ops, the SET_CONTROLLER_MODE RPC) now records what it commanded and telemetry's ctrl_mode/input_mode finally track it. (3) THE COUNTER GATE. The cumulative hand lead-clamp and dev_over counters counted ticks whose command never reached the wire, so any aborted stage left them non-zero forever and the runbook's 'non-zero lead during a throw ⇒ abort the sitting' rule was unfalsifiable. They now count inside the same s_output_enabled && !coldstart gate as the TX. Clamps and the residual observations (dev_last/dev_max/snapshots) are NOT gated - only the counting. (4) `hand7 reset` zeroes every [hand7] counter and residual without a Teensy reboot (which destroyed the aged uptime state a sitting often exists to interrogate), leaving the observe/arm switch, the hand_source latch and the lane's knot state untouched. The armed MAX_DEVIATION census tolerates it because fault_machine now trips on a counter INCREASE (`>`), not on a change (`!=`) - under the old test the zeroing itself would have latched a spurious E-STOP. (5) MPC_CMD_STALENESS_US → SETPOINT_STALENESS_US and the matching comments: the producer has been the trajectory node's 40 Hz Setpoint stream since the MPC chain was removed. s_mpc_active and the hand_source 'mpc' vocabulary are deliberately untouched. NO WIRE CHANGE of any kind - no MsgType, no payload, PROTOCOL_VERSION STAYS 6 - so an FW 17 board and an FW 18 board are wire-identical and a pre-flash host is NOT dark against either. That is exactly why, as with 9→10 through 16→17, a healthy link is NOT evidence this build is aboard: confirm on the BRIDGE_IDENTITY frame (link_status/bridge_fw_version) or the boot banner, never by inference. EXPECTED_BRIDGE_FW_VERSION moves 17 → 18 in the same commit; until the flash the live board reporting 17 raises the BRIDGE_FW_CHECK skew advisory on every launch - advisory only, never enforced, and CORRECT: the tree has FW 18, the board does not; 18→19: 2026-09-09 PLATFORM FIRMWARE-OVER-CAN RELAY — ADDITIVE, NO WIRE CHANGE. The Platform Teensy's USB port is damaged, so all future Platform firmware has to arrive over CAN3, and the only conduit that exists is this board's typed relay (platform_relay.*, the TILT_READ / STATE_READ / STATE_WRITE seam). Four ADDITIVE RpcMethods — PLATFORM_FW_BEGIN 0x0056, PLATFORM_FW_DATA 0x0057, PLATFORM_FW_VERIFY 0x0058, PLATFORM_FW_COMMIT 0x0059, appended after HAND_SOURCE_SET on the FW 17 precedent — each of which the bridge turns into ONE frame on PlatformCanId::FW_UPDATE_CMD (0x6F0), byte 0 = opcode: BEGIN dlc 8 [0x01][image_len u32 LE][0,0,0], DATA dlc 3+n [0x02][seq u16 LE][payload[0..n)] with n validated 1..5 (ERR_BAD_ARGS out of range, refused before a byte reaches CAN3), VERIFY dlc 8 [0x03][crc32 u32 LE][0,0,0], COMMIT dlc 8 [0x04][0×7]. TYPED, NOT A FORWARDER: the host supplies only image_len / seq+payload / crc32 and the FIRMWARE lays out the frame — the same least-privilege reason state_write re-encodes 0x6E0 rather than relaying Jetson bytes, and the reason a careless edit here cannot become an arbitrary-frame injection primitive on the leg bus. The Platform answers every op on FW_UPDATE_REPLY (0x6F1, dlc 8: [opcode][status][seq u16 LE][detail u32 LE]); is_platform_reply_id now classifies that id too, so on_jugglebot_rx copies the reply into the existing relay ring and it reaches the host VERBATIM as a PLATFORM_FRAME — the RPCs themselves return only the synchronous queued-on-CAN3 ack (OK / ERR_BUS_DOWN), exactly like the other relay writes, and the host owns correlation. GATE: all four are refused with ERR_REJECTED while the setpoint output is armed (mpc_active — the same condition and status code HAND_SOURCE_SET uses), because a Platform Teensy erasing flash or rebooting mid-update is not a bus partner to have while the legs are under 500 Hz command; fault_mpc_active() is passed IN from rpc.cpp so platform_relay.cpp stays fault-machine-free for the native harness. One DATA frame per RPC is DELIBERATE — no bulk framing, no queue, no new ISR work (~25k RPCs for a 120 KB image, under a minute, every chunk individually acked). NOTHING ELSE ON THE BRIDGE CHANGES: no interp, no fault machine, no leg path, no new task, no new counter. NO WIRE CHANGE of any kind — no MsgType, no payload move, PROTOCOL_VERSION STAYS 6 (additive RpcMethods only) — so an FW 18 board and an FW 19 board are wire-identical and a host that predates these ids is NOT dark against either; a board that predates them answers the four new methods with ERR_UNKNOWN_METHOD, loudly. That is exactly why, as with 9→10 through 17→18, a healthy link is NOT evidence this build is aboard: confirm on the BRIDGE_IDENTITY frame (link_status/bridge_fw_version) or the boot banner, never by inference. EXPECTED_BRIDGE_FW_VERSION in teensy_link/rpc_args.py must move 18 → 19 with the host-side half of this work — it is NOT bumped in this firmware commit, so tests/firmware/test_bridge_fw_version_xref.py reds until it lands; 19→20: 2026-09-09 the Ball Butler ODrive Get_Version sweep on CAN1 — the half of can_node's BOOT firmware check that commit 5875531 dropped when BB moved to teensy_bridge_node over the now-removed USB-CAN, and deferred to a "phase B ... by decoding axes 7+8 on CAN1 and surfacing the result via teensy_bridge_node (a new T2J flag or RPC)" that never landed; the RX decode arrived, this is the version half. One ADDITIVE RpcMethod (GET_BB_AXIS_VERSIONS = 0x5A) returning a new ResultBbAxisVersions blob, a BB-relative version cache, a bus-paced CAN1 sweep on the cold-start monitor task (one frame per tick, gated by can_bb_tx's own partner_recent presence check so an absent Ball Butler is a no-op) and a get_version case in decode_bb_odrive. NO WIRE CHANGE to any existing frame — no MsgType, no payload move, PROTOCOL_VERSION stays 6 — so an FW 19 board and an FW 20 board are wire-identical and a host predating this id is NOT dark against either; what an FW 19 board lacks is the method, so it answers ERR_UNKNOWN_METHOD and the Jetson reports both BB axes as never-seen, which is the honest report. Deliberately a NEW method rather than a widening of ResultAxisVersions, whose fixed NUM_AXES*8 array cannot grow without an incompatible bump and a lockstep flash. UNLIKE 18→19 above, EXPECTED_BRIDGE_FW_VERSION moves to 20 in the SAME commit as this bump, so the xref test never reds in between20→21: 2026-09-11 skill-stack R1 — the hand mastery latch (hand_source.*) and the hand_ops conduit are DELETED: the hand lane follows a latched HAS_HAND Setpoint bit alone, the bridge's 2 ms interp is the ONE hand master, and the hand deviation guard BOOTS ARMED (`hand7 observe` is a bench-diagnosis verb, and the disarm edge that ends an armed session returns the switch to ARMED). PROTOCOL_VERSION 6→7 in the same breath — HAND_TRAJ_CMD/HAND_SOURCE_SET/ERR_HAND_SOURCE removed, HeartbeatT2J bit 6 retired, the BridgeTxDiag hand_* counters removed — so this board is DARK against any host < 7 and a host on 7 is dark against any board ≤ 20. That darkness is the INTENDED failure: a second hand master is not a thing to fail soft about. Same bump: ACTIVATE widens to axis 6 — it energises the hand, parks it at JBOp::HAND_ACTIVATE_POSITION_REV (0 rev, the clip floor) and leaves it in POSITION/PASSTHROUGH; DEACTIVATE idles it first. The bench --close-loop operator step retires from the launch-up path); 21→22: 2026-09-14 hand C2 (U2a, UDP PROTOCOL_VERSION 7→8) — SCHEDULED PLAYBACK: HAS_SCHED setpoints are queued and played on their t_origin_us stamp (not on UDP arrival) over a 2-knot Hermite cover (v2[7]); a jerk-bounded C2 stop on cover exhaustion, then a hold that refuses a discontinuous resume while armed (latched, loud); promotion-continuity diagnostics on [hand7] and HeartbeatT2J; legacy (unstamped) frames keep FW 21 arrival semantics bit-for-bit; hand torque still hard zero (the torque path is U2b; 22→23: 2026-09-15 AXIS-SILENCE WATCHDOG — the fatal CAN_BUS_DOWN predicate reads AxisState::last_rx_us (ANY frame from that node) instead of the 10 Hz heartbeat alone (CAN_HEARTBEAT_TIMEOUT_US renamed CAN_AXIS_SILENCE_TIMEOUT_US, value unchanged at 2.0 s); ODrive heartbeat dropouts become DIAGNOSTIC-only (HeartbeatT2J flags bits 16-22 HB_STALE_MASK at the sharper CAN_HEARTBEAT_STALE_US = 0.5 s, plus per-axis hb_frames[7] on CacheDiag); the tripping leg, its silence age and a trip count are LATCHED and uplinked (can_fault_leg/can_fault_age_ms/can_fault_count) because the 2026-09-15 fault self-cleared in <= 100 ms and left no record of WHICH leg. UDP PROTOCOL_VERSION 8→9 (HeartbeatT2J and CacheDiag both GROW) — LINK DARKNESS against any FW <= 22 board until the lockstep flash, loud and fail-closed by design.)
// 23→24: 2026-09-27 STROKE_MIN/MAX_REV now bind to the GENERATED Geometry::STROKE_MIN/MAX_REV (kinematic calibration: per-leg mm_to_rev changed -1.3..+0.5 %, the hand-captured 2026-06-01 table was ~0.7 % stale). NO WIRE CHANGE — PROTOCOL_VERSION stays 9.
// 24→25: 2026-09-28 Ball Butler firmware-over-CAN relay ported from mvp-trajectory-bringup (its FW 21 + FW 22): five ADDITIVE RpcMethods BB_FW_BEGIN/DATA/VERIFY/COMMIT/INFO = 0x5C..0x60 (0x5B is GET_HAND_TORQUE_SCALE here) that platform_relay turns into the Platform's frame layout on BB's CAN1 id 0x7D6, BB's 0x7D7 replies uplinked as PLATFORM_FRAMEs; and the RPC socket receive queue 1 → 8 (RPC_RX_QUEUE_CAPACITY, udp_link.cpp). No wire change to any existing frame, PROTOCOL_VERSION stays 9. The mvp-trajectory-bringup images numbered 21/22 are proto 6 and DARK against this tree.
// 25→26: 2026-10-04 HAND_MOVE_TO — one ADDITIVE RpcMethod 0x61 (ArgHandMoveTo axis/target_rev/vel_rps, ResultHandMoveTo): ACTIVATE's axis-6 TRAP_TRAJ ladder with a caller target in [0, HAND_MOTOR_MAX_POSITION] and cruise in (0, GENTLE_MOVE_VEL_LIMIT_RPS], the same gates (mpc_active → ERR_REJECTED, E-STOP latch / bus → ERR_BUS_DOWN), the same 10 s timeout → IDLE and the same PASSTHROUGH hand-off; never touches the current limit. The first DEFERRED RPC reply: the activate task posts the answer to a mailbox and task_net sends it (Rpc::rpc_service) at arrival / timeout / abort / supersede, carrying the measured hand position; a second HAND_MOVE_TO in flight RETARGETS the first (answered SUPERSEDED). For the hand-jam recovery. NO WIRE CHANGE to any existing message; PROTOCOL_VERSION stays 9, an FW 25 board answers 0x61 ERR_UNKNOWN_METHOD.
// 26→27: 2026-10-04 HAND GUARD FRESHNESS (R5 sitting 4, attempt 2 false MAX_DEVIATION trip). Two guard-rule changes, both on axis 6 only: (1) the 500 Hz hand deviation tick counts an EXCEED (s_hand_dev_over_ticks + the trip snapshot the fault task latches MAX_DEVIATION off) only when the raw encoder anchor age is <= HAND_DEV_FRESH_US (30 ms); a stale-anchor exceed is counted in s_hand_dev_stale_skips ([hand7] dev_stale=) instead, because fb + vel*age on a frozen velocity mis-estimates a stroke by a*age^2/2 (2.5 rev at ~36 ms of age at 3900 rev/s^2) and the ODrive-side encoder frame drops (plans/active/leg-bus-frame-drops.md, gaps <= ~100 ms) made attempt 2 trip on a 99.9 ms-old anchor with a true residual of ~0.4-1.4 rev; (2) MOTOR_FB_STALE (recoverable output suppression) now also covers the hand while the hand lane is active, at the legs' MOTOR_FB_STALENESS_US (150 ms) - until FW 26 its loop stopped at NUM_LEGS, so a hand streaming blind past 150 ms was never stopped. NO WIRE CHANGE; PROTOCOL_VERSION stays 9 (the new counter rides the [hand7] console line only).
// 27→28: 2026-10-09 STAMPED BB YAW. CAN1 BallButlerCanId::YAW_ESTIMATE (0x7D8, BB FW 6: f32 yaw_deg | i16 vel | u16 sample age at TX) decodes into bb_yaw (ball_butler_state.h), and each 100 Hz telemetry tick emits one ADDITIVE UDP BB_YAW_ESTIMATE (0x93) immediately BEFORE BB_AXIS_ESTIMATES, carrying the IDENTICAL t_bridge_us so the host pairs them into /bb/axis_estimates name bb_yaw. Sent only while a yaw frame is fresher than BB_YAW_FRESH_US. No existing frame changes — PROTOCOL_VERSION stays 9.
// 28→29: 2026-10-12 BB ABSOLUTE RELEASE (PROTOCOL_VERSION 10). BB_THROW carries ArgBbThrow.release_wall_us (absolute, the shared wall clock) instead of a relative delay_s that this bridge added to now ON RECEIPT — Jetson dispatch latency moved the release 1:1 (R5 release jitter, logbook 2026-10-12). The bridge is the lead gate: a throw whose lead at receipt is <= 0, < BB_RELEASE_MIN_LEAD_US (0.7 s) or > BB_RELEASE_MAX_LEAD_US (30 s, inside BB's ±32.768 s 16-bit epoch-ms decode) is refused with ERR_RELEASE_PAST / _TOO_SOON / _TOO_FAR and nothing reaches CAN1; ResultBbThrow returns the lead at receipt. Aim (speed 0) keeps the bridge-stamped now. BB firmware unchanged.
// 29→30: 2026-10-13 BB THROW CANCEL (R5 sitting 7 decision 5: an attempt ended 0.5 s after a 6.8 s-lead bb/throw and BB threw at the frozen platform anyway). One ADDITIVE RpcMethod BB_CANCEL 0x44 (payloadless, presence-gated like BB_RESET) sends BallButlerCanId::CANCEL_CMD 0x7D9 on CAN1; BB (FW 9) aborts a throw whose wind-up has not started and answers on CMD_RESULT (command_type CANCEL). NO WIRE CHANGE to any existing message — PROTOCOL_VERSION stays 10: an FW <= 29 board answers 0x44 with ERR_UNKNOWN_METHOD (rpc.cpp default), loudly.
// 30→31: 2026-10-24 FRAME-AGE-AWARE LEG LEAD CLAMP (plans/archived/leg-lead-clamp-age-aware.md P1; the 2026-10-24 single-leg ~10 Hz staircases, two with the iq setpoint on the 15 A clamp). The leg lead clamp in interp_isr anchors to a DEAD-RECKONED encoder while the encoder frame is aged: anchor = pos_rev + (raw command now - raw command at the tick the frame landed), the shift frozen once the frame age passes MOTOR_FB_STALENESS_US (150 ms, the fault task's MOTOR_FB_STALE suppression is the terminating arm). Bit-identical to FW 30 at age 0 (a fresh frame resets the shift to 0); through a 76-108 ms frame gap the clamp's verdict is frozen instead of pinning the command at stale fb + MAX_LEAD_REV and jumping 11-12 mm per frame. The recovery-slew re-clamp uses the same per-leg anchor. Two new per-leg cumulative counters (clamp-engaged ticks, gated out_en && !coldstart like the hand lane; anchor-age > LEG_ANCHOR_STALE_US ticks) ride one ADDITIVE 1 Hz uplink LegClampDiag (0x94, 48 B). NO WIRE CHANGE to any existing message — PROTOCOL_VERSION stays 10: an FW <= 30 Jetson ignores the unknown msg_type, a new Jetson shows the row never-seen against an FW <= 30 board.
// 31→32: 2026-10-25 LEAD-CLAMP SHIFT SLEW BOUND (plans/archived/leg-lead-clamp-age-aware.md P2). The dead-reckoned anchor shift of FW 31 may grow by at most LEG_ANCHOR_SHIFT_SLEW_REV (vel_limit x tick = 0.024 rev) per 500 Hz tick, so a command discontinuity landing in an encoder-frame gap is ramped at vel_limit behind the lead clamp instead of passing unclamped until the next frame (the P1 pinned exposure). A stream at or below vel_limit never meets the bound: FW 31 exactly on every legit command, FW 30 bit-identical at age 0. NO WIRE CHANGE (no MsgType, no payload, PROTOCOL_VERSION unchanged).
// 32→33: 2026-10-19 WAVE CAMERA ADAPTER (renumbered from 30→31 at the 2026-10-25 merge with main, whose FW 31/32 are the lead clamp) (ADR-0014). One ADDITIVE RpcMethod WAVE_CMD 0x62 (ArgWaveCmd: desired u8, cmd_seq u8, flags u8, reserved u8, session_id u32 — 8 B) sent VERBATIM as the WaveCameraCanId::CMD 0x7E2 DLC-8 frame on the cone-role bus (CAN3 peripheral) via the new send_cone_frame(): can_cone_tx's presence gate FAILED -> ERR_BUS_DOWN, MAILBOX/DEFERRED -> OK; desired > 1 or reserved != 0 -> ERR_BAD_ARGS before the gate. The adapter's uplink (0x7E3 HEARTBEAT, 0x7E4 REC_EVENT, 0x7E5 INFO) already rides the verbatim CONE_FRAME relay, so on_cone_rx is unchanged. NO WIRE CHANGE to any existing message — PROTOCOL_VERSION stays 10: an FW <= 32 board answers 0x62 with ERR_UNKNOWN_METHOD (rpc.cpp default), loudly. EXPECTED_BRIDGE_FW_VERSION moves 32 -> 33 in the same change.
// 33→34: 2026-10-28 BUG-20 + BUG-18. (a) SETPOINT_STALE measures from max(last setpoint, mpc_active arm edge) and the output gate stays shut until a setpoint lands after the arm edge, so a re-arm on a bridge that streamed before can no longer latch on the previous stream's age in the 16-37 ms before the first new frame; a dead stream after an arm still trips 250 ms after the ARM. (b) Diagnostic pad[0] becomes homing_epoch (u8, bumped on every ACCEPTED HOME, with HomingResult set to RUNNING at accept in the same IRQ-guarded section; result + epoch read as one pair). Same payload size, previously-zero byte: an older host ignores it and a newer host against an FW <= 33 board reads epoch 0 and falls back to its RUNNING gate, so PROTOCOL_VERSION stays 10 (the u32-flags precedent). EXPECTED_BRIDGE_FW_VERSION moves 33 -> 34 in the same change.
// 34→35: 2026-11-01 BUG-19 SUPPRESS-EDGE HOLD FLUSH. During a MOTOR_FB_STALE suppression the ODrive held its last Set_Input_Pos INCLUDING vel_ff and settled at input_pos + vel_ff/pos_gain (bench 2026-10-27: 0.05 rev past the last command; 0.0875 rev at the 3.5 rev/s LEAD_CLAMP_VELFF_LIMIT_RPS cap). On the first suppressed tick the interp now re-sends each lane's LAST TRANSMITTED frame once with vel_ff = 0: legs keep input_pos and torque_ff (gravity FF), the Hand keeps input_pos and its FW 22 tau drain now carries vel_ff = 0 (a tau == 0 Hand gets one hold frame). Only when fb_stale is the SOLE reason output is off (interp_set_output_enabled(allow, hold_flush)): never on an E-STOP latch, fatal, bus-down, guard DISABLED or the FW 34 arm shut, never during a cold-start move, never for the deferred Stow (it forces output on). The flush replaces the burst it follows, so the bus never carries more than the qualified 7-frame burst. Census interp_hold_flush_edges() (not uplinked). NO WIRE CHANGE — PROTOCOL_VERSION stays 10.
// 35→36: 2026-11-02 BUG-56 HAND STALL GUARD. The ACTIVATE / HAND_MOVE_TO ladder (leg_activate.cpp) now aborts the HAND when |iq_measured| >= HAND_STALL_IQ_A (25 A) AND |vel| <= HAND_STALL_VEL_RPS (0.5 rev/s) hold continuously for HAND_STALL_HOLD_US (300 ms; owner rule "no motion with high current for >= 300 ms aborts the move"): axis 6 is commanded IDLE and dropped from the ladder, the legs of an ACTIVATE carry on to their active pose (a Hand stall never drops the Platform). Incident 2026-11-02 16:52: an ODrive GUI save reset the Hand zero, ACTIVATE parked into the stop, the position loop wound up to ~70 A in 0.55 s and held it 5.5 s to MOTOR_OVER_TEMP. Named on the wire two ways, both previously-zero values: a HAND_MOVE_TO is answered ERR_REJECTED with the NEW outcome HAND_MOVE_STALLED = 4 (an older host prints outcome_4), and the hand's Diagnostic flags gain bit2 = activate_stall (sticky until the next ladder that targets the hand starts; flags is also a change-detect term for that bit, so the edge is sent at once). Legs are NOT guarded (no config-derivable leg stall threshold, and a leg abort IDLEs a loaded Platform). Same build, owner 2026-11-02 (BUG-57): the scheduled-playback stream STOP's hand deceleration SCHED_STOP_ACCEL_HAND_RPS2 (hardware_config.yaml trajectory_op.stream_stop_hand_accel_rps2) 3500 -> 4500 rev/s^2, the session hand acceleration limit, so a stall mid-brake stops as hard as the planner's brake seed (jerk bound unchanged at 350000). NO WIRE CHANGE to any layout: PROTOCOL_VERSION stays 10.
// 36→37: 2026-11-03 BUG-55 HAND C1 STOP. When the scheduled hand cover ends with no newer frame while the Hand moves UP faster than HAND_C1_STOP_MIN_UP_VEL_RPS (50 rev/s), the hand group shortens SCHED_GRACE_S to HAND_C1_STOP_GRACE_US (6 ms: the span-2 cubic continues, a frame landing inside it is promoted as before, so one late knot up to 56 ms after the previous stamp rides through) and, if the CONTINUED velocity is still upward above the threshold, stops at cover end + 6 ms: position and velocity continuous with the continued cubic, acceleration stepping to -SCHED_STOP_ACCEL_HAND_RPS2 (4500 rev/s^2) and held to v = A^2/(2J), then a jerk-limited ramp-out (SCHED_STOP_JERK_HAND_RPS3) to rest and HOLD. Before this the 20 ms grace plus the C2 stop carried a fast upward Hand to 13-16 rev against the 10.501 rev stroke clip (tools/probes/hand_stall_stop.py --option 2 --grace-ms 6: release-knot stop 8.30 / 9.79 rev at Apex 1.05 / 1.42 step, +0.71 rev to the clip at 1.42; 8 ms would leave +0.23). Slow or downward Hands and every leg lane keep the grace and the C2 stop unchanged. Tradeoff accepted: a frame landing more than 6 ms after an uncovered cover end during a fast upward stroke meets the stop and is refused (latched hold) instead of riding the 20 ms grace. Census interp_sched_hand_c1_stops() (not uplinked). NO WIRE CHANGE: PROTOCOL_VERSION stays 10.
// 37→38: 2026-11-03 BUG-58 SCHEDULED-LANE OBSERVABILITY. HeartbeatT2J GROWS 126→158 B (UDP PROTOCOL_VERSION 10→11): the cumulative leg_interp counters sched_superseded, sched_stale, sched_hand_c1_stops, sched_future_drops and sched_q_overflow (serial-only until now; sched_stops/expired/refused/demoted were already on the wire) plus a per-heartbeat-window frame-age census, rx_age = micros64() − the frame's t_start taken in the net task at queue entry (interp_on_setpoint, inside the existing queue IRQ-off section, O(1), off the 500 Hz ISR): window max rx_age_max_us (INT32_MIN when no stamped frame arrived) and four counts at 25 / 50 / 70 ms (70 = SCHED_EXHAUST_US, static_assert), read-and-reset by the heartbeat task (interp_sched_rx_age_take). Why: two LANE_REFUSED ends on 2026-11-03 had a clean host stream (forward gap ≤ 42 ms) while the firmware STOPped, so the cover expired between the bridge's send and promotion where nothing uplinked could see it. No behaviour change on any lane. Darkness against an FW ≤ 37 board is the INTENDED failure (a 126 B heartbeat read as 158 B would misread every counter).
// 38→39: 2026-11-05 BUG-66 / BUG-55 / BUG-42 / BUG-34 HAND C1 STOP GRACE 6→14 ms (owner decision 2026-11-05 ~23:20 AEDT). HAND_C1_STOP_GRACE_US 6000→14000 (decision point = 50 ms cover + 14 = 64 ms). On the 2026-11-05 Sitting the C1 stop fired 3 of 3 times mid-upstroke on a single missing hand frame (every drop counter 0, frame ages <= 27.6 ms, all frames sent by the host) and each firing ended the Attempt (latched hold, refused resume, 2x MAX_DEVIATION, 1x SPINOUT). A 14 ms grace lets a one-knot hole ride through when the next frame is under 14 ms old, while the release-knot C1 stop still fits the 10.501 rev stroke clip at Apex 1.00 (+0.47 rev) and 1.10 (+0.08); Apex 1.35 would overrun by 0.93 rev, so under FW 39 only Apex <= 1.10 is flown until BUG-66's hole counters land (tools/probes/hand_stall_stop.py --option 2 --grace-ms 14 1.00 1.10 1.35). Tradeoff accepted: a frame later than 14 ms after an uncovered cover end during a fast upward stroke still meets the stop. NO WIRE CHANGE: PROTOCOL_VERSION stays 11. EXPECTED_BRIDGE_FW_VERSION moves 38 -> 39 in the same change.
// 39→40: 2026-11-06 FEAT-41 / BUG-58 / BUG-66 STREAM-SOCKET RECEIVE QUEUE 1→8 + DOWNLINK LOSS ACCOUNTING. The stream socket kept QNEthernet's default queue of ONE packet, which a second datagram in the same 1 kHz task_net tick OVERWRITES; the host sends 40 Hz SETPOINT and 10 Hz HEARTBEAT_J2T to that one socket, so a heartbeat landing just after a setpoint deleted the setpoint. Measured: the scheduled-frame census ran 1.3-1.5 % short of the host's sent count in three Sittings, and every STOP on a clean host stream (both-lane at frame age > 20 ms, Hand C1 at > 6 ms) needed exactly one missing frame. STREAM_RX_QUEUE_CAPACITY = 8 (<= UDP_RX_DRAIN_BUDGET, FIFO, drained in the tick it fills: no added latency, no lane behaviour change). HeartbeatT2J GROWS 158→190 B (UDP PROTOCOL_VERSION 11→12) by eight cumulative u32: dn_rx_setpoints, dn_queue_dropped (the library's droppedReceiveCount), dn_seq_gaps, dn_crc_errors, sched_frames, sp_seq_drops, sp_no_hand, sp_no_sched. LINK DARKNESS against any FW <= 39 board until the lockstep flash is the intended failure. EXPECTED_BRIDGE_FW_VERSION moves 39 -> 40 in the same change.
// 40→41: 2026-11-07 HAND FAN RELAY. One ADDITIVE RpcMethod HAND_FAN_SET 0x63 (ArgHandFanSet mode/on_above_c/off_below_c), encoded as PlatformCanId::HAND_FAN_CMD 0x6E1 behind the shared relay gate, and HAND_FAN_STATUS 0x6E2 joins is_platform_reply_id so it uplinks as a PLATFORM_FRAME. No PROTOCOL_VERSION bump; no lane, guard or interp change. Pairs with Platform FW 9.
// 41→42: 2026-11-08 FEAT-46 / BUG-58 FIRMWARE STOP RECORD. Each scheduler STOP (cover + grace, or the Hand C1 stop) writes its group's record: the playing frame's t_start, the queue depth and head at the STOP, the last four queued frames' t_origin_us / mapped t_start / arrival (a per-group ring the net task keeps inside the queue's existing PRIMASK section), the next queued frame's (filled by the net task when it arrives) and the last wall-offset change > 1 ms (time_base_last_jump). HeartbeatT2J GROWS 190→380 B by sr_seq, sr_overwritten, sr_entry_wall_us, sr_play_start_rel_us, sr_q_head_rel_us, sr_ring_*, sr_next_*, sr_tb_*, sr_flags, sr_ring_n, sr_q_depth, so the bump IS a wire change: PROTOCOL_VERSION 12→13. Observability only: no lane behaviour change.
// 42→43: 2026-11-10 BUG-7 STATE_WRITE encodes the levelling offset as ROUNDED 0.1 mrad counts (PlatformState::TILT_COUNTS_PER_RAD, was a truncating cast to whole mrad) and refuses a finite value past the int16 span with ERR_BAD_ARGS. PROTOCOL_VERSION 13→14 is the lockstep guard: no frame layout changes, but a stale peer would read the offset ten times wrong.
// 43→44: 2026-11-18 LEG SCHEDULER GRACE 20→30 ms, THE HAND STAYS AT 20 ms (owner decision 2026-11-18: "Let's keep the hand at 20 ms and bring the legs to 30 ms"). SCHED_GRACE_S splits per lane group: SCHED_GRACE_LEG_S 0.030 (leg cover + grace 70→80 ms, SCHED_EXHAUST_LEG_US 80000) and SCHED_GRACE_HAND_S 0.020 (SCHED_EXHAUST_HAND_US 70000, unchanged); HAND_C1_STOP_GRACE_US (14 ms) unchanged, so the Hand lane is bit-identical to FW 43. Why: on the 2026-11-18 Sitting two Attempts ended on plain lateness with a forwarded lag of 21-23 ms against the 20 ms grace. A global 30 ms was withdrawn: it carried a Hand moving down at 70-100 rev/s past the 0 rev floor clip before its stop (the bench stroke-cut rung accepted at 20 ms was refused) and a Hand frame promoted 25-30 ms into the grace stepped past the Hand's 0.05 rev resume tolerance. Legs: 2.8-3.5 mm more travel before the stop at a constant 275-350 mm/s, 10-12 mm at the sitting-limit bound. Mixed case: a frame 70-80 ms after the playing frame's stamp is now promoted by the legs and met by the Hand's stop, judged by the Hand's resume rule exactly as at FW 43 (refused while armed: Hand latched, LANE_REFUSED at the host); FW 37's C1 stop already split the two groups at 64-70 ms. The HeartbeatT2J rx_age bucket edges stay 25/50/70 ms (70 = the Hand's cover + grace; rx_age_le70/gt70 unchanged). NO WIRE CHANGE: PROTOCOL_VERSION stays 14. EXPECTED_BRIDGE_FW_VERSION moves 43 -> 44 in the same change.
// 44→45: 2026-11-19 PLATFORM IMU RELAY (IDEA-20 P3a). IMU_REPLY 0x6E4 and IMU_STATUS 0x6E5 join is_platform_reply_id (PLATFORM_FRAME, the existing 8-slot ring: a few frames/s). IMU_DATA 0x6E6 goes to its own lock-free SPSC ring (imu_ring.h, IMU_RING_CAP 128, drop-newest, counted) filled in on_jugglebot_rx (task_can_rx) and drained at the 100 Hz telemetry tick into the ADDITIVE MsgType PLATFORM_IMU_BATCH 0x95 (24 frames per datagram, at most 4 datagrams per tick, cumulative rx/drop/hwm/sent/fail counters in every batch). Two ADDITIVE RpcMethods PLATFORM_IMU_CTRL 0x64 and PLATFORM_IMU_READ 0x65 encode IMU_CMD 0x6E3 behind the shared relay gate, both allowed while Armed, READ's gap raised to PlatformImu::BRIDGE_ARMED_MIN_GAP_10US (63 x 10 us) while fault_mpc_active(). No ABORT at arming. No PROTOCOL_VERSION bump (stays 14); no lane, guard, interp or task-priority change. Pairs with Platform FW 11. The held BUG-93 branch also claimed 45 and must renumber to 46.
// 45→46: 2026-11-15 BUG-93 (built as FW 44 on its held branch, renumbered to 45 on 2026-11-18 after the scheduler-grace FW 44 was flashed first, and to 46 on 2026-11-20 after FW 45 went to the Platform IMU relay, IDEA-20) the silence predicates no longer wrap on a stamp newer than the clock read. A SAFETY PREDICATE changed: any_present_leg_silent / all_present_legs_alive (the CAN_AXIS_SILENCE_TIMEOUT_US CAN_BUS_DOWN trip and its reconnect), first_silent_leg (the can_fault_leg latch), fault_hb_stale_mask, heartbeat_stale and the MOTOR_FB_STALE checks all age a task_can_rx-written timestamp through ONE helper, rx_older_than (now > ts && now - ts > limit), so a frame stamped by the priority-5 RX task after the priority-3 fault task captured `now` reads age zero (live), not ~2^64 (a one-tick false CAN_BUS_DOWN + Stow latched as leg 0xFF / age 0). NO WIRE CHANGE, PROTOCOL_VERSION stays 14, so only BRIDGE_FW_CHECK (not link health) says whether the fix is aboard.
// 46→47: 2026-11-22 IDEA-20 run-time capture rate. Relay::platform_imu_ctrl relays IMU_CMD SET_ODR 0x07 (Platform FW 13) as [0x07][odr_khz][0 x 6], odr_khz carried in ArgPlatformImuCtrl.reason exactly as FREEZE's reason is, the value judged by the Platform Teensy (1 or 2, else its ERR_BAD_ARGS; FROZEN or UPLOADING is its ERR_FROZEN); FW 46 answered SET_ODR ERR_BAD_ARGS and sent nothing. Allowed while Armed like the other IMU ops, behind the same shared relay gate (jugglebot_commands_allowed, TxCls::SAFETY), one frame per RPC. NO WIRE CHANGE (no MsgType, RpcMethod or arg struct), PROTOCOL_VERSION stays 14; no lane, guard, interp or task-priority change. The held BUG-123 branch also claimed 47 and must renumber to 48.
// 47→48: 2026-11-20 BUG-123 HAND STALL GUARD ON THE STREAMED LANE AND LATCHED HOLDS (owner decision 2026-11-20: "Let's go with 40 A / 1 rev/s / 150 ms, after which the hand motor should enter IDLE"). A SAFETY GUARD was added: whenever the ACTIVATE / HAND_MOVE_TO ladder does not own the Hand, |iq| >= HAND_LANE_STALL_IQ_A (40 A) AND |vel| <= HAND_LANE_STALL_VEL_RPS (1 rev/s) on every Hand Get_Iq sample for HAND_LANE_STALL_HOLD_US (150 ms, measured on sample stamps, a hole over HAND_LANE_STALL_GAP_US restarts it) commands the Hand IDLE (leg_activate.cpp hand_lane_stall_guard, task_homing 100 Hz) and latches FaultState HAND_STALL (fault_machine.cpp fault_notify_hand_stall: guard ESTOP, interp output gated, released only by CLEAR_ERRORS). Diagnostic flags bit3 DIAG_FLAG_LANE_STALL is the sticky per-axis record. AxisState gains iq_timestamp_us. The ladder guard (FW 36) is unchanged. ADDITIVE ON THE WIRE (a new FaultState value in the existing u8 field, a previously-zero Diagnostic bit): no layout change, PROTOCOL_VERSION stays 14. EXPECTED_BRIDGE_FW_VERSION moves 47 -> 48 in the same change.
// 48→49: 2026-11-23 BUG-105 HAND VEL_FF ZEROED ON EVERY SUPPRESS EDGE. On a Soft E-stop, a disarm or a link loss the Hand stays in Closed-loop (nothing commands it Idle) and held its last Set_Input_Pos INCLUDING vel_ff, settling at input_pos + vel_ff/35 (bench 2026-11-22: 0.284 rev at 10 rev/s; ~8.6 rev at the 300 rev/s HAND_VELFF_LIMIT_RPS cap), and the FW 22 tau drain re-sent that stale vel_ff. The FW 35 hold flush's HAND branch now keys off `!out_en && !coldstart` (every suppress reason) instead of s_hold_flush_ok: on the first suppressed tick after the Hand was on the wire the record's vel_ff = 0, so the tau != 0 drain carries vel_ff = 0 for its HAND_TORQUE_DRAIN_TICKS frames, and a tau == 0 session gets ONE hold frame (last transmitted input_pos, vel_ff = 0, torque_ff 0). The Hand now brakes to the last commanded position (deceleration bounded by the ODrive's own current limit). The LEGS' flush is UNCHANGED (MOTOR_FB_STALE only). A lane gap with output enabled is not a trigger; never during a cold-start move; nothing without a Hand record. Census interp_hold_flush_edges() now counts Hand-only edges (not uplinked). NO WIRE CHANGE — PROTOCOL_VERSION stays 14. EXPECTED_BRIDGE_FW_VERSION moves 48 -> 49 in the same change. Also in FW 49 (BUG-131 item 1): a ladder that targets the Hand drops a lane stall trip's still-refused IDLE (s_lane_idle_pending, cleared in leg_activate.cpp stall_reset_for_targets after that tick's retry), so it can no longer land mid-ladder; CLEAR_ERRORS alone does not drop it. Also in FW 49 (BUG-131 item 2): the lane stall guard counts a Get_Iq sample only while the Hand may be in CLOSED_LOOP (no fresh heartbeat, i.e. none within CAN_HEARTBEAT_STALE_US of the sample, reporting another state), because an IDLE ODrive keeps sending its last Iq and the frozen >= 40 A re-tripped the HAND_STALL latch ~150 ms after every CLEAR_ERRORS (bench 2026-11-23).
// 49→50: 2026-11-25 BUG-99 OBSERVABILITY AND PINS ONLY (nothing changes what the motors do on a live stamp). (A1) OVERFLOW-SAFE STAMP BOUND: interp_on_setpoint compares t_origin_us to the wall clock in UNSIGNED arithmetic and drops a stamp more than SCHED_STAMP_RANGE_US = 2^31 us (35.8 min) off in either direction, counted in sched_future_drops ("stamp out of range"); FW 49's signed mono + ((int64)t_origin − wall) overflowed for ~2 ms of stamps at 2^63 + wall, which passed the future check and were PROMOTED (now − t_start overflowed too). A live stamp is within ~0.3 s of the wall. (A2) static_assert Kp × MAX_LEAD_REV + LEAD_CLAMP_VELFF_LIMIT_RPS <= LEG_VEL_LIMIT_RPS on every leg (40 × 0.10 + 3.5 = 7.5 <= 12), YAML twin in test_config_drift.py. (Row 1) a CONSOLE-ONLY count of scheduled <-> legacy lane transitions while output is enabled ([hand7] xfer=, not uplinked). Native PINS of FW 49 behaviour for rows 1-3 (demotion step, offset-slew promotion step, legacy Mode 1 starvation). FEAT-28's gpio_poll PROVISIONAL comment retired (comment only). (FEAT-64) ADDITIVE UDP ENCODER_AGE (0x96, 22 B): per-axis encoder sample age (u16 us, saturating at 0xFFFE, 0xFFFF = no sample yet) sent each 100 Hz telemetry tick just BEFORE TELEMETRY with the identical t_teensy_us, from the pos_timestamp_us stamps send_telemetry already read; no new capture point, nothing reads it. NO EXISTING FRAME CHANGES: PROTOCOL_VERSION stays 14.
// 50→51: 2026-11-25 BUG-130 ACTIVATE_TO — one ADDITIVE RpcMethod 0x66 (ArgActivateTo, six f32 Leg targets): ACTIVATE(AXIS_ALL) to caller Leg targets, the Levelled Active pose the Jetson computes, so the Platform rises straight onto Level instead of to the uncorrected neutral. ONE enforcement point, activate_to_request: every target finite and within ACTIVATE_TO_BAND_REV (0.10 rev) of JBOp::ACTIVATE_POSITION_REVS[i], all six Legs present, else ERR_BAD_ARGS with nothing latched (never clipped); then exactly activate_request's gates in the same order. The SAME ladder (SETUP preamble, settle, one encode_leg_setpoint per axis, TRAP_TRAJ at GENTLE_MOVE_VEL_LIMIT_RPS, MONITOR against the latched target, PASSTHROUGH hand-off), the same Hand park at HAND_ACTIVATE_POSITION_REV, the same aborts. ACTIVATE (0x48) is unchanged and bit-identical: it latches the constants through the same target buffer. NO WIRE CHANGE to any existing message; PROTOCOL_VERSION stays 14, an FW <= 50 board answers 0x66 ERR_UNKNOWN_METHOD.
// 51→52: 2026-11-25 BUG-99 OWNER DECISIONS D1-D5 (behavioural; no wire change, PROTOCOL_VERSION stays 14). (D1, row 4a) ARMED RECONFIGURATION GATE: one predicate, Rpc::refused_while_armed, asked at send_axis_frame (every per-axis frame) and the REBOOT_ODRIVES AXIS_ALL branch: while fault_mpc_active() it answers ERR_REJECTED with nothing on CAN for SET_ABSOLUTE_POSITION, SDO_WRITE, SET_CONTROLLER_MODE, SET_VEL_GAINS, a Leg SET_POS_GAIN, SET_AXIS_STATE to anything but IDLE and REBOOT_ODRIVES (per axis, and the AXIS_ALL broadcast, which asks the same predicate itself: a reboot drops a live loop); CLEAR_ERRORS, SET_VEL_CURR_LIMITS, SDO_READ and SET_AXIS_STATE IDLE stay allowed; keyed on Armed, not on frames flowing, so the arming preamble (Hand CLOSED_LOOP + mode before mpc_active) passes. (D2, row 4b) PER-AXIS CLEAR SCOPE: only an AXIS_ALL CLEAR_ERRORS calls fault_notify_clear_errors (Soft E-stop, HAND_STALL, CAN_BUS_DOWN identity, every disarm cache); a per-axis clear calls fault_notify_clear_axis_errors(axis), that axis's disarm cache only. (D3, row 1) HELD CLOCK OFFSET: a full HAS_SCHED frame arriving unsynced stays SCHEDULED on the held offset while the output is enabled and a scheduled group is active, up to TIME_OFFSET_HOLD_MAX_US = 180 s since the last anchor (drift <= 3.6 ms at 20 ppm), then is dropped as unmappable (sched_future_drops) so the group stops and SETPOINT_STALE trips; a legacy -> scheduled entry while the output is enabled is checked like a RESUME against the recorded legacy command and a discontinuous one is refused into a LATCHED C2 stop. (D5, A3) JETSON-ONLY UDP: a datagram whose source is not JETSON_IP is dropped before decode, counted in crc_errors (uplinked) and a console-only foreign_src. (D4, row 3) the Legs' legacy Mode-1 hold is unchanged; I-FW-10 is scoped instead.
// 52→53: 2026-11-26 NO LEG LEAVES CLOSED-LOOP ABOVE STOW (I-FW-19; owner rule 2026-11-25: "A Leg should never be made IDLE unless the Platform is already at the Stow position. Once the Platform is at Stow, then any/all Legs can freely enter IDLE."; the Hand is exempt). No wire change: PROTOCOL_VERSION stays 14, no MsgType or struct change; the two new Diagnostic flags bits are additive and an older host masks them. (U1) New module leg_stow_gate.{h,cpp}: the predicate platform_at_stow (every present Leg fresh and CL-confirmed, IDLE or ENCODER_INDEX_SEARCH, or Closed-loop at rest inside the Stow window), the three wrappers odrive_set_state_tx / odrive_reboot_tx / odrive_sdo_write_tx that are the ONLY code allowed to build a Set_Axis_State, Reboot or SDO write (tests/firmware/test_leg_deenergise_lint.py forbids the raw encoders everywhere else; its allowlist is empty), the hold leg_freeze_tx, the per-Leg HELD mask and the refusal census. (U1b) rig_is_bench: exactly one ODrive and no Platform Teensy frame for 5 s on a transmittable bus, sticky toward robot, exempts the one-Leg bench (leg_idle_permitted = bench or at Stow). (U2) DEACTIVATE never IDLEs above Stow: an abort holds the Legs (nothing sent before the descent, a freeze on the commanded segment during it), a guard E-STOP after COMMAND lets the descent finish, the arrival IDLE goes through the gate, a single-Leg DEACTIVATE is refused while another present Leg is posed. (U3) ACTIVATE never IDLEs above Stow: a Soft E-stop, commands-not-allowed or timeout mid-rise returns the Platform to Stow under the gentle profile and IDLEs the Legs there, a pre-rise abort waits (bounded, CL_CONFIRM_WAIT_US, 400 ms since U8) for CL confirmation, and both ladders share one descent monitor. (U4) HOME(Leg) is refused unless every present Leg is IDLE (the firmware twin of ARMING_CONTRACT A6; the one-Leg bench exempt), Homing frames go through the gate as HOMING_OWNER, and the deferred stow IDLEs the Legs only once their encoders confirm Stow, holding them HELD after 10 s; a stow blocked at the reconnect tick starts when the blocking move ends. (U5, this unit) rpc.cpp: SET_AXIS_STATE on a Leg (any state but CLOSED_LOOP), REBOOT_ODRIVES (per Leg; AXIS_ALL refused whole, no Hand frame, latch not armed) and SDO_WRITE on a Leg go through the wrappers and answer ERR_REJECTED (existing code, nothing on CAN) when the Platform is not at Stow, so a Leg IDLE while Armed passes the Armed gate and is then refused by the Stow gate; a Hand IDLE always passes; Leg CLOSED_LOOP and any Leg SDO_WRITE are refused while homing_active(); the BUG-47 homing-abort IDLE is the single rpc.cpp HOMING_OWNER use; CLEAR_ERRORS(AXIS_ALL) clears every HELD bit; the Hand ball-sensor Function-Invoke (gpio_poll.cpp) goes through odrive_sdo_write_tx; Diagnostic flags bit4 DIAG_FLAG_LEG_HELD (0x10, per Leg) and bit5 DIAG_FLAG_RIG_BENCH (0x20); the firmware classifiers requires_platform_at_stow / home_requires_all_legs_idle (twins in teensy_link/rpc_args.py, pinned by tests/firmware/test_stow_gate_xref.py). Host: EXPECTED_BRIDGE_FW_VERSION 53. (U8) Both ladders send no motion target to any Leg until every target Leg has confirmed Closed-loop (legs_cl_confirm: a fresh heartbeat received at least CL_ENGAGE_SETTLE_US after its own CLOSED_LOOP command, reporting CLOSED_LOOP; the Hand is not in the wait and keeps the fixed 10 ms settle); a Leg with an error (active_errors or the cached disarm_reason) fails at once, a post-settle non-CLOSED_LOOP heartbeat with no error is waited for (a drive still engaging), and no confirmation within CL_CONFIRM_WAIT_US (raised 250 -> 400 ms, shared with ABORT_WAIT; tolerates an engage latency up to about 190 ms with one lost heartbeat) of the last CLOSED_LOOP command ends the wait; either takes the pre-motion abort (IDLE from Stow or on the bench, else hold, HELD), so no Leg is lowered or raised while another is free; a normal ladder starts its move up to about 100 ms plus the engage latency later (one more 99 ms period with one lost heartbeat). (Audit follow-up, 2026-11-26) a Leg counts as dropped out on a cached active_errors or disarm_reason too, so its Get_Error arriving before its heartbeat freezes the others at once instead of starting a return or continuing a descent; an arrival IDLE refused by a frame landing inside the tick is retried silently (Who::ARRIVAL_RETRY, no HELD); the deferred-stow CONFIRM timeout freezes at the measured position (no stopping distance, PASSTHROUGH-safe); a static_assert pins TRAP_ACC_LIMIT_RPS2 >= TRAP_DEC_LIMIT_RPS2 for the RETURN apex.
// 53→55: 2026-12-03 STOW CURRENT LIMIT (FEAT-76, I-FW-23; owner confirmed 8 A 2026-12-03). Every return to Stow (DEACTIVATE COMMAND, the ACTIVATE RETURN after a mid-rise abort, the fault machine deferred stow) runs each target Leg under JBOp::STOW_LEG_CURR_LIMIT_A (8 A, an ODrive Set_Limits frame, the one Homing sends) from just before its first Stow target; leg_stow_gate restores the flight limit at every end of the descent and at every Activate. Behavioural only: no wire change, PROTOCOL_VERSION stays 14. FW 54 is not skipped by accident: it names the stream-delivery work (offline/stall-fw54-int, PROTOCOL 15), which has not landed, so this change ships first as 55.
// 56→57 (U5 of the FW 57 ladder-lane work, PROTOCOL_VERSION 15→16): LADDER OWNERSHIP AND THE SAFETY BLOCK ON THE WIRE (I-FW-25).
//   ladder_owned_mask() (leg_stow_gate.cpp registry, published by ACTIVATE / DEACTIVATE / HOME / HAND_MOVE_TO / the deferred Stow);
//   rpc.cpp refuses SET_CONTROLLER_MODE / SET_VEL_CURR_LIMITS / SET_POS_GAIN / SET_VEL_GAINS / SET_ABSOLUTE_POSITION / SDO_WRITE /
//   SET_AXIS_STATE CLOSED_LOOP on an owned axis with ERR_LADDER_ACTIVE 0x000B (nothing on CAN); fault_set_mpc_active refuses an arm
//   (counted, one ARM_REFUSED event per ladder). HeartbeatT2J 380->428 B: flags bits 23-27 ladder active, phase / holding / owned
//   masks, leg_slew_clamps, leg_slew_excess_max, leg_tx_refused, lane_start_refused, stream_suppressed_ticks, ladder_tx_fail(+site),
//   txq_jb_overwrites, arm_refused_ladder, and the BUS_OFF episode fields + flags bit 28 (filled by the I-FW-26 episode timer, U6).
//   LADDER_EVENT (MsgType 0x98, PORT_EVENT, 137 B) for every ladder abort / abnormal end, sent like STOP_EVENT (ladder_event_tx.h).
// 55→56: the stall work formerly called "FW 54" (built on offline/stall-fw54-int as 53→54, renumbered to 56 at the 2026-12-03 merge with main's FW 55; the number 54 was never flashed and is skipped). It carries the deep Setpoint frames (UDP PROTOCOL_VERSION 14→15, so FW ≤ 55 and this host are dark to each other) and the STOP_EVENT on PORT_EVENT (I-FW-22), on top of FW 55's Stow current limit (I-FW-23), which it keeps unchanged. Its entries as built follow.
// 53→54 (as built, now part of 55→56): 2026-11-29 DEEP SETPOINT FRAMES, WIRE AND N-KNOT PLAYBACK (BUG-89 / FEAT-40 design A, unit U2a; UDP PROTOCOL_VERSION 14→15). The Setpoint grows 240→466 B by u3..u6, v3..v6 and two mandatory u8 depth fields, frame_knots ([3, 7]) and committed_knots ([2, frame_knots]); a frame with an out-of-range depth, or deeper than 3 without the full HAS_U1|HAS_U2|HAS_V1|HAS_V2 set, or with a non-finite knot inside its declared depth, is dropped whole exactly like a non-finite frame (no counter, the staleness clock not fed). The scheduler plays a frame of N knots over its N-1 Hermite spans: cover (N-1)T, exhaustion (N-1)T + the group's grace, the Hand C1 decision on the LAST span at (N-1)T + HAND_C1_STOP_GRACE_US, expiry at promotion at the frame's own (N-1)T. BEHAVIOUR-IDENTICAL to FW 53 for every frame declaring 3 knots (the depth this image ACCEPTS: SCHED_FRAME_KNOTS_ACCEPT_MAX = 3 refuses any deeper frame at ingest, because at N = 7 the leg MAX_DEVIATION guard still reads the promoted frame's u0 and would false-trip a leg moving faster than about 1.0 rev / 180 ms = 5.6 rev/s while the frame rides through a late successor, and the promotion rule for the tentative region is not in yet; unit U2b lifts the cap with both). committed_knots is carried and stored, not yet read. No grace, tolerance or guard value changed. UNIT U2b (same FW 54, unflown): the cap rises to 7; I-FW-20, a promotion while the playing frame is past its committed region plus grace ((committed_knots-1)T + grace; never for a frame whose knots are all committed, so every 3/3 frame keeps FW 53's rule) must pass the existing RESUME test, else the group stops at once from its current state (C1 for a fast-up Hand, else C2) and latches with the FW 53 refusal semantics; I-FW-21 (pending owner sign-off), the leg MAX_DEVIATION reference follows the played span with a lag of one (u0 through spans 0-1, then knot k-1 while span k plays; bit-identical to FW 53 for 3-knot frames); counters promo_step (F2: PLAY promotions accepted beyond the RESUME tolerances) and tent_refused, console only ([hand7] pstep= tref=). No grace, tolerance or guard threshold changed.
//   Same FW 56 (formerly FW 54), unit U5 (proposed I-FW-22): STOP_EVENT (MsgType 0x97, 216 B, additive) on the new PORT_EVENT 5007. The interp ISR captures each lane-group STOP entry (C1, C2, the I-FW-20 tentative-refusal stop, the FW 52 legacy-entry refusal stop), the first refusal of a stop (latch false→true) and each resume into an 8-deep single-producer ring, with the stop curve evaluated at its D (final_p = what the group holds); task_net sends it first thing on its next 1 ms pass and repeats it at +2 / +5 ms on one ev_seq (stop_event_tx.h). Downlink seq holes are counted per SOURCE PORT (one host sender = one counter; dn_seq_gaps is the sum), the split in the event and on the [diag] line. The heartbeat, the guards, every tolerance, the stop curves and the refusal rule are unchanged.

// ── Network (static, point-to-point /30) ─────────────────────────────────────
// IP octets and ports come from the generated udp_protocol.h (JbUdp::).
constexpr uint8_t  TEENSY_IP[4] = { JbUdp::TEENSY_IP_0, JbUdp::TEENSY_IP_1,
                                    JbUdp::TEENSY_IP_2, JbUdp::TEENSY_IP_3 };
constexpr uint8_t  JETSON_IP[4] = { JbUdp::TEENSY_IP_0, JbUdp::TEENSY_IP_1,
                                    JbUdp::TEENSY_IP_2, JbUdp::JETSON_IP_3 };
constexpr uint8_t  NETMASK[4]   = { 255, 255, 255, 252 };   // /30
// No gateway, no DHCP, no mDNS (static point-to-point link).

// ── CAN bus wiring (Teensy 4.1) — three subsystem-isolated buses (ADR-0013) ───
//  One FlexCAN_T4 peripheral per robot subsystem (supersedes the old two-bus
//  shared-aux / private-leg split). Pin directions below are the FlexCAN_T4
//  silicon-fixed DEF mux (FlexCAN_T4.tpp setTX/setRX, invoked by begin()) — the
//  library default that can_buses.cpp actually runs; these constants are
//  documentation only (nothing reads them; the peripheral picks its own pads).
//
//    CAN1 = Ball Butler bus     (BB Teensy only)                  TX 22 / RX 23
//    CAN2 = catching cone bus   (cone Teensy, often disconnected) TX  1 / RX  0
//    CAN3 = Jugglebot core bus  (6 leg ODrives + Hand ODrive +    TX 31 / RX 30
//           platform Teensy 4.0 + can-bridge)
//
//  CAN3 is the FD-capable peripheral, run classical 1 Mbps today to match the
//  classical-only ODrive firmware; a future CAN-FD upgrade is a config change,
//  not a rewire. All three buses carry the 100 Hz 0x7DD time-sync broadcast.
//  NB: ADR-0013 lists CAN2 and CAN3 TX/RX reversed — the
//  FlexCAN_T4 silicon mux above is authoritative.
constexpr uint32_t CAN_BITRATE  = CanBus::BAUD_RATE;   // 1 Mbps, all nodes agree
constexpr uint8_t  CAN1_TX_PIN  = 22;   // Ball Butler
constexpr uint8_t  CAN1_RX_PIN  = 23;
constexpr uint8_t  CAN2_TX_PIN  = 1;    // catching cone (FlexCAN_T4 DEF: TX=1, RX=0)
constexpr uint8_t  CAN2_RX_PIN  = 0;
constexpr uint8_t  CAN3_TX_PIN  = 31;   // Jugglebot core (FlexCAN_T4 DEF: TX=31, RX=30)
constexpr uint8_t  CAN3_RX_PIN  = 30;

// ── Status LED ────────────────────────────────────────────────────────────────
constexpr uint8_t  LED_PIN      = 13;          // Teensy on-board LED

// ── Axis layout (mirrors odrive.py groupings) ────────────────────────────────
constexpr uint8_t  NUM_LEGS     = JbUdp::NUM_LEGS;   // 6, node ids 0..5
constexpr uint8_t  HAND_AXIS    = NodeId::JUGGLEBOT_HAND;  // 6
constexpr uint8_t  NUM_AXES     = JbUdp::NUM_AXES;   // 7 (legs + hand) — cache + telemetry breadth

// ── Loop rates ────────────────────────────────────────────────────────────────
constexpr uint32_t INTERP_RATE_HZ      = 500;     // motor_guard DEFAULT_RATE_HZ
constexpr uint32_t INTERP_PERIOD_US    = 1000000u / INTERP_RATE_HZ;   // 2000 us
constexpr uint32_t TIME_SYNC_RATE_HZ   = 100;     // 0x7DD broadcast (can_node ts_period 0.01)
constexpr uint32_t TIME_SYNC_PERIOD_US = 1000000u / TIME_SYNC_RATE_HZ;
#if BENCH_SYSID_BUILD
constexpr uint32_t TELEM_RATE_HZ       = 250;     // bench-only: un-alias the ~14 Hz pos_gain-90 loop (4 ms task tick; configTICK_RATE_HZ=1000)
#else
constexpr uint32_t TELEM_RATE_HZ       = 100;     // motor-state uplink
#endif
constexpr uint32_t TELEM_PERIOD_US     = 1000000u / TELEM_RATE_HZ;
// BB_YAW_ESTIMATE (FW 28): the last BB YAW_ESTIMATE (0x7D8, ~150 Hz) must be
// younger than this, by bridge RX time, for the 100 Hz tick to forward it. 50 ms
// = 7 missed BB frames: a dark/old-firmware BB goes SILENT, never a stale yaw.
constexpr uint64_t BB_YAW_FRESH_US     = 50000u;
constexpr uint32_t HEARTBEAT_RATE_HZ   = JbUdp::HEARTBEAT_HZ;   // 10
constexpr uint32_t DIAG_HEARTBEAT_HZ   = 1;       // 1 Hz forced diagnostic/profile refresh
constexpr uint32_t FAULT_TASK_HZ       = 10;      // can_node fault cadence
constexpr uint32_t WATCHDOG_HZ         = 1;       // can_node 1 Hz heartbeat watchdog
// Homing monitor. 100 Hz ≈ the Iq update rate so the current EMA tracks
// can_node's per-reading cadence (a slower tick over-smooths → laggier, but still
// safe: it detects the stall later, never harder than the ODrive current limit).
constexpr uint32_t HOMING_RATE_HZ      = 100;

// Time-of-day drift re-sync interval (design range 10-60 s).
constexpr uint32_t TIMEOFDAY_RESYNC_MS = 30000u;  // 30 s

// ── FreeRTOS task table (priorities + stacks) ────────────────────────────────
//  Priority 6 (interp) is the HIGHEST — nothing preempts the 500 Hz tick.
//  Stacks are in StackType_t WORDS (4 bytes on Cortex-M7). Budgets are in
//  bytes; *_STACK is the word count = bytes / 4.
constexpr uint8_t PRIO_INTERP      = 6;   // leg_interp (hard deadline)
constexpr uint8_t PRIO_CAN_TX      = 5;   // CAN TX mailbox drain
constexpr uint8_t PRIO_CAN_RX      = 5;   // can_rx task (pumps all three buses)
constexpr uint8_t PRIO_UDP_RX      = 4;   // usb_rx (UDP downlink)
constexpr uint8_t PRIO_TIME_SYNC   = 4;   // time_sync_master
constexpr uint8_t PRIO_UDP_TX      = 3;   // usb_tx (telemetry uplink)
constexpr uint8_t PRIO_FAULT       = 3;   // fault_state
constexpr uint8_t PRIO_HOMING      = 2;   // leg_homing monitor (rare bench op)
constexpr uint8_t PRIO_WATCHDOG    = 2;   // watchdog
constexpr uint8_t PRIO_DIAG        = 1;   // diag / profiling

constexpr uint16_t STACK_INTERP    = 2048 / 4;   // 512 words
constexpr uint16_t STACK_CAN_TX    = 1024 / 4;
constexpr uint16_t STACK_CAN_RX    = 2048 / 4;
constexpr uint16_t STACK_UDP_RX    = 4096 / 4;
constexpr uint16_t STACK_TIME_SYNC = 1024 / 4;
constexpr uint16_t STACK_UDP_TX    = 4096 / 4;
constexpr uint16_t STACK_FAULT     = 2048 / 4;
constexpr uint16_t STACK_HOMING    = 1024 / 4;   // state machine + a few CAN sends
constexpr uint16_t STACK_WATCHDOG  = 1024 / 4;
constexpr uint16_t STACK_DIAG      = 8192 / 4;   // bumped from 1024 (7-arg printf overflowed), again from 4096
                                                 // for the 13-arg [canerrs] diagnostic printf (2026-07-05)

// ── Interpolator constants (PORTED 1:1 from motor_guard.py) ──────────────────
//  Source: ros_ws/src/jugglebot/jugglebot/motion/motor_guard.py constants block.
#if BENCH_SYSID_BUILD
// Bench-only: 100 Hz knots. SEG_T is the Hermite segment span and MUST equal the
// actual inter-knot interval — the interpolated velocity uses invT = 1/SEG_T and
// v1 = (u2-u1)/SEG_T, so a SEG_T that disagrees with the send cadence distorts the
// velocity profile (each segment re-latches at s = dt/SEG_T before completing). The
// Jetson harness must run --knot-hz 100 so knots actually arrive every 10 ms.
constexpr float    SEGMENT_T_S          = 0.010f;  // 100 Hz knots (matches --knot-hz 100)
#else
constexpr float    SEGMENT_T_S          = 0.025f;  // _mpc_segment_T (nominal MPC fine step)
#endif
// MAX_EXTRAP / EXTRAP_DECAY / JERK_EMA are NOT knot-cadence-derived: they are the
// missed-knot graceful-degradation windows (Taylor-extrapolate then decay velocity
// to a safe stop) and the jerk-EMA memory, all consumed ONLY when has_next is false.
// The bench harness streams Hermite (has_next true), where s is clamped to 1.0 and
// these never fire; and they are wall-clock safety ramps (a leg coasting to rest),
// not knot-count. Justify-KEEP at their absolute production values under both builds.
constexpr float    MAX_EXTRAP_DT_S      = 0.05f;   // MAX_EXTRAP_DT_S
constexpr float    EXTRAP_DECAY_DT_S    = 0.06f;   // EXTRAP_DECAY_DT_S
constexpr float    JERK_EMA_ALPHA       = 0.3f;    // JERK_EMA_ALPHA
// MAX_LEAD_REV lead-clamp: cap the commanded position at encoder ± this.
// Lowered 0.15 → 0.10 (2026-07-10 MAX_DEVIATION-runaway forensics). The ODrive
// legs run POSITION/PASSTHROUGH with LEG_POS_GAINS = 40 and the LEG_VEL_LIMIT_RPS
// pushed from hardware_config leg_vel_limit_rps (4.0 through 2026-07-15; 6.0 then
// 12.0 on 2026-07-16 — see logbook 2026-07-16-max-deviation-guard-tracking-lag.md).
// While the clamp is engaged the position error is pinned at MAX_LEAD_REV, so the
// position loop's velocity command is pos_gain × lead. At the old 0.15 that was
// 40 × 0.15 = 6.0 rev/s — ABOVE the THEN-4.0 vel_limit — so the loop saturated the
// limit, sprinted, overshot, braked (measured negative iq), and re-lagged: a ~6 Hz
// bang-bang limit cycle whose accumulated lead crossed MAX_DEVIATION_REV and latched
// the guard.
// At 0.10, 40 × 0.10 = 4.0 bounds the position-loop P-term (pos_gain × lead) to
// 4.0 rev/s — but that is the P-TERM ALONE. The ODrive's velocity setpoint is
// vel_ff + pos_gain × lead, and vel_ff is now PASSED THROUGH when the clamp engages
// (bounded to LEAD_CLAMP_VELFF_LIMIT_RPS = 3.5, no longer zeroed — see below).
// Against the OLD 4.0 vel_limit the P-term (4.0) EXACTLY equalled the limit, so when
// the clamp engaged the setpoint was already pinned at 4.0 by the P-term and vel_ff
// had ZERO room to add — every rev/s of feedforward was clipped, and the steady
// clamped sprint stayed vel_limit-bound. With the 2026-07-16 raises (4.0 → 6.0 → 12.0)
// the constraint becomes an INEQUALITY: 40 × 0.10 = 4.0 ≤ vel_limit, so the P-term sits
// well BELOW the limit and vel_ff regains genuine catch-up authority — the full 3.5
// VELFF cap now passes unclipped, making the clamp-engaged velocity setpoint top out at
// 4.0 + 3.5 = 7.5 rev/s (the VELFF cap, not vel_limit, is the binding bound). What the 0.10 +
// vel_ff-pass-through pair bought at 2026-07-10 was BOUNDARY CONTINUITY (no vel_ff
// discontinuity at clamp engage, a P-term no longer above the limit, killing the ~6 Hz
// limit cycle); the 6.0 raise converts the remaining P-term-EQUALS-limit saturation
// into usable catch-up headroom. MAX_LEAD stays 0.10 — do NOT change it; Kp·MAX_LEAD ≤
// vel_limit (the v2-bug constraint) is exactly what un-saturates the velocity setpoint.
constexpr float    MAX_LEAD_REV         = 0.10f;
// Feed-forward velocity cap applied to the interpolated vel_ff before it reaches the
// leg ODrive (2026-07-10 forensics). The lead clamp used to ZERO vel_ff whenever it
// engaged; that discontinuity (and the pos-loop sprint above) seeded the stutter.
// leg_interp now sends the TRUE interpolated vel_ff instead of zeroing it, bounded to
// this magnitude — kept below the drive vel_limit so a runaway command can never inject
// an over-vel_limit feedforward. NOTE (2026-07-16, vel_limit now 12): this 3.5 cap is now
// the BINDING clamp-engaged catch-up bound (Kp·MAX_LEAD + 3.5 = 7.5 rev/s ≈ 529 mm/s of
// leg speed); raising it toward ~10 is a flash item for the accel-FF chapter — keep it
// strictly below the drive vel_limit when raised.
constexpr float    LEAD_CLAMP_VELFF_LIMIT_RPS = 3.5f;
// FW 50 (BUG-99 A2): the prose invariant above, compiled. For every leg,
// pos_gain × MAX_LEAD_REV + LEAD_CLAMP_VELFF_LIMIT_RPS <= LEG_VEL_LIMIT_RPS
// (today 40 × 0.10 + 3.5 = 7.5 <= 12): a clamp-engaged velocity setpoint never
// reaches the drive's vel_limit, so the clamp cannot re-enter the 2026-07-10
// saturated limit cycle. A gain or limit edit in hardware_config.yaml that breaks
// it now fails the build instead of the bench. Python twin over the YAML:
// tests/firmware/test_config_drift.py::test_lead_clamp_velocity_headroom_*.
constexpr bool lead_clamp_velocity_headroom_ok() {
  for (int i = 0; i < 6; ++i)
    if (ODriveDefaults::LEG_POS_GAINS[i] * MAX_LEAD_REV + LEAD_CLAMP_VELFF_LIMIT_RPS
        > ODriveDefaults::LEG_VEL_LIMIT_RPS)
      return false;
  return true;
}
static_assert(lead_clamp_velocity_headroom_ok(),
              "Kp x MAX_LEAD_REV + LEAD_CLAMP_VELFF_LIMIT_RPS must stay <= LEG_VEL_LIMIT_RPS on every leg");
// MAX_DEVIATION_REV (E-stop): raw streamed u0 vs encoder guard, checked at FAULT_TASK_HZ
// (fault_machine.cpp). Raised 0.5 → 1.0 (2026-07-16 max-deviation-guard-tracking-lag
// forensics). Three guard E-STOPs latched during the S4 limit-ramp bench session at
// leg-vel 200 mm/s (trip deviations 0.52 / 0.55 / 0.56 rev, always leg 1 first, always
// at move onset). Those deviations were LEGITIMATE velocity-loop lag under coordinated-
// move load — the reflected platform inertia (~5-20× the bare rotor J_eff) makes the
// velocity loop lag the commanded ramp, and the deficit integrates into position
// deviation superlinearly with velocity (0.17-0.22 rev at 100 mm/s, ~0.41 at 160,
// 0.52-0.56 at ~190) — NOT runaway (peak iq_setpoint 8.7 A of 10 A, peak vel 2.2 of
// 4.0 rev/s: never current- nor velocity-railed). The guard watches the RAW streamed
// u0 against the encoder PRE lead-clamp, so it counts exactly the command-space lag the
// lead clamp deliberately tolerates. Raising it adds ZERO physical excursion for
// command-side faults: the executed command is bounded independently by the lead clamp
// (enc ± MAX_LEAD 0.10) + the stroke clamp + the ODrive position clip. The accepted cost
// is the encoder-side-runaway detect distance: 0.5→1.0 rev ⇒ 35→70 mm before a true
// encoder-side runaway latches (still caught; the firmware MAX_MOTOR_VEL_RPS = 16.5
// overspeed guard is unchanged). NOTE: the legacy Jetson-side MPC-path guard
// (motor_guard.py MAX_DEVIATION_REV) deliberately stays 0.5 — it has seen none of this
// data and its path is dormant on the mvp branch; re-decide when the MPC path revives.
// See logbook 2026-07-16-max-deviation-guard-tracking-lag.md.
constexpr float    MAX_DEVIATION_REV    = 1.0f;
// MAX_MOTOR_VEL_RPS = ODRIVE_TRAP_VEL_LIMIT_RPS * 1.1 (10% noise margin).
constexpr float    MAX_MOTOR_VEL_RPS    = ODriveDefaults::TRAP_VEL_LIMIT_RPS * 1.1f;  // 16.5

// ── Hand-lane (axis 6) guard constants — unified-7dof FW 17 ──────────────────
//  OWNER-SIGNED 2026-08-30 (Phase 0 Decision 4,
//  logbook/2026-08-30-unified-7dof-planner-phase0-probes.md). The leg constants
//  above are LEG numbers and must NEVER be applied to axis 6: the hand runs
//  13× leg speed, so the leg values are either dead weight (a deviation bound
//  the stroke can't reach) or a stall (a 0.10 rev lead clamp that clips every
//  peak-speed throw — the S1/S2 silent-stall failure mode at 13× the speed).
//
//  MAX_DEVIATION_HAND_REV (2.5 rev = 79.1 mm): VELOCITY-COMPENSATED BOTH SIDES
//  — the residual is (interpolated command now) − (fb + fb_vel·age), computed
//  in the 500 Hz interp tick; the 10 Hz fault task latches the E-STOP off the
//  tick's verdict (fault_machine.cpp). A static worst-lag bound was ruled out
//  by arithmetic: honest apparent deviation at 221 rev/s sums to 8.6–11.3 rev
//  against a 10.701 rev stroke (FW 18, 2026-09-08; was 10.8) — a guard that
//  cannot fire before the hard stop.
//  Ships OBSERVE-FIRST (leg_interp.cpp `hand7 arm` console switch, boot
//  default observe): report the max residual at the first sitting, arm the
//  trip at the second — an observe-only guard left forever is a guard that
//  does not exist (Phase 0 Open Question 4 names the second sitting's step).
constexpr float    MAX_DEVIATION_HAND_REV = 2.5f;
//  MAX_LEAD_HAND_REV (2.0 rev = 63.3 mm): the lead clamp anchor is the
//  AGE-EXTRAPOLATED encoder (fb + vel·age) — freshness-aware, because a
//  freshness-blind clamp needs 5.0 rev (46 % of stroke) to avoid clipping
//  legitimate commands, and the naive leg-time-equivalent (1.3 rev) sits below
//  the 3.5 rev staleness term and clips EVERY peak-speed throw. The REQUIRED
//  lead-duty counter lives beside the clamp (interp_hand_lead_clamp_ticks —
//  [hand7] console + lead_clamp_mask bit 6): non-zero duty during a throw is a
//  hard-abort-the-sitting signal (the FW 14 clamp-duty-0 precedent).
constexpr float    MAX_LEAD_HAND_REV      = 2.0f;
//  HAND_VELFF_LIMIT_RPS (300): the coupled fifth constant. The legs'
//  LEAD_CLAMP_VELFF_LIMIT_RPS is 3.5 — a mechanical port would be a 51×
//  feedforward cut, i.e. the velocity FF silently ceasing to exist on the
//  fastest axis in the machine. 300 = the owner-signed hand velocity CEILING
//  (above any planned hand speed, below the 327.67 rev/s int16 wire
//  saturation), tied to the config chain rather than a literal.
constexpr float    HAND_VELFF_LIMIT_RPS   = TrajOp::HAND_VEL_CEILING_RPS;   // 300
//  Hand overspeed E-STOP bound (fault_machine.cpp): ~1.15× the 300 rev/s
//  ceiling = 345. The planner cap (200/300) is otherwise the only practical
//  hand overspeed guard — the leg loop correctly excludes axis 6 and the next
//  backstop is the ODrive's own 1200 rev/s trip.
constexpr float    HAND_MAX_MOTOR_VEL_RPS = TrajOp::HAND_VEL_CEILING_RPS * 1.15f;   // 345
//  (HAND_SETTLE_BAND_REV / HAND_SOURCE_SETTLE_VEL_RPS lived here as the
//  hand_source switch's settle gate. Both went with the latch at FW 21
//  (skill-stack R1): there is no switch to gate, so the firmware has no
//  consumer, and the host config chain is now the SINGLE source of the settle
//  band (INVARIANTS.md item 9 — no timing/geometry twin).

// ── Staleness / liveness thresholds (PORTED 1:1) ─────────────────────────────
//  motor_guard.py: MPC_CMD_STALENESS_S=0.25, MOTOR_FB_STALENESS_S=0.15.
//  can_node.py:   _HEARTBEAT_TIMEOUT_S=2.0 (CAN heartbeat watchdog).
constexpr uint32_t SETPOINT_STALENESS_US = 250000u;   // 0.25 s → E-STOP (link-fault trigger)
constexpr uint32_t MOTOR_FB_STALENESS_US = 150000u;  // 0.15 s → suppress commands
// HAND_DEV_FRESH_US (FW 27) — the hand deviation guard's anchor-freshness gate.
// The 500 Hz hand residual is (raw command) − (fb + fb_vel·age): the encoder
// extrapolated on its last REPORTED velocity. Mid-stroke that velocity is
// frozen while the hand keeps accelerating, so the anchor's own error grows as
// ½·a·age² and crosses the 2.5 rev MAX_DEVIATION_HAND_REV band at ~36 ms of age
// at 3900 rev/s² (~54 ms at attempt 2's measured 1700 rev/s² stroke) with NO
// real deviation at all. Healthy hand anchor age is 1–10 ms (100 Hz encoder
// frames); the ODrive-side frame-drop class (plans/active/leg-bus-frame-drops.md)
// produces gaps up to ~100 ms at ~2 episodes per streaming minute. R5 sitting 4
// attempt 2 (2026-10-04 1791104246.0) latched MAX_DEVIATION on axis 6 with
// u0 9.6116 vs fb_ex 6.3405 — an anchor 99.9 ms old (frozen at 1.213 rev /
// 51.30 rev/s) whose true residual was ~0.4–1.4 rev: a FALSE trip. So an
// exceed tick counts toward the latch only when the raw (pre-cap) anchor age
// is <= this bound, 30 ms: above the healthy 10 ms with margin, below the
// 36 ms where extrapolation error alone fills the band.
// TRADE-OFF (accepted): a GENUINE runaway that coincides with a feedback gap
// is not seen by this guard for the gap's length (measured <= ~100 ms). That
// window is bounded: past MOTOR_FB_STALENESS_US (150 ms) the fault task's
// MOTOR_FB_STALE now suppresses output for the hand too (fault_machine.cpp,
// FW 27), detected at the next 10 Hz poll — so <= ~250 ms of age worst case —
// and throughout it the hand lead clamp still holds the transmitted command
// within MAX_LEAD_HAND_REV of the (age-capped) anchor and the stroke clip
// holds [0, HAND_MOTOR_MAX_POSITION].
constexpr uint32_t HAND_DEV_FRESH_US = 30000u;   // 30 ms
static_assert(HAND_DEV_FRESH_US < MOTOR_FB_STALENESS_US,
              "the deviation freshness gate must sit inside the staleness cap, "
              "or the cap would decide what the guard sees");
// LEG_ANCHOR_STALE_US (FW 31) — the leg lead clamp's stale-anchor CENSUS threshold,
// NOT a behaviour switch. The clamp's dead-reckoned anchor (leg_interp.cpp
// interp_isr, leg_clamp_anchor()) follows the command continuously from age 0 and
// freezes at MOTOR_FB_STALENESS_US; this constant only decides which ticks the
// per-leg stale_anchor_ticks counter (LegClampDiag 0x94) counts. Measured on the
// robot 2026-10-24 (/cache_diag age_max_us over two Sittings): healthy per-leg
// anchor age p95 <= 10.1 ms (one 10 ms encoder refresh), the ODrive frame-drop
// class 76-108 ms, nothing between. 30 ms = 3x the refresh, the same figure the
// hand deviation guard uses as its freshness gate (HAND_DEV_FRESH_US), and well
// below the 76 ms floor — so a non-zero count over a window is a frame-drop
// episode on that leg, never jitter.
constexpr uint32_t LEG_ANCHOR_STALE_US = 30000u;   // 30 ms
static_assert(LEG_ANCHOR_STALE_US < MOTOR_FB_STALENESS_US,
              "the stale-anchor census threshold must sit inside the anchor's age cap");
// LEG_ANCHOR_SHIFT_SLEW_REV (FW 32) — the most the dead-reckoned anchor shift may
// grow in one 500 Hz tick: the drive's vel_limit (ODriveDefaults::LEG_VEL_LIMIT_RPS,
// generated from hardware_config leg_vel_limit_rps, 12 rev/s) times the tick, 0.024
// rev. FW 31 let the shift follow the raw command exactly, so a command DISCONTINUITY
// landing while a leg's frame was aged passed unclamped until the next frame (up to
// the 150 ms cap — the P1 pinned exposure). With the bound the step is ramped at
// vel_limit behind the clamp instead. A stream at or below vel_limit never meets it
// (the oval's fastest planned leg move is ~8.5 rev/s), so on every legit command this
// is FW 31 exactly; at age 0 the shift is reset, not slewed, so FW 30 bit-identity
// holds. plans/archived/leg-lead-clamp-age-aware.md P2.
constexpr float LEG_ANCHOR_SHIFT_SLEW_REV =
    ODriveDefaults::LEG_VEL_LIMIT_RPS * (float)INTERP_PERIOD_US * 1e-6f;   // 0.024 rev/tick
static_assert(LEG_ANCHOR_SHIFT_SLEW_REV > 0.0f && LEG_ANCHOR_SHIFT_SLEW_REV < MAX_LEAD_REV,
              "the shift slew must be positive and below one lead band per tick");
// I-FW-24 (FW 57 U1): THE LEG POSITION CHOKE, leg_position_tx() in leg_interp.cpp.
// Every Leg Set_Input_Pos it sends lies within V_b x max(dt, INTERP_PERIOD_US) +
// LEG_TX_SLEW_EPS_REV of the last frame sent to that Leg (dt measured, capped at
// LEG_TX_GAP_US), or moves a STREAM frame toward the Leg's clamp anchor inside the
// lead band, or (no frame sent to the Leg within LEG_TX_GAP_US, or the record was
// invalidated) is measured from the clamp anchor, refused outright while the encoder
// is older than MOTOR_FB_STALENESS_US. A frame past the bound is clamped onto it and
// counted (interp_leg_slew_clamps), never dropped and never a Fault.
//   V_b = LEG_STREAM_SLEW_RPS for the stream (owner 2026-12-07: 0.0185 rev per
//   500 Hz tick = 9.25 rev/s, hardware_config leg_stream_backstop_rps), and
//   LEG_LANE_SLEW_RPS for the Leg lane (FW 57 U2; 0.005 rev per tick = 2.5 rev/s).
constexpr uint32_t LEG_TX_GAP_US       = 3u * INTERP_PERIOD_US;                      // 6 ms
constexpr float    LEG_STREAM_SLEW_RPS = ODriveDefaults::LEG_STREAM_BACKSTOP_RPS;    // 9.25 rev/s
constexpr float    LEG_LANE_SLEW_RPS   = JBOp::GENTLE_MOVE_VEL_LIMIT_RPS;            // 2.5 rev/s
constexpr float    LEG_TX_SLEW_EPS_REV = 1e-6f;   // float rounding: the lane cruises exactly on its bound
static_assert(LEG_STREAM_SLEW_RPS > 0.0f && LEG_STREAM_SLEW_RPS <= ODriveDefaults::LEG_VEL_LIMIT_RPS,
              "the stream backstop must be positive and no faster than the drive's own vel_limit");
static_assert(LEG_LANE_SLEW_RPS > 0.0f && LEG_LANE_SLEW_RPS < LEG_STREAM_SLEW_RPS,
              "the lane bound must be positive and tighter than the stream's");
// The lead-clamped catch-up (Kp x MAX_LEAD_REV + LEAD_CLAMP_VELFF_LIMIT_RPS, 7.5 rev/s
// today) must stay under the backstop, or every clamp-engaged catch-up is clamped twice.
constexpr bool leg_stream_backstop_above_catch_up() {
  for (int i = 0; i < 6; ++i)
    if (ODriveDefaults::LEG_POS_GAINS[i] * MAX_LEAD_REV + LEAD_CLAMP_VELFF_LIMIT_RPS
        >= LEG_STREAM_SLEW_RPS)
      return false;
  return true;
}
static_assert(leg_stream_backstop_above_catch_up(),
              "Kp x MAX_LEAD_REV + LEAD_CLAMP_VELFF_LIMIT_RPS must stay below LEG_STREAM_SLEW_RPS on every leg");
// THE LEG LANE (FW 57 U2, leg_interp.cpp lane_tick): bridge-generated Leg ramps.
// Cruise LEG_LANE_SLEW_RPS (2.5 rev/s = 0.005 rev per 500 Hz tick, exactly the
// choke's lane bound), brake LANE_DEC_RPS2 (30 rev/s^2: 2.5 rev/s to rest in
// 0.104 rev and 83 ms), acceleration chosen per goal (the deferred Stow keeps its
// STOW_ACCEL_RPS2 = 10, owner Q3; the ladders take 30 from FW 57 U3).
// LANE_ARRIVE_DV_TICKS: the lane lands on its goal at rest only from a speed of at
// most this many braking decrements (2 x 30 x 2 ms = 0.12 rev/s); a faster arrival
// (a goal moved inside the stopping distance) overshoots and comes back instead.
constexpr float LANE_DEC_RPS2         = JBOp::LADDER_DEC_LIMIT_RPS2;   // 30 rev/s^2
constexpr float LANE_ARRIVE_DV_TICKS  = 2.0f;
static_assert(LANE_DEC_RPS2 > 0.0f, "the lane must brake");
// One braking constant for the lane and the freeze: leg_stow_gate.cpp's stopping
// point (pos + v|v| / (2 x TRAP_DEC_LIMIT_RPS2)) and the RETURN apex bound assume the
// Leg brakes at TRAP_DEC_LIMIT_RPS2 (FW 57 design section 4).
static_assert(LANE_DEC_RPS2 == ODriveDefaults::TRAP_DEC_LIMIT_RPS2,
              "the lane's brake must equal the freeze formula's TRAP_DEC_LIMIT_RPS2");
// AXIS SILENCE (FW 23) — the FATAL predicate. A PRESENT leg that has sent NO
// frame OF ANY KIND on the Jugglebot bus for this long is silent → CAN_BUS_DOWN
// (output suppressed, deferred stow armed). Renamed from CAN_HEARTBEAT_TIMEOUT_US
// with the same 2.0 s value: until FW 23 the fatal predicate read ONLY the 10 Hz
// ODrive heartbeat, so 20 consecutive lost heartbeats stowed the machine while the
// SAME leg's 100 Hz encoder stream kept arriving (2026-09-15: two CAN_BUS_DOWN
// trips, 0 CAN errors, ring leak 0, worst encoder age 95 ms). Liveness is now the
// union of every cyclic stream the node emits (AxisState::last_rx_us), which is
// ~272 frames/s/leg instead of 10 — the same 2.0 s window now needs ~544 lost
// frames, not 20.
constexpr uint32_t CAN_AXIS_SILENCE_TIMEOUT_US = 2000000u;  // 2.0 s → fatal_can_error
// HEARTBEAT staleness (FW 23) — DIAGNOSTIC ONLY, never a fault. Deliberately
// SHORTER than the silence timeout (5 lost heartbeats, not 20) so the
// HeartbeatT2J HB_STALE_MASK is SENSITIVE to the load-gated per-leg frame loss
// that plans/active/leg-bus-frame-drops.md tracks: the dropout is the thing to
// report, and reporting it must not be gated on the threshold that stows.
constexpr uint32_t CAN_HEARTBEAT_STALE_US = 500000u;     // 0.5 s → HB_STALE_MASK bit (report-only)
// Ball Butler heartbeat (CAN1) is tighter: BB broadcasts at 10 Hz and the
// production timeout (can_node._bb_heartbeat_timeout_s = proto.BB_HEARTBEAT_TIMEOUT_MS
// / 1000) is 0.5 s — only 5 missed heartbeats vs the ODrive's 20. Reused 1:1 here.
constexpr uint32_t BB_HEARTBEAT_TIMEOUT_US = BallButler::HEARTBEAT_TIMEOUT_MS * 1000u;
// Bus-partner presence window (generalised 2026-07-05 from CONE_PRESENT_STALENESS_US).
// EVERY can_*_send() gates its TX on "some partner frame arrived on this bus within
// this window" — never transmit into a bus with no recently-seen partner. Un-ACKed TX
// into a dead/unpowered bus retransmits forever, pins TEC at the error-passive
// threshold (128), and during supply transitions can push through to bus-off — the
// sticky BUSOFF/tec=254 pollution diagnosed in the 2026-07-05 marginal-CAN3
// investigation. Originally shipped for CAN2 only (cone-absent tolerance); the failure class is identical on
// all three buses (CAN1 pinned tec=128/passive from a Ball-Butler-absent window, CAN3
// reached BUSOFF across robot-supply cycles). A partner counts as "present" if any
// frame arrived within this window; generous so a brief silence (e.g. the ~3.5 s
// worst-case ODrive reboot gap) doesn't blip the gate — and on CAN3 the Platform
// Teensy's 2 Hz TRAFFIC_REPORT keeps the bus "present" through ODrive-only outages.
constexpr uint32_t BUS_PARTNER_STALENESS_US = 5000000u;  // 5.0 s
// How long live error-PASSIVE confinement must PERSIST before the CAN3 command
// gate refuses commands (classify_command_gate in can_buses.h; the observability
// classifier classify_bus_health is deliberately NOT debounced). BUS_OFF is exempt
// — it refuses instantly.
//
// SIZED BY THE DECAY-PUMP ARITHMETIC, NOT by the observed flap distribution —
// picking a threshold that makes a symptom disappear is tuning-to-green, and the
// 2026-07-29 wire errors are still unexplained (layer 2 of that investigation is
// open pending the bench A/B). The physics: TEC climbs +8 per errored TX and
// decays −1 per successful one, so recovery time is set by the SUCCESSFUL TX rate.
// CAN3's floor is the 100 Hz 0x7DD time-sync broadcast (the only TX that survives
// an idle robot — leg_interp is silent when the output gate is closed), so
// climbing back from TEC ≈ 160 to the 127 error-active boundary takes ~330 ms.
// 1.0 s therefore sits comfortably above every excursion a self-healing bus can
// produce at the minimum TX rate, while staying WELL under the 2.0 s
// CAN_AXIS_SILENCE_TIMEOUT_US staleness term — so the gate is never slower to react
// than the path sitting beside it.
constexpr uint32_t CAN_PASSIVE_SUSTAIN_US = 1000000u;    // 1.0 s
// Jetson UDP link: declare lost after LINK_LOST_MISSES missed heartbeats.
constexpr uint32_t JETSON_LINK_TIMEOUT_US =
    (1000000u / HEARTBEAT_RATE_HZ) * JbUdp::LINK_LOST_MISSES;   // 500 ms

// ── Fault state machine constants (PORTED 1:1 from can_node.py / motor_state.py) ─
//  motor_state.py: max_soft_reset_attempts = 1 (the cap exists because of a real
//  soft-reset bounce-loop incident — DO NOT raise it without that context).
constexpr uint8_t  MAX_SOFT_RESET_ATTEMPTS = 1;
//  odrive.py ERR_DC_BUS_UNDER_VOLTAGE = 512.
constexpr uint32_t ERR_DC_BUS_UNDER_VOLTAGE = 512u;

// Reboot-in-progress watchdog-suppression window (see logbook 2026-06-30-canbridge-phase6-reboot-latch). A REBOOT_ODRIVES RPC
// arms fault_notify_reboot_started(), which suppresses the CAN3 CAN-loss detector
// for this bounded window so the deliberate ODrive-reboot silence is NOT read as a
// real CAN loss (which would falsely arm the 2026-05-19 deferred stow). Sized to the
// MEASURED reboot→first-leg-heartbeat latency + margin: 2.3–3.5 s across 3 bench runs
// (motor power off, 2026-06-30, tools/probes/canbridge_reboot_latch_probe.py) + ~2.5 s
// headroom for reboot variance / ODrive cold-boot — NOT the untuned ~10 s can_node
// assumed. With the fresh-heartbeats-after-stale release, a normal reboot releases the
// latch the instant the legs return (well before this deadline), so this deadline only
// bounds the FAILURE case (legs never return); during it the ODrives autonomously hold
// their last setpoint (safe — the deferred-stow inversion), so the blind-spot cost is
// a bounded delay of the eventual safe-stow, never a collapse.
constexpr uint64_t REBOOT_WATCHDOG_SUPPRESS_US = 6000000ULL;  // 6.0 s

// Deferred-stow profiled descent (mirrors can_node _gently_move_to_setpoint):
// velocity-limited move to the off pose at the same limit on_shutdown uses.
constexpr float GENTLE_MOVE_VEL_LIMIT_RPS = JBOp::GENTLE_MOVE_VEL_LIMIT_RPS;  // 2.5
// ACTIVATE_TO (FW 51, BUG-130): how far a caller Leg target may sit from the
// constant Active pose JBOp::ACTIVATE_POSITION_REVS[i]. The Levelled Active pose is
// the constant pose counter-rotated by the measured Level offset; the worst Leg
// moves 0.050 rev (3.55 mm) per degree of correction in the worst direction
// (IK probe 2026-11-25, linear to 3 deg), and the measured correction is 0.574 deg
// (BUG-130: 0.027 rev, 1.88 mm worst Leg). 0.10 rev = 7.1 mm = a 2.0 deg correction:
// 3.5x the measured one. A larger request means the Level is wrong or the host
// sent something else (mm for rev, another height): refused, never clipped.
constexpr float ACTIVATE_TO_BAND_REV = 0.10f;
constexpr float STOW_OFF_POSE_REV = 0.0f;    // off pose = fully retracted (can_node stows to 0.0)
constexpr float STOW_DONE_EPS_REV = 0.01f;   // legs within this of the off pose ⇒ stow complete
// ── The Stow window (FW 53, I-FW-19, leg_stow_gate.cpp) ───────────────────────
// A Closed-loop Leg is "at Stow" for the de-energise gate iff its fresh encoder
// reads inside [STOW_WINDOW_MIN_REV, STOW_OFF_POSE_REV + TARGET_REACHED_POS_TOL_REV]
// and |vel| <= TARGET_REACHED_VEL_TOL_RPS. The lower bound is DERIVED, not a
// literal: a homed Leg on its bottom stop reads -Homing::LEG_ABS_POS_REV in
// Jugglebot sign (encode_set_absolute_position does not sign-flip, the RX decode
// does), so the window must reach it plus the arrival tolerance. About 7.7 mm
// wide (1 rev ~ 70 mm): an IDLE from anywhere in it drops < 8 mm onto the stop.
// The upper bound and the velocity term are DEACTIVATE's own arrival constants,
// so DEACTIVATE's arrival test always implies the gate (pinned below and by
// tests/firmware/native/test_leg_stow_gate.cpp).
constexpr float STOW_WINDOW_MIN_REV =
    -Homing::LEG_ABS_POS_REV - JBOp::TARGET_REACHED_POS_TOL_REV;   // -0.11 rev
static_assert(STOW_WINDOW_MIN_REV < STOW_OFF_POSE_REV,
              "the Stow window must contain the off pose");
static_assert(STOW_WINDOW_MIN_REV <= STOW_OFF_POSE_REV - JBOp::TARGET_REACHED_POS_TOL_REV,
              "DEACTIVATE's arrival band [off - tol, off + tol] must lie inside the Stow window");
// How long after the bridge's last CLOSED_LOOP command to a Leg a heartbeat must
// be received before its reported state counts for the gate: a heartbeat cached
// before the command (<= 100 ms at 10 Hz) still says IDLE. 10 ms, the ladders'
// SETUP settle (leg_activate/leg_deactivate SETTLE_SETUP_US). The ODrive's CL
// engage latency is assumed, not measured (fw53_design.md section 9).
constexpr uint64_t CL_ENGAGE_SETTLE_US = 10000ull;   // 10 ms
// The one-Leg bench is exempt from the Stow gate (owner, 2026-11-25): rig_is_bench()
// in leg_stow_gate.h. It reads "bench" only after exactly one ODrive axis and no
// Platform Teensy frame have been heard for this long, counted from the LATER of the
// first axis frame since boot and the Jugglebot bus last becoming transmittable
// (ESR1.SYNCH). Sized so a robot whose drives come up one by one cannot be caught
// between its first and second drive: an ODrive heartbeats at 10 Hz (100 ms) and
// streams ~272 frames/s, so a live drive is heard within ~100 ms; robot drives share
// one supply and boot together; and 5 s exceeds the ~3.5 s worst-case ODrive reboot
// gap quoted at BUS_PARTNER_STALENESS_US, so even a drive that takes the longest
// observed boot lands inside the window. Also ten Platform Teensy TRAFFIC_REPORTs
// (2 Hz). The cost is a bench Leg that cannot be idled off-Stow for the first 5 s.
constexpr uint64_t RIG_BENCH_SETTLE_US = 5000000ull;   // 5 s
// Accel limit for the stow descent so the commanded velocity ramps (no startup
// step). Reaches the gentle-move velocity limit in ~0.25 s.
constexpr float STOW_ACCEL_RPS2 = 10.0f;

// ── Re-enable recovery slew (2026-07-11 clear-errors jolt forensics) ──────────
// On the s_output_enabled false→true edge (every /clear_errors, /recover, arm, and
// fb-stale/stow resumption) the ISR re-baselines the transmitted command to the LIVE
// encoder and slews toward the streamed (lead-clamped) command at this bounded
// velocity + accel. Root cause it defends: while output is suppressed the ODrive
// holds its frozen setpoint (enc_freeze + lead) while the leg physically drifts onto
// the live encoder, so at the re-enable instant the streamed command can sit up to a
// full lead clamp (0.10 rev) BELOW the encoder. Transmitting it directly injects
// pos_gain × lead = 40 × 0.10 = a 4 rev/s velocity step straight to the -10 A current
// rail on every leg (measured on both clear events, 2026-07-11 forensics RESULT 3).
// The bounded slew replaces that step with a visibly-gentle ramp. VEL is kept well
// under the gentle-move limit (2.5) so the recovery reads as deliberate, not a lurch;
// ACCEL smooths the onset so the very first re-enabled frame is at the encoder with
// zero vel_ff (no velocity step either). At 5 rev/s² a worst-case full-clamp 0.10 rev
// slew peaks at exactly √(2·5·0.10) = 1.0 rev/s and completes in ~0.2 s.
constexpr float RECOVER_SLEW_VEL_RPS       = 1.0f;    // bounded recovery slew velocity (rev/s)
constexpr float RECOVER_SLEW_ACCEL_RPS2    = 5.0f;    // onset accel so there is no vel step at the edge
constexpr float RECOVER_SLEW_DONE_EPS_REV  = 0.002f;  // per-leg converged band → hand back to normal streaming

// ── FW 22 scheduled (stamped) playback — hand C2 spec 2026-09-14 ─────────────
// A HAS_SCHED setpoint is PLAYED at its t_origin_us stamp, not at arrival. It
// needs the full knot set (HAS_U1|HAS_U2|HAS_V1|HAS_V2) and a bridge clock:
// synced, or (FW 52) held for up to TIME_OFFSET_HOLD_MAX_US (180 s) while the
// output is enabled and a scheduled group is active, after which the frame is
// dropped (sched_future_drops). Otherwise it is counted (sched_demoted) and
// played as a legacy frame.
constexpr uint32_t SP_FLAG_HAS_V2       = 0x10u;
constexpr uint32_t SP_FLAG_HAS_SCHED    = 0x20u;
constexpr uint32_t SCHED_REQUIRED_FLAGS = 0x1Bu;   // HAS_U1|HAS_U2|HAS_V1|HAS_V2
// FW 56 (the stall work, formerly called FW 54) (PROTOCOL 15) frame depth. Every Setpoint declares frame_knots, the
// knots it carries (u0..u[N-1], v0..v[N-1]; the scheduler plays its N-1 Hermite
// spans), and committed_knots, the leading knots the planner never changes once
// published. Ingest drops a frame whose depth lies outside
// [SCHED_MIN_FRAME_KNOTS, SCHED_MAX_FRAME_KNOTS] or whose committed count lies
// outside [SCHED_MIN_COMMITTED_KNOTS, frame_knots], like a non-finite frame.
constexpr uint8_t  SCHED_MIN_FRAME_KNOTS     = 3;   // the FW 53 frame: u0, u1, u2
constexpr uint8_t  SCHED_MAX_FRAME_KNOTS     = 7;   // u0..u6: 150 ms of plan from the stamp
constexpr uint8_t  SCHED_MIN_COMMITTED_KNOTS = 2;
// The deepest frame this image ACCEPTS at ingest. U2a held it at 3 until two
// things landed; U2b lifted it to SCHED_MAX_FRAME_KNOTS in the same commit as
// both (leg_interp.cpp):
//  1. I-FW-21: the leg MAX_DEVIATION reference (s_base_pos, read by
//     fault_machine.cpp) follows the played span (leg_guard_ref_follow), so a
//     leg riding a 7-knot cover through a late successor no longer compares the
//     encoder with a u0 up to 180 ms old (a false trip above ~5.6 rev/s);
//  2. I-FW-20: a successor promoted past the committed region plus grace is
//     resume-tested, and a discontinuous one stops and latches (sched_apply).
constexpr uint8_t  SCHED_FRAME_KNOTS_ACCEPT_MAX = SCHED_MAX_FRAME_KNOTS;
// The largest committed_knots this image ACCEPTS at ingest (FW 56 audit fix).
// A successor is promoted WITHOUT a continuity test while the playing frame is
// inside (C-1)T + grace of its stamp (I-FW-20), so C bounds how long a stalled
// group can play a plan the host may already have abandoned and still accept a
// stepped successor: C = 4 is 3T + grace = 95 ms (Hand) / 105 ms (Legs), and
// 3/3 frames (C = 3) keep FW 53's 2T + grace exactly. A 7/7 frame would turn the
// promotion rule off and accept steps without a test up to 6T + grace = 170 /
// 180 ms. A frame with C above this cap is dropped whole at ingest like any
// other invalid depth (not queued, no staleness feed, no seq high-water).
constexpr uint8_t  SCHED_COMMITTED_KNOTS_ACCEPT_MAX = 4;
static_assert(SCHED_COMMITTED_KNOTS_ACCEPT_MAX >= SCHED_MIN_FRAME_KNOTS &&
              SCHED_COMMITTED_KNOTS_ACCEPT_MAX <= SCHED_MAX_FRAME_KNOTS,
              "every 3/3 frame must stay acceptable, and the cap must be a depth the wire can carry");
static_assert(SCHED_MIN_FRAME_KNOTS == 3 && SCHED_MAX_FRAME_KNOTS == 7,
              "the Setpoint wire carries u0..u6 / v0..v6 (PROTOCOL 15): re-generate the wire with the depth");
static_assert(SCHED_FRAME_KNOTS_ACCEPT_MAX >= SCHED_MIN_FRAME_KNOTS &&
              SCHED_FRAME_KNOTS_ACCEPT_MAX <= SCHED_MAX_FRAME_KNOTS,
              "the accepted depth must be a depth the wire can carry");
static_assert(SCHED_MIN_COMMITTED_KNOTS >= 2 && SCHED_MIN_COMMITTED_KNOTS <= SCHED_MIN_FRAME_KNOTS,
              "a committed region is at least one span");
// Pending queue depth. At 40 Hz with a 1-knot emit lead the queue holds <= 2;
// 4 absorbs a late burst. Overflow drops the OLDEST stamp (counted).
constexpr uint8_t  SCHED_QUEUE_LEN      = 4;
// A stamp further than this ahead of arrival is a clock-domain confusion, not a
// lead: refuse it (counted, and the frame does NOT feed the staleness clock).
constexpr int64_t  SCHED_MAX_FUTURE_US  = 250000;
// FW 50 (BUG-99 A1): the OVERFLOW-SAFE stamp bound, checked BEFORE the future
// check. t_origin_us is a u64 off the wire; FW 49 mapped it with signed int64
// arithmetic (mono + ((int64)t_origin - wall)), which overflows for a stamp near
// 2^63 + wall: about 2 ms of such stamps (the ingest-to-promotion latency) wrap
// to a t_start near INT64_MIN, pass the future check, and are PROMOTED because
// the expiry test (now - t_start) overflows negative too. The stamp is now
// compared to the wall clock in unsigned arithmetic and dropped when it is more
// than 2^31 us (35.8 min) off in EITHER direction; the drop is counted in
// sched_future_drops ("stamp out of range"), no wire change. A live stamp is
// within ~0.3 s of the wall (emit lead + SCHED_MAX_FUTURE_US), ~7000x inside
// this bound: logbook 2026-11-25-can-bridge-fw50-observability-and-pins.
constexpr int64_t  SCHED_STAMP_RANGE_US = (int64_t)1 << 31;
static_assert(SCHED_STAMP_RANGE_US > SCHED_MAX_FUTURE_US,
              "the overflow bound must never pre-empt the future check on a live stamp");
// Promotion continuity tolerances (|outgoing - incoming| at the promotion tick).
// A consistent knot-aligned source gives 0 up to float32 knot quantisation plus
// a few-us stamp jitter: hand 200 rev/s x 5 us = 1e-3 rev, jerk 1.4e5 x 5 us =
// 0.7 rev/s^2. Over-tolerance promotions are COUNTED; out of a stop/hold while
// armed they are REFUSED (the latched-hold rule, leg_interp.cpp).
constexpr float    SCHED_PROMO_TOL_POS_LEG_REV   = 0.002f;
constexpr float    SCHED_PROMO_TOL_VEL_LEG_RPS   = 0.1f;
constexpr float    SCHED_PROMO_TOL_ACC_LEG_RPS2  = 10.0f;
constexpr float    SCHED_PROMO_TOL_POS_HAND_REV  = 0.005f;
constexpr float    SCHED_PROMO_TOL_VEL_HAND_RPS  = 0.5f;
constexpr float    SCHED_PROMO_TOL_ACC_HAND_RPS2 = 50.0f;
// RESUME tolerances — the accept/refuse decision out of a stop/hold while armed,
// deliberately looser than the diagnostic tolerances above. With the host emit
// lead at 0 knots a frame lands 1-15 ms after its stamp, so a frame more than
// 25 ms late exhausts the previous cover and meets a stop that is only a tick or
// two old. The stop and the plan leave the shared entry state with different
// jerk, so after δ the gap is ~Δj·δ in accel, Δj·δ²/2 in vel, Δj·δ³/6 in pos
// (hand Δj up to ~3.5e5 rev/s³: δ = 2 ms → 700 rev/s², 0.7 rev/s, 5e-4 rev).
// Refusing that would latch-hold (and E-STOP) a healthy stream on one hiccup; a
// deeper stop (δ ≳ 3 ms hand, ≳ 2 ms legs) is refused — the latched hold.
constexpr float    SCHED_RESUME_TOL_POS_LEG_REV   = 0.005f;
constexpr float    SCHED_RESUME_TOL_VEL_LEG_RPS   = 0.3f;
constexpr float    SCHED_RESUME_TOL_ACC_LEG_RPS2  = 60.0f;
constexpr float    SCHED_RESUME_TOL_POS_HAND_REV  = 0.05f;
constexpr float    SCHED_RESUME_TOL_VEL_HAND_RPS  = 8.0f;
constexpr float    SCHED_RESUME_TOL_ACC_HAND_RPS2 = 1000.0f;
// GRACE before the C2 stop. At the host's emit lead of 0 knots EVERY emitter
// overrun drops a knot, and the next frame lands 1-15 ms after its stamp — past
// the previous frame's 2T cover. Stopping at 2T would meet that on-time-ish frame
// with a stop a few ms old whose jerk (up to the stop limit, 3.5e5 rev/s³ hand)
// has already opened Δa ≈ 1000+ rev/s²: refused, latched, E-STOP — on every
// overrun. Instead the previous frame's span-2 cubic simply CONTINUES (C∞ — it is
// the same curve) for its group's grace; a same-plan frame landing inside the
// window differs only by the plan's own knot jerk change (δ = 20 ms, Δj 2.7e4 →
// 550 rev/s², 5.5 rev/s, 0.04 rev on the Hand) and is promoted as a normal PLAY
// frame (counted by the diagnostics). Exhaustion therefore needs a gap of
// 2T + GRACE from the last frame's stamp. The price is ≤ GRACE of open-loop
// extrapolation at the span's jerk before the stop starts from the extended
// state (C2 at the junction).
// PER GROUP since FW 44 (owner, 2026-11-18: "keep the hand at 20 ms and bring
// the legs to 30 ms"). The LEG group's grace is 30 ms (cover + grace 80 ms); the
// HAND group's stays 20 ms (70 ms) because at 30 ms a Hand moving down at 70-100
// rev/s is carried past the 0 rev floor clip before its stop. Each group reads
// only its own constant (leg_interp.cpp: expiry, the C2 stop entry, the
// promotion handover instant); the 43→44 line has the numbers.
constexpr float    SCHED_GRACE_LEG_S          = 0.030f;
constexpr float    SCHED_GRACE_HAND_S         = 0.020f;
// C2 stop profile limits (hardware_config.yaml trajectory_op.stream_stop_*).
constexpr float    SCHED_STOP_ACCEL_LEG_RPS2  = TrajOp::STREAM_STOP_LEG_ACCEL_RPS2;
constexpr float    SCHED_STOP_JERK_LEG_RPS3   = TrajOp::STREAM_STOP_LEG_JERK_RPS3;
constexpr float    SCHED_STOP_ACCEL_HAND_RPS2 = TrajOp::STREAM_STOP_HAND_ACCEL_RPS2;
constexpr float    SCHED_STOP_JERK_HAND_RPS3  = TrajOp::STREAM_STOP_HAND_JERK_RPS3;
// FW 37 HAND C1 STOP (BUG-55, tools/probes/hand_stall_stop.py --option 2
// --grace-ms 6). A hand cover that ends with no newer frame gets a SHORT grace
// first: the span-2 cubic continues for HAND_C1_STOP_GRACE_US exactly as in the
// full grace (a frame landing inside it is promoted as a normal PLAY frame). At
// cover end + HAND_C1_STOP_GRACE_US, if the CONTINUED Hand velocity is upward and
// faster than HAND_C1_STOP_MIN_UP_VEL_RPS, the hand stop starts there with a C1
// entry (position and velocity continuous with the continued cubic, acceleration
// stepping to -SCHED_STOP_ACCEL_HAND_RPS2), held to v = A^2/(2J), then a
// jerk-limited ramp-out (SCHED_STOP_JERK_HAND_RPS3) to rest. Otherwise (slow or
// downward Hand) the rest of SCHED_GRACE_HAND_S and the C2 stop run unchanged;
// every leg lane is unchanged.
constexpr float    HAND_C1_STOP_MIN_UP_VEL_RPS = 50.0f;
static_assert(HAND_C1_STOP_MIN_UP_VEL_RPS >
              SCHED_STOP_ACCEL_HAND_RPS2 * SCHED_STOP_ACCEL_HAND_RPS2 / (2.0f * SCHED_STOP_JERK_HAND_RPS3),
              "the C1 stop's constant-deceleration phase must exist above the threshold");
// The short grace. WHAT THE CODE DOES: 14 ms (FW 39 on). The Hand's last span
// continues for 14 ms past the cover end, so a frame up to cover + 14 ms after
// the playing frame's stamp (64 ms on a 3-knot frame) is promoted as a normal
// PLAY frame; at that instant the C1 stop starts if the continued velocity is
// upward above HAND_C1_STOP_MIN_UP_VEL_RPS.
// WHAT IS RECORDED. FW 37 derived 6 ms (owner, 2026-11-03: the longest on the
// 2 ms grid whose worst-knot stop at Apex 1.42, step release, keeps >= 0.30 rev
// under the 10.501 rev stroke clip; probe 6 ms -> 9.79 rev, 8 ms -> 10.28 fails).
// That derivation does NOT cover 14 ms. FW 39 raised it to 14 ms on an owner
// decision (2026-11-05, the 38→39 history line above): the release-knot C1 stop
// then fits the clip only at Apex <= 1.10 (+0.08 rev at 1.10; Apex 1.35 overruns
// by 0.93 rev), and the line says Apex <= 1.10 is flown "until BUG-66's hole
// counters land". No later record re-derives 14 ms against the clip or says
// whether that Apex restriction still holds, so treat this value as having NO
// documented margin: re-derive it (tools/probes/hand_stall_stop.py --option 2
// --grace-ms 14) before relying on it. Value unchanged by FW 56.
// DEEP FRAMES (FW 56, U2b): the stroke-clip margin of a Hand stop under 7-knot
// frames. (1) EXHAUSTION stops (C1 at (N-1)T + this grace, C2 at (N-1)T + 20 ms)
// start from the LAST span (knots N-2, N-1) continued by the grace. The 3-knot
// frame of the same plan stamped (N-3)T later carries those two knots as its
// u1, u2, so it is the SAME cubic and the same entry state: a state FW 53 already
// stops from. That holds while the tentative knots are the plan as it stood at
// emission. When an install the bridge never received superseded them, they are
// still knots of a plan the feasibility gate admitted (inside the stroke), and
// FW 53 reaches that plan's 3-knot frame too whenever the install comes later
// (install timing does not depend on the stall): no new entry state. RESIDUAL:
// FW 56 plays up to (N-1)T + grace of an abandoned plan where FW 53 played
// 2T + grace, and this 14 ms grace's own margin is unchanged (above: none
// recorded past Apex 1.10). (2) A TENTATIVE-REGION REFUSAL (I-FW-20) stops from
// the plan's own interpolated state at the refusing tick, with no extrapolation
// (the C1 stop if moving up faster than HAND_C1_STOP_MIN_UP_VEL_RPS, else C2).
// That start set is NEW. Probe (hand_stall_stop.py --option 2 --grace-ms 0, run
// 2026-11-29, the zero-grace C1 stop at release-aligned knots -3..+2): worst stop
// end 10.21 rev at Apex 1.10 step 0 (+0.29 to the 10.501 clip), 8.78 at Apex 1.42
// step 1 (+1.72); the same knots at --grace-ms 14 reach 10.42 (+0.08) and 11.73
// (-1.23). So on every sampled case it is no worse than FW 53's C1 stop. Phases
// between knots (any 2 ms tick) are NOT sampled by that run; they are now:
// hand_stall_stop.py --tentative 0.95 1.05 1.10 1.20 1.35 1.42 (2026-11-29; exact
// firmware curves via teensy_link.stop_curve; every knot pair of the planner Throw
// stroke as the last span, refused at every 1 ms; the audit fix 1 rule past the C1
// instant; planned peaks 149-162 rev/s; Apex 1.35/1.42 step 0 refused by the planner).
// BETWEEN KNOTS (s in [0,1), the new I-FW-20 start set): worst stop end C1 10.066 rev
// (+0.435 to the clip; Apex 1.20 step 0, entry +52.1 rev/s), C2 10.281 (+0.220;
// entry +12.8 rev/s, -2039 rev/s^2); floor: C2 min +0.024 rev. NO OVERRUN. A Hand
// just under 50 rev/s accelerating up takes C2 and is inside these numbers.
// GRACE (s in [1, 1.8]): worst C1 11.729 rev (-1.228, Apex 1.42 step 1) AT the C1
// decision instant +14 ms, i.e. the FW 53 C1 exhaustion stop (the 14 ms value
// above); floor C2 -0.106 rev (Apex 0.95, the stroke's last knot, entry -8.9 rev/s)
// AT the +20 ms exhaustion instant, the FW 53 C2 stop. Refusals earlier in the
// grace start before those instants on the same continued cubic and end lower
// (not separately tabulated). These overruns are pre-existing and unchanged here;
// owner options: re-derive HAND_C1_STOP_GRACE_US, take C1 whenever the C2 stop
// distance would pass the clip, or a clip-aware stop entry.
constexpr uint32_t HAND_C1_STOP_GRACE_US = 14000u;
static_assert((float)HAND_C1_STOP_GRACE_US < SCHED_GRACE_HAND_S * 1e6f,
              "the fast-upstroke grace must be shorter than the Hand group's full grace");
static_assert(SCHED_GRACE_HAND_S <= SCHED_GRACE_LEG_S,
              "the Hand group's cover runs out no later than the legs' (the STOP verdicts and gap_monitor.SCHED_COVER_MS judge against the Hand's, the earlier one)");
static_assert(HAND_C1_STOP_GRACE_US % INTERP_PERIOD_US == 0,
              "the fast-upstroke grace must be a whole number of interpolator ticks");
constexpr float    SCHED_STOP_BRACKET_S       = 0.004f;   // first bisection bracket
constexpr float    SCHED_STOP_MAX_S           = 0.5f;     // duration cap (counted if it binds)
constexpr uint8_t  SCHED_STOP_BISECT_ITERS    = 20;
constexpr float    SCHED_STOP_REL_EPS         = 1e-4f;    // float slack on the accel bound
// Hand acceleration-FF gain K from the wire: finite, clamped to [0, this].
constexpr float    HAND_FF_GAIN_MAX           = 1.5f;

// ── FW 22 hand acceleration torque feedforward (U2b; trajectory_op yaml) ─────
// tau = fade * sat(Ks * J * 2pi * a_cmd + bias). J is the MEASURED reflected
// inertia (the larger identification — feedforward sized on it cannot exceed
// the physical J*alpha by the declared-vs-measured gap). Clamp 0.234 N m =
// 0.85 × 50 A × Kt 0.0055133; at scale 1000 that is 234 int16 counts.
constexpr float    HAND_TORQUE_FF_CLAMP_NM        = TrajOp::STREAM_HAND_TORQUE_FF_CLAMP_NM;
constexpr float    HAND_FF_GAIN_SLEW_PER_S        = TrajOp::STREAM_HAND_FF_GAIN_SLEW_PER_S;
constexpr float    HAND_TORQUE_BIAS_CLAMP_NM      = TrajOp::STREAM_HAND_TORQUE_BIAS_CLAMP_NM;
constexpr float    HAND_TORQUE_BIAS_RATE_NM_PER_S = TrajOp::STREAM_HAND_TORQUE_BIAS_RATE_NM_PER_S;
constexpr float    HAND_TORQUE_FADE_PER_S         = TrajOp::STREAM_HAND_TORQUE_FADE_PER_S;
constexpr float    HAND_TORQUE_FF_J_2PI           = HandEnv::MEASURED_REFLECTED_INERTIA_KGM2 * 6.2831853f;   // N m per rev/s^2
constexpr uint8_t  HAND_TORQUE_DRAIN_TICKS        = 3;   // tau=0 re-sends after hand TX stops (6 ms)

// ── Per-leg stroke clamp bounds (rev) ────────────────────────────────────────
//  Backstop matching motor_guard's _stroke_min_rev / _stroke_max_rev, which are
//  WorkspaceLimits.from_geometry(leg_hard_{min,max}_mm) * GEOM_MM_TO_REV (per-leg).
//  GENERATED since 2026-09-27 (FW 24): Geometry::STROKE_MIN_REV / STROKE_MAX_REV in
//  hardware_config.h are [leg_hard_margin_mm, leg_stroke_mm - margin] x mm_to_rev[i]
//  from config/hardware_config.yaml. Until then this was a table hand-captured from
//  the live MotorGuard on 2026-06-01, which the kinematic calibration's new per-leg
//  mm_to_rev left ~0.7 % stale (about 2 mm at the top of stroke). The xref harness
//  (tests/firmware/test_hermite_xref.py) asserts generated == running guard.
//  `static`: a namespace-scope constexpr REFERENCE has external linkage (unlike a
//  constexpr object), so without it every TU that includes this header defines
//  CanBridge::STROKE_MIN_REV and the link fails with multiple definitions.
static constexpr const float (&STROKE_MIN_REV)[NUM_LEGS] = Geometry::STROKE_MIN_REV;
static constexpr const float (&STROKE_MAX_REV)[NUM_LEGS] = Geometry::STROKE_MAX_REV;

// ── ODrive position clip bounds (odrive.clip_position) ───────────────────────
constexpr float LEG_MOTOR_MAX_POSITION  = Geometry::LEG_MOTOR_MAX_POSITION_REVS;   // 4.2
// The hand setpoint clip STANDS OFF the metal by Geometry::HAND_CLIP_MARGIN_REV
// (FW 18, 2026-09-06): 10.701 − 0.2 = 10.501 rev. Through FW 17 this was a
// ZERO-margin alias of the hard stop, i.e. a clip AT the metal — and with the
// stop itself then reading 0.099 rev high, a clip 3.1 mm PAST it (3.2 mm at
// the measured 32.5685 mm/rev once the geometry correction lands).
//
// A zero-margin clip is a guard that cannot fire. Neither hand guard can see a
// stall in the gap between the clip and the stop: MAX_DEVIATION_HAND_REV compares
// the command to the encoder, and once the slider is jammed at the clip value the
// two AGREE (residual ~0, guard silent, motor pushing into metal); and the
// MAX_LEAD_HAND_REV clamp anchors the setpoint TO the encoder (fb + clamped lead),
// so it re-issues the jam rather than refusing it. The margin is the only thing
// standing between a saturated command and the stop.
// Both terms come from hardware_config.yaml jugglebot_geometry
// (hand_motor_hard_stop_revs / hand_clip_margin_rev) — never a literal here.
constexpr float HAND_MOTOR_MAX_POSITION =
    Geometry::HAND_MOTOR_HARD_STOP_REVS - Geometry::HAND_CLIP_MARGIN_REV;   // 10.501

// ── Hand stall guard on the cold-start ladder (FW 36, BUG-56) ────────────────
// Owner rule (2026-11-02): "no motion with high current for >= 300 ms aborts the
// move". Evaluated every activate_step() tick (HOMING_RATE_HZ = 100 Hz; the Hand
// ODrive sends Get_Iq a little faster, iq_msg_rate_ms 9 in odrive_pro_hand_config
// since 2026-11-08, odd so it cannot phase-lock to the 2 ms tick, BUG-82)
// on axis 6 while the ACTIVATE / HAND_MOVE_TO ladder targets it. All three terms
// must hold on every tick of the window; any tick that breaks one restarts it.
//
// INCIDENT (2026-11-02 16:52, bag 2026-11-02_16-52-08_Hand-motor-overheat): an
// ODrive GUI save rebooted the Hand ODrive and erased its homed zero; the bridge
// stayed homed, so ACTIVATE's park at "0.0 rev" was in the wrong frame. The hand
// stalled on the stop 0.22 rev short; the position loop wound up LINEARLY to the
// ~70 A soft limit in 0.55 s and held it 5.5 s until MOTOR_OVER_TEMP. That ramp is
// exactly the shipped gains': pos_gain 35 x 0.22 rev = 7.7 rev/s of velocity error,
// vel_gain 0.007 N·m/(rev/s) -> 9.8 A at once, vel_integrator_gain 0.07 -> +98 A/s
// (Kt 0.00551 N·m/A), i.e. 70 A at ~0.6 s. A position loop with an integrator on a
// stalled axis ALWAYS winds iq up to the current limit, so the iq threshold does
// not decide WHETHER a stall is seen; it decides which deliberately capped moves
// are left alone.
//
// HAND_STALL_IQ_A = 25 A, from the physics on both sides:
//   * legitimate need of a gentle move: gravity hold HandEnv::GRAVITY_HOLD_CURRENT_A
//     1.5 A + acceleration at TRAP_ACC 30 rev/s^2 on the measured reflected inertia
//     1.05e-5 kg·m^2 (0.36 A) ~= 1.9 A; the healthy 2026-11-01 levelling peaked at
//     <= 5 A (holding 1.5 A). 25 A is 5x the observed peak.
//   * the hand-jam recovery deliberately runs HAND_MOVE_TO at a RELIEF current and
//     stalls it on a ball (hand_jam.py RELIEF_CURR_MAX_A = 20 A, default 10 A); its
//     own anchor/raise logic answers that stall and must not be pre-empted by an
//     IDLE that drops a raised hand onto the ball. 25 A sits above the whole relief
//     range (iq is clamped at the ODrive limit), so the guard never acts on it.
//     tests/firmware/test_hand_stall_guard_xref.py pins IQ > RELIEF_CURR_MAX_A.
//   * the shipped limit is ODriveDefaults::HAND_CURR_LIMIT_A 70 A (= the drive's
//     own soft max since 2026-11-02); 25 A is well under half of it. On the incident's ramp it is crossed at
//     ~0.16 s, so the abort lands at ~0.46 s (~55 A) instead of 6 s at 70 A —
//     about 2 % of the incident's I^2·t.
// HAND_STALL_VEL_RPS = 0.5 rev/s = 20 % of GENTLE_MOVE_VEL_LIMIT_RPS. A profiled
// move accelerates at 30 rev/s^2, so it spends <= 17 ms below 0.5 rev/s at each
// end of the profile, an order of magnitude inside the 300 ms window, and does so
// at ~2 A. It is 5x TARGET_REACHED_VEL_TOL_RPS so the encoder's velocity noise on a
// hand pinned against a stop cannot keep restarting the window.
// HAND_STALL_HOLD_US = 300 ms: the owner's number. It is 30 Get_Iq samples, longer
// than any legitimate current transient on this ladder (a ball landing on the cup
// stalls < 100 ms, hand_jam.py), and short against the ~5 s the motor took to trip
// MOTOR_OVER_TEMP at the limit.
// NaN iq or vel never reads as a stall (the comparisons are false); a silent hand
// ODrive freezes the cache, which can only make the guard fire (IDLE), never hide.
constexpr float    HAND_STALL_IQ_A    = 25.0f;
constexpr float    HAND_STALL_VEL_RPS = 0.5f;
constexpr uint64_t HAND_STALL_HOLD_US = 300000ull;
static_assert(HAND_STALL_IQ_A > 4.0f * HandEnv::GRAVITY_HOLD_CURRENT_A,
              "hand stall current must sit far above the gravity hold");
static_assert(HAND_STALL_IQ_A < 0.5f * ODriveDefaults::HAND_CURR_LIMIT_A,
              "hand stall current must sit well below the shipped current limit");
static_assert(HAND_STALL_VEL_RPS < JBOp::GENTLE_MOVE_VEL_LIMIT_RPS &&
              HAND_STALL_VEL_RPS > JBOp::TARGET_REACHED_VEL_TOL_RPS,
              "hand stall velocity must sit between the settle tolerance and the cruise");

// ── Hand stall guard on the streamed lane and latched holds (FW 48, BUG-123) ──
// OWNER DECISION (2026-11-20, verbatim): "Let's go with 40 A / 1 rev/s / 150 ms,
// after which the hand motor should enter IDLE." Do not tune these here.
//
// INCIDENT (2026-11-20 13:34:22, bag 2026-11-20_12-49-25): the Hand stalled
// against its top stop on a lost home. MAX_DEVIATION latched 80 ms in, but a
// latch only FREEZES the output: the drive kept its last lead-clamped input_pos
// (measured 5.86 + MAX_LEAD_HAND_REV 2.0 = 7.85 rev) and pushed 68-70 A for 4.4 s
// until the E-stop button. The motor reached 88 C. The FW 36 guard above covers
// only the ladder, so nothing outside it could de-energise a pushing Hand.
//
// Armed whenever the ladder does NOT own the Hand (the streamed lane, a lane
// STOP, a guard-latched hold, Homing); evaluated in task_homing (100 Hz) on each
// NEW Hand Get_Iq sample (iq_msg_rate_ms 9, odrive_pro_hand_config.json). The
// window is measured on the samples' receive stamps, never on the tick clock: a
// tick with no new sample neither advances nor restarts it, so stale data cannot
// trip it. A velocity sample older than HAND_LANE_STALL_GAP_US at the iq sample,
// or a gap of more than HAND_LANE_STALL_GAP_US between iq samples, restarts it.
// FW 49 (BUG-131 item 2): so does a sample taken while a heartbeat no older than
// CAN_HEARTBEAT_STALE_US reports the Hand in any state but CLOSED_LOOP. An IDLE
// ODrive keeps broadcasting its LAST Iq with fresh frames (bench 2026-11-23: 44.9 A
// for > 250 ms on an IDLE Hand), so without this the guard re-latched ~150 ms after
// every CLEAR_ERRORS. A never-seen or stale heartbeat counts (unknown = may push).
// Trip: Hand IDLE (re-sent every tick until the TX path queues it) + the
// FaultState HAND_STALL latch (fault_machine.cpp; guard ESTOP; CLEAR_ERRORS only).
//
// Measured 2026-11-20 at 100 Hz from the bags: Throw and brake peaks 28-48 A
// while MOVING; a trapped-Ball pinch 72.3 A for 0.09 s (does not trip; a longer
// pinch would, which is intended); Feed Catch touches <= 38.7 A; Homing 8-9 A;
// no run of >= 40 A below 1 rev/s longer than 0.15 s apart from the real stall.
// HAND_LANE_STALL_GAP_US = 50 ms: five lost 9 ms samples, five ticks.
constexpr float    HAND_LANE_STALL_IQ_A    = 40.0f;
constexpr float    HAND_LANE_STALL_VEL_RPS = 1.0f;
constexpr uint64_t HAND_LANE_STALL_HOLD_US = 150000ull;
constexpr uint64_t HAND_LANE_STALL_GAP_US  = 50000ull;
static_assert(HAND_LANE_STALL_IQ_A < ODriveDefaults::HAND_CURR_LIMIT_A,
              "the lane stall current must be reachable under the shipped current limit");
static_assert(HAND_LANE_STALL_IQ_A > 4.0f * HandEnv::GRAVITY_HOLD_CURRENT_A,
              "the lane stall current must sit far above the gravity hold");
static_assert(HAND_LANE_STALL_GAP_US < HAND_LANE_STALL_HOLD_US,
              "a sample hole must be shorter than the window it restarts");
static_assert(HAND_LANE_STALL_GAP_US >= 2ull * (1000000ull / HOMING_RATE_HZ),
              "the hole bound must tolerate one late task_homing tick");

// ── ODrive int16 input scaling (matches protocol_config InputScale) ──────────
constexpr float LEG_VEL_SCALE  = InputScale::leg_vel;   // 1000.0
constexpr float LEG_TOR_SCALE  = InputScale::leg_tor;   // 10000.0
constexpr float HAND_VEL_SCALE = InputScale::hand_vel;  // 100.0
constexpr float HAND_TOR_SCALE = InputScale::hand_tor;  // 1000.0 since FW 22 (was 100: 1.81 A/count)
static_assert(HAND_TORQUE_FF_CLAMP_NM > 0.0f && HAND_TORQUE_FF_CLAMP_NM * HAND_TOR_SCALE < 32767.0f,
              "hand torque clamp must fit the int16 wire field");

}  // namespace CanBridge
