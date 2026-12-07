/*****************************************************************************************
 *  Teensy 4.1 — Jugglebot "can-bridge" microcontroller (NEW)
 *  ------------------------------------------------------------------
 *  Owns all leg CAN responsibility, offloaded from the Jetson. See
 *  the can-hub bring-up logbook entry (2026-06-06-can-hub-bringup).
 *
 *  Stack: FreeRTOS (FreeRTOS_TEENSY4) + QNEthernet (lwIP) + FlexCAN_T4 (x3).
 *
 *  Topology (three subsystem-isolated CAN buses, ADR-0013):
 *    Jetson  <--UDP/Ethernet 192.168.42.0/30-->  THIS Teensy
 *    THIS Teensy  <--ball_butler bus-->  BB Teensy
 *    THIS Teensy  <--wave_camera bus-->  Wave camera adapter (or a catching cone)
 *    THIS Teensy  <--jugglebot bus-->  6 leg ODrives + Hand ODrive +
 *                                              platform Teensy 4.0
 *
 *  Roles: time-sync MASTER broadcasting 0x7DD on all three buses (replaces the
 *  Jetson); 500 Hz Hermite interpolator → leg setpoints on the Jugglebot bus; telemetry/
 *  diagnostics uplink; fault state machine with the can_node deferred-stow
 *  safety inversion preserved.
 *
 *  This file is the FreeRTOS scaffold: it brings up Ethernet, creates the tasks,
 *  and starts the scheduler. Subsystem logic lives in the sibling modules.
 *  The include list below notes which subsystem each sibling module owns.
 *****************************************************************************************/

#include <Arduino.h>
#include "freertos_shim.h"

// tsandmann/freertos-teensy scopes Arduino pin constants (OUTPUT/LOW/HIGH/etc.)
// into the `arduino::` namespace via its `arduino_freertos.h`. Hoist them so
// `pinMode(LED_PIN, OUTPUT)` etc. compile unmodified.
using namespace arduino;

#include "canbridge_config.h"
#include "udp_protocol.h"
#include "time_base.h"
#include "net_ethernet.h"
#include "udp_link.h"
#include "can_roles.h"
#include "can_buses.h"           // three subsystem CAN buses (controllers from the role table, can_roles.h)
#include "time_sync_master.h"    // 0x7DD time-sync master
#include "rpc.h"                 // Jetson->Teensy RPC server
#include "axis_state.h"          // per-axis state cache (populated by CAN RX)
#include "ball_butler_state.h"   // BB heartbeat cache (populated by Ball Butler bus RX)
#include "telemetry.h"           // motor-state + diagnostics uplink
#include "leg_interp.h"          // 500 Hz leg setpoint interpolator
#include "fault_machine.h"       // fault state machine + Jugglebot bus watchdog
#include "leg_homing.h"          // leg homing state machine
#include "leg_activate.h"        // leg activate (move to active pose)
#include "leg_deactivate.h"      // leg deactivate (controlled lower + IDLE)
#include "leg_stow_gate.h"       // rig_is_bench verdict for the [rig] console line (FW 53)
#include "version_check.h"       // Get_Version sweep + version cache
#include "gpio_poll.h"           // hand ball-present sensor poll (hand ODrive G02)
#include "profiling.h"           // Profiling/instrumentation
#include "ladder_event_tx.h"     // FW 57 U5: LADDER_EVENT sender (I-FW-25)
#include "stop_event_tx.h"       // FW 56 (the stall work, formerly called FW 54) STOP_EVENT sender (I-FW-22, proposed)

using namespace CanBridge;

// ─────────────────────────────────────────────────────────────────────────────
//  Link health (updated by the Jetson heartbeat handler)
// ─────────────────────────────────────────────────────────────────────────────
static volatile uint64_t g_last_jetson_hb_us = 0;

static void on_jetson_heartbeat(uint16_t /*seq*/, const uint8_t* payload, uint16_t len) {
  if (len < sizeof(JbUdp::HeartbeatJ2TPayload)) return;
  atomic_write_u64(&g_last_jetson_hb_us, micros64());   // 64-bit monotonic; read as an interval by link_state()
  JbUdp::HeartbeatJ2TPayload p;
  memcpy(&p, payload, sizeof(p));
  fault_set_mpc_active((p.flags & 0x1u) != 0);   // bit0 = MPC commanding (guard ENABLED)
}

// True iff every axis has been seen and none is heartbeat-stale. DIAGNOSTIC, and
// deliberately still HEARTBEAT-based at the 2.0 s CAN_AXIS_SILENCE_TIMEOUT_US —
// the flag is named ALL_AXIS_HEARTBEATS_OK and means exactly that. The fatal
// predicate moved to axis liveness at FW 23; this flag did not, so the two are no
// longer the same question and a consumer must not read this one as "the bus is
// up". hb_stale_mask() above is the sharper, per-axis form of the same reading.
static bool all_axis_heartbeats_ok() {
  const uint64_t now = micros64();   // interval clock: heartbeat freshness
  for (uint8_t i = 0; i < NUM_AXES; ++i) {
    if (!axes[i].heartbeat_seen) return false;
    if (now - atomic_read_u64(&axes[i].last_heartbeat_us) > CAN_AXIS_SILENCE_TIMEOUT_US) return false;
  }
  return true;
}

static uint8_t link_state() {
  if (!net_link_up()) return JbUdp::LinkState::INIT;
  const uint64_t last = atomic_read_u64(&g_last_jetson_hb_us);
  if (last == 0) return JbUdp::LinkState::INIT;
  const uint64_t age = micros64() - last;   // interval: g_last_jetson_hb_us is mono
  if (age > JETSON_LINK_TIMEOUT_US) return JbUdp::LinkState::LOST;
  return JbUdp::LinkState::UP;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Heartbeat uplink (T→J) — also our liveness beacon
// ─────────────────────────────────────────────────────────────────────────────
static void send_heartbeat_t2j() {
  const CanStats cs = can_buses_stats();
  JbUdp::HeartbeatT2JPayload p{};
  p.t_teensy_us = now_wall_us();   // wire-bound absolute timestamp — wall by contract
  p.link_state  = link_state();
  // Two on-wire health slots, three buses: the safety-critical
  // Jugglebot core bus takes slot 1, Ball Butler slot 2. The wire field NAMES
  // (bus1_health/bus2_health) are fixed by udp_protocol.h and stay unchanged.
  // TODO(cone-health-uplink): expose cone (CAN2) health on the uplink in the next
  // protocol codegen update (a third health slot).
  p.bus1_health = cs.jugglebot_health;   // Jugglebot core bus (wire name is historical)
  p.bus2_health = cs.bb_health;          // Ball Butler bus
  p.fault_state = fault_state();
  namespace HF = JbUdp::HeartbeatT2JFlags;   // generated single source for these bits
  p.flags       = (time_synced() ? HF::TIME_SYNCED : 0u)
                | (fault_stow_pending() ? HF::STOW_PENDING_ON_RECONNECT : 0u)
                | (all_axis_heartbeats_ok() ? HF::ALL_AXIS_HEARTBEATS_OK : 0u)
                | (fault_mpc_active() ? HF::MPC_ACTIVE : 0u)   // bit3:
                                                        // firmware-side mpc_active — a setpoint source
                                                        // can verify its arm actually took (catches
                                                        // a competing heartbeat authority).
                | (((uint32_t)interp_torque_clamp_mask()
                    << JbUdp::HEARTBEAT_TORQUE_CLAMP_SHIFT)
                   & HF::TORQUE_CLAMP_MASK);            // bits 8-13: per-leg torque_ff
                                                        // ingest-clamp mask from the last ACCEPTED
                                                        // setpoint (mirrors lead_clamp_mask below;
                                                        // 2026-07-14 gravity-FF observability).
  // bits 4-5: cone (CAN2) BusHealth — closes the cone-health-uplink TODO above.
  p.flags      |= ((uint32_t)cs.cone_health << JbUdp::HEARTBEAT_CONE_HEALTH_SHIFT)
                  & HF::CONE_HEALTH_MASK;
  // bits 6-7: reserved. Bit 6 carried the FW 17 hand-mastery latch until
  // FW 21 (skill-stack R1): there is one hand master, so there is nothing to
  // report.
  p.uptime_ms   = (uint32_t)(micros64() / 1000ULL);

  // Ball Butler heartbeat snapshot (replaces legacy can_node bb/
  // heartbeat publisher). snapshot_bb() takes a seqlock-consistent view so the
  // multi-field copy never reads a torn write from the CAN1 RX decode.
  BallButlerSnapshot bb{};
  snapshot_bb(bb_state, bb);
  p.bb_state      = bb.state;
  p.bb_state_data = bb.state_data;
  p.bb_flags      = (uint8_t)((bb.ball_in_hand    ? 0x1u : 0x0u)
                            | (bb.heartbeat_seen  ? 0x2u : 0x0u)
                            | (bb.heartbeat_stale ? 0x4u : 0x0u));
  p.bb_yaw_deg    = bb.yaw_deg;
  p.bb_pitch_deg  = bb.pitch_deg;
  p.bb_hand_mm    = bb.hand_mm;

  // Leg guard-deviation diagnostics (2026-07-10 forensics). Live per-leg
  // deviation (u0 - encoder — the exact MAX_DEVIATION guard quantity) + the
  // lead-clamp bitmask from the last 500 Hz interp tick, plus the frozen
  // latch-event snapshot. Individual fields are single-word reads (float/uint8,
  // atomic on the M7); a rare torn multi-field snapshot is acceptable for 10 Hz
  // diagnostics and cannot affect any safety decision (these are report-only).
  for (uint8_t i = 0; i < JbUdp::NUM_LEGS; ++i)
    p.live_deviation[i] = interp_base_pos(i) - axes[i].pos_rev;
  p.lead_clamp_mask = interp_lead_clamp_mask();
  p.max_dev_leg     = fault_max_dev_leg();
  p.max_dev_value   = fault_max_dev_value();
  p.max_dev_u0      = fault_max_dev_u0();
  p.max_dev_enc     = fault_max_dev_enc();

  // FW 22 scheduled-playback promotion continuity (PROTOCOL_VERSION 8). Locals,
  // not &p.field: the payload struct is packed.
  float pdp = 0.0f, pdv = 0.0f, pda = 0.0f;
  interp_sched_promo_max(1, &pdp, &pdv, &pda);
  p.hand_promo_dp_max = pdp; p.hand_promo_dv_max = pdv; p.hand_promo_da_max = pda;
  interp_sched_promo_max(0, &pdp, &pdv, &pda);
  p.leg_promo_dp_max = pdp; p.leg_promo_dv_max = pdv; p.leg_promo_da_max = pda;
  p.hand_promo_over = interp_sched_promo_over(1);
  p.leg_promo_over  = interp_sched_promo_over(0);
  p.sched_stops     = interp_sched_stops();
  p.sched_expired   = interp_sched_expired();
  p.sched_refused   = interp_sched_refused();
  p.sched_demoted   = interp_sched_demoted();
  // FW 38 / PROTOCOL 11 (BUG-58): the rest of the scheduled-lane census and the
  // per-window frame-age statistics (read-and-reset here, once per heartbeat).
  p.sched_superseded    = interp_sched_superseded();
  p.sched_stale         = interp_sched_stale();
  p.sched_hand_c1_stops = interp_sched_hand_c1_stops();
  p.sched_future_drops  = interp_sched_future_drops();
  p.sched_q_overflow    = interp_sched_q_overflow();
  {
    int32_t age_max = INT32_MIN;
    uint16_t age_b[4] = { 0, 0, 0, 0 };
    interp_sched_rx_age_take(&age_max, age_b);   // locals: the payload struct is packed
    p.rx_age_max_us = age_max;
    p.rx_age_le25 = age_b[0]; p.rx_age_le50 = age_b[1]; p.rx_age_le70 = age_b[2]; p.rx_age_gt70 = age_b[3];
  }
  // FW 40 / PROTOCOL 12 (FEAT-41): downlink loss accounting. Cumulative since
  // boot; the host differences them against its own sent count.
  {
    const UdpStats us = udp_link_stats();
    p.dn_rx_setpoints  = us.rx_setpoints;
    p.dn_seq_gaps      = us.seq_gaps;
    p.dn_crc_errors    = us.crc_errors;
  }
  p.dn_queue_dropped = udp_link_stream_queue_dropped();
  p.sched_frames     = interp_sched_frames();
  p.sp_seq_drops     = interp_sp_seq_drops();
  p.sp_no_hand       = interp_sp_no_hand();
  p.sp_no_sched      = interp_sp_no_sched();
  // FW 42 / PROTOCOL 13 (FEAT-46): the latest STOP record per group (0 legs,
  // 1 Hand), re-sent every heartbeat; the take marks it uplinked. Copied out
  // through a local because the payload struct is packed.
  for (uint8_t g = 0; g < 2; ++g) {
    InterpStopRecord r;
    interp_stop_record_take(g, &r);
    p.sr_seq[g]                = r.seq;
    p.sr_overwritten[g]        = r.overwritten;
    p.sr_entry_wall_us[g]      = r.entry_wall_us;
    p.sr_play_start_rel_us[g]  = r.play_start_rel_us;
    p.sr_q_head_rel_us[g]      = r.q_head_rel_us;
    for (uint8_t j = 0; j < STOP_REC_RING; ++j) {
      p.sr_ring_origin_rel_us[g * STOP_REC_RING + j] = r.ring_origin_rel_us[j];
      p.sr_ring_start_rel_us[g * STOP_REC_RING + j]  = r.ring_start_rel_us[j];
      p.sr_ring_arrive_rel_us[g * STOP_REC_RING + j] = r.ring_arrive_rel_us[j];
    }
    p.sr_next_origin_rel_us[g] = r.next_origin_rel_us;
    p.sr_next_start_rel_us[g]  = r.next_start_rel_us;
    p.sr_next_arrive_rel_us[g] = r.next_arrive_rel_us;
    p.sr_tb_rel_us[g]          = r.tb_rel_us;
    p.sr_tb_delta_us[g]        = r.tb_delta_us;
    p.sr_flags[g]              = r.flags;
    p.sr_ring_n[g]             = r.ring_n;
    p.sr_q_depth[g]            = r.q_depth;
  }
  static_assert(sizeof(p.sr_ring_start_rel_us) == 2 * STOP_REC_RING * sizeof(int32_t),
                "HeartbeatT2J's STOP record ring is 2 groups x STOP_REC_RING");
  static_assert(JbUdp::StopRecordFlags::HAND_C1 == STOP_REC_HAND_C1 &&
                JbUdp::StopRecordFlags::NEXT_VALID == STOP_REC_NEXT_VALID &&
                JbUdp::StopRecordFlags::TB_VALID == STOP_REC_TB_VALID,
                "StopRecordFlags on the wire must match leg_interp's bits");
  if (interp_sched_hold_latched()) p.flags |= HF::SCHED_HOLD_LATCHED;   // bit 15
  // bit 14: the hand torque feedforward saturated at ±HAND_TORQUE_FF_CLAMP_NM on
  // at least one on-wire tick since the previous heartbeat (read-and-clear).
  if (interp_hand_torque_clamp_take()) p.flags |= HF::HAND_TORQUE_CLAMP;
  // bits 16-22: per-axis heartbeat-stale mask (FW 23, report-only).
  p.flags      |= (fault_hb_stale_mask() << JbUdp::HEARTBEAT_HB_STALE_SHIFT)
                  & HF::HB_STALE_MASK;

  // FW 57 safety block (PROTOCOL_VERSION 16). Ladder state first: flags bits 23-27, the
  // phase / holding / owned masks and the two ownership counters (leg_stow_gate.cpp).
  {
    LadderSnapshot ls;
    ladder_snapshot(ls);   // also posts the one STREAM_SUPPRESSED event per ladder run
    p.flags |= ((uint32_t)ls.active_bits << 23) & (HF::ACTIVATE_ACTIVE | HF::DEACTIVATE_ACTIVE |
               HF::HOMING_ACTIVE | HF::HAND_MOVE_ACTIVE | HF::DEFERRED_STOW_ACTIVE);
    p.ladder_phase = ls.phase;
    p.ladder_holding_mask = ls.holding_mask;
    p.ladder_owned_mask = ls.owned_mask;
    p.stream_suppressed_ticks = ls.stream_suppressed_ticks;
    p.arm_refused_ladder = ls.arm_refused_ladder;
  }
  p.ladder_tx_fail = activate_tx_fail_count() + deactivate_hand_idle_fail_count();
  p.ladder_tx_fail_site = activate_tx_fail_site();
  {
    uint32_t clamps = 0, refused = 0, lane_refused = 0; float exmax = 0.0f;
    for (uint8_t i = 0; i < NUM_LEGS; ++i) {
      clamps += interp_leg_slew_clamps(i);
      refused += interp_leg_tx_refused(i);
      lane_refused += interp_lane_start_refused(i);
      const float e = interp_leg_slew_excess_max(i);
      if (e > exmax) exmax = e;
    }
    p.leg_slew_clamps = clamps; p.leg_slew_excess_max = exmax;
    p.leg_tx_refused = refused; p.lane_start_refused = lane_refused;
  }
  p.txq_jb_overwrites = can_jugglebot_txq_overwrites();
  {
    // FW 57 U6 (I-FW-26): the BUS_OFF episode timer's report. busoff_sustained is the ONLY BUS_OFF
    // condition the host may Fault on; bus1_health stays the instantaneous word.
    const CanBridge::BusoffReport br = CanBridge::can_jugglebot_busoff_report();
    p.busoff_entries = br.entries;
    p.busoff_episodes_sustained = br.sustained_episodes;
    p.busoff_episode_max_ms = br.max_ms;
    p.busoff_episode_open_ms = br.open_ms;
    if (br.sustained) p.flags |= HF::BUSOFF_SUSTAINED;
  }

  // FW 23 CAN_BUS_DOWN trip latch. The fault self-clears as soon as one frame
  // from the silent leg arrives (on 2026-09-15 inside one 10 Hz fault tick), so
  // these are the ONLY record that the trip happened and which leg caused it.
  p.can_fault_leg    = fault_can_fault_leg();
  {
    const uint32_t age_ms = fault_can_fault_age_ms();
    p.can_fault_age_ms = (age_ms > 0xFFFFu) ? 0xFFFFu : (uint16_t)age_ms;   // saturate, never wrap
  }
  p.can_fault_count  = fault_can_fault_count();

  udp_send_stream(JbUdp::MsgType::HEARTBEAT_T2J, (const uint8_t*)&p, sizeof(p));
}

// ─────────────────────────────────────────────────────────────────────────────
//  TASKS
// ─────────────────────────────────────────────────────────────────────────────

// FW 56 (U5, I-FW-22 proposed): the STOP_EVENT sender. task_net owns it alone.
static LadderEventTx s_ladder_ev_tx;   // FW 57 U5: same schedule, its own ring (ladder_event_pop)
static bool ladder_event_send(JbUdp::LadderEventPayload* p) {
  return udp_send_event(JbUdp::MsgType::LADDER_EVENT, (const uint8_t*)p, sizeof(*p));
}
static StopEventTx s_stop_ev_tx;
static bool stop_event_send(JbUdp::StopEventPayload* p) {
  uint16_t ports[2];
  uint32_t gaps[2];
  udp_dn_seq_ports(ports, gaps);   // locals: the payload struct is packed
  p->dn_port[0] = ports[0]; p->dn_port[1] = ports[1];
  p->dn_port_seq_gaps[0] = gaps[0]; p->dn_port_seq_gaps[1] = gaps[1];
  return udp_send_event(JbUdp::MsgType::STOP_EVENT, (const uint8_t*)p, sizeof(*p));
}

// UDP RX / network service (priority 4). Pumps lwIP + dispatches downlink.
static void task_net(void*) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    // FW 56: edges FIRST, so an edge the ISR took since the last pass leaves
    // within one 1 ms period (and its repeats at +2 / +5 ms) ahead of any RX work.
    s_stop_ev_tx.service(micros64(), interp_stop_event_pop, stop_event_send);
    s_ladder_ev_tx.service(micros64(), ladder_event_pop, ladder_event_send);   // FW 57 U5
    udp_link_service();
    Rpc::rpc_service();   // deferred HAND_MOVE_TO replies (FW 26) — sent on THIS task's stack
    // 1 ms cadence: well above the 40 Hz downlink + 10 Hz heartbeat rates while
    // leaving the CPU to the higher-priority CAN/interp tasks.
    vTaskDelayUntil(&last, pdMS_TO_TICKS(1));
  }
}

// CAN RX/TX servicing (priority 5). Pumps all three buses' events() so onReceive
// callbacks decode into the cache (CAN3) / count (CAN1, CAN2) and TX mailboxes drain.
static void task_can_rx(void*) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    can_buses_service();
    vTaskDelayUntil(&last, pdMS_TO_TICKS(1));   // 1 kHz CAN service (matches can_node poll)
  }
}

// Time-sync master (priority 4) at TIME_SYNC_RATE_HZ. Broadcasts 0x7DD and paces
// the time-of-day query.
static void task_time_sync(void*) {
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / TIME_SYNC_RATE_HZ);
  for (;;) {
    time_sync_step();
    vTaskDelayUntil(&last, period);
  }
}

// Telemetry uplink (priority 3) at TELEM_RATE_HZ. 100 Hz motor state + on-change
// diagnostics + the cone CAN2→CONE_FRAME relay (cone uplink) + the BB
// CAN1 CMD_RESULT→host relay (loud command-outcome channel).
static void task_telem(void*) {
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / TELEM_RATE_HZ);
  for (;;) {
    telemetry_step();
    cone_uplink_step();
    cmd_result_uplink_step();
    platform_uplink_step();   // Platform-Teensy relay reply uplink
    platform_imu_uplink_step();  // FW 45 Platform IMU_DATA ring → PLATFORM_IMU_BATCH (silent when empty)
    hand_cmd_echo_uplink_step(); // hand Set_Input_Pos command-echo
    hand_sensor_uplink_step();   // hand ball-sensor state (per new reply + 1 Hz keepalive)
    can_errors_uplink_step();    // Jugglebot bus wire-error + confinement counters @ 1 Hz
    bridge_tx_diag_uplink_step();  // per-bus TX deferral/queue + hand-stage exits @ 1 Hz
    leg_clamp_diag_uplink_step();  // FW 31 per-leg lead-clamp census (engaged / stale-anchor ticks) @ 1 Hz
    cache_diag_uplink_step();      // encoder-cache age floor/peak + CAN RX ring @ 1 Hz
                                   // (samples the ages EVERY tick — see telemetry.h)
    ring_diag_uplink_step();       // TRUE RX-ring occupancy vs reported `_available`
                                   // (= the FlexCAN_T4 leak) + jb delivery lag + SDO RTT @ 1 Hz
    bridge_identity_uplink_step(); // FW_VERSION + PROTOCOL_VERSION echo @ 1 Hz
    vTaskDelayUntil(&last, period);
  }
}

// Fault state machine (priority 3) at FAULT_TASK_HZ. Error eval + CAN3 watchdog
// + deferred stow + guard-mode/output gate.
static void task_fault(void*) {
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / FAULT_TASK_HZ);
  for (;;) {
    fault_step();
    vTaskDelayUntil(&last, period);
  }
}

// Cold-start leg-motion monitor + slow CAN3 pollers (priority 2) at
// HOMING_RATE_HZ. Runs the velocity-limited move-to-hardstop (HOME) and the
// TRAP_TRAJ move to the active pose (ACTIVATE) state machines when an RPC has
// latched a start; both are cheap no-ops otherwise (rare bench/cold-start ops).
// HOME and ACTIVATE each reject a start while the OTHER is active (symmetric),
// and each stays "active" for its whole physical move (homing polls the Iq spike;
// activate's MONITOR waits for the legs to reach + settle), so at most one drives
// at a time for the full duration — not just the fire instant.
static void task_homing(void*) {
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / HOMING_RATE_HZ);
  for (;;) {
    homing_step();
    activate_step();
    deactivate_step();
    version_check_step();   // bus-paced Get_Version sweep (no-op once swept)
    bb_version_check_step();  // same, on the Ball Butler bus for the BB ODrives (no-op once swept)
    gpio_poll_step();       // hand ball-sensor SDO poll (rate-limited, ≤1 TX/tick)
    vTaskDelayUntil(&last, period);
  }
}

// Heartbeat uplink (priority 3) at HEARTBEAT_RATE_HZ.
static void task_heartbeat(void*) {
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / HEARTBEAT_RATE_HZ);
  for (;;) {
    send_heartbeat_t2j();
    vTaskDelayUntil(&last, period);
  }
}

// One RX-health line per bus on the USB Serial console (bench/debug telemetry).
// sync is the LIVE ESR1.SYNCH bit (1 = controller locked onto the bus right now — the
// "is this bus electrically alive" signal); the rest are cumulative/sticky counters —
// see can_buses.h. In a healthy ALIVE bus every field reads sync=1, hwm≈single-digits,
// capHit=0, err=0, rec=0, tec=0, flt=active; anything else points at the failure class
// (sync=0 = no bus/transceiver, task starvation, drain-budget bound, wire errors by type,
// RX/TX error counters climbing toward error-passive, bus-off, or garbled frames). For a
// DISCONNECTED bus partner, watch tec (un-ACKed TX) rising ahead of flt=BUSOFF.
static void print_bus_health(const char* name, const BusRxHealth& b) {
  static const char* const FLT[3] = { "active", "passive", "BUSOFF" };
  // err= counts WIRE-ERROR snapshots only (0 on a healthy bus); chg= is the raw
  // ESR1-change snapshot counter (benign IDLE/RX/TX phase flips included — climbs
  // continuously with traffic; its only diagnostic use is proving the capture
  // machinery is alive). Pre-2026-07-05 captures printed the raw counter AS err=.
  // flt= is the sticky worst-ever confinement; fltNow= is the LIVE FLTCONF that
  // (with RX staleness) drives the health classification the gates + uplink see.
  // defer= / txq= are the TX-path pair (2026-08-02): defer= counts sends whose
  // write() returned -1, i.e. the frame went into the 64-slot software txBuffer
  // instead of a mailbox — DEFERRED, not dropped — and txq= is that buffer's
  // high-water mark, sampled at send instants. txq= at/near 64 is the one that
  // means real loss (overflow overwrites the oldest entry). Existing token names
  // are unchanged ON PURPOSE: the 2026-07-29 A/B discriminator table greps them.
  Serial.printf("[canhealth] %-9s sync=%u hwm=%u capHit=%lu err=%lu flags=0x%02x rec=%u tec=%u flt=%s fltNow=%s gated=%lu defer=%lu txq=%u chg=%lu\n",
                name, (unsigned)b.synced, (unsigned)b.depth_hwm, (unsigned long)b.cap_hits,
                (unsigned long)b.wire_errs, (unsigned)b.err_flags, (unsigned)b.rec_max,
                (unsigned)b.tec_max, FLT[(b.fault_conf < 3) ? b.fault_conf : 2],
                FLT[(b.flt_live < 3) ? b.flt_live : 2],
                (unsigned long)b.tx_gated, (unsigned long)b.tx_deferred,
                (unsigned)b.tx_q_hwm, (unsigned long)b.err_events);
  // Marginal-CAN3 diagnostic (2026-07-05): per-type error-snapshot counters, TX/RX
  // capture context, and the live ECR counters + their positive-delta sums. Printed
  // only for a bus that has seen a wire error or TEC/REC movement (healthy buses
  // stay quiet; tec/rec can move without a captured snapshot during a storm, hence
  // the delta-sum terms in the condition).
  if ((b.wire_errs | b.tec_inc_sum | b.rec_inc_sum) != 0) {
    Serial.printf("[canerrs]  %-9s ack=%lu crc=%lu form=%lu stuff=%lu bit0=%lu bit1=%lu"
                  " txctx=%lu rxctx=%lu tecNow=%u recNow=%u tecInc=%lu recInc=%lu\n",
                  name, (unsigned long)b.ack_cnt, (unsigned long)b.crc_cnt,
                  (unsigned long)b.form_cnt, (unsigned long)b.stuff_cnt,
                  (unsigned long)b.bit0_cnt, (unsigned long)b.bit1_cnt,
                  (unsigned long)b.err_tx_ctx, (unsigned long)b.err_rx_ctx,
                  (unsigned)b.tec_live, (unsigned)b.rec_live,
                  (unsigned long)b.tec_inc_sum, (unsigned long)b.rec_inc_sum);
  }
}

// FW 57 U6: `busoff_sim <count> <spacing_ms>` injects <count> simulated Jugglebot-bus bus-off entries,
// <spacing_ms> apart (3..1000, count 1..1000), into the episode timer (I-FW-26); `busoff_sim stop` cancels;
// bare `busoff_sim` prints the status. No hardware fault is made and the instantaneous bus health word and the
// command gate do not see it. Bench demos: `busoff_sim 1 10` = one isolated entry (no sustained flag);
// `busoff_sim 7 10` = entries every 10 ms for 60 ms (sustained at 50 ms, flag held >= 200 ms);
// `busoff_sim 20 25` = every 25 ms (each closes, never sustained). INTERLOCK: refused while a stream is armed
// (the guard's MPC_ACTIVE) or any ladder (Activate, Deactivate, Homing, Hand move, deferred Stow) runs, because
// the sustained flag it raises would make the host Fault a live robot.
static bool busoff_sim_console(const char* line) {
  if (strncmp(line, "busoff_sim", 10) != 0 || (line[10] != '\0' && line[10] != ' ')) return false;
  const char* arg = line + 10;
  while (*arg == ' ') ++arg;
  if (*arg == '\0') {
    const BusoffReport r = can_jugglebot_busoff_report();
    Serial.printf("[busoff_sim] sim_active=%u entries=%lu sustained_eps=%lu max_ms=%u open_ms=%u flag=%u\n",
                  busoff_sim_active() ? 1u : 0u, (unsigned long)r.entries, (unsigned long)r.sustained_episodes,
                  (unsigned)r.max_ms, (unsigned)r.open_ms, r.sustained ? 1u : 0u);
    return true;
  }
  if (strcmp(arg, "stop") == 0) { busoff_sim_stop(); Serial.println("[busoff_sim] stopped"); return true; }
  if (fault_mpc_active() || ladder_owned_mask() != 0 || ladder_active_bits() != 0) {
    Serial.println("[busoff_sim] REFUSED: a stream is armed or a ladder is running");
    return true;
  }
  unsigned long count = 0, spacing = 0;
  if (sscanf(arg, "%lu %lu", &count, &spacing) != 2 || !busoff_sim_start((uint32_t)count, (uint32_t)spacing)) {
    Serial.println("[busoff_sim] usage: busoff_sim <count 1..1000> <spacing_ms 3..1000> | stop");
    return true;
  }
  Serial.printf("[busoff_sim] injecting %lu entries every %lu ms\n", count, spacing);
  return true;
}

// FW 57 U9 (BUG-193): `cantest [n]` separates the bridge's CAN controller from the transceiver and the bus. Per bus
// (bb CAN1, cone CAN3, jugglebot CAN2): an internal-loopback pass (excludes transceiver and bus), then a normal-mode
// pass of n frames (default 100, 1..200, id 0x7C0, no node answers it; see can_selftest.h), with the error counters by
// kind before and after, and one verdict line. Controller mode is restored on every exit. A bus with no partner seen
// skips its normal pass (a frame nobody can ACK errors by itself). INTERLOCK as busoff_sim, plus every Leg and the Hand
// IDLE: refused while a stream is armed or any ladder runs or a drive is not Idle. Blocks the console task ~0.5 s.
static void cantest_delay_ms(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }
static void cantest_print_counts(const char* tag, const CantestCounts& d) {
  Serial.printf("[cantest]   %s: bit0=%lu bit1=%lu ack=%lu crc=%lu form=%lu stuff=%lu tec_inc=%lu tec=%lu rec=%lu\n", tag,
                (unsigned long)d.bit0, (unsigned long)d.bit1, (unsigned long)d.ack, (unsigned long)d.crc,
                (unsigned long)d.form, (unsigned long)d.stuff, (unsigned long)d.tec_inc, (unsigned long)d.tec,
                (unsigned long)d.rec);
}
static bool cantest_console(const char* line) {
  if (strncmp(line, "cantest", 7) != 0 || (line[7] != '\0' && line[7] != ' ')) return false;
  const char* arg = line + 7;
  while (*arg == ' ') ++arg;
  uint32_t n = 0;
  if (!cantest_parse_n(arg, n)) { Serial.println("[cantest] usage: cantest [frames 1..200]"); return true; }
  bool drives_idle = true;
  for (uint8_t i = 0; i < NUM_AXES; ++i)
    if (axes[i].heartbeat_seen && axes[i].axis_state != 1u) drives_idle = false;   // 1 = IDLE
  if (!cantest_allowed(fault_mpc_active(), ladder_owned_mask(), ladder_active_bits(), drives_idle)) {
    Serial.println("[cantest] REFUSED: a stream is armed, a ladder is running, or a drive is not Idle");
    return true;
  }
  Serial.printf("[cantest] %lu frames per pass, id 0x%lX\n", (unsigned long)n, (unsigned long)CANTEST_ID);
  for (uint8_t b = 0; b < 3; ++b) {
    const CantestResult r = can_selftest_run(b, n, cantest_delay_ms);
    Serial.printf("[cantest] %s: loopback sent=%lu rx=%lu\n", can_selftest_bus_name(b),
                  (unsigned long)r.loop_sent, (unsigned long)r.loop_rx);
    cantest_print_counts("loopback", r.loop_delta);
    if (r.norm_skipped) Serial.println("[cantest]   normal: SKIPPED (no partner seen on this bus)");
    else cantest_print_counts("normal  ", r.norm_delta);
    Serial.printf("[cantest] %s: VERDICT %s\n", can_selftest_bus_name(b),
                  r.norm_skipped ? (r.loop_err ? "loopback erroring: CONTROLLER or its Teensy pin (normal skipped, no partner)"
                                               : "loopback clean; normal skipped (no partner seen)")
                                 : cantest_verdict_text(r.verdict));
  }
  return true;
}

// USB Serial console — line-oriented bench commands, the only INPUT the console
// has ever had (it was print-only until the hand ball sensor needed a live
// on/off). Polled from task_diag, so a typed command lands within one diag tick;
// the static line buffer is what lets a line arrive in fragments across ticks.
// Commands are dispatched to their owning module, which prints its own reply.
static void console_step() {
  static char line[32];
  static uint8_t len = 0;
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (len > 0) {
        line[len] = '\0';
        // Dispatch chain: each module owns its command PREFIX and returns false for
        // anything else, so the chain short-circuits on the first owner and the
        // final `else` is a genuine unknown. `hand7` (FW 17) is the hand-lane
        // status + the observe→arm switch for the hand deviation guard.
        if (!gpio_poll_console(line) && !interp_hand7_console(line) && !busoff_sim_console(line) && !cantest_console(line))
          Serial.printf("[console] unknown command: %s\n", line);
      }
      len = 0;
    } else if (len < sizeof(line) - 1) {
      line[len++] = c;
    }
    // else: line overflow — the excess is dropped, the prefix still dispatches
  }
}

// Diagnostics / LED heartbeat (priority 1, lowest). Blinks the LED at 1 Hz so a
// bench operator can see the scheduler is alive; prints a one-line status; and
// services the serial console.
static void task_diag(void*) {
  TickType_t last = xTaskGetTickCount();
  bool on = false;
  for (;;) {
    console_step();
    on = !on;
    digitalWriteFast(LED_PIN, on);
    if (on) {
      profiling_step();          // emit the 1 Hz PROFILE frame on the LED-on edge
      // Marginal-CAN3 diagnostic (2026-07-05): decoded bit-timing register dump on
      // the first diag tick (Serial is up by then) and every 60 s after, so a
      // monitor attached mid-run still catches it within a minute.
      {
        static uint32_t timing_tick = 0;
        if (timing_tick % 60u == 0u) can_buses_dump_timing();
        timing_tick++;
      }
      const UdpStats s = udp_link_stats();
      uint16_t gp[2]; uint32_t gg[2];
      udp_dn_seq_ports(gp, gg);   // FW 56: the split per source port (a racy read of u16/u32 words: console only)
      // Appended after heap= so the existing parsers (canhub_tier2_hw_validation.py) still match.
      Serial.printf("[diag] link=%u fault=%u rx=%lu tx=%lu crc_err=%lu seq_gaps=%lu drain_cap=%lu synced=%d heap=%u seq_ports=%u:%lu,%u:%lu stop_ev_ovf=%lu\n",
                    link_state(), fault_state(), (unsigned long)s.rx_frames,
                    (unsigned long)s.tx_frames, (unsigned long)s.crc_errors,
                    (unsigned long)s.seq_gaps, (unsigned long)s.drain_cap_hits,
                    (int)time_synced(), (unsigned)xPortGetFreeHeapSize(),
                    (unsigned)gp[0], (unsigned long)gg[0], (unsigned)gp[1], (unsigned long)gg[1],
                    (unsigned long)interp_stop_event_overflow());
      // FW 53: the Stow gate's bench/robot verdict (rig_is_bench, leg_stow_gate.h), on
      // every change and once a minute. "bench" = a Leg may be idled at any position.
      // Evaluating it here at 1 Hz also sets the sticky robot latch promptly.
      {
        static int8_t last_rig = -1;
        static uint32_t rig_tick = 0;
        const bool bench = rig_is_bench(micros64());
        const int8_t rig = rig_robot_latched() ? 2 : (bench ? 1 : 0);
        if (rig != last_rig || rig_tick % 60u == 0u) {
          Serial.printf("[rig] %s axes_heard=0x%02x platform_seen=%d\n",
                        rig == 2 ? "robot (latched)" : (rig == 1 ? "bench (Stow gate off)" : "undecided (gate on)"),
                        (unsigned)rig_axes_heard_mask(), (int)rig_platform_seen());
          last_rig = rig;
        }
        rig_tick++;
      }
      // FW 52 (BUG-99 D5): datagrams dropped for a source that is not the Jetson.
      // Nonzero = some host other than 192.168.42.1 is talking to the bridge, or
      // the Jetson is sending from another address (then the bridge ignores it:
      // LINK_LOST, RPC timeouts, and dn_crc_errors climbing on the host).
      if (udp_foreign_src_drops() != 0) {
        const uint32_t a = udp_foreign_src_last();
        Serial.printf("[diag] FOREIGN UDP SOURCE dropped: foreign_src=%lu last=%u.%u.%u.%u (only %u.%u.%u.%u is accepted)\n",
                      (unsigned long)udp_foreign_src_drops(), (unsigned)(a >> 24), (unsigned)((a >> 16) & 0xFF),
                      (unsigned)((a >> 8) & 0xFF), (unsigned)(a & 0xFF),
                      JETSON_IP[0], JETSON_IP[1], JETSON_IP[2], JETSON_IP[3]);
      }
      const CanRxHealth ch = can_buses_rx_health();
      print_bus_health("jugglebot", ch.jugglebot);
      print_bus_health("bb", ch.bb);
      print_bus_health("cone", ch.cone);
      Serial.printf("[canhealth] decode_drops jugglebot: short=%lu bad_axis=%lu  cone_fwd_drops=%lu  cmd_result_fwd_drops=%lu\n",
                    (unsigned long)ch.decode_short, (unsigned long)ch.decode_bad_axis,
                    (unsigned long)can_cone_fwd_drops(),
                    (unsigned long)can_cmd_result_fwd_drops());
      // Per-CALLER deferral census (2026-08-24, FW 16). [canhealth]'s defer= is the
      // per-BUS total and cannot say whose pressure it is; these six can. safety= is
      // the dedicated safety-frame counter — a deferred E-stop / CLEAR_ERRORS / relay
      // op still transmits in order, so it is a WATCH SIGNAL rather than a fault, and
      // it is broken out precisely so it never hides inside a leg-burst total. All
      // cumulative since boot; nominal on this bridge is every column 0 (the FW 10
      // setMaxMB raise to 16 TX mailboxes is what keeps them there). Console-only:
      // promoting them to the uplink needs a new additive MsgType (can_buses.h says
      // why appending to BridgeTxDiag is the wrong move).
      {
        const TxDeferCensus dc = can_buses_defer_census();
        Serial.printf("[cantx]     defer_by_class poller=%lu legs=%lu rpc=%lu"
                      " safety=%lu timesync=%lu coldstart=%lu\n",
                      (unsigned long)dc.by_class[TxCls::POLLER],
                      (unsigned long)dc.by_class[TxCls::LEGS],
                      (unsigned long)dc.by_class[TxCls::RPC],
                      (unsigned long)dc.by_class[TxCls::SAFETY],
                      (unsigned long)dc.by_class[TxCls::TIMESYNC],
                      (unsigned long)dc.by_class[TxCls::OTHER]);
      }
      // Hand-lane census — TX counters, the
      // REQUIRED lead-duty read and the observe-first deviation residual, on
      // the same 1 Hz tick as [cantx] so the two are adjacent in a scrollback.
      interp_hand7_diag_step();
      can_buses_print_esr1();   // raw ESR1 words of fresh error snapshots (diagnostic)

      // Per-axis "are all ODrives responding?" line (USB Serial bench/debug, alongside
      // the [canhealth] lines — NOT on the UDP uplink yet). Columns: legs 0..5 then
      // H(and); each is state/age-ms + a status mark ('?'=never seen, '!'=heartbeat
      // stale, '*'=active error/disarm, ' '=ok). The fresh=N/7 headline is the one-glance
      // "all responding" check. ODrive state codes: IDLE=1, CLOSED_LOOP=8.
      {
        const uint64_t now = micros64();   // interval clock: diag heartbeat ages
        uint8_t fresh = 0;
        for (uint8_t i = 0; i < NUM_AXES; ++i)
          if (axes[i].heartbeat_seen && !axes[i].heartbeat_stale
              && axes[i].active_errors == 0 && axes[i].disarm_reason == 0) fresh++;
        Serial.printf("[axes] fresh=%u/%u", (unsigned)fresh, (unsigned)NUM_AXES);
        for (uint8_t i = 0; i < NUM_AXES; ++i) {
          const char tag = (i < NUM_LEGS) ? (char)('0' + i) : 'H';
          char mark = ' ';
          uint32_t age_ms = 9999u;
          if (!axes[i].heartbeat_seen) {
            mark = '?';
          } else {
            const uint64_t age = now - atomic_read_u64(&axes[i].last_heartbeat_us);
            age_ms = (age > 9999000ULL) ? 9999u : (uint32_t)(age / 1000ULL);
            if (axes[i].heartbeat_stale) mark = '!';
            else if (axes[i].active_errors != 0 || axes[i].disarm_reason != 0) mark = '*';
          }
          Serial.printf(" %c:s%u/%lu%c", tag, (unsigned)axes[i].axis_state,
                        (unsigned long)age_ms, mark);
        }
        Serial.println();
      }

      // Leg output-gate diagnostic (bench): is the firmware armed and
      // actually streaming setpoints to CAN3? mpc_active = J→T heartbeat bit0 seen;
      // guard_mode 0=DISABLED/1=ENABLED/2=ESTOP; output = interp gate (1 ⇒ sending);
      // sp_age_ms = age of the last setpoint from the Jetson (huge ⇒ not receiving);
      // u0 = the latched commanded base position for axis 0.
      Serial.printf("[guard] mpc_active=%u guard_mode=%u output=%u sp_age_ms=%lu u0=%.4f\n",
                    (unsigned)fault_mpc_active(), (unsigned)fault_guard_mode(),
                    (unsigned)interp_output_enabled(),
                    (unsigned long)((micros64() - interp_last_setpoint_us()) / 1000ULL),   // interval: setpoint stamped mono
                    (double)interp_base_pos(0));

      // Per-Ball-Butler state line. Format mirrors [axes]:
      //   [bb] state=<name> ball=<0|1> yaw=<deg> pitch=<deg> hand=<mm> age=<ms><mark>
      // Marks: '?' = never seen, '!' = stale (> BB_HEARTBEAT_TIMEOUT_US since last RX),
      // '*' = BB ERROR state, ' ' = ok. The snapshot pattern matches the [axes] read —
      // we take a seqlock-consistent snapshot so a writer mid-update never produces a
      // torn print.
      {
        BallButlerSnapshot bb{};
        snapshot_bb(bb_state, bb);
        const uint64_t now = micros64();   // interval clock: diag heartbeat ages
        const char* state_names[] = {
            "BOOT", "IDLE", "TRACKING", "THROWING",
            "RELOADING", "CAL", "CHKBALL"};  // states 0..6
        const char* sname =
            (bb.state == BallButlerState::ERROR) ? "ERROR"
            : (bb.state < 7) ? state_names[bb.state] : "?";
        char mark = ' ';
        uint32_t age_ms = 9999u;
        if (!bb.heartbeat_seen) {
          mark = '?';
        } else {
          const uint64_t age = now - bb.last_heartbeat_us;
          age_ms = (age > 9999000ULL) ? 9999u : (uint32_t)(age / 1000ULL);
          if (bb.heartbeat_stale) mark = '!';
          else if (bb.state == BallButlerState::ERROR) mark = '*';
        }
        Serial.printf("[bb] state=%s ball=%u yaw=%.1f pitch=%.1f hand=%.1f age=%lums%c\n",
                      sname, (unsigned)bb.ball_in_hand,
                      (double)bb.yaw_deg, (double)bb.pitch_deg, (double)bb.hand_mm,
                      (unsigned long)age_ms, mark);
      }

      // Hand ball-sensor poller: silent unless the Get_Version gate has parked it
      // on a firmware mismatch, in which case one loud line per tick. It prints
      // HERE and not on task_homing because STACK_DIAG is the only stack sized for
      // Serial formatting (canbridge_config.h:135).
      gpio_poll_diag_step();
    }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(500));   // toggle every 500 ms → 1 Hz blink
  }
}

// ─────────────────────────────────────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWriteFast(LED_PIN, LOW);

  // Bring up Ethernet at the static IP (boots the PHY out of reset — only now
  // do the Jetson-side adapter link lights start blinking).
  const bool link = net_ethernet_begin();
  Serial.printf("[boot] %s v%u  eth link=%d  ip=%u.%u.%u.%u\n",
                FW_NAME, FW_VERSION, (int)link,
                TEENSY_IP[0], TEENSY_IP[1], TEENSY_IP[2], TEENSY_IP[3]);
  // FW 57: the bus role map (protocol_config.yaml can_bus.bridge_roles). The
  // Sitting's swap check reads this line against the looms.
  Serial.printf("[boot] can-bridge bus roles: jugglebot=%s ball_butler=%s wave_camera=%s\n",
                CanBridge::can_ctrl_info(CanBridge::CTRL_JUGGLEBOT).name,
                CanBridge::can_ctrl_info(CanBridge::CTRL_BALL_BUTLER).name,
                CanBridge::can_ctrl_info(CanBridge::CTRL_WAVE_CAMERA).name);
  // Register downlink handlers before the scheduler starts.
  udp_on_heartbeat_j2t(on_jetson_heartbeat);
  Rpc::rpc_server_init();          // Jetson→Teensy ODrive RPCs
  time_sync_master_init();         // time-of-day RPC client
  udp_on_setpoint(interp_on_setpoint);   // 40 Hz setpoint downlink

  udp_link_init();
  can_buses_init();                // bb + cone (wave_camera) + jugglebot, on the role table's controllers
  telemetry_init();                // motor-state + diagnostics uplink
  fault_machine_init();            // before interp so the output gate is off at boot
  leg_interp_init();               // starts the 500 Hz IntervalTimer ISR
  homing_init();                   // idle until a HOME RPC latches a start
  activate_init();                 // idle until an ACTIVATE RPC latches a start
  deactivate_init();               // idle until a DEACTIVATE RPC latches a start
  version_check_init();            // clears the version sweep masks
  bb_version_check_init();         // ditto for the Ball Butler ODrive sweep
  gpio_poll_init();                // hand ball-sensor poller (boots ON)
  profiling_init();                // instrumentation baselines

  // Create tasks. (Higher number = higher priority in FreeRTOS.)
  xTaskCreate(task_can_rx,    "canrx", STACK_CAN_RX,    nullptr, PRIO_CAN_RX,    nullptr);
  xTaskCreate(task_time_sync, "tsync", STACK_TIME_SYNC, nullptr, PRIO_TIME_SYNC, nullptr);
  xTaskCreate(task_net,       "net",   STACK_UDP_RX,    nullptr, PRIO_UDP_RX,    nullptr);
  xTaskCreate(task_fault,     "fault", STACK_FAULT,     nullptr, PRIO_FAULT,     nullptr);
  xTaskCreate(task_homing,    "home",  STACK_HOMING,    nullptr, PRIO_HOMING,    nullptr);
  xTaskCreate(task_telem,     "telem", STACK_UDP_TX,    nullptr, PRIO_UDP_TX,    nullptr);
  xTaskCreate(task_heartbeat, "hb",    STACK_UDP_TX,    nullptr, PRIO_UDP_TX,    nullptr);
  xTaskCreate(task_diag,      "diag",  STACK_DIAG,      nullptr, PRIO_DIAG,      nullptr);

  Serial.println("[boot] starting FreeRTOS scheduler");
  vTaskStartScheduler();

  // Never reached unless the scheduler fails to start (out of heap, etc.).
  Serial.println("[fatal] scheduler returned — insufficient heap?");
  for (;;) { digitalWriteFast(LED_PIN, HIGH); delay(100); digitalWriteFast(LED_PIN, LOW); delay(100); }
}

void loop() {
  // Unused — FreeRTOS owns execution after vTaskStartScheduler().
}
