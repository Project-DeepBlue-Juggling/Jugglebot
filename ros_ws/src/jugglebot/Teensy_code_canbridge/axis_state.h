#pragma once
// =============================================================================
//  axis_state.h — per-axis motor state cache
// =============================================================================
//  The Teensy mirror of the Jetson's MotorStateTracker (motor_state.py).
//  One AxisState per ODrive axis: 6 legs + the hand. Populated by the CAN3 RX
//  decode (the Jugglebot core bus carries all leg + hand ODrives — ADR-0013),
//  read by the interpolator, fault state machine, and telemetry uplink.
//
//  Concurrency: single-word volatile reads/writes are atomic on Cortex-M7.
//  The hot pos/vel/timestamp triple is read as
//  a consistent snapshot via a seqlock-style retry loop (snapshot_pos_vel),
//  mirroring the platform Teensy's getHandPosVel() in Teensy_code_platform.ino.
//
//  Convention: pos_rev / vel_rps are in the JUGGLEBOT convention
//  (positive = leg extension), i.e. ALREADY sign-flipped from the ODrive
//  convention by the CAN RX decode (see odrive_protocol leg_sign()).
// =============================================================================

#include <cstdint>
#include "canbridge_config.h"

namespace CanBridge {

struct AxisState {
  // ── Hot — updated by CAN3 RX decode ────────────────────────────────────────
  volatile float    pos_rev          = 0.0f;   // Jugglebot convention (pos = extension)
  volatile float    vel_rps          = 0.0f;
  volatile uint64_t pos_timestamp_us = 0;      // monotonic micros64 at last encoder update
  volatile float    iq_setpoint      = 0.0f;   // A
  volatile float    iq_measured      = 0.0f;   // A
  // monotonic micros64 at the last Get_Iq decode (FW 48, BUG-123): the Hand lane
  // stall guard measures its window on real sample arrivals. atomic_*_u64 only.
  volatile uint64_t iq_timestamp_us  = 0;
  volatile float    temp_fet        = 0.0f;   // degC
  volatile float    temp_motor       = 0.0f;   // degC
  volatile float    bus_voltage      = 0.0f;   // V
  volatile float    bus_current      = 0.0f;   // A

  // ── Heartbeat / state — updated by CAN3 RX + fault task ────────────────────
  volatile uint32_t active_errors    = 0;      // bitmask (odrive.py ERROR_CODES)
  volatile uint32_t disarm_reason    = 0;      // bitmask
  volatile uint8_t  axis_state       = 0;      // ODrive current_state (IDLE=1, CLOSED_LOOP=8)
  volatile uint8_t  procedure_result = 0;
  // COMMANDED mode, not a readback: the ODrive broadcasts no controller/input
  // mode, so the only honest source is "what this firmware last told it to be".
  // Every site that sends encode_set_controller_mode records here (leg_activate,
  // leg_deactivate, leg_homing, the SET_CONTROLLER_MODE RPC), so
  // telemetry's ctrl_mode/input_mode finally track reality. Until FW 18 nothing
  // wrote them and they read 0 forever — which is why a hand left in
  // VELOCITY/VEL_RAMP by a home was invisible to every telemetry gate.
  // 0 is the "never commanded since boot" sentinel (no ODriveControlMode is 0).
  volatile uint8_t  controller_mode  = 0;      // ODriveControlMode
  volatile uint8_t  input_mode       = 0;      // ODriveInputMode
  volatile bool     trajectory_done  = false;
  volatile bool     heartbeat_stale  = false;
  volatile bool     heartbeat_seen   = false;  // ever received a heartbeat
  volatile uint64_t last_heartbeat_us = 0;     // monotonic micros64 at last heartbeat
  // FW 58 (pre-flash audit F1): monotonic micros64 of the last request that can
  // leave this drive non-IDLE (a non-IDLE Set_Axis_State, or a host SDO write, which
  // can set requested_state). 0 = none since boot. Written by the send wrappers in
  // leg_stow_gate.cpp BEFORE the send; read by reboot_bridge_refusals (rpc.cpp), which
  // trusts an IDLE heartbeat only if it is newer than this. atomic_*_u64 only.
  volatile uint64_t last_state_req_us = 0;
  // ── AXIS LIVENESS (FW 23) ────────────────────────────────────────────────
  // monotonic micros64 at the last frame of ANY kind decoded from this node:
  // heartbeat, get_error, encoder estimate, iq, temps, bus voltage, version.
  // THIS is what the fatal CAN_BUS_DOWN watchdog reads (fault_machine.cpp
  // any_present_leg_silent), NOT last_heartbeat_us. Rationale: the ODrive emits
  // ~272 frames/s/axis of which only 10 are heartbeats, and it DROPS (never
  // queues) a cyclic frame that finds no free TX mailbox — so under the 62 %
  // streaming bus load the sparsest stream is the first to show a 2 s gap while
  // every other stream from the same node keeps arriving. On 2026-09-15 that
  // stowed the robot twice on a bus with 0 errors and a 95 ms worst encoder age.
  // Written by decode_into_cache BEFORE the per-command switch, so no future
  // frame type can be added to the decode and silently miss the liveness stamp.
  // Read via atomic_read_u64 / written via atomic_write_u64 (two 32-bit stores
  // on Cortex-M7; the priority-5 RX task preempts the priority-3 fault task).
  volatile uint64_t last_rx_us        = 0;

  // ── Targets — updated by interp task ───────────────────────────────────────
  volatile float    target_pos_rev   = 0.0f;
  volatile float    target_vel_rps   = 0.0f;
  volatile float    target_torque_Nm = 0.0f;

  // ── Configured limits / gains (set via RPC) ────────────────────────────────
  // 0 = "never set by a SET_VEL_CURR_LIMITS RPC since boot" — read through
  // axis_shipped_vel_limit()/axis_shipped_curr_limit() below, which fall back to
  // the shipped per-axis config default. They were LEG_* member initialisers
  // until FW 18, which was wrong for axis 6 (the hand ships 1000 rev/s / 50 A,
  // not the legs' 12 / 10) and, since nothing ever wrote them, dead either way.
  float vel_limit_rps = 0.0f;
  float curr_limit_A  = 0.0f;
  float pos_gain      = 0.0f;
  float vel_p_gain    = 0.0f;
  float vel_i_gain    = 0.0f;

  // ── Seqlock for torn-read-free snapshot of the hot pos/vel/timestamp ───────
  // Bumped odd before a write, even after. Readers retry while odd or changed.
  volatile uint32_t seq = 0;
};

// 6 legs (index = node id 0..5) + hand at index HAND_AXIS (6). Defined in axis_state.cpp.
extern AxisState axes[NUM_AXES];

inline AxisState& leg(uint8_t i)  { return axes[i]; }
inline AxisState& hand_axis()     { return axes[HAND_AXIS]; }

// ── The limits this axis is SHIPPED with ──────────────────────────────────────
// The value a cold-start restore must put back: the operator's live override if
// one was pushed over SET_VEL_CURR_LIMITS this session, else the generated
// config default for that axis class. NO literals — legs take ODriveDefaults::
// LEG_*, the hand takes ODriveDefaults::HAND_* (1000 rev/s, 50 A), which is the
// same pair the host's cold-start _run_configure pushes.
inline float axis_shipped_vel_limit(uint8_t a) {
  const float v = (a < NUM_AXES) ? axes[a].vel_limit_rps : 0.0f;
  if (v > 0.0f) return v;
  return (a == HAND_AXIS) ? ODriveDefaults::HAND_VEL_LIMIT_RPS
                          : ODriveDefaults::LEG_VEL_LIMIT_RPS;
}
inline float axis_shipped_curr_limit(uint8_t a) {
  const float c = (a < NUM_AXES) ? axes[a].curr_limit_A : 0.0f;
  if (c > 0.0f) return c;
  return (a == HAND_AXIS) ? ODriveDefaults::HAND_CURR_LIMIT_A
                          : ODriveDefaults::LEG_CURR_LIMIT_A;
}

// Present-axis predicate. A leg is "present" iff we have ever received
// a CAN3 heartbeat from its ODrive (heartbeat_seen is latched-once by the RX
// decode and never cleared, so this is monotonic and stable mid-run). It is the
// single enforcement point for the present-axis contract: the firmware must never
// STREAM setpoints to, nor require fresh heartbeats from, a leg node that is not
// physically on the bus. This self-scales with NO compile-time mask or separate
// build — on the single-leg bench rig only odrv0 (node 0) is present; on the full
// six-leg robot all six are. On the full robot every leg heartbeats continuously
// from power-on, so by the time the operator arms (mpc_active=1, post-telemetry)
// all present legs read true → every gate below is a no-op there. NB: this gates
// only the CONTINUOUS leg-command fan-out (interp setpoint + stow descent) and
// the all-leg freshness predicate; the low-rate operator/fault one-shots
// (CLEAR_ERRORS, REBOOT, stow-complete IDLE) stay ungated so they still reach a
// configured-but-momentarily-silent or wedged leg.
inline bool leg_present(uint8_t i) { return axes[i].heartbeat_seen; }

// ── Ball Butler ODrives (CAN1) ──────────────────────────────────────────────
// BB pitch/hand ODrives live on CAN1 (node ids 7/8 — protocol_config.yaml
// node_ids), a SEPARATE bus + cache from the platform axes[] (CAN3). Decoded by
// on_bb_rx and emitted as DIAGNOSTIC frames with axis_id 7/8 (telemetry.cpp), so
// the platform per-axis path (axes[], NUM_AXES, TELEMETRY breadth) is untouched.
constexpr uint8_t BB_FIRST_NODE = 7;    // node_ids.bb_pitch
constexpr uint8_t NUM_BB_AXES   = 2;    // bb_pitch (7), bb_hand (8)
extern AxisState bb_axes[NUM_BB_AXES];  // index = node id - BB_FIRST_NODE

// Writer: update the hot triple atomically (call from CAN RX on encoder frame).
inline void write_pos_vel(AxisState& a, float pos, float vel, uint64_t t_us) {
  a.seq = a.seq + 1;          // odd → write in progress
  asm volatile("" ::: "memory");
  a.pos_rev = pos;
  a.vel_rps = vel;
  a.pos_timestamp_us = t_us;
  asm volatile("" ::: "memory");
  a.seq = a.seq + 1;          // even → done
}

// Encoder sample age for the ENCODER_AGE uplink (FW 50, FEAT-64): how old the sample behind a
// telemetry pos/vel was, in whole microseconds, as a SATURATING u16. `now_mono_us` must be read
// AFTER the snapshot that produced `ts_us` (same micros64 clock as pos_timestamp_us), so a
// real sample is never newer than now; the ts > now branch only absorbs a caller that broke
// that order and reads 0, never a wrapped huge age. ts_us == 0 is the "no frame yet this boot"
// sentinel (pos_timestamp_us starts at 0 and micros64 is nonzero by the time a frame lands)
// and reads ENCODER_AGE_NONE; an age >= ENCODER_AGE_MAX reads exactly ENCODER_AGE_MAX.
// Pure arithmetic on two values already in hand: no state, no effect on any control output.
inline uint16_t encoder_age_us16(uint64_t now_mono_us, uint64_t ts_us) {
  if (ts_us == 0) return (uint16_t)JbUdp::ENCODER_AGE_NONE;
  if (ts_us >= now_mono_us) return 0;
  const uint64_t d = now_mono_us - ts_us;
  return d >= JbUdp::ENCODER_AGE_MAX ? (uint16_t)JbUdp::ENCODER_AGE_MAX : (uint16_t)d;
}

// Reader: consistent snapshot of the hot triple.
inline void snapshot_pos_vel(const AxisState& a, float& pos, float& vel, uint64_t& t_us) {
  uint32_t s0, s1;
  do {
    s0 = a.seq;
    pos = a.pos_rev;
    vel = a.vel_rps;
    t_us = a.pos_timestamp_us;
    asm volatile("" ::: "memory");
    s1 = a.seq;
  } while ((s0 & 1) || (s0 != s1));   // retry if writer was mid-update
}

}  // namespace CanBridge
