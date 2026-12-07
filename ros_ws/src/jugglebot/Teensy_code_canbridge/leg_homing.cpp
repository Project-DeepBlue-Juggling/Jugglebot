// =============================================================================
//  leg_homing.cpp — firmware homing (velocity-limited move to hardstop)
// =============================================================================
//  Port of can_node.py `_home_motor_steps` (~:1387). The reference recipe:
//    set CLOSED_LOOP → VELOCITY/VEL_RAMP → vel/curr limits (abs(speed)*2,
//    limit+headroom) → settle → set_input_vel(speed) → poll Iq, EMA it, trip
//    when |EMA| ≥ limit → IDLE → set_absolute_position(home_ref).
//  Preserved EXACTLY: the current-headroom (push to limit+headroom, detect at
//  limit), the EMA weight, and the NO-position-back-off behaviour (the IDLE relax
//  plus the LEG_ABS_POS_REV offset is the recipe — there is no separate back-off
//  move).
//
//  Hand homing: the hand (axis 6) homes with this SAME state machine,
//  parameterised by Homing::HAND_* (see the per-axis accessors below) instead of
//  Homing::LEG_*. Its PID gains are applied host-side by the bridge BEFORE HOME(6)
//  (leg_homing.h), so the move here is gain-agnostic. All the per-axis arrays and
//  bounds are widened NUM_LEGS → NUM_AXES.
//
//  Precondition: the leg ODrive must have usable velocity gains (flash defaults
//  or a prior SET_VEL_GAINS RPC) — like can_node, this routine sets only
//  state/mode/limits and inherits gains from the prior `_setup_odrives`. Bad
//  gains fail SAFE: the leg won't push, current won't rise, and the move aborts
//  to IDLE on the hard timeout.
// =============================================================================
#include "leg_homing.h"

#include <Arduino.h>          // __get_PRIMASK / __disable_irq / __set_PRIMASK
#include <cmath>              // fabsf
#include "canbridge_config.h"
#include "protocol_config.h"  // ODriveState, ODriveControlMode, ODriveInputMode
#include "hardware_config.h"  // Homing::
#include "udp_protocol.h"     // JbUdp::RpcStatus / BusHealth / FaultState
#include "odrive_protocol.h"
#include "axis_state.h"
#include "can_buses.h"
#include "fault_machine.h"    // fault_can_bus_down / fault_state
#include "leg_activate.h"     // activate_active (no concurrent cold-start moves)
#include "leg_deactivate.h"   // deactivate_active (no concurrent cold-start moves)
#include "time_base.h"        // micros64
#include "leg_stow_gate.h"    // FW 53: odrive_set_state_tx (HOMING_OWNER), the A6 twin

namespace CanBridge {

// ── Sub-phase ladder (mirrors the _home_motor_steps generator's structure) ─────
enum class Phase : uint8_t {
  IDLE,         // nothing running
  SETUP,        // state/mode/limits issued
  DRIVE,        // settle elapsed → issue set_input_vel
  MONITOR,      // poll Iq EMA for the hardstop spike
  STOP_SETTLE,  // IDLE issued, let the motor stop before defining the reference
  SET_REF,      // set_absolute_position(home_ref)
};

// Settle windows. DRIVE settle mirrors can_node `yield 0.01` (10 ms, "let
// settings take effect") — a local firmware-impl timing with no named config
// source. STOP settle (the delay after stopping before set_absolute_position) is
// sourced from Homing::STOP_SETTLE_MS (jugglebot_homing.stop_settle_ms) so it tracks
// the generated config and cannot drift (was a hardcoded 5000ull magic;
// the old comment named a Homing:: constant that did not exist — the real 5 ms
// stop-settle lived only in the BB-hand's config).
static constexpr uint64_t SETTLE_DRIVE_US = 10000ull;   // 10 ms
static constexpr uint64_t SETTLE_STOP_US  = (uint64_t)Homing::STOP_SETTLE_MS * 1000ull;   // 5 ms, from config
// Hard per-axis timeout (Homing::MOTOR_TIMEOUT_S = 30 s) — a missed hardstop
// NEVER drives the leg indefinitely; it aborts to IDLE.
static const uint64_t TIMEOUT_US = (uint64_t)(Homing::MOTOR_TIMEOUT_S * 1.0e6f);

// ── Per-axis homing parameters ─────────────────────────────────────────────────
// Legs use Homing::LEG_*, the hand (axis 6) uses Homing::HAND_* — exactly the
// speed/limit/headroom/abs-pos split can_node applied in _home_robot_steps
// (leg branch vs HAND branch, can_node.py:1366-1383). Values come from the SAME
// generated config the host xref reads (hardware_config.h Homing:: ↔ hw.HOMING_*),
// so they cannot drift; test_homing_xref.py pins the arithmetic identical to
// can_node for BOTH axis classes.
static inline bool  is_hand(uint8_t axis)          { return axis == HAND_AXIS; }
static inline float homing_speed_rps(uint8_t a)    { return is_hand(a) ? Homing::HAND_SPEED_RPS          : Homing::LEG_SPEED_RPS; }
static inline float homing_curr_limit_a(uint8_t a) { return is_hand(a) ? Homing::HAND_CURRENT_LIMIT_A    : Homing::LEG_CURRENT_LIMIT_A; }
static inline float homing_headroom_a(uint8_t a)   { return is_hand(a) ? Homing::HAND_CURRENT_HEADROOM_A : Homing::LEG_CURRENT_HEADROOM_A; }
static inline float homing_abs_pos_rev(uint8_t a)  { return is_hand(a) ? Homing::HAND_ABS_POS_REV        : Homing::LEG_ABS_POS_REV; }

// ── State (owned by the homing task; start-request handed off from the net task)
static volatile bool    s_start_req  = false;   // net task → homing task
static volatile uint8_t s_start_axis = 0xFF;

static Phase    s_phase = Phase::IDLE;
static uint8_t  s_axis  = 0xFF;
static float    s_iq_ema = 0.0f;
static uint64_t s_t_start_us = 0;   // homing start (overall timeout clock)
static uint64_t s_t_phase_us = 0;   // current sub-phase entry (settle clock)
static volatile uint8_t s_result[NUM_AXES] = { HOMING_NONE };   // legs + hand
// ── Per-home epoch (FW 34, BUG-18) ────────────────────────────────────────────
// Bumped (u8, wraps) by homing_request() on every ACCEPTED HOME, in the same
// IRQ-guarded section that sets s_result to RUNNING, and uplinked beside the
// result in the Diagnostic. The host records the epoch it saw before the HOME and
// trusts a terminal result only under a NEWER epoch, so a home that completes
// between two Diagnostics is still attributed to this HOME, while a stale OK left
// by an earlier home (old epoch) still cannot end the new one. Readers take the
// (result, epoch) pair through homing_status(), which reads both under the same
// guard: a torn read of a new epoch beside the previous home's OK would be
// exactly the false success the epoch exists to rule out.
static volatile uint8_t s_epoch[NUM_AXES] = { 0 };

// ── Bus / fault gate (mirror rpc.cpp jugglebot_commands_allowed + the fatal
//    conditions can_node checked: `fatal_error or fatal_can_error`). Never drive
//    a confirmed-dead bus or a faulted leg. The firmware's GuardMode::ESTOP is
//    the canonical `fatal_error` analogue — it is set on (estop || s_fatal_error),
//    so it covers ODrive-fatal AND every E-STOP class (notably MOTOR_OVERSPEED,
//    which fault_machine raises independent of mpc_active; a position/velocity
//    estop must abort homing, not just an ODrive-reported fatal). ───────────────
static bool homing_allowed() {
  // Bus term routed through the SHARED predicate (2026-07-29): this used to
  // re-derive it from can_buses_stats().jugglebot_health, which is the
  // INSTANTANEOUS report and would keep refusing on a transient error-passive
  // blip long after jugglebot_commands_allowed() stopped doing so. One
  // enforcement point — see classify_command_gate in can_buses.h. The fault /
  // E-STOP terms below are this gate's own and are unchanged.
  if (!jugglebot_commands_allowed()) return false;
  if (fault_can_bus_down()) return false;
  if (fault_guard_mode() == JbUdp::GuardMode::ESTOP) return false;
  return true;
}

// Stop the active axis and record the outcome. Called on every abort path (the
// success path reached SET_REF already left it IDLE at the stall stop) — the leg
// is ALWAYS left in IDLE, never driving.
// FW 53 (I-FW-19): the IDLE goes through the Stow gate as HOMING_OWNER, which
// passes it for homing_axis_in_flight() only, so it MUST be asked for while s_axis
// still names this axis (s_axis is cleared below, after the send). A homing Leg
// only retracts and the A6 twin at accept established every other Leg IDLE; a
// refusal here would leave the Leg pushing its stop (fw53_design.md 1.3).
static void finish(uint8_t result) {
  if (s_axis < NUM_AXES) {
    (void)odrive_set_state_tx(s_axis, ODriveState::IDLE, TxCls::OTHER, Who::HOMING_OWNER);
    s_result[s_axis] = result;
  }
  s_phase = Phase::IDLE;
  s_axis  = 0xFF;
}

// Read from the net task (RPC) and the ladders through leg_stow_gate.cpp; the
// homing task is the only writer. A single-byte read is atomic on Cortex-M7, and
// the volatile access stops the compiler caching it across the caller's checks.
uint8_t homing_axis_in_flight() { return *(const volatile uint8_t*)&s_axis; }

void homing_init() {
  s_start_req = false;
  s_phase = Phase::IDLE;
  s_axis  = 0xFF;
  s_iq_ema = 0.0f;
  for (uint8_t i = 0; i < NUM_AXES; ++i) { s_result[i] = HOMING_NONE; s_epoch[i] = 0; }
}

static void publish_ladder();   // FW 57 U5 (defined with homing_step)
uint16_t homing_request(uint8_t axis) {
  using namespace JbUdp;
  if (axis >= NUM_AXES) return RpcStatus::ERR_BAD_ARGS;   // legs 0..5 + hand 6 (rejects AXIS_ALL / out-of-range)
  if (!homing_allowed())  return RpcStatus::ERR_BUS_DOWN;
  // Presence gate: never home an axis that is not on the bus.
  // leg_present() covers legs AND the hand axis 6 (heartbeat_seen). Homing an absent
  // axis streams ~30 s of velocity frames to a phantom node — those TX never ACK, so
  // the FlexCAN TEC climbs toward bus-off. Rejected here before any drive frame.
  if (!leg_present(axis)) return RpcStatus::ERR_REJECTED;
  if (activate_active() || deactivate_active()) return RpcStatus::ERR_REJECTED; // no concurrent cold-start moves (symmetric with activate_request)
  if (fault_stow_pending()) return RpcStatus::ERR_REJECTED;   // not during a deferred stow (adversarial-review fix: else the stow's virtual-complete IDLEs the legs)
  // MPC-stream interlock: reject while the MPC is actively driving
  // the legs (guard ENABLED on the Jetson). A homing move co-driving the same ODrives
  // the 500 Hz stream commands would fight it — mutual exclusion, both directions
  // (the interp ISR also suppresses its TX during a cold-start move).
  if (fault_mpc_active()) return RpcStatus::ERR_REJECTED;
  // FW 53 (I-FW-19): the firmware twin of the host's Homing gate (ARMING_CONTRACT
  // A6). Homing never starts while the Platform is up: a Leg HOME needs every
  // present Leg reporting IDLE in a fresh, CL-confirmed heartbeat, unless the rig is
  // the one-Leg bench (owner, 2026-11-25). HOME(Hand) is not gated. Between two
  // Legs of the production sequence the previous Leg's last heartbeat can still read
  // CLOSED_LOOP for up to one heartbeat period after its stall IDLE; the host
  // retries ERR_REJECTED (teensy_bridge_node _run_home, 20 x 50 ms).
  if (axis < NUM_LEGS) {
    const uint64_t now = micros64();
    if (!rig_is_bench(now) && !all_present_legs_idle(now)) return RpcStatus::ERR_REJECTED;
  }
  // Reject if a homing is active or a start is already pending (idempotent).
  // IRQ-guarded so the (busy-check + latch) is atomic vs the homing task that
  // consumes s_start_req at the top of homing_step.
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  const bool busy = (s_phase != Phase::IDLE) || s_start_req;
  if (!busy) {
    s_start_axis = axis; s_start_req = true;
    // FW 34 (BUG-18): RUNNING at ACCEPT (not at the homing task's consume) and the
    // epoch bump in the same guarded section, so no Diagnostic can carry the new
    // epoch beside the previous home's terminal result. Not busy ⇒ the homing task
    // is not touching s_result, so this write has no concurrent writer. A start
    // that is never consumed stays RUNNING (the host's timeout backstop); one that
    // aborts at its first homing_step ends FAILED under the new epoch.
    s_result[axis] = HOMING_RUNNING;
    s_epoch[axis]  = (uint8_t)(s_epoch[axis] + 1u);
  }
  __set_PRIMASK(pm);
  // An accepted HOME clears the Leg's HELD bit (leg_stow_gate.h): on the robot it
  // was accepted with every Leg reporting IDLE, so the bit is stale.
  if (!busy && axis < NUM_LEGS) leg_held_clear(axis);
  if (!busy) publish_ladder();   // FW 57 U5: owned from acceptance
  return busy ? RpcStatus::ERR_REJECTED : RpcStatus::OK;
}

void homing_status(uint8_t axis, uint8_t* result, uint8_t* epoch) {
  uint8_t r = HOMING_NONE, e = 0;
  if (axis < NUM_AXES) {
    const uint32_t pm = __get_PRIMASK(); __disable_irq();
    r = s_result[axis]; e = s_epoch[axis];
    __set_PRIMASK(pm);
  }
  if (result) *result = r;
  if (epoch)  *epoch  = e;
}

bool homing_active() { return s_phase != Phase::IDLE || s_start_req; }

uint8_t homing_result(uint8_t axis) {
  return (axis < NUM_AXES) ? s_result[axis] : (uint8_t)HOMING_NONE;
}

// FW 57 U5 (I-FW-25): the registry entry. HOME drives one axis, so it owns that axis.
static void publish_ladder() {
  // Audit note 6: compute AND store under PRIMASK. The net task (a request accepted)
  // and the ladder task (end of step) both publish; a ladder task preempted between
  // its read of s_phase / s_start_req and its stores would write "no ladder, owned 0"
  // over the acceptance for up to one 10 ms step, and an arm in that step was honoured.
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  const bool running = (s_phase != Phase::IDLE);
  const uint8_t ax = running ? s_axis : (uint8_t)s_start_axis;
  const uint8_t bit = (ax < NUM_AXES) ? (uint8_t)(1u << ax) : (uint8_t)0;
  ladder_publish(JbUdp::LadderId::HOMING, running || s_start_req, bit, (uint8_t)s_phase, bit);
  __set_PRIMASK(pm);
}
static void homing_step_impl();
void homing_step() { homing_step_impl(); publish_ladder(); }
static void homing_step_impl() {
  // ── Consume a pending start request (net task → homing task). ──
  if (s_phase == Phase::IDLE) {
    // Clear s_start_req AND advance s_phase out of IDLE atomically: otherwise a
    // HOME arriving between the clear and the phase write would see
    // (s_phase==IDLE && !s_start_req) and be wrongly accepted, queuing a
    // spurious re-home. With both inside the guard, a concurrent request always
    // sees busy (either s_start_req still set, or s_phase already past IDLE).
    const uint32_t pm = __get_PRIMASK(); __disable_irq();
    const bool    start = s_start_req;
    const uint8_t ax    = s_start_axis;
    s_start_req = false;
    if (start) s_phase = Phase::SETUP;
    __set_PRIMASK(pm);
    if (!start) return;
    s_axis       = ax;
    s_iq_ema     = 0.0f;
    s_t_start_us = micros64();
    s_t_phase_us = s_t_start_us;
    s_result[ax] = HOMING_RUNNING;
    // s_phase already set to SETUP inside the guard above.
    // fall through and run SETUP this tick
  }

  const uint8_t  a   = s_axis;
  const uint64_t now = micros64();

  // ── Aborts that apply in every active phase (checked before any drive). ──
  if (!homing_allowed())            { finish(HOMING_FAILED); return; }
  if (now - s_t_start_us > TIMEOUT_US) { finish(HOMING_FAILED); return; }

  switch (s_phase) {
    case Phase::SETUP: {
      bool ok = true;
      // FW 53: through the gate, which stamps the Leg's CL-command time (the
      // Stow predicate's CL confirmation). CLOSED_LOOP is never refused.
      ok = (odrive_set_state_tx(a, ODriveState::CLOSED_LOOP, TxCls::OTHER, Who::HOMING_OWNER)
            == DeResult::SENT) && ok;
      ok = can_jugglebot_send(ODrive::encode_set_controller_mode(
               a, ODriveControlMode::VELOCITY, ODriveInputMode::VEL_RAMP)) && ok;
      // vel limit = |speed|*2 (headroom so travel isn't velocity-clamped),
      // curr limit = detect-limit + headroom (so the motor can push past the
      // detection threshold against the stop). Exactly can_node's args, per-axis
      // (LEG_* for legs, HAND_* for the hand).
      ok = can_jugglebot_send(ODrive::encode_set_vel_curr_limits(
               a, fabsf(homing_speed_rps(a)) * 2.0f,
               homing_curr_limit_a(a) + homing_headroom_a(a))) && ok;
      if (!ok) { finish(HOMING_FAILED); return; }
      // Record what we just commanded (see axis_state.h): during the home this
      // axis really IS in VELOCITY/VEL_RAMP on the homing limits, and telemetry
      // should say so rather than reporting a boot zero.
      axes[a].controller_mode = (uint8_t)ODriveControlMode::VELOCITY;
      axes[a].input_mode      = (uint8_t)ODriveInputMode::VEL_RAMP;
      s_t_phase_us = now;
      s_phase = Phase::DRIVE;
      break;
    }
    case Phase::DRIVE: {
      if (now - s_t_phase_us < SETTLE_DRIVE_US) break;   // let settings take effect
      if (!can_jugglebot_send(ODrive::encode_set_input_vel(a, homing_speed_rps(a), 0.0f))) {
        finish(HOMING_FAILED); return;
      }
      s_iq_ema = 0.0f;
      s_phase = Phase::MONITOR;
      break;
    }
    case Phase::MONITOR: {
      // Iq EMA (single-word atomic read). |EMA| ≥ limit ⇒ stalled on the
      // hardstop. EMA weight + threshold are can_node's exact values.
      const float iq = axes[a].iq_measured;
      s_iq_ema = Homing::EMA_WEIGHT * s_iq_ema + (1.0f - Homing::EMA_WEIGHT) * iq;
      if (fabsf(s_iq_ema) >= homing_curr_limit_a(a)) {
        // Stop pushing. HOMING_OWNER: s_axis == a is the axis in flight (FW 53).
        (void)odrive_set_state_tx(a, ODriveState::IDLE, TxCls::OTHER, Who::HOMING_OWNER);
        s_t_phase_us = now;
        s_phase = Phase::STOP_SETTLE;
      }
      break;
    }
    case Phase::STOP_SETTLE: {
      if (now - s_t_phase_us < SETTLE_STOP_US) break;
      s_phase = Phase::SET_REF;
      break;
    }
    case Phase::SET_REF: {
      // Define the hardstop as the post-homing reference (LEG_ABS_POS_REV for legs,
      // HAND_ABS_POS_REV for the hand).
      can_jugglebot_send(ODrive::encode_set_absolute_position(a, homing_abs_pos_rev(a)));
      // ── RESTORE the operating mode and limits (FW 18) ─────────────────────
      // SETUP put this axis in VELOCITY/VEL_RAMP on the homing vel/curr limits,
      // and until FW 18 nothing put it back. The axis is left IDLE here, so the
      // next thing to command CLOSED_LOOP inherits VELOCITY/VEL_RAMP — and in
      // VELOCITY mode an ODrive SWALLOWS set_input_pos: the 500 Hz stream would
      // be accepted on the wire, acked by nothing, and simply not move the axis.
      // For the legs that hazard is masked by leg_activate re-sending
      // POSITION/TRAP_TRAJ before it enters CLOSED_LOOP; for the HAND nothing
      // did, so a homed hand sat in a mode where the whole streamed lane was
      // silently inert. (Since skill-stack R1 leg_activate covers axis 6 too and
      // ends it in POSITION/PASSTHROUGH — but HOMING still owns the restore: it
      // leaves the hand IDLE on the stop, and ACTIVATE is what energises it.) Worse, it was UNOBSERVABLE: controller_mode/input_mode
      // were never written by anything and read 0 forever, so no telemetry gate
      // could see it (the fault the FW 18 bundle names).
      //
      // POSITION/PASSTHROUGH is the streaming mode (what the host's cold-start
      // _run_configure pushes and what the streamed hand lane commands in); the
      // limits come from
      // axis_shipped_*_limit(), i.e. the live SET_VEL_CURR_LIMITS override if
      // one was pushed this session, else the generated per-axis config default
      // — never a literal, and never the legs' numbers on axis 6.
      //
      // A failed restore FAILS THE HOME. Reporting HOMING_OK on an axis left in
      // VELOCITY/VEL_RAMP is exactly the silent state this change exists to
      // remove; the sends can only fail when the bus partner is absent, in which
      // case the home had already failed earlier in the ladder.
      {
        bool rok = true;
        rok = can_jugglebot_send(ODrive::encode_set_controller_mode(
                  a, ODriveControlMode::POSITION, ODriveInputMode::PASSTHROUGH)) && rok;
        rok = can_jugglebot_send(ODrive::encode_set_vel_curr_limits(
                  a, axis_shipped_vel_limit(a), axis_shipped_curr_limit(a))) && rok;
        if (!rok) { finish(HOMING_FAILED); return; }
        axes[a].controller_mode = (uint8_t)ODriveControlMode::POSITION;
        axes[a].input_mode      = (uint8_t)ODriveInputMode::PASSTHROUGH;
      }
      s_result[a] = HOMING_OK;
      s_phase = Phase::IDLE;
      s_axis  = 0xFF;
      break;
    }
    default:
      finish(HOMING_FAILED);
      break;
  }
}

}  // namespace CanBridge
