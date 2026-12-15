// =============================================================================
//  rpc.cpp — RPC envelope helpers + server dispatcher
// =============================================================================
#include "rpc.h"

#include "udp_protocol.h"
#include "udp_link.h"
#include "canbridge_config.h"
#include "odrive_protocol.h"
#include "ball_butler_protocol.h"
#include "ball_butler_state.h"
#include "time_base.h"          // now_wall_us() — the BB_THROW release-lead gate
#include "can_buses.h"
#include "axis_state.h"   // commanded-mode / shipped-limit record
#include "fault_machine.h"
#include "leg_homing.h"
#include "leg_activate.h"
#include "leg_deactivate.h"
#include "leg_stow_gate.h"   // FW 53 (I-FW-19): the Stow gate every Leg IDLE / reboot / SDO write goes through
#include "platform_relay.h"
#include "version_check.h"
#include "leg_interp.h"      // FW 58 (FEAT-81): interp_output_enabled / interp_stow_active

namespace CanBridge {
namespace Rpc {

// RPC response result-blob buffer capacity (the `result[]` in on_request). The
// methods that return a result blob today are GET_AXIS_VERSIONS
// (ResultAxisVersions = 57 B) and GET_BB_AXIS_VERSIONS (ResultBbAxisVersions =
// 17 B); keep this ≥ the largest result blob.
static constexpr uint16_t RESULT_BUF_CAP = 64;
// Build-time guard: fail the build if the largest RPC result blob outgrows the buffer, so a
// future growth of ResultAxisVersions (or a new result-bearing method) can never
// silently truncate in version_fill_blob / dispatch instead of being caught here.
// EVERY result-bearing method must be listed: a new one that outgrows the buffer
// would otherwise fail at run time, on hardware, as a silent truncation.
static_assert(RESULT_BUF_CAP >= sizeof(JbUdp::RpcArgs::ResultAxisVersions),
              "RESULT_BUF_CAP too small for the largest RPC result blob");
static_assert(RESULT_BUF_CAP >= sizeof(JbUdp::RpcArgs::ResultRebootBridge),
              "RESULT_BUF_CAP must hold the REBOOT_BRIDGE result");
static_assert(RESULT_BUF_CAP >= sizeof(JbUdp::RpcArgs::ResultBbAxisVersions),
              "RESULT_BUF_CAP too small for ResultBbAxisVersions");

// ── Envelope ──────────────────────────────────────────────────────────────────
uint16_t pack_request(uint16_t method, uint16_t req_id,
                      const uint8_t* args, uint16_t arg_len,
                      uint8_t* out, uint16_t out_cap) {
  if ((uint32_t)REQ_HEAD + arg_len > out_cap) return 0;
  memcpy(out + 0, &method, 2);
  memcpy(out + 2, &req_id, 2);
  memcpy(out + 4, &arg_len, 2);
  const uint16_t pad = 0; memcpy(out + 6, &pad, 2);
  if (arg_len && args) memcpy(out + REQ_HEAD, args, arg_len);
  return REQ_HEAD + arg_len;
}

bool parse_request(const uint8_t* payload, uint16_t len,
                   uint16_t* method, uint16_t* req_id,
                   const uint8_t** args, uint16_t* arg_len) {
  if (len < REQ_HEAD) return false;
  memcpy(method, payload + 0, 2);
  memcpy(req_id, payload + 2, 2);
  memcpy(arg_len, payload + 4, 2);
  if ((uint32_t)REQ_HEAD + *arg_len > len) return false;
  *args = payload + REQ_HEAD;
  return true;
}

uint16_t pack_response(uint16_t method, uint16_t req_id, uint16_t status,
                       const uint8_t* result, uint16_t res_len,
                       uint8_t* out, uint16_t out_cap) {
  if ((uint32_t)RESP_HEAD + res_len > out_cap) return 0;
  memcpy(out + 0, &method, 2);
  memcpy(out + 2, &req_id, 2);
  memcpy(out + 4, &status, 2);
  memcpy(out + 6, &res_len, 2);
  if (res_len && result) memcpy(out + RESP_HEAD, result, res_len);
  return RESP_HEAD + res_len;
}

bool parse_response(const uint8_t* payload, uint16_t len,
                    uint16_t* method, uint16_t* req_id, uint16_t* status,
                    const uint8_t** result, uint16_t* res_len) {
  if (len < RESP_HEAD) return false;
  memcpy(method, payload + 0, 2);
  memcpy(req_id, payload + 2, 2);
  memcpy(status, payload + 4, 2);
  memcpy(res_len, payload + 6, 2);
  if ((uint32_t)RESP_HEAD + *res_len > len) return false;
  *result = payload + RESP_HEAD;
  return true;
}

// ── Server dispatch ───────────────────────────────────────────────────────────

// jugglebot_commands_allowed() ("never command a confirmed-dead bus") now lives in
// can_buses.cpp — it is shared with platform_relay.cpp (the relay reads/writes gate
// on the same CAN3-health predicate). See can_buses.h.

// The single CAN3 gate chokepoint. CLEAR_ERRORS / REBOOT_ODRIVES are
// non-motion recovery one-shots that gate on the LIVE bus-transmittable signal
// (jugglebot_bus_transmittable() = ESR1.SYNCH) so a recovery clear reaches a
// just-repowered bus that is electrically alive but not yet heartbeating (the
// 2026-06-27 deadlock); every other op keeps the heartbeat-staleness gate
// (jugglebot_commands_allowed) — a stale bus SHOULD withhold a setpoint/config.
// Both send_axis_frame() (per-axis) and the AXIS_ALL loops route through here, so the
// method→gate-basis mapping has exactly one enforcement point. The policy predicate is
// header-inline in rpc.h (method_gates_on_bus_transmittable) and pinned by the harness.
// ── FW 22 hand torque-scale readback (GET_HAND_TORQUE_SCALE) ─────────────────
// The hand torque feedforward is encoded at HAND_TOR_SCALE (1000 counts/N m); a
// hand ODrive still on input_torque_scale 100 would apply 10x the torque. The
// Jetson forces the gain to 0 unless this readback matches, so the read must be
// provable: (1) the endpoint id is (board, fw)-qualified and the RxSdo leaves
// ONLY when the hand's cached Get_Version is that fw (JBBallDetect::EXPECTED_FW,
// the same Pro 0.6.11 gate the ball-sensor poller uses — a wrong-but-existing id
// answers plausibly); (2) only a TxSdo whose endpoint id matches is cached
// (can_buses.cpp); (3) the host accepts only a reply_seq newer than its own
// trigger. The net task never waits on CAN.
static constexpr uint64_t HTS_INFLIGHT_TIMEOUT_US = 500000u;   // re-trigger an unanswered read
static uint32_t s_hts_value = 0;
static uint32_t s_hts_seq = 0;
static uint64_t s_hts_mono_us = 0;
static bool     s_hts_inflight = false;
static uint64_t s_hts_sent_us = 0;

// CAN RX decode context (outranks the net task): PRIMASK around the multi-word store.
void hand_torque_scale_record(uint32_t value, uint64_t mono_us) {
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  s_hts_value = value;
  s_hts_mono_us = mono_us;
  ++s_hts_seq;
  s_hts_inflight = false;
  __set_PRIMASK(pm);
}

void hand_torque_scale_reset() {
  const uint32_t pm = __get_PRIMASK(); __disable_irq();
  s_hts_value = 0; s_hts_seq = 0; s_hts_mono_us = 0; s_hts_inflight = false; s_hts_sent_us = 0;
  __set_PRIMASK(pm);
}

static uint16_t hand_torque_scale_rpc(uint8_t* result, uint16_t& res_len) {
  JbUdp::RpcArgs::ResultHandTorqueScale r{};
  const uint64_t now = micros64();
  uint32_t pm = __get_PRIMASK(); __disable_irq();
  if (s_hts_inflight && (now - s_hts_sent_us) > HTS_INFLIGHT_TIMEOUT_US) s_hts_inflight = false;
  const bool inflight = s_hts_inflight;
  r.value = s_hts_value; r.reply_seq = s_hts_seq;
  const uint64_t mono = s_hts_mono_us;
  __set_PRIMASK(pm);
  if (r.reply_seq == 0u) r.age_ms = 0xFFFFFFFFu;
  else { const uint64_t a = (now > mono) ? (now - mono) / 1000u : 0u; r.age_ms = (a > 0xFFFFFFFEull) ? 0xFFFFFFFEu : (uint32_t)a; }

  uint8_t raw[8];
  bool fw_ok = false;
  if (version_raw_copy(HAND_AXIS, raw)) {
    const ODrive::Version v = ODrive::decode_get_version(raw);
    fw_ok = (v.fw_major == JBBallDetect::EXPECTED_FW[0]) && (v.fw_minor == JBBallDetect::EXPECTED_FW[1])
         && (v.fw_rev == JBBallDetect::EXPECTED_FW[2]);
  }
  if (!fw_ok) {
    r.state = 3;   // never RxSdo an unverified (board, fw): the id may name another register
  } else if (inflight) {
    r.state = 1;
  } else if (!jugglebot_commands_allowed()) {
    r.state = 4;
  } else if (tx_reached_the_wire(can_jugglebot_tx(
                 ODrive::encode_sdo_read(HAND_AXIS, EndpointId::odrive_pro_0_6_11::can_input_torque_scale),
                 TxCls::RPC))) {
    pm = __get_PRIMASK(); __disable_irq();
    s_hts_inflight = true; s_hts_sent_us = now;
    __set_PRIMASK(pm);
    r.state = 1;
  } else {
    r.state = 4;
  }
  memcpy(result, &r, sizeof(r));
  res_len = sizeof(r);
  return JbUdp::RpcStatus::OK;
}

static bool gate_allows(uint16_t method) {
  return method_gates_on_bus_transmittable(method) ? jugglebot_bus_transmittable()
                                                   : jugglebot_commands_allowed();
}

// Send an ODrive frame to a Jugglebot axis. Legs (0..5) always pass the (method,
// axis) check; the HAND ODrive (axis 6) is on CAN3 too and is forwarded ONLY for
// the narrow allow-table (JbUdp::hand_axis6_permitted — set/mode/gains/limits/
// clear/reboot/home/abs-pos), replacing the old blanket axis==HAND_AXIS reject so
// hand homing + the hand command surface work. Every permitted op — leg
// or hand — is still gated via gate_allows(): the hand is GATED like a leg, never
// ungated. Returns an RpcStatus.
// FW 52 (BUG-99 D1, row 4a): THE Armed reconfiguration predicate. True iff
// `method` on `axis` (with `requested_state` for SET_AXIS_STATE) must be refused
// while the robot is Armed (fault_mpc_active(): the Jetson's heartbeat says it is
// driving setpoints). Refused: anything that re-zeroes, re-tunes or re-modes an
// ODrive under a running position loop — SET_ABSOLUTE_POSITION (a Leg re-zero is
// up to ~1 rev of unplanned travel before MAX_DEVIATION), SDO_WRITE (any
// endpoint), SET_CONTROLLER_MODE, SET_VEL_GAINS, a LEG SET_POS_GAIN (the
// Kp x MAX_LEAD_REV headroom, canbridge_config.h, is a Leg invariant) and
// SET_AXIS_STATE to anything but IDLE, and REBOOT_ODRIVES (orchestrator, 2026-11-25,
// the same intent: a reboot drops a live loop mid-stream). Allowed: CLEAR_ERRORS
// (/recover clears while Armed), SET_VEL_CURR_LIMITS (the Hand jam relief and the GUI
// limits), SET_AXIS_STATE IDLE (a stop), SDO_READ, and every other method. Keyed on ARMED, never on
// "frames flowing": the host's arming preamble sends Hand CLOSED_LOOP + mode with
// frames already streaming but before mpc_active rises, and must pass.
// Python twin: teensy_link/rpc_args.py refused_while_armed.
static bool refused_while_armed(uint16_t method, uint8_t axis, uint32_t requested_state) {
  using namespace JbUdp;
  switch (method) {
    case RpcMethod::SET_ABSOLUTE_POSITION:
    case RpcMethod::SDO_WRITE:
    case RpcMethod::SET_CONTROLLER_MODE:
    case RpcMethod::SET_VEL_GAINS:
    case RpcMethod::REBOOT_ODRIVES:
      return true;
    case RpcMethod::SET_POS_GAIN:
      return axis < NUM_LEGS;
    case RpcMethod::SET_AXIS_STATE:
      return requested_state != ODriveState::IDLE;
    default:
      return false;
  }
}

// FW 53 (I-FW-19): the firmware classifiers behind the Stow gate. Python twins:
// teensy_link/rpc_args.py requires_platform_at_stow / home_requires_all_legs_idle
// (pinned by tests/firmware/test_stow_gate_xref.py). The owner rule: "A Leg should
// never be made IDLE unless the Platform is already at the Stow position."
// requires_platform_at_stow is true for every request that can de-energise a Leg:
// SET_AXIS_STATE to anything but CLOSED_LOOP, REBOOT_ODRIVES on a Leg or
// AXIS_ALL, and SDO_WRITE on a Leg (an SDO write can set requested_state). The Hand
// is exempt. The enforcement is leg_stow_gate.cpp's wrappers (single point; the lint
// forbids the raw encoders everywhere else); rpc.cpp asks this classifier for the
// REBOOT AXIS_ALL up-front check, which must refuse the whole call before any frame.
static bool requires_platform_at_stow(uint16_t method, uint8_t axis, uint32_t requested_state) {
  using namespace JbUdp;
  switch (method) {
    case RpcMethod::SET_AXIS_STATE:
      return axis < NUM_LEGS && requested_state != ODriveState::CLOSED_LOOP;
    case RpcMethod::REBOOT_ODRIVES:
      return axis < NUM_LEGS || axis == RpcArgs::AXIS_ALL;
    case RpcMethod::SDO_WRITE:
      return axis < NUM_LEGS;
    default:
      return false;
  }
}
// HOME(Leg) is refused by homing_request unless every present Leg is IDLE (the
// firmware twin of ARMING_CONTRACT A6). HOME(Hand) is not gated. Not asked by the
// dispatch (homing_request owns its check, leg_homing.cpp); it exists so the host
// twin has a firmware counterpart the xref test can parse.
[[maybe_unused]] static bool home_requires_all_legs_idle(uint8_t axis) { return axis < NUM_LEGS; }

// The pre-checks every per-axis frame shares: axis range, the hand-axis-6 allow
// table, the FW 52 Armed reconfiguration gate and the bus gate. OK means "go on".
static uint16_t axis_precheck(uint16_t method, uint8_t axis, uint32_t requested_state = 0) {
  if (axis == HAND_AXIS) {
    if (!JbUdp::hand_axis6_permitted(method)) return JbUdp::RpcStatus::ERR_REJECTED;
  } else if (axis >= NUM_LEGS) {
    return JbUdp::RpcStatus::ERR_BAD_ARGS;
  }
  // FW 52 (BUG-99 D1): the enforcement point of the Armed reconfiguration gate for
  // every per-axis frame (the REBOOT_ODRIVES AXIS_ALL broadcast asks it itself).
  if (fault_mpc_active() && refused_while_armed(method, axis, requested_state))
    return JbUdp::RpcStatus::ERR_REJECTED;
  if (!gate_allows(method)) return JbUdp::RpcStatus::ERR_BUS_DOWN;
  return JbUdp::RpcStatus::OK;
}

// TxCls (2026-08-24) derived from the SAME predicate that picks the gate basis,
// so the classification has one enforcement point and no call site can drift:
// CLEAR_ERRORS / REBOOT_ODRIVES are the recovery one-shots and ride the
// dedicated safety-deferral counter; everything else is ordinary RPC.
static uint8_t axis_tx_cls(uint16_t method) {
  return method_gates_on_bus_transmittable(method) ? TxCls::SAFETY : TxCls::RPC;
}

// FW 53: the stow gate's three-way answer as an RpcStatus. SENT (incl. DEFERRED: the
// frame is queued and transmits in order) is OK; REFUSED is ERR_REJECTED with nothing
// on CAN (an existing code: a new one would make an FW 52 host's RpcStatus(status)
// raise during skew); TX_FAILED (no bus partner, nothing on the wire) is the only
// ERR_TIMEOUT, the true-failure retry basis the callers already act on.
static uint16_t gate_status(CanBridge::DeResult r) {
  switch (r) {
    case CanBridge::DeResult::SENT:      return JbUdp::RpcStatus::OK;
    case CanBridge::DeResult::REFUSED:   return JbUdp::RpcStatus::ERR_REJECTED;
    default:                             return JbUdp::RpcStatus::ERR_TIMEOUT;
  }
}

// The ungated per-axis frames (gains, modes, absolute position, clear, SDO read):
// pre-checks, then the raw frame. De-energising frames never come through here.
static uint16_t send_axis_frame(uint16_t method, uint8_t axis, const ODrive::CanFrame& f,
                                uint32_t requested_state = 0) {
  const uint16_t pre = axis_precheck(method, axis, requested_state);
  if (pre != JbUdp::RpcStatus::OK) return pre;
  // DEFERRED = SENT, so the ack is OK. TxResult::FAILED (no bus partner) is the only
  // ERR_TIMEOUT.
  return tx_reached_the_wire(can_jugglebot_tx(f, axis_tx_cls(method)))
             ? JbUdp::RpcStatus::OK : JbUdp::RpcStatus::ERR_TIMEOUT;
}

// Ball Butler presence gate. CAN1 carries no other partner; with BB unpowered
// or unplugged, an un-ACKed TX would climb the FlexCAN TEC and eventually drop
// the bus to bus-off (same failure mode the cone-absent gate prevents on the cone bus —
// but for CAN1). bb_present() requires a fresh
// heartbeat; the bridge-level bb/calibrate handler translates ERR_BUS_DOWN to a
// silent-success for the homing flow (matching can_node._svc_bb_calibrate).
static bool bb_present() {
  // Single-byte volatile reads are atomic on Cortex-M7 — no seqlock needed for
  // this two-bool freshness check. (The decoded yaw/pitch/hand fields require
  // snapshot_bb() for cross-field coherence; here we only sample state metadata.)
  return bb_state.heartbeat_seen && !bb_state.heartbeat_stale;
}

// Send a BB frame to CAN1, gated on BB presence (above). Returns RpcStatus.
static uint16_t send_bb_frame(const ODrive::CanFrame& f) {
  if (!bb_present()) return JbUdp::RpcStatus::ERR_BUS_DOWN;
  return tx_reached_the_wire(can_bb_tx(f, TxCls::RPC))
             ? JbUdp::RpcStatus::OK : JbUdp::RpcStatus::ERR_TIMEOUT;
}

// Send a frame on the cone-role bus (the CAN3 peripheral, can_buses.cpp), used
// by WAVE_CMD (FW 33). Unlike CAN1 there is no decoded partner state to consult
// here: can_cone_tx's own partner_recent() presence gate is the gate, and its
// FAILED (no cone-bus partner heard within BUS_PARTNER_STALENESS_US) is the ONLY
// outcome in which no frame exists, so it maps to ERR_BUS_DOWN. MAILBOX and
// DEFERRED both reached the wire (DEFERRED is queued, in order) and ack OK.
static uint16_t send_cone_frame(const ODrive::CanFrame& f) {
  switch (can_cone_tx(f, TxCls::RPC)) {
    case TxResult::FAILED:   return JbUdp::RpcStatus::ERR_BUS_DOWN;
    case TxResult::MAILBOX:
    case TxResult::DEFERRED: return JbUdp::RpcStatus::OK;
  }
  return JbUdp::RpcStatus::ERR_REJECTED;   // unreachable: TxResult is exhaustive above
}

// Sample the BB firmware-update gate inputs (see platform_relay.h BbFwGate).
// Single-byte volatile reads, atomic on Cortex-M7, as bb_present() above.
static Relay::BbFwGate bb_fw_gate() {
  Relay::BbFwGate g;
  g.seen  = bb_state.heartbeat_seen;
  g.fresh = bb_present();
  g.state = bb_state.state;
  return g;
}

template <typename Arg>
static bool take(const uint8_t* args, uint16_t arg_len, Arg& out) {
  if (arg_len < sizeof(Arg)) return false;
  memcpy(&out, args, sizeof(Arg));
  return true;
}

// ── Deferred replies (HAND_MOVE_TO, FW 26) ───────────────────────────────────
// A dispatch case that LATCHED a long op whose answer comes later returns this
// sentinel instead of a wire status; on_request then sends nothing, and
// rpc_service() sends the real RPC_RESPONSE when the op ends. 0xFFFF is no
// RpcStatus (the wire statuses are 0x0000..0x0006), so it can never be mistaken
// for one; it never leaves this file.
static constexpr uint16_t RPC_DEFERRED = 0xFFFFu;
static_assert(RPC_DEFERRED != JbUdp::RpcStatus::OK &&
              RPC_DEFERRED != JbUdp::RpcStatus::ERR_UNKNOWN_METHOD,
              "RPC_DEFERRED must not alias a wire RpcStatus");
// ── REBOOT_BRIDGE (FW 58, FEAT-81) ───────────────────────────────────────────
// A CPU reset of the bridge, so a bench swap relearns which drives are present
// (heartbeat_seen is never cleared otherwise) without reflashing the same image.
// The latch and its clock are net-task owned (dispatch and rpc_reboot_service
// both run on task_net); s_reboot_latched is also read by the heartbeat handler
// (the same task) through rpc_reboot_pending().
static volatile bool s_reboot_latched = false;
static uint64_t      s_reboot_at_us = 0;
static uint32_t      s_reboot_abandoned = 0;      // fire-time re-checks that failed
static uint8_t       s_reboot_abandon_mask = 0;   // the last one's RebootRefuse bits

// THE refusal predicate (owner decisions 2026-12-15). Every reason at once, as a
// RebootRefuse bitset; `axis_mask` names the drives behind DRIVE_NOT_IDLE. Each
// drive (six Legs AND the Hand) must be one of the owner's three classes:
//   * never seen since boot (heartbeat_seen false): absent, allowed;
//   * heartbeat fresh AND IDLE: allowed;
//   * silent (heartbeat old or gone) AND its last heartbeat said IDLE: allowed.
// A seen drive's axis_state is its LAST heartbeat's state, fresh or not, so the
// three classes are exactly "never seen, or last state IDLE", and a drive that
// went silent in Closed-loop (or any non-IDLE state) refuses: during a BUS_OFF
// storm such a Leg may still be holding the Platform. Deliberately NOT
// all_present_legs_idle(), which also refuses a seen-but-silent Idle Leg (the
// bench-swap case this method exists for) and does not cover the Hand. A drive that
// has been sent a non-IDLE state request since boot is a fourth class (audit F1): it
// needs a heartbeat newer than that request (by REBOOT_STATE_REQ_SETTLE_US) saying IDLE.
uint8_t reboot_bridge_refusals(uint8_t& axis_mask) {
  using namespace JbUdp;
  uint8_t r = 0;
  axis_mask = 0;
  for (uint8_t i = 0; i < NUM_AXES; ++i) {
    // Pre-flash audit F1: a heartbeat is up to ~100 ms old, so a state request sent since
    // would not show in it. A drive with a stamped non-IDLE request (leg_stow_gate.cpp)
    // passes only on a heartbeat at least REBOOT_STATE_REQ_SETTLE_US after the stamp that
    // says IDLE; a stamped drive never seen since boot refuses. Read the heartbeat time
    // BEFORE the state (the RX decode writes state first, then the time).
    const uint64_t req = atomic_read_u64(&axes[i].last_state_req_us);
    const uint64_t hb  = atomic_read_u64(&axes[i].last_heartbeat_us);
    const bool seen    = axes[i].heartbeat_seen;
    const bool idle    = axes[i].axis_state == (uint8_t)ODriveState::IDLE;
    const bool bad = req != 0 ? !(seen && hb >= req + REBOOT_STATE_REQ_SETTLE_US && idle)
                              : (seen && !idle);
    if (bad) axis_mask = (uint8_t)(axis_mask | (1u << i));
  }
  if (axis_mask) r |= RebootRefuse::DRIVE_NOT_IDLE;
  if (fault_mpc_active()) r |= RebootRefuse::ARMED;
  if (activate_active() || deactivate_active() || homing_active()) r |= RebootRefuse::LADDER;
  if (fault_stow_pending() || interp_stow_active()) r |= RebootRefuse::STOW;
  if (interp_output_enabled()) r |= RebootRefuse::STREAM;
  if (s_reboot_latched) r |= RebootRefuse::PENDING;
  return r;
}

bool rpc_reboot_pending() { return s_reboot_latched; }
uint32_t rpc_reboot_abandoned(uint8_t* last_mask) {
  if (last_mask) *last_mask = s_reboot_abandon_mask;
  return s_reboot_abandoned;
}

// task_net, every pass after the RX work: fire a latched reset once its delay is
// up. The refusals are asked again first (PENDING aside): anything that began in
// the window (a drive leaving IDLE by itself, a deferred Stow arming on a link
// loss) abandons the reset and clears the latch, so the bridge runs on as before.
void rpc_reboot_service(uint64_t now) {
  if (!s_reboot_latched || now < s_reboot_at_us) return;
  uint8_t m = 0;
  const uint8_t refuse = (uint8_t)(reboot_bridge_refusals(m) & (uint8_t)~JbUdp::RebootRefuse::PENDING);
  if (refuse) {
    s_reboot_latched = false;
    s_reboot_abandon_mask = refuse;
    ++s_reboot_abandoned;
    return;
  }
  bridge_cpu_reset();   // never returns on the board
}

// req_id of the request being dispatched (net task only — on_request sets it), so
// a deferring case can hand it to the op that will answer.
static uint16_t s_cur_req_id = 0;

static uint16_t dispatch(uint16_t method, const uint8_t* args, uint16_t arg_len,
                         uint8_t* result, uint16_t& res_len) {
  res_len = 0;
  using namespace JbUdp;
  // FW 58 (FEAT-81): once a REBOOT_BRIDGE is latched nothing else may start in
  // the REBOOT_BRIDGE_DELAY_MS before the reset (no ladder, no state change, no
  // relay op). A repeated REBOOT_BRIDGE is answered below with PENDING named.
  if (s_reboot_latched && method != RpcMethod::REBOOT_BRIDGE) return RpcStatus::ERR_REJECTED;
  switch (method) {
    case RpcMethod::NOP:
      return RpcStatus::OK;

    case RpcMethod::REBOOT_BRIDGE: {
      // FW 58, ADDITIVE (an FW <= 57 board answers ERR_UNKNOWN_METHOD). Wrong
      // length or wrong magic: ERR_BAD_ARGS, no result. Otherwise the result names
      // every refusal (0 on OK). On OK the latch is set here and on_request sends
      // this reply synchronously on return, before any later task_net pass can
      // reach rpc_reboot_service: the reply is always on the wire before the reset.
      RpcArgs::ArgRebootBridge a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      if (a.magic != REBOOT_BRIDGE_MAGIC) return RpcStatus::ERR_BAD_ARGS;
      RpcArgs::ResultRebootBridge r;
      r.refuse_mask = reboot_bridge_refusals(r.axis_mask);
      memcpy(result, &r, sizeof(r));
      res_len = (uint16_t)sizeof(r);
      if (r.refuse_mask != 0) return RpcStatus::ERR_REJECTED;
      s_reboot_at_us = micros64() + (uint64_t)REBOOT_BRIDGE_DELAY_MS * 1000ull;
      s_reboot_latched = true;
      return RpcStatus::OK;
    }

    case RpcMethod::SET_AXIS_STATE: {
      ArgAxisState a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      const uint16_t pre = axis_precheck(method, a.axis, a.state);
      if (pre != RpcStatus::OK) return pre;
      // FW 53 (I-FW-19). While a Homing runs, no Leg may be engaged from outside: the
      // homing sequence is the one thing allowed to move a Leg that is not Closed-loop
      // at Stow, and its exemptions assume it is the only writer.
      if (a.axis < NUM_LEGS && a.state == ODriveState::CLOSED_LOOP && homing_active())
        return RpcStatus::ERR_REJECTED;
      // BUG-47 (the host's homing-abort IDLE): the Leg the homing task is driving may
      // be IDLEd on a Homing abort, the A6 twin having made every Leg IDLE when the HOME
      // was accepted. The only HOMING_OWNER use outside leg_homing.cpp.
      const CanBridge::Who who = (a.axis < NUM_LEGS && a.state == ODriveState::IDLE &&
                                  homing_axis_in_flight() == a.axis)
                                     ? CanBridge::Who::HOMING_OWNER : CanBridge::Who::RPC;
      return gate_status(CanBridge::odrive_set_state_tx(a.axis, a.state, axis_tx_cls(method), who));
    }
    case RpcMethod::SET_CONTROLLER_MODE: {
      ArgControllerMode a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      const uint16_t st = send_axis_frame(method, a.axis,
                              ODrive::encode_set_controller_mode(a.axis, a.ctrl, a.input));
      // Record the COMMANDED mode (axis_state.h) so telemetry's ctrl_mode /
      // input_mode stop reading 0 forever. Only on a frame that reached the wire.
      if (st == RpcStatus::OK && a.axis < NUM_AXES) {
        axes[a.axis].controller_mode = (uint8_t)a.ctrl;
        axes[a.axis].input_mode      = (uint8_t)a.input;
      }
      return st;
    }
    case RpcMethod::SET_VEL_CURR_LIMITS: {
      ArgVelCurr a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      // I-FW-23 (FEAT-76): a Leg inside a Stow descent keeps the Stow current limit
      // on the wire (min of the two); the request is still cached below, so the
      // descent's restore puts the operator's value back.
      const float wire_curr = (a.axis < NUM_LEGS)
                                  ? CanBridge::stow_limit_wire_curr(a.axis, a.curr_limit)
                                  : a.curr_limit;
      const uint16_t st = send_axis_frame(method, a.axis,
                              ODrive::encode_set_vel_curr_limits(a.axis, a.vel_limit, wire_curr));
      // Cache the operator's live override so a later cold-start restore
      // (leg_homing's RESTORE) puts THIS back rather than the config default.
      if (st == RpcStatus::OK && a.axis < NUM_AXES) {
        axes[a.axis].vel_limit_rps = a.vel_limit;
        axes[a.axis].curr_limit_A  = a.curr_limit;
      }
      return st;
    }
    case RpcMethod::SET_POS_GAIN: {
      ArgPosGain a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      return send_axis_frame(method, a.axis, ODrive::encode_set_pos_gain(a.axis, a.pos_gain));
    }
    case RpcMethod::SET_VEL_GAINS: {
      ArgVelGains a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      return send_axis_frame(method, a.axis, ODrive::encode_set_vel_gains(a.axis, a.vel_gain, a.vel_int_gain));
    }
    case RpcMethod::SET_ABSOLUTE_POSITION: {
      ArgAbsPosition a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      return send_axis_frame(method, a.axis, ODrive::encode_set_absolute_position(a.axis, a.position));
    }
    case RpcMethod::CLEAR_ERRORS: {
      ArgAxisOnly a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      if (a.axis == AXIS_ALL) {
        // Gate on the bus-transmittable (SYNCH) signal, not staleness, so a
        // recovery clear reaches a just-repowered bus. AXIS_ALL loops legs + hand
        // (i < NUM_AXES) — can_node JUGGLEBOT_AXES parity (the audit's dropped-hand row).
        if (!gate_allows(method)) return RpcStatus::ERR_BUS_DOWN;
        // Send FIRST, notify only if at least one frame was actually enqueued (
        // a clear that cannot reach the bus must NOT refill the soft-reset auto-retry
        // budget or release the guard E-STOP latch). The SYNCH gate above passes on a
        // fully dead-but-idle-recessive bus, and the bus-partner presence gate
        // (2026-07-05) then refuses every send in the parked state — so notify-before-
        // send would fire the side-effects with nothing on the wire. any (not all-ok)
        // is the notify condition: a PARTIAL enqueue still reached the bus. Accumulate
        // the per-axis result: partial failure surfaces as ERR_TIMEOUT; the
        // send is the LEFT operand of &&/|=, so every axis is attempted regardless.
        bool ok = true, any = false;
        for (uint8_t i = 0; i < NUM_AXES; ++i) {
          // TxCls::SAFETY. `any`/`ok` keep their exact meaning: a DEFERRED clear
          // IS on its way to the bus, so it refills the budget and releases the
          // guard latch — which is what the "must not fire the side-effects with
          // nothing on the wire" rule was always trying to express.
          const bool s = tx_reached_the_wire(
              can_jugglebot_tx(ODrive::encode_clear_errors(i), TxCls::SAFETY));
          any |= s; ok = s && ok;
        }
        if (any) {
          fault_notify_clear_errors();
          // FW 53: the operator's acknowledgement of the whole robot also clears every
          // Leg's HELD bit (a Leg left holding above Stow by an aborted ladder).
          CanBridge::leg_held_clear_all();
        }
        return ok ? RpcStatus::OK : RpcStatus::ERR_TIMEOUT;
      }
      // Per-axis (FW 52, BUG-99 D2): clears THAT axis only — its disarm cache, once
      // the frame went out. It releases NO global latch (Soft E-stop, HAND_STALL,
      // CAN_BUS_DOWN identity) and does not refill the soft-reset budget: only the
      // AXIS_ALL clear above is the operator's acknowledgement of the whole robot.
      const uint16_t st = send_axis_frame(method, a.axis, ODrive::encode_clear_errors(a.axis));
      if (st == RpcStatus::OK) fault_notify_clear_axis_errors(a.axis);
      return st;
    }
    case RpcMethod::REBOOT_ODRIVES: {
      ArgAxisOnly a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      // Never REBOOT during a deferred stow (pending OR in-progress). A
      // reboot mid-descent disarms the raised legs → gravity drop; the same hazard
      // class as the DEACTIVATE-during-stow reject. Mirrors the cold-start requests'
      // fault_stow_pending() interlock (homing/activate/deactivate_request). Rejects
      // every axis (incl. a hand-only reboot) for a simple, conservative gate — a
      // stow completes in ~2-3 s, after which REBOOT is available again.
      if (fault_stow_pending()) return RpcStatus::ERR_REJECTED;
      if (a.axis == AXIS_ALL) {
        // FW 52 (BUG-99 D1): the AXIS_ALL broadcast is the one refused method that
        // bypasses send_axis_frame, so it asks the same predicate itself (the second
        // and last call site; the CLEAR_ERRORS AXIS_ALL loop is of an allowed method).
        if (fault_mpc_active() && refused_while_armed(method, AXIS_ALL, 0)) return RpcStatus::ERR_REJECTED;
        // Bus-transmittable gate; AXIS_ALL loops legs + hand (i < NUM_AXES —
        // JUGGLEBOT_AXES parity). Arm the watchdog-suppression latch only ONCE the
        // reboot is actually going out (after the gate passes), so a refused reboot
        // does not blind the detector against a real, coincident loss.
        if (!gate_allows(method)) return RpcStatus::ERR_BUS_DOWN;
        // FW 53 (I-FW-19): a reboot drops every Leg's loop. Refused WHOLE (no Leg
        // frame, no Hand frame, latch not armed) unless the Platform is at Stow or the
        // rig is the one-Leg bench (leg_idle_permitted, never platform_at_stow alone).
        if (requires_platform_at_stow(method, AXIS_ALL, 0) && !CanBridge::leg_idle_permitted(micros64()))
          return RpcStatus::ERR_REJECTED;
        // Send FIRST, arm the watchdog-suppression latch only if at least one reboot
        // frame was actually enqueued — a refused broadcast (SYNCH gate passes on a
        // dead-but-idle bus; the presence gate then refuses every send) must not blind
        // the CAN-loss detector for 6 s with nothing on the wire. any (not all-ok):
        // a partial broadcast still reboots some ODrives, so the coming silence is
        // deliberate and the latch must arm. Accumulate the per-axis result:
        // partial failure surfaces as ERR_TIMEOUT; every axis is still attempted.
        bool ok = true, any = false, refused = false;
        for (uint8_t i = 0; i < NUM_AXES; ++i) {
          const CanBridge::DeResult r = CanBridge::odrive_reboot_tx(i, TxCls::SAFETY, CanBridge::Who::RPC);
          const bool s = (r == CanBridge::DeResult::SENT);
          refused |= (r == CanBridge::DeResult::REFUSED);   // only a state change between the check and the loop
          any |= s; ok = s && ok;
        }
        if (any) fault_notify_reboot_started();
        return ok ? RpcStatus::OK : ((refused && !any) ? RpcStatus::ERR_REJECTED : RpcStatus::ERR_TIMEOUT);
      }
      // Per-axis: send via the shared gate; arm the latch only if the reboot went out
      // AND it targets a LEG. The CAN-loss detector watches leg heartbeats only
      // (any_present_leg_silent), so a hand-only reboot (axis 6) can never false-trip
      // it — arming for it would blind LEG-loss detection for the full window with zero
      // benefit (saw_stale never sets → no fresh-after-stale release). AXIS_ALL arms in
      // its own branch (it reboots the legs too).
      const uint16_t pre = axis_precheck(method, a.axis);
      if (pre != RpcStatus::OK) return pre;
      const uint16_t st = gate_status(CanBridge::odrive_reboot_tx(a.axis, axis_tx_cls(method), CanBridge::Who::RPC));
      if (st == RpcStatus::OK && a.axis < NUM_LEGS) fault_notify_reboot_started();
      return st;
    }
    case RpcMethod::SDO_READ: {
      ArgSdoRead a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      // The TxSdo reply has NO return path to this RPC — nothing correlates it
      // back to the caller, and no encoder-search consumer has ever existed. The
      // bridge's only TxSdo consumer is gpio_poll's hand ball-sensor poll (axis 6,
      // get_gpio_states), which this RPC cannot reach anyway: hand_axis6_permitted
      // rejects SDO_READ for axis 6.
      return send_axis_frame(method, a.axis, ODrive::encode_sdo_read(a.axis, a.endpoint));
    }
    case RpcMethod::SDO_WRITE: {
      ArgSdoWrite a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      const uint16_t pre = axis_precheck(method, a.axis);
      if (pre != RpcStatus::OK) return pre;
      // FW 53: an SDO write can set requested_state, and the gate alone passes it when
      // every Leg is IDLE, so no Leg SDO write runs while a Homing owns the Legs.
      if (a.axis < NUM_LEGS && homing_active()) return RpcStatus::ERR_REJECTED;
      return gate_status(CanBridge::odrive_sdo_write_tx(a.axis, a.endpoint, a.value,
                                                        axis_tx_cls(method), CanBridge::Who::RPC));
    }
    case RpcMethod::ENCODER_SEARCH:
      // Encoder index search stays Jetson-orchestrated over SET_AXIS_STATE
      // — an ODrive-autonomous state needs no firmware move. The RPC
      // remains stubbed; see teensy_bridge_node._run_encoder_search.
      return RpcStatus::ERR_NOT_IMPL;
    case RpcMethod::HOME: {
      // Fire-and-monitor. Validate + latch a start, return immediately
      // (the move takes ~seconds; the net task must not block). The homing task
      // runs the velocity-limited move-to-hardstop; the Jetson observes
      // completion via telemetry (axis_state → IDLE, pos → home ref).
      //
      // Axis-6 policy: HOME does NOT route through send_axis_frame, so its
      // per-axis gate is NOT the hand_axis6_permitted allow-table — it is owned
      // wholly by homing_request(), the single enforcement point for the HOME path.
      // homing_request accepts legs 0..5 AND the hand (axis 6, homed with the
      // Homing::HAND_* params), rejects AXIS_ALL / out-of-range, and
      // presence/bus/concurrency-gates. This is consistent with the allow-table,
      // which also permits HOME for the hand (hand_axis6_permitted(HOME) == true);
      // the two never diverge because homing_request is the only path HOME takes.
      ArgAxisOnly a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      return homing_request(a.axis);
    }
    case RpcMethod::ACTIVATE: {
      // Fire-and-monitor TRAP_TRAJ move to the active pose. Validate
      // + latch a start, return immediately (the ODrive runs the trajectory; the
      // Jetson observes completion via telemetry). axis == AXIS_ALL activates
      // every present leg in parallel (even platform rise).
      ArgAxisOnly a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      return activate_request(a.axis);
    }
    case RpcMethod::ACTIVATE_TO: {
      // FW 51, ADDITIVE (an FW <= 50 board answers ERR_UNKNOWN_METHOD). ACTIVATE
      // (AXIS_ALL) to six caller Leg targets; the band, presence and gate checks all
      // live in activate_to_request, the one enforcement point. Fire-and-monitor
      // exactly as ACTIVATE: OK = latched, the Jetson observes the move.
      RpcArgs::ArgActivateTo a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      float t[6];
      for (uint8_t i = 0; i < 6; ++i) t[i] = a.target_rev[i];
      return activate_to_request(t);
    }
    case RpcMethod::HAND_MOVE_TO: {
      // FW 26, ADDITIVE (an FW <= 25 board answers ERR_UNKNOWN_METHOD). ACTIVATE's
      // axis-6 ladder with a caller target + cruise; every check (axis 6 only,
      // finite in-stroke target, 0 < vel <= GENTLE_MOVE_VEL_LIMIT_RPS, ACTIVATE's
      // gates) lives in hand_move_request, the one enforcement point. Refusals
      // answer NOW; an accepted move is answered when it ENDS (rpc_service), with
      // the measured hand position — the net task never waits on the move.
      ArgHandMoveTo a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      const uint16_t st = hand_move_request(a.axis, a.target_rev, a.vel_rps, s_cur_req_id);
      return (st == RpcStatus::OK) ? RPC_DEFERRED : st;
    }
    case RpcMethod::DEACTIVATE: {
      // Fire-and-monitor TRAP_TRAJ controlled lower to the STOW pose,
      // then IDLE. Validate + latch a start, return immediately (the ODrive runs
      // the descent; the Jetson observes the CLOSED_LOOP → IDLE completion via
      // telemetry). axis == AXIS_ALL deactivates every present leg in parallel
      // (even platform lowering).
      ArgAxisOnly a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      return deactivate_request(a.axis);
    }

    // ── Platform-Teensy relay ──────────────────────────────────────
    // Typed write RPCs that re-establish the Jetson↔Platform-Teensy conduit over
    // CAN3. TILT_READ/STATE_READ only TRIGGER a reply (the Platform answers on the
    // same id; on_jugglebot_rx forwards it verbatim as a PLATFORM_FRAME the host
    // correlates). STATE_WRITE carries the whole RobotState; the firmware encodes
    // the 0x6E0 frame (least-privilege — no Jetson-supplied raw frame). All gate on
    // jugglebot_commands_allowed() inside platform_relay (fail-fast ERR_BUS_DOWN).
    case RpcMethod::TILT_READ:
      return Relay::tilt_read();
    case RpcMethod::STATE_READ:
      return Relay::state_read();
    case RpcMethod::STATE_WRITE: {
      ArgRobotState a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      return Relay::state_write(a);
    }
    case RpcMethod::HAND_FAN_SET: {
      RpcArgs::ArgHandFanSet a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      return Relay::hand_fan_set(a);
    }

    // ── Platform IMU capture (FW 45, IDEA-20 P3a) ───────────────────
    // Both ALLOWED while Armed (owner, 2026-11-19); READ's frame gap is clamped
    // up to PlatformImu::BRIDGE_ARMED_MIN_GAP_10US while fault_mpc_active().
    // OK = the IMU_CMD frame is queued; the verdict is the Platform's IMU_REPLY.
    case RpcMethod::PLATFORM_IMU_CTRL: {
      RpcArgs::ArgPlatformImuCtrl a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      return Relay::platform_imu_ctrl(a);
    }
    case RpcMethod::PLATFORM_IMU_READ: {
      RpcArgs::ArgPlatformImuRead a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      return Relay::platform_imu_read(a, fault_mpc_active());
    }

    // ── Firmware version pull ──────────────────────────────────────
    // Synchronous: returns the bridge-LOCAL Get_Version cache (filled by the
    // cold-start version sweep, version_check.cpp) in the RPC response — NO CAN3
    // round-trip and NO PLATFORM_FRAME (unlike the relay reads). The Jetson
    // decodes the set-bit axes and runs validate_group; ZERO version semantics
    // here. version_fill_blob caps to RESULT_BUF_CAP defensively.
    case RpcMethod::GET_AXIS_VERSIONS:
      res_len = version_fill_blob(result, RESULT_BUF_CAP);
      return res_len ? RpcStatus::OK : RpcStatus::ERR_BAD_ARGS;

    // The Ball Butler twin (FW 20, ADDITIVE — an FW ≤ 19 board answers this id
    // with ERR_UNKNOWN_METHOD and the Jetson renders the two BB rows as
    // never-seen, which is the honest report). Same contract as above: a
    // bridge-LOCAL cache read, no CAN1 round-trip on the pull, zero version
    // semantics here.
    // FW 22 (additive): hand ODrive can.input_torque_scale readback — see
    // hand_torque_scale_rpc above. Always OK with a state byte; the verdict is
    // the host's (value == HAND_TOR_SCALE on a reply newer than its trigger).
    case RpcMethod::GET_HAND_TORQUE_SCALE:
      return hand_torque_scale_rpc(result, res_len);

    case RpcMethod::GET_BB_AXIS_VERSIONS:
      res_len = bb_version_fill_blob(result, RESULT_BUF_CAP);
      return res_len ? RpcStatus::OK : RpcStatus::ERR_BAD_ARGS;

    // (HAND_TRAJ_CMD 0x54 and HAND_SOURCE_SET 0x55 lived here until FW 21,
    // skill-stack R1. Both ids are HOLES now and deliberately have no case:
    // one arriving from a stale host falls through to the dispatcher's
    // ERR_UNKNOWN_METHOD default, which is exactly the loud answer a
    // second hand master deserves. Never renumber a surviving method into
    // either id.)

    // ── Platform firmware-over-CAN (2026-09-09, FW 19) ─────────────────────
    // ADDITIVE methods — no PROTOCOL_VERSION bump (the LegCmd/HandSensor
    // precedent). The Platform Teensy's USB port is damaged, so its
    // firmware arrives over CAN3 through the SAME typed relay as STATE_WRITE:
    // the host supplies only the semantic arguments and platform_relay lays out
    // the 0x6F0 frame (least-privilege — never a Jetson-supplied raw frame).
    // Each returns the synchronous queued-on-CAN3 ack; the Platform's own
    // per-op answer arrives on 0x6F1 and is uplinked verbatim as a
    // PLATFORM_FRAME for the host to correlate (on_jugglebot_rx).
    // fault_mpc_active() is passed IN so
    // platform_relay.cpp stays fault-machine-free for the native harness; the
    // relay refuses every op with ERR_REJECTED while the setpoint output is
    // armed, and PLATFORM_FW_DATA additionally refuses n outside 1..5.
    case RpcMethod::PLATFORM_FW_BEGIN: {
      ArgPlatformFwBegin a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      return Relay::platform_fw_begin(a, fault_mpc_active());
    }
    case RpcMethod::PLATFORM_FW_DATA: {
      ArgPlatformFwData a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      return Relay::platform_fw_data(a, fault_mpc_active());
    }
    case RpcMethod::PLATFORM_FW_VERIFY: {
      ArgPlatformFwVerify a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      return Relay::platform_fw_verify(a, fault_mpc_active());
    }
    case RpcMethod::PLATFORM_FW_COMMIT:
      return Relay::platform_fw_commit(fault_mpc_active());

    // ── Ball Butler firmware-over-CAN (2026-09-28, FW 21) ──────────────────
    // ADDITIVE methods. The Platform contract above, relayed on CAN1 to BB's
    // 0x7D6 (platform_relay.cpp); BB answers on 0x7D7, uplinked by on_bb_rx as a
    // PLATFORM_FRAME. The gate inputs are sampled here and passed in so the
    // relay TU stays bb_state-free for the native harness: BEGIN needs a fresh
    // heartbeat and BB in IDLE/ERROR, the rest only a heartbeat seen since boot
    // (a sector erase stalls BB's heartbeat — see platform_relay.h).
    case RpcMethod::BB_FW_BEGIN: {
      ArgPlatformFwBegin a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      return Relay::bb_fw_begin(a, bb_fw_gate());
    }
    case RpcMethod::BB_FW_DATA: {
      ArgPlatformFwData a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      return Relay::bb_fw_data(a, bb_fw_gate());
    }
    case RpcMethod::BB_FW_VERIFY: {
      ArgPlatformFwVerify a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      return Relay::bb_fw_verify(a, bb_fw_gate());
    }
    case RpcMethod::BB_FW_COMMIT:
      return Relay::bb_fw_commit(bb_fw_gate());
    case RpcMethod::BB_FW_INFO:
      return Relay::bb_fw_info(bb_fw_gate());

    // ── Ball Butler (CAN1) — typed commands ──────────────────────────────
    // Each gated on BB presence to prevent the un-ACKed-TX bus-off failure
    // mode (analogous to the cone-bus cone-absent gate). Bridge node
    // bb/calibrate translates ERR_BUS_DOWN to silent-success to preserve
    // can_node's homing semantics.
    case RpcMethod::BB_THROW: {
      ArgBbThrow a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      // Range-check BEFORE building the frame — refuses a malformed throw
      // before CAN1 sees a byte. Mirrors
      // ball_butler.py:98-105 ValueError raises.
      if (!BallButler::throw_args_valid(a.yaw_rad, a.pitch_rad, a.speed_mps))
        return RpcStatus::ERR_BAD_ARGS;
      // Aim/track (speed 0): BB routes it to requestTracking and ignores the
      // time, so the bridge stamps its own now (byte-identical to the FW ≤ 28
      // delay-0 aim) — the lead gate is for throws only.
      const uint64_t now_us = now_wall_us();
      if (a.speed_mps == 0.0f)
        return send_bb_frame(BallButler::encode_throw(
            a.yaw_rad, a.pitch_rad, 0.0f, now_us));
      // A throw carries its ABSOLUTE release instant (FW 29). Refuse — never
      // re-time — one that is gone, too close for BB, or past BB's 16-bit
      // epoch-ms window; nothing reaches CAN1 on a refusal. The lead rides
      // back in ResultBbThrow (on the refusals too) for the host's C1 log.
      int32_t lead_us = 0;   // a local: a packed member cannot bind to int32_t&
      const BallButler::ReleaseVerdict v =
          BallButler::check_release(a.release_wall_us, now_us, lead_us);
      JbUdp::RpcArgs::ResultBbThrow r{};
      r.lead_us = lead_us;
      memcpy(result, &r, sizeof(r)); res_len = sizeof(r);
      switch (v) {
        case BallButler::ReleaseVerdict::PAST:     return RpcStatus::ERR_RELEASE_PAST;
        case BallButler::ReleaseVerdict::TOO_SOON: return RpcStatus::ERR_RELEASE_TOO_SOON;
        case BallButler::ReleaseVerdict::TOO_FAR:  return RpcStatus::ERR_RELEASE_TOO_FAR;
        case BallButler::ReleaseVerdict::OK:       break;
      }
      return send_bb_frame(BallButler::encode_throw(
          a.yaw_rad, a.pitch_rad, a.speed_mps, a.release_wall_us));
    }
    case RpcMethod::BB_RELOAD:
      return send_bb_frame(BallButler::encode_reload());
    case RpcMethod::BB_RESET:
      return send_bb_frame(BallButler::encode_reset());
    case RpcMethod::BB_CALIBRATE_LOC:
      return send_bb_frame(BallButler::encode_calibrate_loc());
    case RpcMethod::BB_CANCEL:
      // FW 30, ADDITIVE (an FW <= 29 board answers ERR_UNKNOWN_METHOD via the
      // default below). Payloadless, presence-gated like BB_RESET: OK means the
      // frame reached CAN1, NOT that a throw was cancelled — BB's own verdict
      // (CANCEL OK / CANCEL_TOO_LATE / CANCEL_NOTHING_PENDING) comes back on
      // CMD_RESULT. 0x7D9 loses arbitration to a THROW_CMD queued beside it.
      return send_bb_frame(BallButler::encode_cancel());

    // ── Wave camera adapter (cone-role bus) — FW 33, ADDITIVE ─────────────
    // An FW <= 32 board answers 0x62 with ERR_UNKNOWN_METHOD via the default
    // below. The 8 arg bytes ARE the WaveCameraCanId::CMD (0x7E2) payload
    // (desired, cmd_seq, flags, reserved, session_id u32 LE — ArgWaveCmd is
    // packed little-endian, as is the CAN frame). Validated BEFORE gating (the
    // BB_THROW ordering): desired must be 0/1 and reserved must be 0, so a host
    // bug cannot put an undefined intent on the bus. Idempotent: a re-dispatch
    // resends the same cmd_seq, which the adapter treats as a keepalive.
    case RpcMethod::WAVE_CMD: {
      RpcArgs::ArgWaveCmd a; if (!take(args, arg_len, a)) return RpcStatus::ERR_BAD_ARGS;
      if (a.desired > 1u || a.reserved != 0u) return RpcStatus::ERR_BAD_ARGS;
      static_assert(sizeof(RpcArgs::ArgWaveCmd) == 8, "WAVE_CMD frame is exactly DLC 8");
      ODrive::CanFrame f;
      f.id = WaveCameraCanId::CMD;
      f.len = 8;
      memcpy(f.buf, &a, sizeof(a));
      return send_cone_frame(f);
    }

    case RpcMethod::TIME_OF_DAY_QUERY:
      // The Teensy is the CLIENT for this method; it should never receive it as
      // a server request. Reject defensively.
      return RpcStatus::ERR_UNKNOWN_METHOD;

    default:
      return RpcStatus::ERR_UNKNOWN_METHOD;
  }
}

static void on_request(uint16_t /*seq*/, const uint8_t* payload, uint16_t len) {
  uint16_t method, req_id, arg_len;
  const uint8_t* args;
  if (!parse_request(payload, len, &method, &req_id, &args, &arg_len)) return;

  uint8_t result[RESULT_BUF_CAP];
  uint16_t res_len = 0;
  s_cur_req_id = req_id;
  const uint16_t status = dispatch(method, args, arg_len, result, res_len);
  if (status == RPC_DEFERRED) return;   // answered later by rpc_service()

  uint8_t out[JbUdp::MAX_PAYLOAD];
  const uint16_t n = pack_response(method, req_id, status,
                                   res_len ? result : nullptr, res_len,
                                   out, sizeof(out));
  if (n) udp_send_rpc(JbUdp::MsgType::RPC_RESPONSE, out, n);
}

void rpc_server_init() {
  udp_on_rpc_request(on_request);
}

void rpc_service() {
  // Drain the deferred HAND_MOVE_TO replies the activate task posted. Called from
  // task_net (the 4 KB-stack task that already sends every other RPC_RESPONSE),
  // so the activate task never touches the socket. Bounded: the mailbox holds at
  // most HM_MAILBOX_CAP (4) replies.
  HandMoveReply r;
  while (hand_move_pop_reply(r)) {
    uint8_t out[RESP_HEAD + sizeof(JbUdp::RpcArgs::ResultHandMoveTo)];
    const uint16_t n = pack_response(JbUdp::RpcMethod::HAND_MOVE_TO, r.req_id, r.status,
                                     reinterpret_cast<const uint8_t*>(&r.result),
                                     sizeof(r.result), out, sizeof(out));
    if (n) udp_send_rpc(JbUdp::MsgType::RPC_RESPONSE, out, n);
  }
}

}  // namespace Rpc
}  // namespace CanBridge
