#pragma once
// =============================================================================
//  rpc.h — RPC envelope helpers + server dispatcher (RPC port, PORT_RPC)
// =============================================================================
//  RPC framing (JbUdp::RpcRequest / RpcResponse fixed heads + variable blob):
//    request  = [method u16][req_id u16][arg_len u16][pad u16][args...]
//    response = [method u16][req_id u16][status u16][res_len u16][result...]
//
//  The Teensy is the RPC SERVER for Jetson-initiated ODrive control (set state,
//  controller mode, gains, limits, clear errors, reboot, SDO). It is the RPC
//  CLIENT for exactly one method — TIME_OF_DAY_QUERY — the time-sync master's
//  wall-clock bootstrap/drift query (handled in time_sync_master).
//
//  Method arg layouts are a per-method sub-contract. They now live in the
//  single-source generator (config/generate_udp_protocol.py -> JbUdp::RpcArgs),
//  because the Jetson UDP bridge became the second consumer; this header pulls
//  them in via the `using` declarations below so rpc.cpp's dispatch is unchanged.
// =============================================================================

#include <cstdint>
#include <cstring>
#include "udp_protocol.h"

namespace CanBridge {
namespace Rpc {

// ── Envelope (de)serialisation ────────────────────────────────────────────────
constexpr uint16_t REQ_HEAD = JbUdp::RPC_REQUEST_SIZE;    // 8
constexpr uint16_t RESP_HEAD = JbUdp::RPC_RESPONSE_SIZE;  // 8

// Build a request payload into `out` (cap out_cap). Returns payload length or 0.
uint16_t pack_request(uint16_t method, uint16_t req_id,
                      const uint8_t* args, uint16_t arg_len,
                      uint8_t* out, uint16_t out_cap);

// Parse a request payload. Returns true + fills outs (args points into payload).
bool parse_request(const uint8_t* payload, uint16_t len,
                   uint16_t* method, uint16_t* req_id,
                   const uint8_t** args, uint16_t* arg_len);

uint16_t pack_response(uint16_t method, uint16_t req_id, uint16_t status,
                       const uint8_t* result, uint16_t res_len,
                       uint8_t* out, uint16_t out_cap);

bool parse_response(const uint8_t* payload, uint16_t len,
                    uint16_t* method, uint16_t* req_id, uint16_t* status,
                    const uint8_t** result, uint16_t* res_len);

// ── Per-method arg layouts ────────────────────────────────────────────────────
// HOISTED into the single-source generator (config/generate_udp_protocol.py):
// the packed structs now live in JbUdp::RpcArgs (config/generate_udp_protocol.py
// → udp_protocol.h), since the Jetson UDP bridge became the second consumer.
// We consume them here so rpc.cpp's dispatch is unchanged. The generated
// `static_assert(sizeof(...))`s guard size drift. Jetson-side consumer:
// controller/teensy_link/rpc_args.py; round-trip test: tests/teensy_link/test_rpc_args.py.
using JbUdp::RpcArgs::ArgAxisState;
using JbUdp::RpcArgs::ArgControllerMode;
using JbUdp::RpcArgs::ArgVelCurr;
using JbUdp::RpcArgs::ArgPosGain;
using JbUdp::RpcArgs::ArgVelGains;
using JbUdp::RpcArgs::ArgAbsPosition;
using JbUdp::RpcArgs::ArgAxisOnly;
using JbUdp::RpcArgs::ArgSdoRead;
using JbUdp::RpcArgs::ArgSdoWrite;
using JbUdp::RpcArgs::ResultTimeOfDay;
using JbUdp::RpcArgs::ArgBbThrow;
using JbUdp::RpcArgs::ArgRobotState;   // STATE_WRITE (Platform-Teensy relay)
using JbUdp::RpcArgs::ArgPlatformFwBegin;    // PLATFORM_FW_BEGIN  (FW-over-CAN relay, FW 19)
using JbUdp::RpcArgs::ArgPlatformFwData;     // PLATFORM_FW_DATA   (FW-over-CAN relay, FW 19)
using JbUdp::RpcArgs::ArgPlatformFwVerify;   // PLATFORM_FW_VERIFY (FW-over-CAN relay, FW 19)
using JbUdp::RpcArgs::ArgHandMoveTo;         // HAND_MOVE_TO (FW 26, deferred reply)

using JbUdp::RpcArgs::AXIS_ALL;   // broadcast to all axes (CLEAR_ERRORS/REBOOT)

// Gate-basis policy: which operator RPCs gate on the bus-TRANSMITTABLE signal
// (live ESR1.SYNCH, jugglebot_bus_transmittable()) instead of the default heartbeat-
// staleness gate (jugglebot_commands_allowed()). CLEAR_ERRORS and REBOOT_ODRIVES are
// non-motion recovery one-shots that MUST reach the ODrives on a just-repowered /
// motor-cycled bus that is electrically alive but has not heartbeated yet (the
// 2026-06-27 deadlock); every other op keeps the staleness gate (a stale bus means a
// dropped setpoint/config, which SHOULD be withheld). Pure + header-inline so the
// native harness pins the policy directly — a future edit that drops a method from
// this set (re-gating clear/reboot back onto staleness) fails the test. rpc.cpp's
// single gate chokepoint (gate_allows) routes on this predicate.
inline bool method_gates_on_bus_transmittable(uint16_t method) {
  return method == JbUdp::RpcMethod::CLEAR_ERRORS ||
         method == JbUdp::RpcMethod::REBOOT_ODRIVES;
}

// Register the server dispatcher with udp_link (call during setup).
void rpc_server_init();

// Net-task service hook (call from task_net after udp_link_service): sends the
// deferred HAND_MOVE_TO replies (FW 26) the activate task posted.
void rpc_service();

// FW 22 hand torque-scale readback cache (GET_HAND_TORQUE_SCALE). record: the
// CAN3 TxSdo decode seam, for a reply whose endpoint id is the qualified
// can.input_torque_scale. reset: native test isolation.
// ── REBOOT_BRIDGE (FW 58, FEAT-81) ──
// The refusal predicate (a RebootRefuse bitset; axis_mask = the drives behind
// DRIVE_NOT_IDLE). See rpc.cpp for the owner's three drive classes.
uint8_t  reboot_bridge_refusals(uint8_t& axis_mask);
// True from an accepted REBOOT_BRIDGE until the reset (or a fire-time abandon):
// every other RPC is refused and the Jetson heartbeat cannot arm.
bool     rpc_reboot_pending();
// task_net, after udp_link_service(): fires the latched reset when due.
void     rpc_reboot_service(uint64_t now);
// Fire-time abandons since boot (and the last one's RebootRefuse bits), console only.
uint32_t rpc_reboot_abandoned(uint8_t* last_mask);
// The CPU reset itself: SCB_AIRCR = 0x05FA0004 (SYSRESETREQ), never
// _reboot_Teensyduino_() (that enters the HalfKay bootloader and waits for a
// flash). Defined in Teensy_code_canbridge.ino; a native test supplies a stub.
void     bridge_cpu_reset();

void hand_torque_scale_record(uint32_t value, uint64_t mono_us);
void hand_torque_scale_reset();

}  // namespace Rpc
}  // namespace CanBridge
