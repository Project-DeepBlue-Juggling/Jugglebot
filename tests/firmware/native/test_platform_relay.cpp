// =============================================================================
//  test_platform_relay.cpp — compiled test of the REAL Platform-Teensy relay seam
// =============================================================================
//  Drives the actual compiled platform_relay.cpp (it #includes the .cpp) against
//  the recording fake HAL, asserting the safety-relevant BEHAVIOURS of the
//  Platform-Teensy relay write seam:
//
//    * tilt_read() / state_read() emit the right CAN3 TRIGGER frame on the right
//      arbitration id (0x7DE / 0x6E0) and dlc — so a Platform-Teensy reply is
//      actually solicited;
//    * state_write() byte-for-byte re-encodes the 0x6E0 RobotState frame exactly
//      as Teensy_code_platform.ino decodeStateCANMessage unpacks it (flags + int16 pose) —
//      so the can-bridge, as the SOLE writer, cannot corrupt the persisted state;
//    * every relay send is GATED on jugglebot_commands_allowed() (the never-
//      command-a-dead-bus fail-fast: ERR_BUS_DOWN, and NOTHING put on CAN3);
//    * is_platform_reply_id() classifies the two reply ids and nothing else (the
//      CAN3 RX ring filter that routes replies to the verbatim uplink);
//    * the generated hand_axis6_permitted() allow-table permits exactly the hand
//      ODrive ops the plan locks and rejects the rest (the compiled predicate the
//      rpc.cpp axis-6 gate consumes).
//
//  SCOPE: validates DECISION LOGIC, not FreeRTOS/ISR concurrency or 500 Hz
//  timing (the SPSC relay ring + the on-wire SRX_DIS reply-correlation assumption
//  remain on-hardware-replay/bench gaps). See README.md.
// =============================================================================

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

#include <cstdint>
#include <cstring>
#include <cmath>                 // NAN / INFINITY (state_write float validation)
#include <vector>                // recorded CAN1 frames (BB firmware-over-CAN)
#include <thread>                // IMU ring: one producer, one consumer (SPSC stress)

#include "udp_protocol.h"
#include "protocol_config.h"
#include "odrive_protocol.h"
#include "can_buses.h"
#include "rpc.h"                 // method_gates_on_bus_transmittable (reboot-latch gate policy)
#include "fake_hal.h"

#include "platform_relay.cpp"   // the unit under test

using namespace CanBridge;

// ── Recording CAN1 (Ball Butler) TX — overrides fake_hal's WEAK inert default ─
//  The BB firmware-over-CAN ops (FW 21) send on CAN1 through can_bb_tx; record
//  them here so a case can assert id/dlc/bytes and that nothing leaked onto CAN3.
namespace CanBridge {
static std::vector<ODrive::CanFrame> g_bb_tx;
TxResult can_bb_tx(const ODrive::CanFrame& f, uint8_t) {
  g_bb_tx.push_back(f);
  return TxResult::MAILBOX;
}
}  // namespace CanBridge

static Relay::BbFwGate bb_gate(bool seen, bool fresh, uint8_t state) {
  Relay::BbFwGate g; g.seen = seen; g.fresh = fresh; g.state = state; return g;
}
static uint32_t le_u32(const uint8_t* b) {
  return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

// Decode a recorded little-endian int16 from a frame buffer (pose field check).
static int16_t le_i16(const uint8_t* b) {
  return (int16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
}

TEST_CASE("relay reads emit the right CAN3 trigger frame") {
  fake_reset();
  fake_set_commands_allowed(true);

  CHECK(Relay::tilt_read() == JbUdp::RpcStatus::OK);
  REQUIRE(fake_sent_count() == 1);
  CHECK(fake_sent_at(0).id == PlatformCanId::TILT_READING);   // 0x7DE
  CHECK(fake_sent_at(0).len == 1);                            // dlc 1 (≠ the dlc-8 reply)

  fake_clear_sent();
  CHECK(Relay::state_read() == JbUdp::RpcStatus::OK);
  REQUIRE(fake_sent_count() == 1);
  CHECK(fake_sent_at(0).id == PlatformCanId::STATE_UPDATE);   // 0x6E0
  CHECK(fake_sent_at(0).len == 1);
  CHECK(fake_sent_at(0).buf[0] == 0x01);                      // request discriminator
}

TEST_CASE("state_write re-encodes the 0x6E0 RobotState frame (createStateCANMessage parity)") {
  fake_reset();
  fake_set_commands_allowed(true);

  JbUdp::RpcArgs::ArgRobotState s{};
  s.is_homed = 1;
  s.levelling_complete = 0;
  s.pose_offset_tiltX = 0.012f;    // 0.1 mrad counts → 120
  s.pose_offset_tiltY = -0.034f;   // 0.1 mrad counts → -340
  CHECK(Relay::state_write(s) == JbUdp::RpcStatus::OK);

  REQUIRE(fake_sent_count() == 1);
  const SentFrame& f = fake_sent_at(0);
  CHECK(f.id == PlatformCanId::STATE_UPDATE);
  CHECK(f.len == 8);
  CHECK(f.buf[0] == 0x01);          // flags: bit0 is_homed=1, bit1 levelling=0
  CHECK(le_i16(&f.buf[1]) == 120);   // tilt X, 0.1 mrad counts
  CHECK(le_i16(&f.buf[3]) == -340);  // tilt Y, 0.1 mrad counts
  CHECK(f.buf[5] == 0);
  CHECK(f.buf[6] == 0);
  CHECK(f.buf[7] == 0);

  // The flags byte ORs both bits when both are set.
  fake_clear_sent();
  s.is_homed = 1; s.levelling_complete = 1;
  s.pose_offset_tiltX = 0.0f; s.pose_offset_tiltY = 0.0f;
  CHECK(Relay::state_write(s) == JbUdp::RpcStatus::OK);
  REQUIRE(fake_sent_count() == 1);
  CHECK(fake_sent_at(0).buf[0] == 0x03);   // bit0 | bit1
}

TEST_CASE("state_write rejects a non-finite pose offset (ERR_BAD_ARGS, nothing sent)") {
  // A NaN/Inf pose offset makes the conversion to int16 counts UNDEFINED, and the corrupt
  // value would be PERSISTED on the Platform Teensy across reboots. Reject before the cast.
  fake_reset();
  fake_set_commands_allowed(true);

  JbUdp::RpcArgs::ArgRobotState s{};
  s.is_homed = 1;
  s.pose_offset_tiltX = NAN;   s.pose_offset_tiltY = 0.0f;
  CHECK(Relay::state_write(s) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(fake_sent_count() == 0);          // rejected before any CAN3 frame

  s.pose_offset_tiltX = 0.0f;  s.pose_offset_tiltY = INFINITY;
  CHECK(Relay::state_write(s) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(fake_sent_count() == 0);

  s.pose_offset_tiltX = -INFINITY;  s.pose_offset_tiltY = NAN;
  CHECK(Relay::state_write(s) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(fake_sent_count() == 0);

  // A finite pose still encodes + sends (the guard is non-finite ONLY).
  s.pose_offset_tiltX = 0.012f;  s.pose_offset_tiltY = -0.034f;
  CHECK(Relay::state_write(s) == JbUdp::RpcStatus::OK);
  REQUIRE(fake_sent_count() == 1);
  CHECK(le_i16(&fake_sent_at(0).buf[1]) == 120);
  CHECK(le_i16(&fake_sent_at(0).buf[3]) == -340);
}

TEST_CASE("state_write rounds the offset to 0.1 mrad counts, symmetric about zero (BUG-7)") {
  // The 2026-07-27 Sitting's offset. A truncating cast to whole mrad persisted
  // 14 and 2; rounded counts keep it to 0.05 mrad and do not bias toward level.
  fake_reset();
  fake_set_commands_allowed(true);

  JbUdp::RpcArgs::ArgRobotState s{};
  s.pose_offset_tiltX = 0.014455f;   // 144.55 counts → 145
  s.pose_offset_tiltY = 0.00207f;    // 20.7 counts → 21
  CHECK(Relay::state_write(s) == JbUdp::RpcStatus::OK);
  REQUIRE(fake_sent_count() == 1);
  CHECK(le_i16(&fake_sent_at(0).buf[1]) == 145);
  CHECK(le_i16(&fake_sent_at(0).buf[3]) == 21);

  fake_clear_sent();
  s.pose_offset_tiltX = -0.014455f;
  s.pose_offset_tiltY = -0.00207f;
  CHECK(Relay::state_write(s) == JbUdp::RpcStatus::OK);
  REQUIRE(fake_sent_count() == 1);
  CHECK(le_i16(&fake_sent_at(0).buf[1]) == -145);
  CHECK(le_i16(&fake_sent_at(0).buf[3]) == -21);
}

TEST_CASE("state_write refuses a finite offset past the int16 count span (BUG-7)") {
  fake_reset();
  fake_set_commands_allowed(true);

  JbUdp::RpcArgs::ArgRobotState s{};
  s.pose_offset_tiltX = 3.3f;   s.pose_offset_tiltY = 0.0f;
  CHECK(Relay::state_write(s) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  s.pose_offset_tiltX = 0.0f;   s.pose_offset_tiltY = -3.3f;
  CHECK(Relay::state_write(s) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(fake_sent_count() == 0);

  s.pose_offset_tiltX = 3.2f;   s.pose_offset_tiltY = -3.2f;   // inside the span
  CHECK(Relay::state_write(s) == JbUdp::RpcStatus::OK);
  REQUIRE(fake_sent_count() == 1);
  CHECK(le_i16(&fake_sent_at(0).buf[1]) == 32000);
  CHECK(le_i16(&fake_sent_at(0).buf[3]) == -32000);

  // The exact edge, in single precision: 3.2768f * 10000.f is exactly 32768.0f,
  // the first value whose int16 cast would wrap to -32768. 3.2767f is exactly 32767.0f.
  fake_clear_sent();
  s.pose_offset_tiltX = 3.2768f;   s.pose_offset_tiltY = 0.0f;
  CHECK(Relay::state_write(s) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  s.pose_offset_tiltX = -3.2768f;  s.pose_offset_tiltY = 0.0f;
  CHECK(Relay::state_write(s) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  s.pose_offset_tiltX = 0.0f;      s.pose_offset_tiltY = 3.2768f;
  CHECK(Relay::state_write(s) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(fake_sent_count() == 0);

  s.pose_offset_tiltX = 3.2767f;   s.pose_offset_tiltY = -3.2767f;
  CHECK(Relay::state_write(s) == JbUdp::RpcStatus::OK);
  REQUIRE(fake_sent_count() == 1);
  CHECK(le_i16(&fake_sent_at(0).buf[1]) == 32767);
  CHECK(le_i16(&fake_sent_at(0).buf[3]) == -32767);
}

TEST_CASE("relay sends fail-fast when CAN3 is down (never command a dead bus)") {
  fake_reset();
  fake_set_commands_allowed(false);

  CHECK(Relay::tilt_read()  == JbUdp::RpcStatus::ERR_BUS_DOWN);
  CHECK(Relay::state_read() == JbUdp::RpcStatus::ERR_BUS_DOWN);
  JbUdp::RpcArgs::ArgRobotState s{};
  s.is_homed = 1;
  CHECK(Relay::state_write(s) == JbUdp::RpcStatus::ERR_BUS_DOWN);

  // Crucially: nothing reached CAN3 (the bus-down fail-fast is BEFORE the send).
  CHECK(fake_sent_count() == 0);
}

TEST_CASE("hand_fan_set encodes the HAND_FAN_CMD frame the Platform's hand_fan.h decodes") {
  fake_reset();
  fake_set_commands_allowed(true);

  JbUdp::RpcArgs::ArgHandFanSet a{};
  a.mode = 1;
  a.on_above_c = 30.0f;
  a.off_below_c = 28.5f;
  CHECK(Relay::hand_fan_set(a) == JbUdp::RpcStatus::OK);

  REQUIRE(fake_sent_count() == 1);
  const SentFrame& f = fake_sent_at(0);
  CHECK(f.id == PlatformCanId::HAND_FAN_CMD);
  CHECK(f.len == 8);
  // The same bytes tests/firmware/native/test_platform_hand_fan.cpp feeds the Platform.
  const uint8_t expected[8] = {1, 0xB8, 0x0B, 0x22, 0x0B, 0, 0, 0};
  for (int i = 0; i < 8; ++i) CHECK(f.buf[i] == expected[i]);
}

TEST_CASE("hand_fan_set refuses bad arguments before anything reaches CAN") {
  fake_reset();
  fake_set_commands_allowed(true);

  const auto refused = [](uint8_t mode, float on_c, float off_c) {
    JbUdp::RpcArgs::ArgHandFanSet a{};
    a.mode = mode;
    a.on_above_c = on_c;
    a.off_below_c = off_c;
    return Relay::hand_fan_set(a) == JbUdp::RpcStatus::ERR_BAD_ARGS;
  };
  CHECK(refused(3, 35.0f, 34.0f));          // unknown mode
  CHECK(refused(0, NAN, 34.0f));
  CHECK(refused(0, 35.0f, NAN));
  CHECK(refused(0, INFINITY, 34.0f));
  CHECK(refused(0, 35.0f, -INFINITY));
  CHECK(refused(0, 34.0f, 34.0f));          // no gap
  CHECK(refused(0, 33.0f, 34.0f));          // inverted
  CHECK(refused(0, 60.5f, 34.0f));          // above TeensyOp::HAND_FAN_THRESHOLD_MAX_C
  CHECK(refused(0, 35.0f, 4.5f));           // below TeensyOp::HAND_FAN_THRESHOLD_MIN_C
  CHECK(fake_sent_count() == 0);
}

TEST_CASE("hand_fan_set fails fast on a dead bus") {
  fake_reset();
  fake_set_commands_allowed(false);
  JbUdp::RpcArgs::ArgHandFanSet a{};
  a.on_above_c = 35.0f;
  a.off_below_c = 34.0f;
  CHECK(Relay::hand_fan_set(a) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  CHECK(fake_sent_count() == 0);
}

TEST_CASE("is_platform_reply_id classifies exactly the six relay reply ids") {
  CHECK(is_platform_reply_id(PlatformCanId::STATE_UPDATE));   // 0x6E0
  CHECK(is_platform_reply_id(PlatformCanId::TILT_READING));   // 0x7DE
  CHECK(is_platform_reply_id(PlatformCanId::HAND_FAN_STATUS));  // 0x6E2
  CHECK(is_platform_reply_id(PlatformCanId::FW_UPDATE_REPLY));  // 0x6F1
  CHECK(is_platform_reply_id(PlatformCanId::IMU_REPLY));        // 0x6E4 (FW 45)
  CHECK(is_platform_reply_id(PlatformCanId::IMU_STATUS));       // 0x6E5 (FW 45)
  CHECK_FALSE(is_platform_reply_id(PlatformCanId::IMU_DATA));   // 0x6E6 has its own ring
  CHECK_FALSE(is_platform_reply_id(PlatformCanId::IMU_CMD));    // the bridge's own TX
  CHECK_FALSE(is_platform_reply_id(PlatformCanId::IMU_LIVE_ACCEL));  // reserved, never uplinked
  CHECK_FALSE(is_platform_reply_id(PlatformCanId::IMU_LIVE_GYRO));
  CHECK_FALSE(is_platform_reply_id(PlatformCanId::HAND_FAN_CMD));  // the bridge's own TX
  CHECK_FALSE(is_platform_reply_id(0x6D0u));  // the RETIRED hand-traj id (skill-stack R1) — never a reply, never reused
  CHECK_FALSE(is_platform_reply_id(ODrive::arb_id(0, ODriveCmd::heartbeat_message)));  // a leg frame
  CHECK_FALSE(is_platform_reply_id(0x000u));
}

TEST_CASE("bus_partner_present pins the TX presence-gate window semantics") {
  // The can_*_send() gate (2026-07-05 marginal-CAN3 fix): TX is allowed only when
  // some partner frame arrived within BUS_PARTNER_STALENESS_US. Pin the window
  // value and the boundary/never-seen semantics so a config drift or an off-by-one
  // in the predicate fails loudly here rather than as silent bus-off pollution.
  constexpr uint64_t W = CanBridge::BUS_PARTNER_STALENESS_US;
  CHECK(W == 5000000u);                                    // 5.0 s contract window
  CHECK_FALSE(CanBridge::bus_partner_present(0, 0));       // never seen ⇒ absent (boot)
  CHECK_FALSE(CanBridge::bus_partner_present(0, 10 * W));  // never seen stays absent
  CHECK(CanBridge::bus_partner_present(1000, 1000));       // same-instant frame ⇒ present
  CHECK(CanBridge::bus_partner_present(1000, 1000 + W));   // exactly at window ⇒ present
  CHECK_FALSE(CanBridge::bus_partner_present(1000, 1001 + W));  // one past ⇒ absent
}

TEST_CASE("classify_bus_health pins the health_of truth table (bus-off wiring 2026-07-05)") {
  // health_of() = classify_bus_health(last_rx, now, flt_live): RX staleness plus
  // the LIVE fault-confinement state (0 active / 1 passive / 2 bus-off). Pin the
  // severity ordering and boundaries — WARN/BUS_OFF refuse motion commands
  // (jugglebot_commands_allowed + the homing/activate/deactivate gates), so a
  // drift here silently changes when the robot refuses to move.
  using CanBridge::classify_bus_health;
  constexpr uint64_t T = CanBridge::CAN_AXIS_SILENCE_TIMEOUT_US;
  CHECK(T == 2000000u);   // 2.0 s staleness contract (can_node _HEARTBEAT_TIMEOUT_S parity)

  // Never seen a frame ⇒ UNKNOWN, whatever the registers say (bring-up allows
  // commands; the TX presence gate independently refuses sends on such a bus).
  CHECK(classify_bus_health(0, 0, 0) == JbUdp::BusHealth::UNKNOWN);
  CHECK(classify_bus_health(0, 10 * T, 2) == JbUdp::BusHealth::UNKNOWN);

  // Live confinement, RX fresh: active ⇒ OK, passive ⇒ WARN, bus-off ⇒ BUS_OFF.
  CHECK(classify_bus_health(1000, 1000, 0) == JbUdp::BusHealth::OK);
  CHECK(classify_bus_health(1000, 1000, 1) == JbUdp::BusHealth::WARN);
  CHECK(classify_bus_health(1000, 1000, 2) == JbUdp::BusHealth::BUS_OFF);
  CHECK(classify_bus_health(1000, 1000, 3) == JbUdp::BusHealth::BUS_OFF);  // clamped ≥2

  // Staleness boundary (active confinement): exactly at the window ⇒ still OK
  // (strict >, matching the pre-wiring health_of), one past ⇒ WARN.
  CHECK(classify_bus_health(1000, 1000 + T, 0) == JbUdp::BusHealth::OK);
  CHECK(classify_bus_health(1000, 1001 + T, 0) == JbUdp::BusHealth::WARN);

  // Bus-off outranks staleness (a bus-off controller stops receiving, so the two
  // co-occur; report the cause, not the symptom).
  CHECK(classify_bus_health(1000, 1001 + T, 2) == JbUdp::BusHealth::BUS_OFF);
  // Passive + stale still WARN (both terms agree).
  CHECK(classify_bus_health(1000, 1001 + T, 1) == JbUdp::BusHealth::WARN);
}

TEST_CASE("classify_command_gate keys on SUSTAINED confinement, health stays instantaneous") {
  // The 2026-07-29 CAN3 flap fix. classify_bus_health REPORTS instantaneous
  // confinement (the uplink must keep telling the truth); classify_command_gate
  // ACTS only once error-passive has PERSISTED >= CAN_PASSIVE_SUSTAIN_US. Root
  // cause: error-passive is transient by construction (TEC decays -1 per clean
  // TX), so gating every CAN3 command on an instantaneous reading created
  // positive feedback — refusing TX removes the 0x7DD traffic that IS the decay
  // pump — and amplified a low-rate wire-error source into a 42.4%-duty outage
  // across every consumer of the predicate. See can_buses.h.
  //
  // The classifier takes flt_sustained as an INPUT: the dwell timing itself is
  // maintained in service_bus() from the 1 kHz ESR1 read (can_buses.cpp) and is
  // not reachable from the native harness. What is pinned here is the truth
  // table the gate applies to it.
  using CanBridge::classify_bus_health;
  using CanBridge::classify_command_gate;
  constexpr uint64_t T = CanBridge::CAN_AXIS_SILENCE_TIMEOUT_US;
  CHECK(CanBridge::CAN_PASSIVE_SUSTAIN_US == 1000000u);   // 1.0 s dwell contract
  CHECK(CanBridge::CAN_PASSIVE_SUSTAIN_US < T);           // never slower than staleness

  // Never seen a frame ⇒ UNKNOWN, whatever the registers say (bring-up allows
  // commands; the TX presence gate independently refuses sends on such a bus).
  CHECK(classify_command_gate(0, 0, 0, 0) == JbUdp::BusHealth::UNKNOWN);
  CHECK(classify_command_gate(0, 10 * T, 2, 1) == JbUdp::BusHealth::UNKNOWN);

  // Active confinement, RX fresh ⇒ OK regardless of the (meaningless) sustain bit.
  CHECK(classify_command_gate(1000, 1000, 0, 0) == JbUdp::BusHealth::OK);
  CHECK(classify_command_gate(1000, 1000, 0, 1) == JbUdp::BusHealth::OK);

  // THE FIX: passive but NOT yet sustained ⇒ commands still ALLOWED (OK), where
  // classify_bus_health reports WARN for the very same registers.
  CHECK(classify_command_gate(1000, 1000, 1, 0) == JbUdp::BusHealth::OK);
  CHECK(classify_bus_health(1000, 1000, 1) == JbUdp::BusHealth::WARN);

  // Passive AND sustained ⇒ refuse. A genuinely stuck bus still gates.
  CHECK(classify_command_gate(1000, 1000, 1, 1) == JbUdp::BusHealth::WARN);

  // Bus-off refuses INSTANTLY — exempt from the dwell requirement in both
  // directions (it is not a counter excursion; TX is physically impossible).
  CHECK(classify_command_gate(1000, 1000, 2, 0) == JbUdp::BusHealth::BUS_OFF);
  CHECK(classify_command_gate(1000, 1000, 2, 1) == JbUdp::BusHealth::BUS_OFF);
  CHECK(classify_command_gate(1000, 1000, 3, 0) == JbUdp::BusHealth::BUS_OFF);  // clamped >=2

  // RX staleness is unchanged and still instantaneous (it is sustained by
  // definition — 2 s of silence is already a dwell).
  CHECK(classify_command_gate(1000, 1000 + T, 0, 0) == JbUdp::BusHealth::OK);       // boundary: strict >
  CHECK(classify_command_gate(1000, 1001 + T, 0, 0) == JbUdp::BusHealth::WARN);
  // ...and it refuses even when confinement is clean and unsustained.
  CHECK(classify_command_gate(1000, 1001 + T, 1, 0) == JbUdp::BusHealth::WARN);
  // Bus-off still outranks staleness (report the cause, not the symptom).
  CHECK(classify_command_gate(1000, 1001 + T, 2, 0) == JbUdp::BusHealth::BUS_OFF);

  // classify_bus_health is BYTE-UNCHANGED by this work: it has no sustain input
  // and no gate state can alter its verdict. Pinned explicitly so a future
  // session cannot "simplify" the two classifiers back into one — that merge is
  // exactly what would hide the flap from the uplink and from /link_status,
  // which is the observability the fix depends on keeping.
  for (uint8_t flt = 0; flt <= 3; ++flt) {
    const uint8_t reported = classify_bus_health(1000, 1000, flt);
    // The gate may DIFFER from the report only in the passive-unsustained cell.
    const uint8_t gated_unsust = classify_command_gate(1000, 1000, flt, 0);
    const uint8_t gated_sust   = classify_command_gate(1000, 1000, flt, 1);
    if (flt == 1) {
      CHECK(reported == JbUdp::BusHealth::WARN);
      CHECK(gated_unsust == JbUdp::BusHealth::OK);     // the whole point
      CHECK(gated_sust == JbUdp::BusHealth::WARN);
    } else {
      CHECK(gated_unsust == reported);                 // identical everywhere else
      CHECK(gated_sust == reported);
    }
  }
}

TEST_CASE("hand axis-6 allow-table permits exactly the locked hand ODrive ops") {
  using namespace JbUdp;
  // Permit (the hand homing + command surface).
  CHECK(hand_axis6_permitted(RpcMethod::SET_AXIS_STATE));
  CHECK(hand_axis6_permitted(RpcMethod::SET_CONTROLLER_MODE));
  CHECK(hand_axis6_permitted(RpcMethod::SET_POS_GAIN));
  CHECK(hand_axis6_permitted(RpcMethod::SET_VEL_GAINS));
  CHECK(hand_axis6_permitted(RpcMethod::SET_VEL_CURR_LIMITS));
  CHECK(hand_axis6_permitted(RpcMethod::CLEAR_ERRORS));
  CHECK(hand_axis6_permitted(RpcMethod::REBOOT_ODRIVES));
  CHECK(hand_axis6_permitted(RpcMethod::HOME));
  CHECK(hand_axis6_permitted(RpcMethod::SET_ABSOLUTE_POSITION));
  // Reject (leg-specific cold-start moves + absolute-encoder search + non-axis ops).
  CHECK_FALSE(hand_axis6_permitted(RpcMethod::ENCODER_SEARCH));
  CHECK_FALSE(hand_axis6_permitted(RpcMethod::ACTIVATE));
  CHECK_FALSE(hand_axis6_permitted(RpcMethod::DEACTIVATE));
  CHECK_FALSE(hand_axis6_permitted(RpcMethod::SDO_READ));
  CHECK_FALSE(hand_axis6_permitted(RpcMethod::SDO_WRITE));
  CHECK_FALSE(hand_axis6_permitted(RpcMethod::NOP));
}

TEST_CASE("gate policy: only CLEAR_ERRORS/REBOOT gate on bus-transmittable (SYNCH)") {
  using namespace JbUdp;
  using CanBridge::Rpc::method_gates_on_bus_transmittable;
  // The two operator recovery one-shots gate on the LIVE bus-transmittable (SYNCH)
  // signal so a recovery clear reaches a just-repowered bus (the 2026-06-27 deadlock).
  CHECK(method_gates_on_bus_transmittable(RpcMethod::CLEAR_ERRORS));
  CHECK(method_gates_on_bus_transmittable(RpcMethod::REBOOT_ODRIVES));
  // Every other op keeps the heartbeat-staleness gate (jugglebot_commands_allowed):
  // a stale bus SHOULD withhold a setpoint/config. A future edit that drops a method
  // from the bus-transmittable set (re-gating clear/reboot onto staleness) fails here.
  CHECK_FALSE(method_gates_on_bus_transmittable(RpcMethod::SET_AXIS_STATE));
  CHECK_FALSE(method_gates_on_bus_transmittable(RpcMethod::SET_CONTROLLER_MODE));
  CHECK_FALSE(method_gates_on_bus_transmittable(RpcMethod::SET_POS_GAIN));
  CHECK_FALSE(method_gates_on_bus_transmittable(RpcMethod::SET_VEL_GAINS));
  CHECK_FALSE(method_gates_on_bus_transmittable(RpcMethod::SET_VEL_CURR_LIMITS));
  CHECK_FALSE(method_gates_on_bus_transmittable(RpcMethod::SET_ABSOLUTE_POSITION));
  CHECK_FALSE(method_gates_on_bus_transmittable(RpcMethod::HOME));
  CHECK_FALSE(method_gates_on_bus_transmittable(RpcMethod::ACTIVATE));
  CHECK_FALSE(method_gates_on_bus_transmittable(RpcMethod::DEACTIVATE));
}

// ── Ball Butler firmware-over-CAN (FW 21) ─────────────────────────────────────

TEST_CASE("bb_fw ops emit the Platform frame layout on BB's CAN1 id, never on CAN3") {
  fake_reset(); g_bb_tx.clear();
  const Relay::BbFwGate ok = bb_gate(true, true, BallButlerState::IDLE);

  JbUdp::RpcArgs::ArgPlatformFwBegin b{}; b.image_len = 0x0001E2F4;
  CHECK(Relay::bb_fw_begin(b, ok) == JbUdp::RpcStatus::OK);
  JbUdp::RpcArgs::ArgPlatformFwData d{}; d.seq = 0x1234; d.n = 3;
  d.payload[0] = 0xAA; d.payload[1] = 0xBB; d.payload[2] = 0xCC; d.payload[3] = 0xDD;
  CHECK(Relay::bb_fw_data(d, ok) == JbUdp::RpcStatus::OK);
  JbUdp::RpcArgs::ArgPlatformFwVerify v{}; v.crc32 = 0xADBD39DB;
  CHECK(Relay::bb_fw_verify(v, ok) == JbUdp::RpcStatus::OK);
  CHECK(Relay::bb_fw_commit(ok) == JbUdp::RpcStatus::OK);
  CHECK(Relay::bb_fw_info(ok) == JbUdp::RpcStatus::OK);

  CHECK(fake_sent_count() == 0);                 // nothing on CAN3
  REQUIRE(g_bb_tx.size() == 5);
  for (const auto& f : g_bb_tx) CHECK(f.id == BallButlerCanId::FW_UPDATE_CMD);

  CHECK(g_bb_tx[0].len == 8);                    // BEGIN [0x01][len u32][0,0,0]
  CHECK(g_bb_tx[0].buf[0] == 0x01);
  CHECK(le_u32(&g_bb_tx[0].buf[1]) == 0x0001E2F4u);
  CHECK(g_bb_tx[0].buf[5] == 0); CHECK(g_bb_tx[0].buf[7] == 0);

  CHECK(g_bb_tx[1].len == 3 + 3);                // DATA dlc 3+n, [0x02][seq u16][payload)
  CHECK(g_bb_tx[1].buf[0] == 0x02);
  CHECK(g_bb_tx[1].buf[1] == 0x34); CHECK(g_bb_tx[1].buf[2] == 0x12);
  CHECK(g_bb_tx[1].buf[3] == 0xAA); CHECK(g_bb_tx[1].buf[5] == 0xCC);

  CHECK(g_bb_tx[2].buf[0] == 0x03);              // VERIFY [0x03][crc32]
  CHECK(le_u32(&g_bb_tx[2].buf[1]) == 0xADBD39DBu);
  CHECK(g_bb_tx[3].buf[0] == 0x04); CHECK(g_bb_tx[3].len == 8);   // COMMIT
  CHECK(g_bb_tx[4].buf[0] == 0x05); CHECK(g_bb_tx[4].len == 8);   // INFO (BB only)
  for (uint8_t i = 1; i < 8; ++i) CHECK(g_bb_tx[4].buf[i] == 0);
}

TEST_CASE("bb_fw_begin needs a FRESH heartbeat and BB in IDLE or ERROR") {
  fake_reset(); g_bb_tx.clear();
  JbUdp::RpcArgs::ArgPlatformFwBegin b{}; b.image_len = 100;
  CHECK(Relay::bb_fw_begin(b, bb_gate(false, false, BallButlerState::IDLE)) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  CHECK(Relay::bb_fw_begin(b, bb_gate(true,  false, BallButlerState::IDLE)) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  const uint8_t busy[] = { BallButlerState::BOOT, BallButlerState::TRACKING, BallButlerState::THROWING,
                           BallButlerState::RELOADING, BallButlerState::CALIBRATING,
                           BallButlerState::CHECKING_BALL };
  for (uint8_t st : busy)
    CHECK(Relay::bb_fw_begin(b, bb_gate(true, true, st)) == JbUdp::RpcStatus::ERR_REJECTED);
  CHECK(g_bb_tx.empty());                        // every refusal is BEFORE the send
  CHECK(Relay::bb_fw_begin(b, bb_gate(true, true, BallButlerState::IDLE))  == JbUdp::RpcStatus::OK);
  CHECK(Relay::bb_fw_begin(b, bb_gate(true, true, BallButlerState::ERROR)) == JbUdp::RpcStatus::OK);
  CHECK(g_bb_tx.size() == 2);
}

TEST_CASE("in-session bb_fw ops ride a stale heartbeat (sector-erase stall) but not a never-seen BB") {
  fake_reset(); g_bb_tx.clear();
  const Relay::BbFwGate stale = bb_gate(true, false, BallButlerState::IDLE);
  const Relay::BbFwGate absent = bb_gate(false, false, BallButlerState::BOOT);
  JbUdp::RpcArgs::ArgPlatformFwData d{}; d.seq = 0; d.n = 5;
  JbUdp::RpcArgs::ArgPlatformFwVerify v{};
  CHECK(Relay::bb_fw_data(d, stale) == JbUdp::RpcStatus::OK);
  CHECK(Relay::bb_fw_verify(v, stale) == JbUdp::RpcStatus::OK);
  CHECK(Relay::bb_fw_commit(stale) == JbUdp::RpcStatus::OK);
  CHECK(Relay::bb_fw_info(stale) == JbUdp::RpcStatus::OK);
  CHECK(g_bb_tx.size() == 4);
  g_bb_tx.clear();
  CHECK(Relay::bb_fw_data(d, absent) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  CHECK(Relay::bb_fw_verify(v, absent) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  CHECK(Relay::bb_fw_commit(absent) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  CHECK(Relay::bb_fw_info(absent) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  CHECK(g_bb_tx.empty());
}

TEST_CASE("bb_fw_data refuses n outside 1..5 before the gate and the wire") {
  fake_reset(); g_bb_tx.clear();
  JbUdp::RpcArgs::ArgPlatformFwData d{};
  d.n = 0; CHECK(Relay::bb_fw_data(d, bb_gate(true, true, BallButlerState::IDLE)) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  d.n = 6; CHECK(Relay::bb_fw_data(d, bb_gate(true, true, BallButlerState::IDLE)) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  d.n = 6; CHECK(Relay::bb_fw_data(d, bb_gate(false, false, BallButlerState::BOOT)) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(g_bb_tx.empty());
}

TEST_CASE("is_bb_relay_reply_id classifies exactly 0x7D7, disjoint from the Platform reply ids") {
  CHECK(is_bb_relay_reply_id(BallButlerCanId::FW_UPDATE_REPLY));
  CHECK_FALSE(is_bb_relay_reply_id(BallButlerCanId::FW_UPDATE_CMD));
  CHECK_FALSE(is_bb_relay_reply_id(BallButlerCanId::HEARTBEAT));
  CHECK_FALSE(is_bb_relay_reply_id(BallButlerCanId::CMD_RESULT));
  CHECK_FALSE(is_bb_relay_reply_id(PlatformCanId::FW_UPDATE_REPLY));
  CHECK_FALSE(is_platform_reply_id(BallButlerCanId::FW_UPDATE_REPLY));
  CHECK_FALSE(is_bb_relay_reply_id(ODrive::arb_id(NodeId::BB_PITCH, ODriveCmd::heartbeat_message)));
}

// ── Platform IMU (FW 45, IDEA-20 P3a) ────────────────────────────────────────

TEST_CASE("is_platform_imu_data_id is exactly 0x6E6, and every IMU id sits above the ODrive decode range") {
  CHECK(is_platform_imu_data_id(PlatformCanId::IMU_DATA));
  for (uint32_t id : {PlatformCanId::IMU_CMD, PlatformCanId::IMU_REPLY, PlatformCanId::IMU_STATUS,
                      PlatformCanId::IMU_LIVE_ACCEL, PlatformCanId::IMU_LIVE_GYRO, 0x000u, 0x6E0u}) {
    CHECK_FALSE(is_platform_imu_data_id(id));
  }
  // decode_into_cache keys on axis_of(id) < NUM_AXES: every IMU id must miss it, so
  // a reserved id (0x6E7/0x6E8) that reached the decoder is discarded, never cached.
  for (uint32_t id = PlatformCanId::IMU_CMD; id <= PlatformCanId::IMU_LIVE_GYRO; ++id) {
    CHECK(ODrive::axis_of(id) >= NUM_AXES);
  }
}

static JbUdp::RpcArgs::ArgPlatformImuCtrl imu_ctrl(uint8_t op, uint8_t reason = 0, uint16_t cid = 0) {
  JbUdp::RpcArgs::ArgPlatformImuCtrl a{}; a.op = op; a.reason = reason; a.capture_id = cid; return a;
}
static JbUdp::RpcArgs::ArgPlatformImuRead imu_read(uint16_t cid, uint16_t first, uint16_t count, uint8_t gap) {
  JbUdp::RpcArgs::ArgPlatformImuRead a{}; a.capture_id = cid; a.first_seq = first; a.count = count;
  a.frame_gap_10us = gap; return a;
}

TEST_CASE("platform_imu_ctrl lays out the spec's IMU_CMD frames, DLC 8, unused bytes 0") {
  fake_reset();
  fake_set_commands_allowed(true);
  for (uint8_t op : {PlatformImuOp::ENABLE, PlatformImuOp::DISABLE, PlatformImuOp::ABORT}) {
    fake_clear_sent();
    CHECK(Relay::platform_imu_ctrl(imu_ctrl(op, 9, 0xBEEF)) == JbUdp::RpcStatus::OK);
    REQUIRE(fake_sent_count() == 1);
    const auto& f = fake_sent_at(0);
    CHECK(f.id == PlatformCanId::IMU_CMD);
    CHECK(f.len == 8);
    CHECK(f.buf[0] == op);
    for (int i = 1; i < 8; ++i) CHECK(f.buf[i] == 0);   // args of other ops never leak
  }
  fake_clear_sent();
  CHECK(Relay::platform_imu_ctrl(imu_ctrl(PlatformImuOp::FREEZE, PlatformImuFreezeReason::ATTEMPT_END, 0xBEEF))
        == JbUdp::RpcStatus::OK);
  REQUIRE(fake_sent_count() == 1);
  CHECK(fake_sent_at(0).buf[0] == PlatformImuOp::FREEZE);
  CHECK(fake_sent_at(0).buf[1] == PlatformImuFreezeReason::ATTEMPT_END);
  for (int i = 2; i < 8; ++i) CHECK(fake_sent_at(0).buf[i] == 0);

  fake_clear_sent();
  CHECK(Relay::platform_imu_ctrl(imu_ctrl(PlatformImuOp::RESUME, 7, 0x4A21)) == JbUdp::RpcStatus::OK);
  REQUIRE(fake_sent_count() == 1);
  CHECK(fake_sent_at(0).buf[0] == PlatformImuOp::RESUME);
  CHECK(fake_sent_at(0).buf[1] == 0x21);
  CHECK(fake_sent_at(0).buf[2] == 0x4A);
  for (int i = 3; i < 8; ++i) CHECK(fake_sent_at(0).buf[i] == 0);
}

TEST_CASE("platform_imu_ctrl relays SET_ODR (FW 47) as [0x07][odr_khz], the Platform's imu_proto.h layout") {
  // Platform FW 13 parse_cmd: SET_ODR needs len >= 2 and reads odr_hz = d[1] * 1000. The bridge does
  // not judge the value (as FREEZE's reason): 0 or 3 go out and the Platform answers ERR_BAD_ARGS.
  fake_reset();
  fake_set_commands_allowed(true);
  for (uint8_t khz : {(uint8_t)1, (uint8_t)2, (uint8_t)0, (uint8_t)3}) {
    fake_clear_sent();
    CHECK(Relay::platform_imu_ctrl(imu_ctrl(PlatformImuOp::SET_ODR, khz, 0xBEEF)) == JbUdp::RpcStatus::OK);
    REQUIRE(fake_sent_count() == 1);
    const auto& f = fake_sent_at(0);
    CHECK(f.id == PlatformCanId::IMU_CMD);
    CHECK(f.len == 8);
    CHECK(f.buf[0] == PlatformImuOp::SET_ODR);
    CHECK(f.buf[0] == 0x07);
    CHECK(f.buf[1] == khz);
    for (int i = 2; i < 8; ++i) CHECK(f.buf[i] == 0);   // capture_id never leaks into the frame
  }
  // The shared CAN3 gate still applies: bus down is ERR_BUS_DOWN with nothing sent.
  fake_clear_sent();
  fake_set_commands_allowed(false);
  CHECK(Relay::platform_imu_ctrl(imu_ctrl(PlatformImuOp::SET_ODR, 2)) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  CHECK(fake_sent_count() == 0);
}

TEST_CASE("platform_imu_ctrl refuses READ and unknown ops before the wire") {
  fake_reset();
  fake_set_commands_allowed(true);
  for (uint8_t op : {(uint8_t)0, PlatformImuOp::READ, (uint8_t)0x08, (uint8_t)0xFF}) {
    CHECK(Relay::platform_imu_ctrl(imu_ctrl(op)) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  }
  CHECK(fake_sent_count() == 0);
}

TEST_CASE("platform_imu_read lays out the READ frame and clamps the gap only while Armed") {
  fake_reset();
  fake_set_commands_allowed(true);
  const uint8_t floor = (uint8_t)PlatformImu::BRIDGE_ARMED_MIN_GAP_10US;
  CHECK(floor == 63);   // spec section 6 item 4: 630 us, about 1590 frames/s
  struct Case { uint8_t asked; bool armed; uint8_t wire; };
  const Case cases[] = {
    {80, true, 80},        // the 1250 frames/s target passes untouched
    {63, true, 63},        // exactly the floor
    {62, true, 63},        // one below: raised
    {40, true, 63},        // the Platform's own floor: raised while Armed
    {0, true, 63},         // zero: raised
    {255, true, 255},
    {40, false, 40},       // not Armed: verbatim, the Platform's 400 us floor applies
    {0, false, 0},
    {100, false, 100},
  };
  for (const auto& c : cases) {
    fake_clear_sent();
    CHECK(Relay::imu_read_effective_gap(c.asked, c.armed) == c.wire);
    CHECK(Relay::platform_imu_read(imu_read(0x4A21, 0x1235, 256, c.asked), c.armed) == JbUdp::RpcStatus::OK);
    REQUIRE(fake_sent_count() == 1);
    const auto& f = fake_sent_at(0);
    CHECK(f.id == PlatformCanId::IMU_CMD);
    CHECK(f.len == 8);
    CHECK(f.buf[0] == PlatformImuOp::READ);
    CHECK(f.buf[1] == 0x21); CHECK(f.buf[2] == 0x4A);   // capture_id LE
    CHECK(f.buf[3] == 0x35); CHECK(f.buf[4] == 0x12);   // first_seq LE
    CHECK(f.buf[5] == 0x00); CHECK(f.buf[6] == 0x01);   // count 256 LE
    CHECK(f.buf[7] == c.wire);
  }
}

TEST_CASE("platform_imu_read refuses count 0 and count above READ_MAX_WORDS, nothing sent") {
  fake_reset();
  fake_set_commands_allowed(true);
  CHECK(Relay::platform_imu_read(imu_read(1, 0, 0, 80), false) == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(Relay::platform_imu_read(imu_read(1, 0, (uint16_t)(PlatformImu::READ_MAX_WORDS + 1), 80), true)
        == JbUdp::RpcStatus::ERR_BAD_ARGS);
  CHECK(fake_sent_count() == 0);
  CHECK(Relay::platform_imu_read(imu_read(1, 0, (uint16_t)PlatformImu::READ_MAX_WORDS, 80), true)
        == JbUdp::RpcStatus::OK);
  CHECK(Relay::platform_imu_read(imu_read(1, 0, 1, 80), true) == JbUdp::RpcStatus::OK);
  CHECK(fake_sent_count() == 2);
}

TEST_CASE("the IMU relay ops fail fast on a dead bus") {
  fake_reset();
  fake_set_commands_allowed(false);
  CHECK(Relay::platform_imu_ctrl(imu_ctrl(PlatformImuOp::ABORT)) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  CHECK(Relay::platform_imu_read(imu_read(1, 0, 16, 80), true) == JbUdp::RpcStatus::ERR_BUS_DOWN);
  CHECK(fake_sent_count() == 0);
}

static void imu_frame(uint8_t out[8], uint16_t seq) {
  out[0] = (uint8_t)(seq & 0xFF); out[1] = (uint8_t)(seq >> 8);
  for (int i = 2; i < 8; ++i) out[i] = (uint8_t)(seq * 7 + i);
}

TEST_CASE("IMU ring: FIFO across many index wraps, occupancy and high-water mark") {
  static ImuDataRingT ring;   // static: 1 KB, and the firmware's instance is static too
  uint8_t in[8], out[8];
  uint16_t next_in = 0, next_out = 0;
  // 70000 frames in bursts of 1..IMU_RING_CAP-1 wrap the u16 indices past 65536.
  uint32_t total = 0;
  uint16_t burst = 1;
  while (total < 70000) {
    for (uint16_t i = 0; i < burst; ++i) { imu_frame(in, next_in++); REQUIRE(ring.push(in, 8)); }
    CHECK(ring.size() == burst);
    for (uint16_t i = 0; i < burst; ++i) {
      REQUIRE(ring.pop(out));
      uint8_t want[8]; imu_frame(want, next_out++);
      CHECK(memcmp(out, want, 8) == 0);
    }
    CHECK_FALSE(ring.pop(out));
    total += burst;
    burst = (uint16_t)(burst % (IMU_RING_CAP - 1) + 1);
  }
  CHECK(ring.drops() == 0);
  CHECK(ring.rx_frames() == total);
  CHECK(ring.hwm() == IMU_RING_CAP - 1);
}

TEST_CASE("IMU ring: full drops the NEWEST and counts it, never blocks, keeps the oldest") {
  static ImuDataRingT ring;
  uint8_t in[8], out[8];
  for (uint16_t s = 0; s < IMU_RING_CAP; ++s) { imu_frame(in, s); REQUIRE(ring.push(in, 8)); }
  CHECK(ring.size() == IMU_RING_CAP);
  for (uint16_t s = 0; s < 10; ++s) { imu_frame(in, (uint16_t)(1000 + s)); CHECK_FALSE(ring.push(in, 8)); }
  CHECK(ring.drops() == 10);
  CHECK(ring.rx_frames() == IMU_RING_CAP + 10);
  CHECK(ring.hwm() == IMU_RING_CAP);
  REQUIRE(ring.pop(out));
  CHECK((out[0] | (out[1] << 8)) == 0);              // the oldest survived
  imu_frame(in, 2000); CHECK(ring.push(in, 8));      // one slot free again
  uint16_t last = 0;
  while (ring.pop(out)) last = (uint16_t)(out[0] | (out[1] << 8));
  CHECK(last == 2000);                               // 1000..1009 never entered
}

TEST_CASE("IMU ring: a short frame is zero-padded, an over-long DLC is cut to 8") {
  static ImuDataRingT ring;
  const uint8_t d[8] = {1, 2, 3, 4, 5, 6, 7, 8};
  uint8_t out[8];
  memset(out, 0xAA, 8);
  REQUIRE(ring.push(d, 3));
  REQUIRE(ring.pop(out));
  const uint8_t want[8] = {1, 2, 3, 0, 0, 0, 0, 0};
  CHECK(memcmp(out, want, 8) == 0);
  REQUIRE(ring.push(d, 15));
  REQUIRE(ring.pop(out));
  CHECK(memcmp(out, d, 8) == 0);
}

TEST_CASE("IMU batch framing: 24 records per batch, FIFO, zero past count, counters carried") {
  static ImuDataRingT ring;
  static JbUdp::PlatformImuBatchPayload p;
  uint8_t in[8];
  CHECK(sizeof(p) == 220);
  CHECK(JbUdp::PLATFORM_IMU_BATCH_MAX_FRAMES == 24);
  CHECK(imu_batch_fill(ring, p, 0, 0) == 0);          // empty ring: nothing to send
  CHECK(p.count == 0);
  for (uint16_t s = 0; s < 40; ++s) { imu_frame(in, (uint16_t)(0x1230 + s)); REQUIRE(ring.push(in, 8)); }
  CHECK(imu_batch_fill(ring, p, 5, 2) == 24);
  CHECK(p.count == 24);
  CHECK(p.rx_frames == 40);
  CHECK(p.ring_drops == 0);
  CHECK(p.ring_hwm == 40);
  CHECK(p.batches_sent == 5);
  CHECK(p.send_fails == 2);
  CHECK(p.flags == 0);
  for (uint8_t k = 0; k < 24; ++k) {
    uint8_t want[8]; imu_frame(want, (uint16_t)(0x1230 + k));
    CHECK(memcmp(&p.frames[k * 8], want, 8) == 0);
  }
  CHECK(imu_batch_fill(ring, p, 6, 2) == 16);         // the remainder, then empty
  uint8_t want[8]; imu_frame(want, (uint16_t)(0x1230 + 24));
  CHECK(memcmp(&p.frames[0], want, 8) == 0);
  for (size_t i = 16 * 8; i < sizeof(p.frames); ++i) CHECK(p.frames[i] == 0);
  CHECK(imu_batch_fill(ring, p, 7, 2) == 0);
  CHECK(IMU_RING_CAP >= 2 * 16);                      // two ticks of the 1600 fps cap at least
  CHECK(IMU_BATCHES_PER_TICK_MAX * JbUdp::PLATFORM_IMU_BATCH_MAX_FRAMES >= IMU_RING_CAP / 2);
}

// Audit T4: the SPSC ordering claim (acquire/release between task_can_rx and task_telem) exercised with two
// real threads. One producer pushes a sequence-numbered stream, retrying when full; one consumer pops and
// checks every frame arrives once, in order, intact. Pass under -fsanitize=thread as well (run by hand).
TEST_CASE("IMU ring: one producer thread and one consumer thread keep order and content") {
  static ImuDataRingT ring;
  const uint32_t TOTAL = 400000;
  std::thread prod([&] {
    uint8_t in[8];
    for (uint32_t i = 0; i < TOTAL;) {
      imu_frame(in, (uint16_t)i);
      if (ring.push(in, 8)) ++i;            // full: the producer retries the SAME frame (nothing is lost here)
    }
  });
  uint32_t got = 0, bad = 0;
  uint8_t out[8], want[8];
  while (got < TOTAL) {
    if (ring.pop(out)) {
      imu_frame(want, (uint16_t)got);
      if (memcmp(out, want, 8) != 0) ++bad;
      ++got;
    }
  }
  prod.join();
  CHECK(bad == 0);
  CHECK(got == TOTAL);
  CHECK_FALSE(ring.pop(out));
  CHECK(ring.hwm() <= IMU_RING_CAP);
}

// ── I-FW-26 (FW 57 U6): busoff_episode_step, the BUS_OFF episode timer ────────────────────────────────
// Driven at 1 kHz like the CAN service. A bus-off is modelled as FLTCONF 2 for `dur` ticks (the real
// controller recovers in ~1.4 ms, so 1 or 2 ticks), entries `spacing` ms apart.
namespace {
struct BoRun {
  CanBridge::BusoffEpisode s{};
  CanBridge::BusoffReport r{};
  uint32_t t;
  bool ever_sustained = false;
  uint32_t first_sustained_ms = 0, flag_last_ms = 0;
  explicit BoRun(uint32_t t0 = 1000) : t(t0) {}
  uint32_t t0() const { return t0_; }
  uint32_t t0_ = 0;
  // Run `total` ms from now; an entry (FLTCONF 2 for `dur` ticks) every `spacing` ms from offset 0, `n_entries` of them.
  void run(uint32_t total, uint32_t spacing, uint32_t n_entries, uint32_t dur = 2) {
    const uint32_t base = t; t0_ = base;
    for (uint32_t k = 0; k < total; ++k, ++t) {
      const uint32_t off = k;
      bool live = false;
      if (spacing != 0) {
        const uint32_t idx = off / spacing, ph = off % spacing;
        live = idx < n_entries && ph < dur;
      }
      r = CanBridge::busoff_episode_step(s, t, live ? 2 : 0, 0);
      if (r.sustained) { if (!ever_sustained) first_sustained_ms = t - base; ever_sustained = true; flag_last_ms = t - base; }
    }
  }
};
}  // namespace

TEST_CASE("busoff episode: one isolated 1.4 ms bus-off is never sustained and counts once") {
  BoRun b;
  b.run(500, 1000, 1);                       // one entry at 0, nothing after
  CHECK_FALSE(b.ever_sustained);
  CHECK(b.r.entries == 1);
  CHECK(b.r.sustained_episodes == 0);
  CHECK_FALSE(b.s.open);                     // closed 20 ms after the recovery
  CHECK(b.r.open_ms == 0);
  CHECK(b.r.max_ms == 1);                    // entry tick 0, last bus-off tick 1
}

TEST_CASE("busoff episode: entries every 10 ms are sustained at 50 ms, flag held >= 200 ms after the close") {
  BoRun b;
  b.run(1000, 10, 7);                        // entries at 0,10,...,60 ms, then quiet
  CHECK(b.ever_sustained);
  CHECK(b.first_sustained_ms == 50);         // the episode was open exactly the sustain time
  CHECK(b.r.sustained_episodes == 1);
  CHECK(b.r.entries == 7);
  CHECK_FALSE(b.s.open);                     // closed after the last recovery (61) + gap
  // The flag is held BUSOFF_FLAG_HOLD_MS past the last tick the episode was open (the close is detected
  // at 61+21 = 82; the flag was last refreshed at 81): it must cover two 10 Hz heartbeats (>= 200 ms).
  CHECK(b.flag_last_ms - 82 + 1 >= 200 - 1);
  CHECK(b.flag_last_ms >= 61 + 200 - 2);
  CHECK_FALSE(b.r.sustained);                // and it did clear by the end of the run
}

TEST_CASE("busoff episode: entries every 25 ms for 500 ms never sustain (each episode closes)") {
  BoRun b;
  b.run(700, 25, 20);                        // 20 entries over 500 ms
  CHECK_FALSE(b.ever_sustained);
  CHECK(b.r.entries == 20);
  CHECK(b.r.sustained_episodes == 0);
  CHECK(b.r.max_ms == 1);
}

TEST_CASE("busoff episode: the 20 ms re-entry gap boundary, both sides") {
  // Recovery (last bus-off tick) at 1; gap 20 ms: an entry at 1+20 = 21 recurs inside the gap, at 22 it does not.
  using namespace CanBridge;
  for (uint32_t second : {21u, 22u}) {
    BusoffEpisode s{};
    uint32_t t = 5000;
    BusoffReport r{};
    for (uint32_t k = 0; k <= 60; ++k, ++t) {
      const bool live = (k == 0 || k == 1 || k == second || k == second + 1);
      r = busoff_episode_step(s, t, live ? 2 : 0, 0);
      if (k == second + 1) {
        if (second == 21) { CHECK(s.open); CHECK(s.entries_in_episode == 2); CHECK(s.start_ms == 5000); }
        else              { CHECK(s.open); CHECK(s.entries_in_episode == 1); CHECK(s.start_ms == 5000 + 22); }
      }
    }
    CHECK(r.entries == 2);
    if (second == 22) CHECK(s.longest_ms == 1);   // the first episode closed, as an isolated 1 ms one
  }
}

TEST_CASE("busoff episode: a snapshot-only entry (live FLTCONF already 0) counts; live+snapshot of one entry counts once") {
  using namespace CanBridge;
  BusoffEpisode s{};
  BusoffReport r = busoff_episode_step(s, 100, 0, 0);
  r = busoff_episode_step(s, 101, 0, 1);          // snapshot saw an entry the 1 kHz read missed
  CHECK(r.entries == 1);
  CHECK(s.open);
  // the same entry seen live AND in a snapshot (snapshot lands the tick after the live edge)
  BusoffEpisode q{};
  busoff_episode_step(q, 200, 2, 0);              // live edge: entry 1
  r = busoff_episode_step(q, 201, 0, 1);          // snapshot of the same entry, live already back at 0
  CHECK(r.entries == 1);                          // deduped (within BUSOFF_SNAP_DEDUP_MS and prev_live)
}

TEST_CASE("busoff episode: counters, longest episode and a stuck bus-off") {
  using namespace CanBridge;
  BusoffEpisode s{};
  uint32_t t = 0;
  BusoffReport r{};
  for (; t < 300; ++t) r = busoff_episode_step(s, t, 2, 0);   // held dominant: one entry, never recovers
  CHECK(r.entries == 1);
  CHECK(r.sustained_episodes == 1);               // sustained once, counted once however long it lasts
  CHECK(r.sustained);
  CHECK(r.open_ms == 299);
  CHECK(r.max_ms == 299);
  for (; t < 700; ++t) r = busoff_episode_step(s, t, 0, 0);   // recovers: the episode closes, max is kept
  CHECK_FALSE(s.open);
  CHECK(r.open_ms == 0);
  CHECK(r.max_ms == 299);
  CHECK_FALSE(r.sustained);
  CHECK(r.sustained_episodes == 1);
}

TEST_CASE("busoff episode: the millisecond clock wraps without effect") {
  using namespace CanBridge;
  BoRun b(0xFFFFFFFFu - 30u);                     // the run crosses 2^32 ms inside the first episode
  b.run(300, 10, 7);
  CHECK(b.ever_sustained);
  CHECK(b.first_sustained_ms == 50);
  CHECK(b.r.entries == 7);
  CHECK(b.r.sustained_episodes == 1);
  CHECK_FALSE(b.r.sustained);                     // the hold also expires across the wrap
}
