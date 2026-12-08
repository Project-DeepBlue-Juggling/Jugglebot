#pragma once
// =============================================================================
//  can_roles.h: the can-bridge bus role table (FW 57, 2026-12-07)
// =============================================================================
//  ONE table says which FlexCAN controller each bus ROLE runs on:
//  protocol_config.yaml can_bus.bridge_roles, generated into protocol_config.h
//  as CanBusRoles::{JUGGLEBOT, BALL_BUTLER, WAVE_CAMERA} (controller numbers
//  1..3). A swap is: edit the YAML, run config/generate_config.py, rebuild,
//  flash. Everything controller-specific is derived from it here or in
//  can_buses.cpp (the FlexCAN_T4 instance types): the pins, the ESR1 base, the
//  error-counter attribution and every printed bus name.
//
//  This header is FlexCAN-free on purpose so the native test harness can check
//  the table (tests/firmware/test_can_roles.cpp).
//
//  What MOVES with a role: the subsystem it serves (decode, rings, presence
//  gate, TX gate), its mailbox layout (setMaxMB(24) belongs to the Jugglebot
//  role), the baud rate (all roles 1 Mbps classical today) and an FD need.
//  What STAYS with a controller: its pins (FlexCAN_T4 DEF mux, verified against
//  lib/FlexCAN_T4/FlexCAN_T4.tpp setTX/setRX), its register base, and FD
//  capability (only FLEXCAN3 can do CAN-FD).
//
//  History: pre-July jugglebot=CAN3 ball_butler=CAN1 cone=CAN2; 2026-07-31
//  jugglebot=CAN2, third bus=CAN3 (CAN3 drive-path fault); 2026-12-07
//  jugglebot=CAN1, ball_butler=CAN2, wave_camera=CAN3 (bit1 storms and BUS_OFF
//  on CAN2, BUG-193; the owner swapped the looms to match); 2026-12-08 back to
//  jugglebot=CAN2, ball_butler=CAN1 (the storm followed the loom, not the port).
// =============================================================================

#include <cstdint>
#include "protocol_config.h"   // CanBusRoles:: (generated)

namespace CanBridge {

// Per-controller facts (Teensy 4.1, FlexCAN_T4 DEF pin mux). Never move with a role.
struct CanCtrlInfo {
  uint8_t     number;      // 1..3
  uint8_t     tx_pin;
  uint8_t     rx_pin;
  bool        fd_capable;
  uint32_t    base;        // IMXRT_FLEXCANn_ADDRESS (= FlexCAN_T4 CAN_DEV_TABLE value)
  const char* name;        // "CAN1" / "CAN2" / "CAN3"
};

constexpr CanCtrlInfo can_ctrl_info(uint8_t n) {
  return n == 1 ? CanCtrlInfo{1, 22, 23, false, 0x401D0000u, "CAN1"}
       : n == 2 ? CanCtrlInfo{2,  1,  0, false, 0x401D4000u, "CAN2"}
       :          CanCtrlInfo{3, 31, 30, true,  0x401D8000u, "CAN3"};
}

// Bus index used by cantest and the role-named diagnostics: 0 = Ball Butler,
// 1 = the third bus (wave_camera), 2 = Jugglebot. Kept from FW 57 U9.
constexpr uint8_t CTRL_BALL_BUTLER = CanBusRoles::BALL_BUTLER;
constexpr uint8_t CTRL_WAVE_CAMERA = CanBusRoles::WAVE_CAMERA;
constexpr uint8_t CTRL_JUGGLEBOT   = CanBusRoles::JUGGLEBOT;

constexpr bool ctrl_valid(uint8_t n) { return n >= 1 && n <= 3; }
static_assert(ctrl_valid(CTRL_BALL_BUTLER) && ctrl_valid(CTRL_WAVE_CAMERA) && ctrl_valid(CTRL_JUGGLEBOT),
              "can_bus.bridge_roles: every role must map to CAN1, CAN2 or CAN3");
constexpr bool roles_distinct(uint8_t a, uint8_t b, uint8_t c) { return a != b && b != c && a != c; }
static_assert(roles_distinct(CTRL_BALL_BUTLER, CTRL_WAVE_CAMERA, CTRL_JUGGLEBOT),
              "can_bus.bridge_roles: the three roles must map to three different controllers");
static_assert(!CanBusRoles::JUGGLEBOT_NEEDS_FD   || can_ctrl_info(CTRL_JUGGLEBOT).fd_capable,
              "the jugglebot role needs CAN-FD: only CAN3 can carry it");
static_assert(!CanBusRoles::BALL_BUTLER_NEEDS_FD || can_ctrl_info(CTRL_BALL_BUTLER).fd_capable,
              "the ball_butler role needs CAN-FD: only CAN3 can carry it");
static_assert(!CanBusRoles::WAVE_CAMERA_NEEDS_FD || can_ctrl_info(CTRL_WAVE_CAMERA).fd_capable,
              "the wave_camera role needs CAN-FD: only CAN3 can carry it");

constexpr const char* role_name(uint8_t bus_index) {
  return bus_index == 0 ? "ball_butler" : bus_index == 1 ? "wave_camera" : "jugglebot";
}
constexpr uint8_t role_ctrl(uint8_t bus_index) {
  return bus_index == 0 ? CTRL_BALL_BUTLER : bus_index == 1 ? CTRL_WAVE_CAMERA : CTRL_JUGGLEBOT;
}

}  // namespace CanBridge
