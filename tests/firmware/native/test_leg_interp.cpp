// =============================================================================
//  test_leg_interp.cpp — compiled BEHAVIOUR test of the REAL 500 Hz interpolator
// =============================================================================
//  Drives the actual compiled leg_interp.cpp (it #includes the .cpp so it can
//  call the static interp_isr() and reach the file-statics) and asserts the
//  safety-relevant BEHAVIOURS:
//
//    * the lead clamp (never run more than MAX_LEAD_REV ahead of the encoder),
//    * the per-leg stroke clamp (the physical backstop), with vel/torque zeroed,
//    * the present-axis TX gate (stream only to legs physically on the bus, and
//      only when output is enabled),
//    * the Hermite / Taylor / velocity-decay mode transitions, and
//    * the deferred-stow profiled descent reaching the off pose + completing.
//
//  aarch64/x86 host float is true IEEE-32 (closer to the Teensy FPU than the
//  float64 Python mirror), but these assert BEHAVIOUR — clamps fired, modes
//  transitioned, descent converged — NOT bit-exact float equality. The float64
//  numerical xref stays in tests/firmware/test_hermite_xref.py.
//
//  SCOPE: validates DECISION LOGIC, not the 500 Hz ISR timing/jitter. See README.
// =============================================================================

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <vector>

#include "axis_state.h"
#include "odrive_protocol.h"
#include "canbridge_config.h"
#include "udp_protocol.h"
#include "fake_hal.h"

#include "leg_interp.cpp"   // the unit under test (reach statics + static interp_isr)

using namespace CanBridge;

static constexpr uint8_t CMD_SETPOS = ODriveCmd::set_input_pos;   // 0x0C

static void reset_interp_test() {
  fake_reset();
  interp_reset();
  for (uint8_t i = 0; i < NUM_AXES; ++i) {
    axes[i].pos_rev = 0.0f;
    axes[i].vel_rps = 0.0f;
    axes[i].pos_timestamp_us = 0;
    axes[i].heartbeat_seen = false;
    axes[i].target_pos_rev = 0.0f;
    axes[i].target_vel_rps = 0.0f;
    axes[i].target_torque_Nm = 0.0f;
  }
  fake_set_clock(1'000'000, 1'000'000);
}

// Stage one setpoint. u1==nullptr → no next waypoint (flags bit0 clear → Taylor/
// decay extrapolation modes); else cubic Hermite between u0 and u1. `seq` drives the
// wrap-safe monotonic-seq guard (Flash-A item 5); default 0 (fresh after a reset,
// which clears the last-accepted-seq state, so the first frame always latches).
// `torque` (optional) fills torque_ff — drives the ingest torque clamp tests.
static void stage(const float u0[6], const float* u1, const float v0[6], const float accel[6],
                  uint16_t seq = 0, const float* torque = nullptr) {
  JbUdp::SetpointPayload sp;
  memset(&sp, 0, sizeof(sp)); sp.frame_knots = 3; sp.committed_knots = 3;
  for (int i = 0; i < 6; ++i) {
    sp.u0[i] = u0[i];
    if (v0)     sp.v0[i] = v0[i];
    if (accel)  sp.accel[i] = accel[i];
    if (u1)     sp.u1[i] = u1[i];
    if (torque) sp.torque_ff[i] = torque[i];
  }
  sp.flags = u1 ? 0x1u : 0x0u;
  interp_on_setpoint(seq, reinterpret_cast<const uint8_t*>(&sp), sizeof(sp));
}

// ── FW 17 v6 helpers — the hand lane ─────────────────────────────────────────
struct HandKnots { float u0, u1, u2, v0, accel, v1; };

// Stage a full v6 frame: legs flat + an optional hand lane + optional exact v1.
// hk != nullptr sets HAS_HAND (index 6 live); v1legs != nullptr sets HAS_V1 and
// carries the leg v1 array (hk->v1 rides index 6). has_u2 fills u2 = u1 + (u1-u0)
// per leg so the (u2-u1)/SEG_T fallback is a defined quantity.
static void stage_hand(const float u0[6], const float* u1, const float v0[6],
                       const HandKnots* hk, uint16_t seq,
                       const float* v1legs = nullptr, bool has_u2 = false) {
  JbUdp::SetpointPayload sp;
  memset(&sp, 0, sizeof(sp)); sp.frame_knots = 3; sp.committed_knots = 3;
  for (int i = 0; i < 6; ++i) {
    sp.u0[i] = u0[i];
    if (v0) sp.v0[i] = v0[i];
    if (u1) {
      sp.u1[i] = u1[i];
      if (has_u2) sp.u2[i] = u1[i] + (u1[i] - u0[i]);
    }
    if (v1legs) sp.v1[i] = v1legs[i];
  }
  sp.flags = (u1 ? 0x1u : 0x0u) | ((u1 && has_u2) ? 0x2u : 0x0u);
  if (hk) {
    sp.u0[6] = hk->u0; sp.u1[6] = hk->u1; sp.u2[6] = hk->u2;
    sp.v0[6] = hk->v0; sp.accel[6] = hk->accel; sp.v1[6] = hk->v1;
    sp.flags |= 0x4u;                    // HAS_HAND
  }
  if (v1legs) sp.flags |= 0x8u;          // HAS_V1
  interp_on_setpoint(seq, reinterpret_cast<const uint8_t*>(&sp), sizeof(sp));
}

// Park axis 6 at the retract rest on FRESH telemetry — the I-HAND-5 precondition
// (the lane never transmits before the first axis-6 encoder frame). Since FW 21
// there is no mastery latch to flip: a HAS_HAND frame is the whole arming story,
// so this seeds the encoder and nothing else. Tests then move the fake encoder
// wherever the case needs it.
static void seed_hand_encoder() {
  hand_axis().heartbeat_seen = true;
  write_pos_vel(hand_axis(), 0.0f, 0.0f, fake_mono_us());
}

TEST_CASE("lead clamp: bounds position, KEEPS vel_ff (capped), sets the clamp mask") {
  // 2026-07-10 forensics: the lead clamp no longer ZEROES vel_ff when it engages —
  // that manufactured the ~6 Hz bang-bang stutter. It now passes the true
  // interpolated vel_ff through, bounded to ±LEAD_CLAMP_VELFF_LIMIT_RPS, and reports
  // engagement via interp_lead_clamp_mask().
  float zeros[6] = {0, 0, 0, 0, 0, 0};

  SUBCASE("position bounded to encoder ± MAX_LEAD_REV; vel_ff preserved (under cap)") {
    reset_interp_test();
    axes[0].pos_rev = 1.0f;                       // encoder
    float u0[6] = {2.0f, 0.07f, 0.07f, 0.07f, 0.07f, 0.07f};  // leg0 commanded far ahead
    float v0[6] = {2.0f, 0, 0, 0, 0, 0};          // real +2 rev/s feedforward
    stage(u0, nullptr, v0, zeros);
    interp_isr();                                 // dt≈0 → cmd≈u0, then lead-clamped
    CHECK(axes[0].target_pos_rev == doctest::Approx(1.0f + MAX_LEAD_REV).epsilon(0.01));
    CHECK(std::fabs(axes[0].target_pos_rev - axes[0].pos_rev) <= MAX_LEAD_REV + 1e-4f);
    // vel_ff NOT zeroed — the true 2.0 rev/s (< 3.5 cap) survives the clamp.
    CHECK(axes[0].target_vel_rps == doctest::Approx(2.0f));
    CHECK((interp_lead_clamp_mask() & 0x1u) != 0);   // leg0 clamped
    CHECK((interp_lead_clamp_mask() & 0x2u) == 0);   // leg1 not clamped
  }

  SUBCASE("vel_ff magnitude is capped at LEAD_CLAMP_VELFF_LIMIT_RPS") {
    reset_interp_test();
    axes[0].pos_rev = 1.0f;
    float u0[6] = {2.0f, 0.07f, 0.07f, 0.07f, 0.07f, 0.07f};
    float v0[6] = {9.0f, 0, 0, 0, 0, 0};          // over-limit feedforward
    stage(u0, nullptr, v0, zeros);
    interp_isr();
    CHECK(axes[0].target_vel_rps == doctest::Approx(LEAD_CLAMP_VELFF_LIMIT_RPS));
  }

  SUBCASE("clamp mask clears when the command tracks the encoder") {
    reset_interp_test();
    for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = 0.5f;   // all encoders aligned
    float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};       // commanded == encoder → no clamp
    stage(u0, nullptr, zeros, zeros);
    interp_isr();
    CHECK(interp_lead_clamp_mask() == 0);
  }
}

TEST_CASE("stroke clamp: command pinned to [STROKE_MIN, STROKE_MAX], vel/torque zeroed") {
  // Above max: encoder near the top, commanded past the backstop.
  reset_interp_test();
  axes[0].pos_rev = 3.9f;
  float hi[6] = {5.0f, 0.07f, 0.07f, 0.07f, 0.07f, 0.07f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  stage(hi, nullptr, zeros, zeros);
  interp_isr();
  CHECK(axes[0].target_pos_rev == doctest::Approx(STROKE_MAX_REV[0]));
  CHECK(axes[0].target_vel_rps == doctest::Approx(0.0f));
  CHECK(axes[0].target_torque_Nm == doctest::Approx(0.0f));

  // Below min: encoder at 0, commanded below the bottom backstop.
  reset_interp_test();
  axes[0].pos_rev = 0.0f;
  float lo[6] = {-5.0f, 0.07f, 0.07f, 0.07f, 0.07f, 0.07f};
  stage(lo, nullptr, zeros, zeros);
  interp_isr();
  CHECK(axes[0].target_pos_rev == doctest::Approx(STROKE_MIN_REV[0]));
  CHECK(axes[0].target_vel_rps == doctest::Approx(0.0f));
}

TEST_CASE("present-axis TX gate: stream only to present legs, only when enabled") {
  reset_interp_test();
  axes[0].heartbeat_seen = true;                // present
  axes[1].heartbeat_seen = true;                // present
  // legs 2-5 absent
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};

  SUBCASE("output disabled → nothing on the wire") {
    interp_set_output_enabled(false);
    stage(u0, nullptr, zeros, zeros);
    fake_clear_sent();
    interp_isr();
    CHECK(fake_sent_count() == 0);
  }
  SUBCASE("output enabled → exactly the two present legs") {
    interp_set_output_enabled(true);
    stage(u0, nullptr, zeros, zeros);
    fake_clear_sent();
    interp_isr();
    CHECK(fake_sent_count_cmd(CMD_SETPOS) == 2);
    bool axes_seen[7] = {false};
    for (size_t i = 0; i < fake_sent_count(); ++i)
      axes_seen[ODrive::axis_of(fake_sent_at(i).id)] = true;
    CHECK(axes_seen[0]);
    CHECK(axes_seen[1]);
    CHECK(axes_seen[2] == false);               // absent leg never streamed
  }
}

TEST_CASE("Hermite mode: command tracks u0 → u1 across the segment") {
  reset_interp_test();
  axes[0].pos_rev = 0.15f;                       // encoder mid-way (no lead clamp)
  float u0[6] = {0.1f, 0.1f, 0.1f, 0.1f, 0.1f, 0.1f};
  float u1[6] = {0.2f, 0.2f, 0.2f, 0.2f, 0.2f, 0.2f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  stage(u0, u1, zeros, zeros);
  interp_isr();                                  // dt≈0 → s=0 → cmd≈u0
  CHECK(axes[0].target_pos_rev == doctest::Approx(0.1f).epsilon(0.02));
  fake_advance((uint64_t)(SEGMENT_T_S * 1e6f));  // dt≈SEG_T → s=1 → cmd≈u1
  interp_isr();
  CHECK(axes[0].target_pos_rev == doctest::Approx(0.2f).epsilon(0.02));
}

TEST_CASE("Taylor extrapolation mode: position advances by v0*dt") {
  reset_interp_test();
  axes[0].pos_rev = 0.5f;
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float v0[6] = {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};   // 1 rev/s on leg 0
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  stage(u0, nullptr, v0, zeros);                 // no u1 → extrapolation
  interp_isr();                                  // dt≈0
  CHECK(axes[0].target_pos_rev == doctest::Approx(0.5f).epsilon(0.02));
  fake_advance(20'000);                          // dt=0.02 s ≤ MAX_EXTRAP_DT_S
  interp_isr();
  CHECK(axes[0].target_pos_rev == doctest::Approx(0.52f).epsilon(0.02));  // 0.5 + 1.0*0.02
  CHECK(axes[0].target_vel_rps == doctest::Approx(1.0f).epsilon(0.05));
}

TEST_CASE("velocity-decay mode: beyond MAX_EXTRAP_DT the velocity decays to zero") {
  reset_interp_test();
  axes[0].pos_rev = 0.55f;                       // near the extrapolated position (no lead clamp)
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float v0[6] = {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  stage(u0, nullptr, v0, zeros);
  // dt past MAX_EXTRAP_DT_S + EXTRAP_DECAY_DT_S → decay factor 0 → velocity 0.
  fake_advance((uint64_t)((MAX_EXTRAP_DT_S + EXTRAP_DECAY_DT_S) * 1e6f));
  interp_isr();
  CHECK(std::fabs(axes[0].target_vel_rps) < 0.05f);
}

TEST_CASE("deferred-stow descent: converges to the off pose, completes, present-gated") {
  reset_interp_test();
  axes[0].heartbeat_seen = true;                 // only leg 0 present
  axes[0].pos_rev = 1.0f;                        // start the descent from 1.0 rev
  interp_set_output_enabled(true);
  interp_begin_stow();                           // captures pos_rev as the descent start
  CHECK(interp_stow_active());
  CHECK(interp_stow_complete() == false);

  // Drive the descent. With a 2 ms tick and a ~2.5 rev/s limit, ~1.0 rev takes a
  // few hundred ticks; bound it generously and assert convergence + completion.
  int ticks = 0;
  while (!interp_stow_complete() && ticks < 2000) {
    fake_advance(INTERP_PERIOD_US);
    interp_isr();
    ++ticks;
  }
  CHECK(interp_stow_complete());
  CHECK(axes[0].target_pos_rev == doctest::Approx(STOW_OFF_POSE_REV).epsilon(0.02));
  // Descent streamed only to the present leg; absent legs never on the wire.
  bool absent_streamed = false;
  for (size_t i = 0; i < fake_sent_count(); ++i)
    if (ODrive::axis_of(fake_sent_at(i).id) != 0) absent_streamed = true;
  CHECK(absent_streamed == false);
}

// =============================================================================
//  2026-07-14 gravity-FF firmware sitting — the torque_ff ingest clamp
// =============================================================================
//  interp_on_setpoint bounds |torque_ff[i]| to Dynamics::TORQUE_FF_FIRMWARE_
//  CLAMP_WIRE_NM (wire-Nm) per leg BEFORE staging, and publishes a per-leg
//  engagement mask (interp_torque_clamp_mask, mirrored onto HeartbeatT2J flags
//  bits 8-13). CLAMP-not-reject: an oversized torque with valid pos/vel must
//  degrade to a bounded torque, never starve the interp into an SETPOINT_STALE
//  E-STOP mid-motion. A NaN torque still drops the WHOLE frame (isfinite gate).

TEST_CASE("torque_ff ingest clamp: binds at ±TORQUE_FF_FIRMWARE_CLAMP_WIRE_NM, preserves sign, sets the mask") {
  const float LIM = Dynamics::TORQUE_FF_FIRMWARE_CLAMP_WIRE_NM;   // 0.25 wire-Nm
  float u0[6]    = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};

  SUBCASE("over-limit positive clamps to +LIM; in-bounds legs untouched; mask per leg") {
    reset_interp_test();
    for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = 0.5f;   // encoder == command:
                                                              // no lead/stroke clamp
                                                              // (stroke zeroes torque)
    float tq[6] = {5.0f, 0.10f, 0.0f, 0.0f, 0.0f, 0.0f};      // leg0 absurd, leg1 normal
    stage(u0, nullptr, zeros, zeros, 0, tq);
    CHECK(s_pending);                                         // clamped, NOT rejected
    interp_isr();
    CHECK(axes[0].target_torque_Nm == doctest::Approx(LIM));  // bound, sign preserved
    CHECK(axes[1].target_torque_Nm == doctest::Approx(0.10f)); // untouched below the limit
    CHECK((interp_torque_clamp_mask() & 0x1u) != 0);          // leg0 flagged
    CHECK((interp_torque_clamp_mask() & 0x2u) == 0);          // leg1 not flagged
    CHECK(interp_torque_clamp_mask() == 0x1u);                // no other leg flagged
  }

  SUBCASE("over-limit negative clamps to -LIM (sign preserved)") {
    reset_interp_test();
    for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = 0.5f;
    float tq[6] = {-1.0f, -0.10f, 0.0f, 0.0f, 0.0f, 0.0f};
    stage(u0, nullptr, zeros, zeros, 0, tq);
    CHECK(s_pending);
    interp_isr();
    CHECK(axes[0].target_torque_Nm == doctest::Approx(-LIM));
    CHECK(axes[1].target_torque_Nm == doctest::Approx(-0.10f));
    CHECK(interp_torque_clamp_mask() == 0x1u);
  }

  SUBCASE("at/below the threshold passes through untouched, mask stays clear") {
    reset_interp_test();
    for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = 0.5f;
    float tq[6] = {LIM, -LIM, 0.1325f, -0.1325f, 0.0f, 0.0f};  // exactly at the bound +
                                                               // an in-range production-representative value (the pump clamp is 0.1451 wire-Nm since 2026-07-15)
    stage(u0, nullptr, zeros, zeros, 0, tq);
    interp_isr();
    CHECK(axes[0].target_torque_Nm == doctest::Approx(LIM));
    CHECK(axes[1].target_torque_Nm == doctest::Approx(-LIM));
    CHECK(axes[2].target_torque_Nm == doctest::Approx(0.1325f));
    CHECK(axes[3].target_torque_Nm == doctest::Approx(-0.1325f));
    CHECK(interp_torque_clamp_mask() == 0);
  }

  SUBCASE("mask CLEARS on the next accepted in-bounds frame") {
    reset_interp_test();
    for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = 0.5f;
    float hot[6]  = {5.0f, 0, 0, 0, 0, 0};
    float cool[6] = {0.04f, 0, 0, 0, 0, 0};
    stage(u0, nullptr, zeros, zeros, 1, hot);
    interp_isr();
    CHECK(interp_torque_clamp_mask() == 0x1u);
    stage(u0, nullptr, zeros, zeros, 2, cool);
    interp_isr();
    CHECK(interp_torque_clamp_mask() == 0);                   // per-frame semantics
  }

  SUBCASE("a NaN torque_ff still drops the WHOLE frame (clamp does not sanitize NaN)") {
    reset_interp_test();
    for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = 0.5f;
    float tq[6] = {std::nanf(""), 0, 0, 0, 0, 0};
    stage(u0, nullptr, zeros, zeros, 0, tq);
    CHECK_FALSE(s_pending);                                   // dropped before staging
    CHECK(interp_last_setpoint_us() == 0);                    // staleness clock NOT bumped
    CHECK(interp_torque_clamp_mask() == 0);                   // mask untouched by a drop
  }

  SUBCASE("a rejected (stale-seq) over-limit frame does NOT set the mask") {
    reset_interp_test();
    for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = 0.5f;
    float cool[6] = {0.04f, 0, 0, 0, 0, 0};
    float hot[6]  = {5.0f, 0, 0, 0, 0, 0};
    stage(u0, nullptr, zeros, zeros, 10, cool);               // accepted, mask 0
    interp_isr();
    CHECK(interp_torque_clamp_mask() == 0);
    stage(u0, nullptr, zeros, zeros, 9, hot);                 // stale seq → dropped
    CHECK_FALSE(s_pending);
    CHECK(interp_torque_clamp_mask() == 0);                   // only ACCEPTED frames publish
  }
}

// =============================================================================
//  Item 14 — the 500 Hz trajectory phase reads the MONOTONIC clock
// =============================================================================
//  dt = micros64() - s_base_ts_us, and s_base_ts_us was stamped with micros64() at
//  recv. A wall-clock STEP (set_wall_anchor NTP re-acquisition) must NOT move the
//  interpolated command — otherwise the commanded position jumps and jerks the
//  legs. Latch at mono=M0, extrapolate a known dt, then step the WALL clock only
//  (mono frozen) and re-tick: the command must be bit-for-bit the pre-step value.
TEST_CASE("wall step does not perturb the 500 Hz trajectory phase (item 14)") {
  reset_interp_test();
  const uint64_t W0 = 2'000'000'000ULL;   // wall base (>> the 5 s step, no underflow)
  const uint64_t M0 =    10'000'000ULL;   // mono base (independent of wall)
  fake_set_clock(W0, M0);

  axes[0].pos_rev = 0.5f;                  // encoder near the extrapolated pos (no lead clamp)
  interp_set_output_enabled(false);
  float u0[6]    = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float v0[6]    = {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};   // 1 rev/s on leg 0
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  stage(u0, nullptr, v0, zeros);           // recv = micros64() = M0 (Taylor extrapolation mode)

  fake_advance(20'000);                    // dt = 0.02 s (both clocks move together)
  interp_isr();                            // latch + one tick at dt = 0.02 s
  const float pos_before = axes[0].target_pos_rev;
  const float vel_before = axes[0].target_vel_rps;
  REQUIRE(pos_before == doctest::Approx(0.52f).epsilon(0.02));   // 0.5 + 1.0*0.02

  // STEP the wall clock BACKWARD 5 s, mono frozen → dt is recomputed from mono and
  // is unchanged, so the command must be identical.
  fake_set_clock(fake_wall_us() - 5'000'000ULL, fake_mono_us());
  interp_isr();
  CHECK(axes[0].target_pos_rev == doctest::Approx(pos_before));
  CHECK(axes[0].target_vel_rps == doctest::Approx(vel_before));

  // STEP the wall clock FORWARD 10 s, mono still frozen → still identical.
  fake_set_clock(fake_wall_us() + 10'000'000ULL, fake_mono_us());
  interp_isr();
  CHECK(axes[0].target_pos_rev == doctest::Approx(pos_before));
  CHECK(axes[0].target_vel_rps == doctest::Approx(vel_before));
}

// =============================================================================
//  Flash-A item 1a — in-progress-move interlock: a cold-start move suppresses TX
// =============================================================================
//  A firmware homing / activate / deactivate move drives the SAME leg ODrives the
//  500 Hz interp ISR streams to. If both TX at once they co-drive the legs (a fight
//  that can jerk the platform). The ISR suppresses its leg TX at zero latency while
//  any cold-start move is active (FAULT_TASK_HZ = 10 Hz is too slow — up to 100 ms of
//  co-driving otherwise). The target cache STILL updates (telemetry is unaffected).
static void expect_coldstart_suppresses_tx(void (*set_active)(bool)) {
  reset_interp_test();
  axes[0].heartbeat_seen = true;                 // present leg
  axes[0].pos_rev = 0.5f;                         // encoder at the command (no lead clamp)
  interp_set_output_enabled(true);
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  stage(u0, nullptr, zeros, zeros);
  set_active(true);                               // a cold-start move begins
  fake_clear_sent();
  interp_isr();
  CHECK(fake_sent_count() == 0);                  // no leg setpoint streamed during the move
  // The target cache STILL updates (telemetry unaffected by the interlock).
  CHECK(axes[0].target_pos_rev == doctest::Approx(0.5f).epsilon(0.02));
}

TEST_CASE("cold-start move suppresses the 500 Hz leg TX; target cache still updates (item 1a)") {
  expect_coldstart_suppresses_tx(fake_set_homing);
  expect_coldstart_suppresses_tx(fake_set_activate);
  expect_coldstart_suppresses_tx(fake_set_deactivate);

  // Control: with NO cold-start move active, the same setup DOES stream (proves the
  // suppression above is caused by the interlock, not some other gate).
  reset_interp_test();
  axes[0].heartbeat_seen = true;
  axes[0].pos_rev = 0.5f;
  interp_set_output_enabled(true);
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  stage(u0, nullptr, zeros, zeros);
  fake_clear_sent();
  interp_isr();
  CHECK(fake_sent_count_cmd(CMD_SETPOS) == 1);    // the one present leg is streamed
}

// =============================================================================
//  Flash-A item 5 — setpoint trust boundary: isfinite drop + wrap-safe seq guard
// =============================================================================

TEST_CASE("a setpoint with a non-finite field is DROPPED (never staged / streamed), item 5") {
  reset_interp_test();
  axes[0].heartbeat_seen = true;
  interp_set_output_enabled(true);
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  u0[0] = std::nanf("");                          // a NaN in u0[0]
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  fake_clear_sent();
  stage(u0, nullptr, zeros, zeros);               // seq 0, first frame → seq guard passes, isfinite drops it
  CHECK_FALSE(s_pending);                         // dropped before staging (no s_pending set)
  interp_isr();
  CHECK(fake_sent_count() == 0);                  // nothing reached the wire
  // Never latched → the target cache stays at its finite reset value.
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    CHECK(std::isfinite(axes[i].target_pos_rev));
    CHECK(std::isfinite(axes[i].target_vel_rps));
  }
  // CRITICAL: a dropped frame must NOT bump the staleness clock — a stream of all-NaN
  // frames must still eventually trip SETPOINT_STALE (as if the link went quiet).
  CHECK(interp_last_setpoint_us() == 0);
}

TEST_CASE("setpoint seq guard is strictly-greater + wrap-safe (shared host stream counter), item 5") {
  reset_interp_test();
  float a[6] = {0.10f, 0.10f, 0.10f, 0.10f, 0.10f, 0.10f};
  float b[6] = {0.20f, 0.20f, 0.20f, 0.20f, 0.20f, 0.20f};
  float c[6] = {0.30f, 0.30f, 0.30f, 0.30f, 0.30f, 0.30f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};

  // seq 10 accepted (first frame).
  stage(a, nullptr, zeros, zeros, 10);
  CHECK(s_pending);
  interp_isr();                                   // latch → base = a
  CHECK(interp_base_pos(0) == doctest::Approx(0.10f));

  // seq 9 (stale) dropped — (int16_t)(9 - 10) = -1 <= 0.
  stage(b, nullptr, zeros, zeros, 9);
  CHECK_FALSE(s_pending);
  interp_isr();
  CHECK(interp_base_pos(0) == doctest::Approx(0.10f));   // base unchanged

  // seq 10 (duplicate) dropped — (int16_t)(10 - 10) = 0 <= 0.
  stage(b, nullptr, zeros, zeros, 10);
  CHECK_FALSE(s_pending);
  interp_isr();
  CHECK(interp_base_pos(0) == doctest::Approx(0.10f));   // base still unchanged

  // seq 11 accepted — (int16_t)(11 - 10) = 1 > 0. Proves NON-contiguous acceptance:
  // a strictly-greater guard accepts 11 even though 10→11 here skipped nothing, and
  // (critically) it would accept a setpoint whose seq jumped forward past a heartbeat.
  stage(c, nullptr, zeros, zeros, 11);
  CHECK(s_pending);
  interp_isr();
  CHECK(interp_base_pos(0) == doctest::Approx(0.30f));

  // Wrap-safety: last-accepted 0xFFFF, then 0x0000 must be ACCEPTED (not dropped) —
  // (int16_t)(0x0000 - 0xFFFF) = (int16_t)0x0001 = +1 > 0. A naive unsigned/`==last+1`
  // guard would mishandle the 16-bit wrap.
  reset_interp_test();
  stage(a, nullptr, zeros, zeros, 0xFFFF);
  CHECK(s_pending);
  interp_isr();
  CHECK(interp_base_pos(0) == doctest::Approx(0.10f));
  stage(c, nullptr, zeros, zeros, 0x0000);
  CHECK(s_pending);                               // 0x0000 accepted after 0xFFFF (wrap)
  interp_isr();
  CHECK(interp_base_pos(0) == doctest::Approx(0.30f));
}

TEST_CASE("seq guard RE-BASELINES after a stream gap (host restart), review fix") {
  // The host resets its shared _tx_seq_stream to 0 each launch while the Jetson-5V
  // Teensy persists s_last_sp_seq — without the gap-reset, a LOW seq after a restart
  // would be dropped for minutes as 'stale' → a phantom SETPOINT_STALE E-STOP.
  reset_interp_test();
  float a[6] = {0.10f, 0.10f, 0.10f, 0.10f, 0.10f, 0.10f};
  float c[6] = {0.30f, 0.30f, 0.30f, 0.30f, 0.30f, 0.30f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};

  // Establish a HIGH high-water (a long prior session), accepted.
  stage(a, nullptr, zeros, zeros, 20000);
  CHECK(s_pending);
  interp_isr();
  CHECK(interp_base_pos(0) == doctest::Approx(0.10f));

  // A gap longer than the staleness bound = the prior stream is dead (a restart).
  fake_advance(SETPOINT_STALENESS_US + 1);

  // A LOW seq (host restarted its counter to ~0) must be ACCEPTED, not dropped —
  // (int16_t)(5 - 20000) = -19995 <= 0 would drop it WITHOUT the gap-reset.
  stage(c, nullptr, zeros, zeros, 5);
  CHECK(s_pending);                               // re-baselined, accepted
  interp_isr();
  CHECK(interp_base_pos(0) == doctest::Approx(0.30f));

  // And within the NEW session the guard is live again: a stale seq 4 drops.
  stage(a, nullptr, zeros, zeros, 4);
  CHECK_FALSE(s_pending);
}

// =============================================================================
//  2026-07-11 clear-errors jolt — the re-enable recovery slew
// =============================================================================
//  On the s_output_enabled false→true edge (a guard clear / arm) the ISR must
//  re-baseline the transmitted command to the LIVE ENCODER and SLEW toward the
//  streamed (lead-clamped) command with a bounded velocity+accel — never command the
//  diverged setpoint directly. Commanding it directly is what injected the
//  pos_gain × lead ≈ 4 rev/s kick to the −10 A current rail measured on both clear
//  events (forensics RESULT 3). These assert the transient is bounded, not a step,
//  and that a converged command is untouched.

TEST_CASE("re-enable recovery slew: a diverged command slews from the encoder (bounded, no step)") {
  reset_interp_test();
  axes[0].heartbeat_seen = true;                 // present
  axes[0].pos_rev = 1.0f;                        // live encoder = the leg's rest position
  // Command 0.15 rev BELOW the encoder → the lead clamp saturates: the streamed
  // target is encoder − MAX_LEAD_REV = 0.90. v0=accel=0 so cmd stays put across dt.
  float u0[6] = {0.85f, 0.85f, 0.85f, 0.85f, 0.85f, 0.85f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  const float target = 1.0f - MAX_LEAD_REV;      // 0.90 — the lead-clamped streamed command

  interp_set_output_enabled(false);
  stage(u0, nullptr, zeros, zeros);
  interp_isr();                                  // latch while disabled (no edge yet)
  CHECK_FALSE(s_recover_slewing);

  // ── The false→true edge ──
  interp_set_output_enabled(true);
  fake_advance(INTERP_PERIOD_US);
  interp_isr();
  CHECK(s_recover_slewing);
  // The first re-enabled frame is AT the encoder (dev≈0), NOT the −0.10 clamped
  // command — this is the whole fix: no pos_gain × lead velocity step.
  CHECK(axes[0].target_pos_rev == doctest::Approx(1.0f).epsilon(0.01));
  CHECK(std::fabs(axes[0].target_pos_rev - target) > 0.05f);   // decisively NOT the command
  CHECK(std::fabs(axes[0].target_vel_rps) < 0.1f);             // ~0 vel_ff at the edge

  // ── Drive the slew to convergence; bound the per-tick step + the vel_ff ──
  const float dt_tick = INTERP_PERIOD_US * 1e-6f;
  float prev = axes[0].target_pos_rev;
  float max_step = 0.0f, max_vel = 0.0f, min_pos = prev, max_pos = prev;
  int ticks = 0;
  while (s_recover_slewing && ticks < 2000) {
    fake_advance(INTERP_PERIOD_US);
    interp_isr();
    const float step = std::fabs(axes[0].target_pos_rev - prev);
    if (step > max_step) max_step = step;
    prev = axes[0].target_pos_rev;
    const float av = std::fabs(axes[0].target_vel_rps);
    if (av > max_vel) max_vel = av;
    if (axes[0].target_pos_rev < min_pos) min_pos = axes[0].target_pos_rev;
    if (axes[0].target_pos_rev > max_pos) max_pos = axes[0].target_pos_rev;
    ++ticks;
  }
  CHECK(max_vel <= RECOVER_SLEW_VEL_RPS + 1e-3f);              // velocity bounded (never the ~4 rev/s kick)
  CHECK(max_step <= RECOVER_SLEW_VEL_RPS * dt_tick + 1e-5f);   // no position step — bounded per tick
  CHECK(min_pos >= target - 1e-3f);              // never overshoots the command
  CHECK(max_pos <= 1.0f + 1e-3f);                // stays within the encoder+lead band

  // ── Handover: slew disarmed, normal streaming resumes on the clamped command ──
  CHECK_FALSE(s_recover_slewing);
  CHECK(axes[0].target_pos_rev == doctest::Approx(target).epsilon(0.01));
  fake_advance(INTERP_PERIOD_US);
  interp_isr();                                  // a normal (post-slew) tick
  CHECK_FALSE(s_recover_slewing);                // did NOT re-arm (no edge; output stayed enabled)
  CHECK(axes[0].target_pos_rev == doctest::Approx(target).epsilon(0.01));  // normal lead clamp holds
  CHECK(axes[0].target_vel_rps == doctest::Approx(0.0f).epsilon(0.02));    // normal vel_ff (v0=0)
}

TEST_CASE("re-enable recovery slew: a converged command is a one-tick no-op") {
  reset_interp_test();
  axes[0].heartbeat_seen = true;                 // present
  axes[0].pos_rev = 0.5f;                        // encoder
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};   // command already AT the encoder (the /recover happy path)
  float zeros[6] = {0, 0, 0, 0, 0, 0};

  interp_set_output_enabled(false);
  stage(u0, nullptr, zeros, zeros);
  interp_isr();                                  // latch while disabled

  interp_set_output_enabled(true);
  fake_advance(INTERP_PERIOD_US);
  fake_clear_sent();
  interp_isr();                                  // the edge tick
  // Converged: transmitted == command == encoder, and the slew disarms the SAME tick
  // (all present legs already within RECOVER_SLEW_DONE_EPS_REV) — normal streaming
  // is untouched except for this single benign edge tick.
  CHECK(axes[0].target_pos_rev == doctest::Approx(0.5f).epsilon(0.01));
  CHECK(std::fabs(axes[0].target_vel_rps) < 1e-3f);
  CHECK_FALSE(s_recover_slewing);
  CHECK(fake_sent_count_cmd(CMD_SETPOS) == 1);   // still streamed to the one present leg
}

// ── 2026-07-11 F2 fix: cold-start gate + lead re-clamp on the recovery slew ──────
//  A firmware home/activate/deactivate move drives the legs FASTER than the 1 rev/s
//  slew while the MPC leg TX is suppressed. Un-gated, the slew state would lag the
//  fast-moving encoder by more than MAX_LEAD and, un-re-clamped, emit an over-lead kick
//  at move-end. The fix (a) pins s_recover_pos to the LIVE encoder while any cold-start
//  move is active (clean edge, no stale advance), and (b) re-runs the lead clamp on the
//  slewed command so the EMITTED command can never exceed encoder±MAX_LEAD.

TEST_CASE("re-enable recovery slew: a cold-start move re-baselines the slew (never lags the encoder), F2") {
  reset_interp_test();
  axes[0].heartbeat_seen = true;                 // present
  axes[0].pos_rev = 1.0f;                        // encoder at rest
  // Command 0.15 rev below the encoder → lead-clamps to 0.90, so the slew has real work.
  float u0[6] = {0.85f, 0.85f, 0.85f, 0.85f, 0.85f, 0.85f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};

  interp_set_output_enabled(false);
  stage(u0, nullptr, zeros, zeros);
  interp_isr();                                  // latch while disabled
  interp_set_output_enabled(true);
  fake_advance(INTERP_PERIOD_US);
  interp_isr();                                  // edge → slew armed, baselined at 1.0
  REQUIRE(s_recover_slewing);

  // A cold-start move begins and sweeps the leg FAST (homing races the encoder ~1 rev
  // over 50 ticks = ~10 rev/s, an order of magnitude past the 1 rev/s slew).
  fake_set_homing(true);
  for (int k = 0; k < 50; ++k) {
    axes[0].pos_rev -= 0.02f;                    // encoder races down
    fake_advance(INTERP_PERIOD_US);
    interp_isr();
    // Fix (a): the slew state must track the LIVE encoder every tick, never lag it.
    CHECK(std::fabs(s_recover_pos[0] - axes[0].pos_rev) < 1e-4f);
  }
  fake_set_homing(false);
  // The move ended; a fresh command is latched near the new (low) encoder.
  float u0b[6]; for (int i = 0; i < 6; ++i) u0b[i] = axes[0].pos_rev;
  stage(u0b, nullptr, zeros, zeros, 1);
  fake_advance(INTERP_PERIOD_US);
  interp_isr();
  // The emitted command can NEVER exceed encoder±MAX_LEAD — the bug was an over-lead
  // kick here (s_recover_pos stranded ~1 rev above the drifted encoder).
  CHECK(std::fabs(axes[0].target_pos_rev - axes[0].pos_rev) <= MAX_LEAD_REV + 1e-4f);
}

TEST_CASE("re-enable recovery slew: the emitted command is always re-clamped to encoder±MAX_LEAD, F2") {
  reset_interp_test();
  axes[0].heartbeat_seen = true;                 // present
  axes[0].pos_rev = 0.5f;                        // encoder
  // Diverged command (0.15 rev below) → lead-clamps to 0.40, so the slew stays ACTIVE
  // for several ticks (a converged command would disarm on the edge tick).
  float u0[6] = {0.35f, 0.35f, 0.35f, 0.35f, 0.35f, 0.35f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};

  interp_set_output_enabled(false);
  stage(u0, nullptr, zeros, zeros);
  interp_isr();                                  // latch while disabled
  interp_set_output_enabled(true);
  fake_advance(INTERP_PERIOD_US);
  interp_isr();                                  // edge → slew armed at 0.5, still slewing
  REQUIRE(s_recover_slewing);

  // Force the slew state to lag the encoder by FAR more than the lead clamp (the
  // pathological lag the cold-start gate prevents) and prove fix (b) bounds BOTH the
  // emitted command AND the slew state on the very next tick.
  s_recover_pos[0] = 0.5f + 5.0f;                // 5 rev past the encoder — absurd, on purpose
  fake_advance(INTERP_PERIOD_US);
  interp_isr();
  CHECK(std::fabs(axes[0].target_pos_rev - axes[0].pos_rev) <= MAX_LEAD_REV + 1e-4f);
  // And the slew STATE is pulled back inside the band too (never keeps running away).
  CHECK(std::fabs(s_recover_pos[0] - axes[0].pos_rev) <= MAX_LEAD_REV + 1e-4f);
}

// ═══════════════════════════════════════════════════════════════════════════
//  TRI-STATE TX (2026-08-24) — the 500 Hz setpoint burst's owner-delegated ruling
// ═══════════════════════════════════════════════════════════════════════════

TEST_CASE("a DEFERRED leg setpoint is SENT: counted, charged to LEGS, never retried") {
  reset_interp_test();
  for (uint8_t i = 0; i < NUM_LEGS; ++i) axes[i].heartbeat_seen = true;
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  interp_set_output_enabled(true);
  stage(u0, nullptr, zeros, zeros);

  // A saturated mailbox set: every setpoint in the burst defers into the software
  // txBuffer. THE RULING: that is SENT. It transmits, in order, ~0.1-1 ms later.
  fake_clear_sent();
  fake_set_send_defer_all(true);
  interp_isr();

  // Exactly ONE frame per present leg. NOT ONE MORE. The retry that a "failed"
  // reading would invite is the wrong move here and always was: these are
  // latest-wins setpoints at 500 Hz, so re-sending a frame the queue already holds
  // puts a STALE setpoint on the wire behind a fresher one — the interp ladder's
  // whole contract is that the newest command wins.
  CHECK(fake_sent_count_cmd(CMD_SETPOS) == (size_t)NUM_LEGS);
  CHECK(fake_sent_count() == (size_t)NUM_LEGS);

  // Charged to the LEGS bucket, so leg-burst pressure can never be mistaken for a
  // deferred safety frame in the census.
  CHECK(fake_sent_count_cls(TxCls::LEGS) == (size_t)NUM_LEGS);
  CHECK(fake_sent_count_cls(TxCls::SAFETY) == 0u);

  // And the next tick behaves identically — no backlog, no accumulated retry queue,
  // no fault-machine involvement. The ISR does not even look at the result.
  fake_clear_sent();
  fake_advance(INTERP_PERIOD_US);
  interp_isr();
  CHECK(fake_sent_count() == (size_t)NUM_LEGS);
}


// ═══════════════════════════════════════════════════════════════════════════
//  FW 17 — the hand lane (unified-7dof Phase 3, T-U9)
// ═══════════════════════════════════════════════════════════════════════════
//  The hand lane's parity anchor is the IDENTICAL-KNOTS rule: for the same
//  knots, the hand block must produce bit-for-bit the leg block's output in
//  every ladder mode. motor_guard.py is 6-lane BY CONTRACT and is deliberately
//  not modified (the xref chain is the trust anchor) — identical-lane parity
//  TRANSFERS the leg xref's trust to the shared math, which is exactly how the
//  hand lane earns its ladder without a 7-lane Python reference.

TEST_CASE("hand lane inert when HAS_HAND clear (v6 frame, index 6 ignored)") {
  reset_interp_test();
  seed_hand_encoder();                            // encoder fresh: still no HAS_HAND ⇒ no lane
  axes[HAND_AXIS].heartbeat_seen = true;
  interp_set_output_enabled(true);
  axes[0].heartbeat_seen = true;
  axes[0].pos_rev = 0.5f;
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  stage(u0, nullptr, zeros, zeros, 1);            // 6-lane staging: flags carry no HAS_HAND
  hand_axis().target_pos_rev = -1.0f;             // sentinel: must stay untouched
  fake_clear_sent();
  interp_isr();
  CHECK_FALSE(interp_hand_lane_active());
  CHECK(hand_axis().target_pos_rev == doctest::Approx(-1.0f));
  bool hand_streamed_frame = false;
  for (size_t i = 0; i < fake_sent_count(); ++i)
    if (ODrive::axis_of(fake_sent_at(i).id) == HAND_AXIS) hand_streamed_frame = true;
  CHECK_FALSE(hand_streamed_frame);               // no 7th frame
  CHECK(interp_hand_sent() == 0);
}

// FW 21 (skill-stack R1): there is no mastery latch left to consult. A HAS_HAND
// frame latches the lane on its own — the old "discard index 6 while LEGACY"
// branch and its s_hand_discard_legacy counter are gone, so the SAME frame that
// used to be refused by mode is now simply accepted. This case is the fence
// against a second gate creeping back in front of the lane.
TEST_CASE("a HAS_HAND frame latches the lane with no latch to consult") {
  reset_interp_test();
  axes[0].heartbeat_seen = true;
  seed_hand_encoder();
  write_pos_vel(hand_axis(), 1.0f, 0.0f, fake_mono_us());
  interp_set_output_enabled(true);
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  axes[0].pos_rev = 0.5f;
  HandKnots hk{1.0f, 1.1f, 0.0f, 0.5f, 0.0f, 0.0f};
  fake_clear_sent();
  stage_hand(u0, nullptr, zeros, &hk, 1);
  interp_isr();
  CHECK(interp_hand_lane_active());                     // latched by HAS_HAND alone
  CHECK(interp_base_pos(0) == doctest::Approx(0.5f));   // the legs still latched
  bool hand_frame = false;
  for (size_t i = 0; i < fake_sent_count(); ++i)
    if (ODrive::axis_of(fake_sent_at(i).id) == HAND_AXIS) hand_frame = true;
  CHECK(hand_frame);                                    // and the 7th frame goes out
  CHECK(interp_hand_sent() == 1);
}

TEST_CASE("7-lane Hermite parity: identical knots ⇒ hand output == leg output, bit for bit") {
  // Mode 1 with the TRANSMITTED v1 (HAS_V1), sampled across the segment. Values
  // chosen to keep BOTH lanes clamp-free (leg vel cap 3.5, leg lead 0.10) so
  // the comparison is of the LADDER, not of the per-lane clamps.
  reset_interp_test();
  seed_hand_encoder();
  const uint64_t t_now = fake_mono_us();
  write_pos_vel(hand_axis(), 0.52f, 0.0f, t_now);
  for (uint8_t i = 0; i < 6; ++i) { axes[i].pos_rev = 0.52f; axes[i].heartbeat_seen = true; }
  float u0[6] = {0.50f, 0.50f, 0.50f, 0.50f, 0.50f, 0.50f};
  float u1[6] = {0.55f, 0.55f, 0.55f, 0.55f, 0.55f, 0.55f};
  float v0[6] = {2.0f, 2.0f, 2.0f, 2.0f, 2.0f, 2.0f};
  float v1l[6] = {2.0f, 2.0f, 2.0f, 2.0f, 2.0f, 2.0f};
  HandKnots hk{0.50f, 0.55f, 0.0f, 2.0f, 0.0f, 2.0f};
  stage_hand(u0, u1, v0, &hk, 1, v1l);
  for (int k = 0; k < 12; ++k) {                  // 12 ticks × 2 ms spans the 25 ms segment
    interp_isr();
    CHECK(interp_hand_lane_active());
    CHECK(axes[HAND_AXIS].target_pos_rev == axes[0].target_pos_rev);
    CHECK(axes[HAND_AXIS].target_vel_rps == axes[0].target_vel_rps);
    fake_advance(INTERP_PERIOD_US);
  }
}

TEST_CASE("7-lane parity holds in Taylor extrapolation and velocity decay (Modes 2/3)") {
  reset_interp_test();
  seed_hand_encoder();
  write_pos_vel(hand_axis(), 0.5f, 0.0f, fake_mono_us());
  for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = 0.5f;
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float v0[6] = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  HandKnots hk{0.5f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f};
  stage_hand(u0, nullptr, v0, &hk, 1);            // no u1 ⇒ Mode 2/3 on every lane
  interp_isr();                                   // latch at dt≈0
  fake_advance(20'000);                           // dt = 0.02 ≤ MAX_EXTRAP (Mode 2)
  interp_isr();
  CHECK(axes[HAND_AXIS].target_pos_rev == axes[0].target_pos_rev);
  CHECK(axes[HAND_AXIS].target_vel_rps == axes[0].target_vel_rps);
  fake_advance((uint64_t)((MAX_EXTRAP_DT_S + EXTRAP_DECAY_DT_S) * 1e6f));   // deep into Mode 3
  interp_isr();
  CHECK(axes[HAND_AXIS].target_pos_rev == axes[0].target_pos_rev);
  CHECK(axes[HAND_AXIS].target_vel_rps == axes[0].target_vel_rps);
  CHECK(std::fabs(axes[HAND_AXIS].target_vel_rps) < 0.05f);   // both decayed to rest
}

TEST_CASE("Mode-1 endpoint velocity rules pinned: transmitted v1 exact; (u2-u1)/T fallback; (u1-u0)/T last") {
  // At s = 1 the Hermite velocity IS the endpoint v1 (dh00=dh01=dh10=0, dh11=1),
  // so sampling the segment end reads the v1 rule directly, on both lanes.
  float zeros[6] = {0, 0, 0, 0, 0, 0};

  SUBCASE("HAS_V1: the TRANSMITTED value, exactly — not a difference of knots") {
    reset_interp_test();
    seed_hand_encoder();
    write_pos_vel(hand_axis(), 0.52f, 0.0f, fake_mono_us());
    for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = 0.52f;
    float u0[6] = {0.50f, 0.50f, 0.50f, 0.50f, 0.50f, 0.50f};
    float u1[6] = {0.55f, 0.55f, 0.55f, 0.55f, 0.55f, 0.55f};
    float v0[6] = {2.0f, 2.0f, 2.0f, 2.0f, 2.0f, 2.0f};
    float v1l[6] = {3.25f, 3.25f, 3.25f, 3.25f, 3.25f, 3.25f};   // ≠ (u1-u0)/T = 2.0
    HandKnots hk{0.50f, 0.55f, 0.0f, 2.0f, 0.0f, 3.25f};
    stage_hand(u0, u1, v0, &hk, 1, v1l);
    interp_isr();                                  // latch
    fake_advance((uint64_t)(SEGMENT_T_S * 1e6f));  // s = 1
    interp_isr();
    CHECK(axes[0].target_vel_rps == doctest::Approx(3.25f).epsilon(1e-5));
    CHECK(axes[HAND_AXIS].target_vel_rps == doctest::Approx(3.25f).epsilon(1e-5));
  }

  SUBCASE("HAS_V1 clear + u2 present: the flown (u2-u1)/SEG_T forward difference") {
    reset_interp_test();
    seed_hand_encoder();
    write_pos_vel(hand_axis(), 0.52f, 0.0f, fake_mono_us());
    for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = 0.52f;
    JbUdp::SetpointPayload sp;
    memset(&sp, 0, sizeof(sp)); sp.frame_knots = 3; sp.committed_knots = 3;
    for (int i = 0; i < 7; ++i) {
      sp.u0[i] = 0.50f; sp.u1[i] = 0.55f;
      sp.u2[i] = 0.62f;                            // (u2-u1)/T = 0.07/0.025 = 2.8
      sp.v0[i] = 2.0f;
    }
    sp.flags = 0x1u | 0x2u | 0x4u;                 // HAS_U1 | HAS_U2 | HAS_HAND, no HAS_V1
    interp_on_setpoint(1, reinterpret_cast<const uint8_t*>(&sp), sizeof(sp));
    interp_isr();
    fake_advance((uint64_t)(SEGMENT_T_S * 1e6f));
    interp_isr();
    CHECK(axes[0].target_vel_rps == doctest::Approx(2.8f).epsilon(1e-4));
    CHECK(axes[HAND_AXIS].target_vel_rps == doctest::Approx(2.8f).epsilon(1e-4));
  }

  SUBCASE("HAS_V1 clear, no u2: the (u1-u0)/SEG_T last resort") {
    reset_interp_test();
    seed_hand_encoder();
    write_pos_vel(hand_axis(), 0.52f, 0.0f, fake_mono_us());
    for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = 0.52f;
    float u0[6] = {0.50f, 0.50f, 0.50f, 0.50f, 0.50f, 0.50f};
    float u1[6] = {0.55f, 0.55f, 0.55f, 0.55f, 0.55f, 0.55f};
    float v0[6] = {2.0f, 2.0f, 2.0f, 2.0f, 2.0f, 2.0f};
    HandKnots hk{0.50f, 0.55f, 0.0f, 2.0f, 0.0f, 0.0f};
    stage_hand(u0, u1, v0, &hk, 1);
    interp_isr();
    fake_advance((uint64_t)(SEGMENT_T_S * 1e6f));
    interp_isr();
    CHECK(axes[0].target_vel_rps == doctest::Approx(2.0f).epsilon(1e-4));   // (0.55-0.50)/0.025
    CHECK(axes[HAND_AXIS].target_vel_rps == doctest::Approx(2.0f).epsilon(1e-4));
  }
}

TEST_CASE("NORMATIVE falling edge: HAS_HAND falls while leg frames continue ⇒ the hand DECAYS, never holds v1") {
  // The Phase 2 review carry-in, pinned. Frame 1 carries a hand segment ending
  // at v1 = 10 rev/s; every later frame is hand-less while the LEG stream stays
  // fresh. Without the per-lane knot clock the hand would sit at Mode 1's s = 1
  // forever, commanding the endpoint with vel_ff = v1 — hold-at-last-command.
  // Required: segment completes, extrapolates ≤ MAX_EXTRAP, then vel → 0.
  reset_interp_test();
  seed_hand_encoder();
  write_pos_vel(hand_axis(), 5.0f, 0.0f, fake_mono_us());
  for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = 0.5f;
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float u1[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  float v1l[6] = {0, 0, 0, 0, 0, 0};
  HandKnots hk{5.0f, 5.1f, 0.0f, 4.0f, 0.0f, 10.0f};
  stage_hand(u0, u1, zeros, &hk, 1, v1l);
  interp_isr();                                   // latch the hand-bearing frame
  CHECK(interp_hand_lane_active());

  // The falling edge: a fresh LEG frame with no hand channel.
  fake_advance(INTERP_PERIOD_US);
  stage(u0, u1, zeros, zeros, 2);
  interp_isr();
  CHECK(interp_hand_lane_active());               // lane still holds its own knot

  // Just past the hand segment end: still moving (the segment completed and the
  // endpoint state carries it into extrapolation — NOT frozen mid-segment).
  fake_advance((uint64_t)(SEGMENT_T_S * 1e6f));
  interp_isr();
  CHECK(std::fabs(axes[HAND_AXIS].target_vel_rps) > 1.0f);

  // Deep past MAX_EXTRAP + DECAY (measured from the hand's own knot): decayed.
  fake_advance((uint64_t)((MAX_EXTRAP_DT_S + EXTRAP_DECAY_DT_S + 0.01f) * 1e6f));
  interp_isr();
  CHECK(std::fabs(axes[HAND_AXIS].target_vel_rps) < 0.01f);   // vel_ff decayed to zero
  CHECK(std::fabs(axes[HAND_AXIS].target_vel_rps - 10.0f) > 5.0f);  // decisively NOT the held v1
  const float settled = axes[HAND_AXIS].target_pos_rev;
  // ~5.1 (endpoint) + 10·0.05 (extrap) + 10·DECAY/2 (decay distance) = 5.9
  CHECK(settled == doctest::Approx(5.9f).epsilon(0.02));
  fake_advance(INTERP_PERIOD_US);
  interp_isr();
  CHECK(axes[HAND_AXIS].target_pos_rev == doctest::Approx(settled));  // at rest, holding
}

TEST_CASE("guard separation: the LEG constants never touch axis 6") {
  SUBCASE("lead clamp: 1.5 rev of hand deviation passes (band 2.0), the same leg deviation clamps at 0.10") {
    reset_interp_test();
    seed_hand_encoder();
    write_pos_vel(hand_axis(), 1.0f, 0.0f, fake_mono_us());
    axes[0].pos_rev = 1.0f; axes[0].heartbeat_seen = true;
    float u0[6] = {2.5f, 0.07f, 0.07f, 0.07f, 0.07f, 0.07f};   // leg 0: 1.5 rev ahead
    float zeros[6] = {0, 0, 0, 0, 0, 0};
    HandKnots hk{2.5f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};          // hand: same 1.5 rev ahead
    stage_hand(u0, nullptr, zeros, &hk, 1);
    interp_isr();
    CHECK(axes[0].target_pos_rev == doctest::Approx(1.0f + MAX_LEAD_REV));       // leg clamped at 0.10
    CHECK(axes[HAND_AXIS].target_pos_rev == doctest::Approx(2.5f));              // hand passes
    CHECK((interp_lead_clamp_mask() & 0x01u) != 0);
    CHECK((interp_lead_clamp_mask() & 0x40u) == 0);            // hand bit clear
    CHECK(interp_hand_lead_clamp_ticks() == 0);
  }

  SUBCASE("hand lead clamp binds at MAX_LEAD_HAND_REV, sets mask bit 6 + the lead-duty counter") {
    reset_interp_test();
    seed_hand_encoder();
    write_pos_vel(hand_axis(), 1.0f, 0.0f, fake_mono_us());
    float u0[6] = {0.07f, 0.07f, 0.07f, 0.07f, 0.07f, 0.07f};
    float zeros[6] = {0, 0, 0, 0, 0, 0};
    for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = 0.07f;
    HandKnots hk{4.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};          // 3.0 rev ahead of fb 1.0
    stage_hand(u0, nullptr, zeros, &hk, 1);
    interp_isr();
    CHECK(axes[HAND_AXIS].target_pos_rev == doctest::Approx(1.0f + MAX_LEAD_HAND_REV));
    CHECK((interp_lead_clamp_mask() & 0x40u) != 0);
    // FW 18: output is SUPPRESSED here (this subcase never arms it), so the
    // clamp binds, the mask bit sets and the residual is observed — but the
    // CUMULATIVE counters stay at zero, because nothing reached the wire. The
    // transmitting case is the "a TRANSMITTING stage does count…" test below.
    CHECK(interp_hand_lead_clamp_ticks() == 0);
    CHECK(interp_hand_dev_over_ticks() == 0);
    // The deviation verdict still saw the RAW 3.0 rev residual (> 2.5).
    CHECK(interp_hand_dev_max() == doctest::Approx(3.0f).epsilon(0.01));
  }

  SUBCASE("vel_ff cap is 300 (HAND_VELFF_LIMIT_RPS), not the legs' 3.5") {
    reset_interp_test();
    seed_hand_encoder();
    write_pos_vel(hand_axis(), 1.0f, 0.0f, fake_mono_us());
    float u0[6] = {0.07f, 0.07f, 0.07f, 0.07f, 0.07f, 0.07f};
    float zeros[6] = {0, 0, 0, 0, 0, 0};
    for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = 0.07f;
    SUBCASE("50 rev/s passes untouched (the legs' cap would crush it 14×)") {
      HandKnots hk{1.0f, 0.0f, 0.0f, 50.0f, 0.0f, 0.0f};
      stage_hand(u0, nullptr, zeros, &hk, 1);
      interp_isr();
      CHECK(axes[HAND_AXIS].target_vel_rps == doctest::Approx(50.0f));
    }
    SUBCASE("350 rev/s is bounded to 300") {
      HandKnots hk{1.0f, 0.0f, 0.0f, 350.0f, 0.0f, 0.0f};
      stage_hand(u0, nullptr, zeros, &hk, 1);
      interp_isr();
      CHECK(axes[HAND_AXIS].target_vel_rps == doctest::Approx(HAND_VELFF_LIMIT_RPS));
    }
  }

  SUBCASE("hand stroke clip is [0, HAND_MOTOR_MAX_POSITION] (10.501), never the leg stroke table") {
    reset_interp_test();
    seed_hand_encoder();
    write_pos_vel(hand_axis(), 10.5f, 0.0f, fake_mono_us());
    float u0[6] = {0.07f, 0.07f, 0.07f, 0.07f, 0.07f, 0.07f};
    float zeros[6] = {0, 0, 0, 0, 0, 0};
    for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = 0.07f;
    HandKnots hk{12.0f, 0.0f, 0.0f, 5.0f, 0.0f, 0.0f};         // past the metal
    stage_hand(u0, nullptr, zeros, &hk, 1);
    interp_isr();
    CHECK(axes[HAND_AXIS].target_pos_rev == doctest::Approx(HAND_MOTOR_MAX_POSITION));
    CHECK(axes[HAND_AXIS].target_vel_rps == doctest::Approx(0.0f));   // FF zeroed at the stop
  }
}

TEST_CASE("hand lane never transmits before the first axis-6 encoder frame (unseen skip, counted)") {
  reset_interp_test();
  seed_hand_encoder();
  axes[0].heartbeat_seen = true;
  axes[0].pos_rev = 0.5f;
  interp_set_output_enabled(true);
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  HandKnots hk{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  stage_hand(u0, nullptr, zeros, &hk, 1);
  hand_axis().pos_timestamp_us = 0;               // never seen (the switch's fresh sample expired conceptually)
  fake_clear_sent();
  interp_isr();
  CHECK(interp_hand_unseen_skips() == 1);
  bool hand_streamed_frame = false;
  for (size_t i = 0; i < fake_sent_count(); ++i)
    if (ODrive::axis_of(fake_sent_at(i).id) == HAND_AXIS) hand_streamed_frame = true;
  CHECK_FALSE(hand_streamed_frame);
  CHECK(fake_sent_count_cmd(CMD_SETPOS) == 1);    // the leg still streamed
}

TEST_CASE("the 7th frame rides the burst: axis-6 set_input_pos, byte-exact, zero torque, TxCls::LEGS") {
  reset_interp_test();
  seed_hand_encoder();
  write_pos_vel(hand_axis(), 1.0f, 0.0f, fake_mono_us());
  axes[HAND_AXIS].heartbeat_seen = true;
  axes[0].heartbeat_seen = true;
  axes[0].pos_rev = 0.5f;
  interp_set_output_enabled(true);
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  HandKnots hk{1.0f, 1.02f, 0.0f, 0.8f, 0.0f, 0.8f};
  float v1l[6] = {0, 0, 0, 0, 0, 0};
  stage_hand(u0, u0, zeros, &hk, 1, v1l);   // legs hold at u0 (u1 == u0)
  fake_clear_sent();
  interp_isr();
  CHECK(interp_hand_sent() == 1);
  size_t hand_i = SIZE_MAX;
  for (size_t i = 0; i < fake_sent_count(); ++i)
    if (ODrive::axis_of(fake_sent_at(i).id) == HAND_AXIS) hand_i = i;
  REQUIRE(hand_i != SIZE_MAX);
  CHECK(fake_sent_at(hand_i).cls == TxCls::LEGS);   // the 7th interpolated axis, not a hand_ops dispatch
  const auto expect = ODrive::encode_leg_setpoint(
      HAND_AXIS, axes[HAND_AXIS].target_pos_rev, axes[HAND_AXIS].target_vel_rps, 0.0f);
  CHECK(fake_sent_at(hand_i).id == expect.id);
  CHECK(memcmp(fake_sent_at(hand_i).buf, expect.buf, 8) == 0);
  // torque bytes (int16 at [6..7]) are hard zero on the hand lane in FW 17.
  CHECK(fake_sent_at(hand_i).buf[6] == 0);
  CHECK(fake_sent_at(hand_i).buf[7] == 0);
}


// (A test named "a latched hand lane goes INERT the tick the latch returns to
// LEGACY" lived here until FW 21. It asserted the mastery latch's own
// dual-master fence; with the latch and the Platform stroke engine deleted
// there is no second master and no second gate, so the case has no subject.
// The falling-edge decay, the arm-edge latch clear and the unseen-skip — the
// rules that actually bound a stale hand lane — are asserted above and below.)

// ═══════════════════════════════════════════════════════════════════════════
//  2026-09-02 adversarial-review fixes — hand-lane session hygiene + slew split
// ═══════════════════════════════════════════════════════════════════════════
//  interp_reset() has no runtime caller, so the hand-lane latch used to persist
//  across armed SESSIONS: a later hand-less armed session found the ancient
//  latch alive and replayed its decayed
//  hold as a live 7th frame. The fix clears the lane on the s_output_enabled
//  false→true edge (before the staging consume, so a live stream's pending
//  HAS_HAND frame re-latches the same tick) — a fresh HAS_HAND latch per armed
//  session, by construction.

TEST_CASE("arm-edge clears a stale hand latch: a hand-less re-armed session is INERT (2026-09-02 fix)") {
  reset_interp_test();
  seed_hand_encoder();
  write_pos_vel(hand_axis(), 1.0f, 0.0f, fake_mono_us());
  axes[HAND_AXIS].heartbeat_seen = true;
  axes[0].heartbeat_seen = true; axes[0].pos_rev = 0.5f;
  interp_set_output_enabled(true);
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  HandKnots hk{1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  stage_hand(u0, u0, zeros, &hk, 1);        // armed session 1: hand-bearing
  interp_isr();                             // edge clear, then the fresh frame re-latches
  CHECK(interp_hand_lane_active());
  CHECK(interp_hand_sent() == 1);

  // Session 1 ends: disarm (output gated off).
  interp_set_output_enabled(false);
  fake_advance(INTERP_PERIOD_US);
  interp_isr();

  // Session 2: re-arm HAND-LESS — the (c2) node
  // fold runs the hand preamble on the latch alone, no hand knots needed, so
  // this is exactly the stale-replay window. The lane must stay inert.
  hand_axis().target_pos_rev = -3.0f;       // sentinel: must stay untouched
  interp_set_output_enabled(true);
  fake_clear_sent();
  uint16_t seq = 2;
  for (int k = 0; k < 5; ++k) {
    fake_advance(INTERP_PERIOD_US);
    stage(u0, nullptr, zeros, zeros, seq++);   // fresh LEG frames, no hand channel
    interp_isr();
  }
  CHECK_FALSE(interp_hand_lane_active());
  CHECK(interp_hand_sent() == 1);           // no 7th frame in session 2
  bool hand_streamed_frame = false;
  for (size_t i = 0; i < fake_sent_count(); ++i)
    if (ODrive::axis_of(fake_sent_at(i).id) == HAND_AXIS) hand_streamed_frame = true;
  CHECK_FALSE(hand_streamed_frame);
  CHECK(hand_axis().target_pos_rev == doctest::Approx(-3.0f));   // untouched
  CHECK(fake_sent_count_cmd(CMD_SETPOS) == 5u);   // the leg stream ran all five ticks
}

TEST_CASE("stale latch + LEGACY→STREAMED round trip: still inert after re-arm until a FRESH HAS_HAND knot (2026-09-02 fix)") {
  reset_interp_test();
  seed_hand_encoder();                      // hand settled at the 0.0 rest
  axes[HAND_AXIS].heartbeat_seen = true;
  axes[0].heartbeat_seen = true; axes[0].pos_rev = 0.5f;
  interp_set_output_enabled(true);
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  HandKnots hk{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};   // hold at the rest position
  stage_hand(u0, u0, zeros, &hk, 1);
  interp_isr();
  CHECK(interp_hand_sent() == 1);

  // Disarm — the stale knot state rides across the disarm/re-arm boundary.
  interp_set_output_enabled(false);
  fake_advance(INTERP_PERIOD_US);
  interp_isr();
  seed_hand_encoder();                      // encoder still fresh

  // Re-arm: the stale session-1 latch must NOT go live again.
  interp_set_output_enabled(true);
  fake_clear_sent();
  fake_advance(INTERP_PERIOD_US);
  stage(u0, nullptr, zeros, zeros, 2);      // hand-less frame
  interp_isr();                             // the arm edge — stale latch cleared
  CHECK_FALSE(interp_hand_lane_active());
  CHECK(interp_hand_sent() == 1);           // still inert …

  // … until a FRESH HAS_HAND knot latches the lane for THIS session.
  fake_advance(INTERP_PERIOD_US);
  stage_hand(u0, nullptr, zeros, &hk, 3);
  interp_isr();
  CHECK(interp_hand_lane_active());
  CHECK(interp_hand_sent() == 2);
}

TEST_CASE("per-axis-group recovery slew: legs resume full FF while the hand still slews (2026-09-02 fix)") {
  // Pre-fix the hand joined the recovery slew under the legs' shared all_done:
  // every output-enable edge held ALL SIX LEGS at vel_ff = torque_ff = 0 for
  // the up-to-~2 s a 2.0 rev hand excursion takes at the 1 rev/s slew speed
  // (was ~0.1 s legs-only). Post-fix the leg set hands back on its OWN
  // convergence; the hand converges on its own flag, clock and speed ramp.
  reset_interp_test();
  seed_hand_encoder();
  write_pos_vel(hand_axis(), 0.0f, 0.0f, fake_mono_us());
  axes[HAND_AXIS].heartbeat_seen = true;
  for (uint8_t i = 0; i < NUM_LEGS; ++i) { axes[i].heartbeat_seen = true; axes[i].pos_rev = 0.5f; }
  interp_set_output_enabled(true);
  JbUdp::SetpointPayload sp; memset(&sp, 0, sizeof(sp)); sp.frame_knots = 3; sp.committed_knots = 3;
  for (int i = 0; i < 6; ++i) { sp.u0[i] = 0.5f; sp.torque_ff[i] = 0.1f; }   // legs AT their encoders, real FF
  sp.u0[HAND_AXIS] = 1.5f;                  // hand commanded 1.5 rev away (inside the 2.0 lead band)
  sp.flags = 0x4u;                          // HAS_HAND, no u1 (Mode-2/3 hold)
  interp_on_setpoint(1, reinterpret_cast<const uint8_t*>(&sp), sizeof(sp));

  // The output-enable edge tick: the pending frame re-latches after the edge
  // clear; the LEG set is already converged (cmd == encoder) so the leg slew
  // disarms this same tick, while the hand starts its own bounded ramp.
  interp_isr();
  CHECK_FALSE(s_recover_slewing);
  CHECK(s_hand_recover_slewing);

  // Next tick: legs stream NORMAL commands — torque FF restored — while the
  // hand is still slewing toward its 1.5 rev command.
  fake_advance(INTERP_PERIOD_US);
  interp_isr();
  CHECK(s_hand_recover_slewing);
  CHECK(axes[0].target_torque_Nm == doctest::Approx(0.1f));   // THE fix: FF back while the hand slews
  CHECK(axes[HAND_AXIS].target_pos_rev < 0.5f);               // hand still far from 1.5

  // Drive the hand to convergence on its own clock; the legs keep full FF the
  // whole way and the hand's slew velocity stays bounded.
  float max_hand_vel = 0.0f;
  bool legs_ff_held = true;
  int ticks = 0;
  while (s_hand_recover_slewing && ticks < 2000) {
    fake_advance(INTERP_PERIOD_US);
    interp_isr();
    const float av = std::fabs(axes[HAND_AXIS].target_vel_rps);
    if (av > max_hand_vel) max_hand_vel = av;
    if (std::fabs(axes[0].target_torque_Nm - 0.1f) > 1e-4f) legs_ff_held = false;
    ++ticks;
  }
  CHECK_FALSE(s_hand_recover_slewing);
  CHECK(ticks < 2000);
  CHECK(legs_ff_held);
  CHECK(max_hand_vel <= RECOVER_SLEW_VEL_RPS + 1e-3f);
  CHECK(axes[HAND_AXIS].target_pos_rev == doctest::Approx(1.5f).epsilon(0.01));
}

// ═══ FW 18: the hand counter gate + `hand7 reset` ════════════════════════════
//
//  The [hand7] lead / dev_over counters are cumulative and boot-zero, and the
//  runbook reads them as ABSOLUTES ("non-zero lead during a throw ⇒ hard-abort
//  the sitting"). Until FW 18 they counted every tick the lane computed, whether
//  or not the resulting frame reached the wire — so an aborted stage (an E-STOP
//  latch, a cold-start move, a bench stage stopped early) left them non-zero
//  forever and the abort rule was unfalsifiable: every reading had to be
//  differenced across the stage by hand. Gated on the SAME
//  `s_output_enabled && !coldstart` condition as the TX, a suppressed lane
//  counts nothing and an absolute read means something again.

// Park the encoder at 0 and command the hand far away, so the deviation exceeds
// MAX_DEVIATION_HAND_REV (2.5) AND the lead clamp exceeds MAX_LEAD_HAND_REV
// (2.0) on every tick the lane computes.
static void stage_hand_far_from_encoder(uint16_t seq) {
  static const float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  static const float zeros[6] = {0, 0, 0, 0, 0, 0};
  HandKnots hk{6.0f, 6.0f, 0.0f, 0.0f, 0.0f, 0.0f};   // 6 rev away from fb = 0
  stage_hand(u0, u0, zeros, &hk, seq);
}

TEST_CASE("an ABORTED (output-suppressed) stage leaves the hand counters at ZERO") {
  reset_interp_test();
  seed_hand_encoder();
  axes[HAND_AXIS].heartbeat_seen = true;
  axes[0].heartbeat_seen = true; axes[0].pos_rev = 0.5f;
  write_pos_vel(hand_axis(), 0.0f, 0.0f, fake_mono_us());

  interp_set_output_enabled(false);          // the stage aborted / guard latched
  uint16_t seq = 1;
  for (int k = 0; k < 20; ++k) {
    fake_advance(INTERP_PERIOD_US);
    write_pos_vel(hand_axis(), 0.0f, 0.0f, fake_mono_us());   // keep fb fresh
    stage_hand_far_from_encoder(seq++);
    interp_isr();
  }
  // The lane really did compute (this is not a vacuous pass): the residual is
  // observed and huge — it is only the CUMULATIVE counters that are gated.
  CHECK(interp_hand_lane_active());
  CHECK(interp_hand_dev_last() > MAX_DEVIATION_HAND_REV);
  CHECK(interp_hand_lead_clamp_ticks() == 0u);
  CHECK(interp_hand_dev_over_ticks() == 0u);
  // …and nothing reached the wire, which is what the counters now mean.
  bool hand_frame = false;
  for (size_t i = 0; i < fake_sent_count(); ++i)
    if (ODrive::axis_of(fake_sent_at(i).id) == HAND_AXIS) hand_frame = true;
  CHECK_FALSE(hand_frame);
}

TEST_CASE("a TRANSMITTING stage does count the lead clamp and the dev_over ticks") {
  reset_interp_test();
  seed_hand_encoder();
  axes[HAND_AXIS].heartbeat_seen = true;
  axes[0].heartbeat_seen = true; axes[0].pos_rev = 0.5f;
  write_pos_vel(hand_axis(), 0.0f, 0.0f, fake_mono_us());

  interp_set_output_enabled(true);
  uint16_t seq = 1;
  for (int k = 0; k < 5; ++k) {
    fake_advance(INTERP_PERIOD_US);
    write_pos_vel(hand_axis(), 0.0f, 0.0f, fake_mono_us());
    stage_hand_far_from_encoder(seq++);
    interp_isr();
  }
  CHECK(interp_hand_lead_clamp_ticks() == 5u);
  CHECK(interp_hand_dev_over_ticks() == 5u);
  CHECK(interp_hand_sent() == 5u);
}

TEST_CASE("coldstart (homing_active) suppresses the hand counter gate exactly like output-disabled") {
  // The counter gate is `s_output_enabled && !coldstart`
  // (leg_interp.cpp's `out_en && !coldstart`). The output-disabled leg of the
  // gate is covered above (the ABORTED-stage test); this pins the OTHER leg —
  // homing_active() true with output ENABLED must also leave the counters at
  // zero, because a cold-start move (leg_homing's SETUP owning axis 6) holds
  // the streamed lane's command off the wire regardless of s_output_enabled.
  reset_interp_test();
  seed_hand_encoder();
  axes[HAND_AXIS].heartbeat_seen = true;
  axes[0].heartbeat_seen = true; axes[0].pos_rev = 0.5f;
  write_pos_vel(hand_axis(), 0.0f, 0.0f, fake_mono_us());

  interp_set_output_enabled(true);
  fake_set_homing(true);
  uint16_t seq = 1;
  for (int k = 0; k < 20; ++k) {
    fake_advance(INTERP_PERIOD_US);
    write_pos_vel(hand_axis(), 0.0f, 0.0f, fake_mono_us());
    stage_hand_far_from_encoder(seq++);
    interp_isr();
  }
  // Non-vacuity: the lane really did compute a huge residual throughout —
  // it is only the CUMULATIVE counters that coldstart gates.
  CHECK(interp_hand_dev_last() > MAX_DEVIATION_HAND_REV);
  CHECK(interp_hand_lead_clamp_ticks() == 0u);
  CHECK(interp_hand_dev_over_ticks() == 0u);
  CHECK(interp_hand_sent() == 0u);

  // Coldstart falling is the same kind of edge as output re-enabling: the very
  // next tick counts.
  fake_set_homing(false);
  fake_advance(INTERP_PERIOD_US);
  write_pos_vel(hand_axis(), 0.0f, 0.0f, fake_mono_us());
  stage_hand_far_from_encoder(seq++);
  interp_isr();
  CHECK(interp_hand_lead_clamp_ticks() == 1u);
  CHECK(interp_hand_dev_over_ticks() == 1u);
  CHECK(interp_hand_sent() == 1u);
}

TEST_CASE("hand7 reset zeroes the counters and residual, and NOT the arm state") {
  reset_interp_test();
  seed_hand_encoder();
  axes[HAND_AXIS].heartbeat_seen = true;
  axes[0].heartbeat_seen = true; axes[0].pos_rev = 0.5f;
  write_pos_vel(hand_axis(), 0.0f, 0.0f, fake_mono_us());
  interp_set_output_enabled(true);
  uint16_t seq = 1;
  for (int k = 0; k < 4; ++k) {
    fake_advance(INTERP_PERIOD_US);
    write_pos_vel(hand_axis(), 0.0f, 0.0f, fake_mono_us());
    stage_hand_far_from_encoder(seq++);
    interp_isr();
  }
  interp_set_hand_dev_guard_armed(true);              // the second sitting's state
  REQUIRE(interp_hand_lead_clamp_ticks() > 0u);
  REQUIRE(interp_hand_dev_over_ticks() > 0u);
  REQUIRE(interp_hand_sent() > 0u);

  CHECK(interp_hand7_console("hand7 reset"));         // the verb is recognised

  CHECK(interp_hand_lead_clamp_ticks() == 0u);
  CHECK(interp_hand_dev_over_ticks() == 0u);
  CHECK(interp_hand_sent() == 0u);
  CHECK(interp_hand_dev_last() == doctest::Approx(0.0f));
  CHECK(interp_hand_dev_max() == doctest::Approx(0.0f));
  CHECK(interp_hand_dev_trip_dev() == doctest::Approx(0.0f));
  // A diagnostic verb must never be a control action: the guard stays ARMED and
  // the lane keeps its knot state, so a reset mid-sitting cannot silently
  // disarm the E-STOP the sitting is relying on.
  CHECK(interp_hand_dev_guard_armed());
  CHECK(interp_hand_lane_active());

  // And it keeps counting afterwards, from zero.
  fake_advance(INTERP_PERIOD_US);
  write_pos_vel(hand_axis(), 0.0f, 0.0f, fake_mono_us());
  stage_hand_far_from_encoder(seq++);
  interp_isr();
  CHECK(interp_hand_lead_clamp_ticks() == 1u);
}

TEST_CASE("hand7 reset does not swallow an unrelated console line") {
  CHECK_FALSE(interp_hand7_console("hand7 resetx"));
  CHECK_FALSE(interp_hand7_console("gpio"));
}

TEST_CASE("hand7 observe lasts ONE armed session: the disarm edge re-arms the deviation guard (FW 21)") {
  // Owner decision 2026-09-11: the guard boots ARMED; `hand7 observe` is a bench
  // read, and the guard must never be left off for the NEXT session by an
  // operator who forgot `hand7 arm`. The re-arm is the true→false output-enable
  // edge, not the arm edge, so the observed session itself stays observed.
  interp_reset();
  CHECK(interp_hand_dev_guard_armed() == true);            // power-on value
  interp_set_hand_dev_guard_armed(false);                  // `hand7 observe` before the stage
  interp_set_output_enabled(true);                         // arm edge: still observing
  CHECK(interp_hand_dev_guard_armed() == false);
  interp_set_output_enabled(true);                         // idempotent re-assert: no edge
  CHECK(interp_hand_dev_guard_armed() == false);
  interp_set_output_enabled(false);                        // disarm edge: back to ARMED
  CHECK(interp_hand_dev_guard_armed() == true);
  interp_set_output_enabled(false);                        // no edge, stays ARMED
  CHECK(interp_hand_dev_guard_armed() == true);
  interp_set_hand_dev_guard_armed(false);                  // `hand7 observe` while disarmed...
  interp_set_output_enabled(true);
  CHECK(interp_hand_dev_guard_armed() == false);           // ...covers the next session...
  interp_set_output_enabled(false);
  CHECK(interp_hand_dev_guard_armed() == true);            // ...and only that one.
}

// ═══ FW 22 scheduled (stamped) playback ══════════════════════════════════════
// The compiled mirror of tests/firmware/test_sched_c2_twin.py's key scenarios.
// Float32 on the host, so these assert against the analytic Hermite with a
// float tolerance, not bit-exactness (the twin carries the float64 claims).

// A C2 knot plan: accel linear between knots (the twin's c2_plan).
struct C2Plan { double p[64], v[64], a[64]; };
static C2Plan make_c2_plan(double amp_a, int period, double p0) {
  C2Plan P{};
  const double T = SEGMENT_T_S;
  for (int k = 0; k < 64; ++k) P.a[k] = amp_a * std::sin(2.0 * M_PI * k / period);
  P.v[0] = -amp_a * period * T / (2.0 * M_PI);
  P.p[0] = p0;
  for (int k = 0; k < 63; ++k) {
    P.v[k + 1] = P.v[k] + T * (P.a[k] + P.a[k + 1]) / 2.0;
    P.p[k + 1] = P.p[k] + T * P.v[k] + T * T * (P.a[k] / 3.0 + P.a[k + 1] / 6.0);
  }
  return P;
}
static void plan_ref(const C2Plan& P, uint64_t t0, uint64_t now, double& p, double& v, double& a) {
  const double tau = (double)(int64_t)(now - t0) / (SEGMENT_T_S * 1e6);
  const int k = (int)std::floor(tau);
  const double s = tau - k, T = SEGMENT_T_S, d = P.p[k + 1] - P.p[k];
  const double s2 = s * s, s3 = s2 * s;
  p = P.p[k] + (s3 - 2 * s2 + s) * T * P.v[k] + (-2 * s3 + 3 * s2) * d + (s3 - s2) * T * P.v[k + 1];
  v = (-6 * s2 + 6 * s) * d / T + (3 * s2 - 4 * s + 1) * P.v[k] + (3 * s2 - 2 * s) * P.v[k + 1];
  a = ((6 - 12 * s) * d / T + (6 * s - 4) * P.v[k] + (6 * s - 2) * P.v[k + 1]) / T;
}

// Stage a stamped frame: hand knots k..k+2 of P, legs flat at 0.5 (clamp-free).
static void stage_sched_frame(uint16_t seq, const C2Plan& P, int k, uint64_t t0,
                              uint32_t flags = 0x3Fu /* U1|U2|HAND|V1|V2|SCHED */) {
  JbUdp::SetpointPayload sp;
  memset(&sp, 0, sizeof(sp)); sp.frame_knots = 3; sp.committed_knots = 3;
  for (int i = 0; i < 6; ++i) { sp.u0[i] = sp.u1[i] = sp.u2[i] = 0.5f; }
  sp.u0[6] = (float)P.p[k];     sp.u1[6] = (float)P.p[k + 1]; sp.u2[6] = (float)P.p[k + 2];
  sp.v0[6] = (float)P.v[k];     sp.v1[6] = (float)P.v[k + 1]; sp.v2[6] = (float)P.v[k + 2];
  sp.accel[6] = (float)P.a[k];
  sp.flags = flags;
  sp.t_origin_us = t0 + (uint64_t)k * 25'000u;
  interp_on_setpoint(seq, reinterpret_cast<const uint8_t*>(&sp), sizeof(sp));
}

// Drive ticks [from, to): ingest frames whose arrival <= now, ISR, then park the
// hand encoder on the command (keeps the lead clamp out of the comparison).
struct SchedRun {
  std::vector<std::pair<uint64_t, int>> ev;   // (arrival wall us, k)
  size_t ei = 0;
  uint16_t seq = 1;
};
static void sched_ticks(SchedRun& r, const C2Plan& P, uint64_t t0, uint64_t to,
                        const std::function<void(uint64_t)>& per_tick) {
  while (fake_wall_us() < to) {
    while (r.ei < r.ev.size() && r.ev[r.ei].first <= fake_wall_us()) stage_sched_frame(r.seq++, P, r.ev[r.ei++].second, t0);
    interp_isr();
    if (interp_hand_lane_active()) write_pos_vel(hand_axis(), axes[HAND_AXIS].target_pos_rev, 0.0f, fake_mono_us());
    per_tick(fake_wall_us());
    fake_advance(INTERP_PERIOD_US);
  }
}

TEST_CASE("FW 22 scheduled: stamped frames with late arrivals + a dropped frame replay the plan (hand pos, vel, a_cmd)") {
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  const uint64_t t0 = 1'100'000;   // wall stamp of knot 0 (fake wall == mono)
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());   // encoder on the plan (lead clamp out of the way)
  SchedRun r;
  uint64_t prev = 0;
  for (int k = 0; k < 40; ++k) {
    // One dropped frame. Frame 22's cover ends at 24T where the Hand moves DOWN at
    // ~72 rev/s through a = 0 (the grace rides it, and the rejoin's knot-jerk change
    // is ~0, as it was at the pre-FW 37 drop of 17); a drop where the Hand moves UP
    // faster than HAND_C1_STOP_MIN_UP_VEL_RPS (17: 18T at +72 rev/s) keeps only the
    // 14 ms (FW 39; 6 ms at FW 37) HAND_C1_STOP_GRACE_US before its C1 stop (FW 37, BUG-55; the twin's
    // ..._rides_the_short_grace_or_meets_the_c1_stop pins both sides of that case).
    if (k == 23) continue;
    const uint64_t late = (uint64_t)(1 + (k * 7919) % 15) * 1000u;   // 1..15 ms AFTER the stamp (emit lead 0)
    uint64_t arr = t0 + (uint64_t)k * 25'000u + late;
    if (arr < prev) arr = prev;
    r.ev.push_back({arr, k});
    prev = arr;
  }
  uint32_t checked = 0;
  float max_da_step = 0.0f, prev_a = 0.0f;
  bool have_prev = false;
  sched_ticks(r, P, t0, t0 + 38u * 25'000u, [&](uint64_t now) {
    if (!interp_hand_lane_active()) return;
    CHECK(interp_sched_phase(1) == 1);                            // never exhausted
    double pr, vr, ar;
    plan_ref(P, t0, now, pr, vr, ar);
    // Frame 23 is dropped: frame 22's span-2 cubic continues (the grace) from 24T
    // until frame 24 lands (≤ 15 ms + one tick) — bounded there, exact elsewhere.
    const uint64_t g0 = t0 + 24u * 25'000u;
    if (now >= g0 && now < g0 + 18'000u) {
      CHECK(std::fabs(axes[HAND_AXIS].target_pos_rev - pr) < SCHED_RESUME_TOL_POS_HAND_REV);
      CHECK(std::fabs(axes[HAND_AXIS].target_vel_rps - vr) < SCHED_RESUME_TOL_VEL_HAND_RPS);
      CHECK(std::fabs(interp_hand_a_cmd() - ar) < SCHED_RESUME_TOL_ACC_HAND_RPS2);
    } else {
      CHECK(std::fabs(axes[HAND_AXIS].target_pos_rev - pr) < 2e-3);
      CHECK(std::fabs(axes[HAND_AXIS].target_vel_rps - vr) < 2e-2);
      CHECK(std::fabs(interp_hand_a_cmd() - ar) < 1.0);
    }
    const float a = interp_hand_a_cmd();
    if (have_prev && std::fabs(a - prev_a) > max_da_step) max_da_step = std::fabs(a - prev_a);
    prev_a = a; have_prev = true;
    ++checked;
  });
  CHECK(checked > 400);
  CHECK(interp_sched_phase(1) == 1);
  CHECK(interp_sched_stops() == 0);
  CHECK(interp_sched_expired() == 0);
  // plan jerk ≈ 1500·2π/12/0.025 ≈ 31 400 rev/s³ ⇒ ≤ ~63 rev/s² per 2 ms tick
  CHECK(max_da_step < 70.0f);
}

TEST_CASE("FW 38 frame-age census: window max + 25/50/70 ms buckets at queue entry, read-and-reset (BUG-58)") {
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  int32_t mx = 0;
  uint16_t b[4] = { 9, 9, 9, 9 };
  interp_sched_rx_age_take(&mx, b);   // drain whatever an earlier case left in the window
  interp_sched_rx_age_take(&mx, b);
  CHECK(mx == INT32_MIN);             // empty window: the no-frame sentinel, zero counts
  CHECK((b[0] == 0 && b[1] == 0 && b[2] == 0 && b[3] == 0));
  fake_advance(500'000);
  const uint64_t now = fake_wall_us();   // fake wall == mono, so age = now - stamp exactly
  // Window 1: a frame 5 ms AHEAD of its stamp, one exactly on the 25 ms edge, one
  // at 40 ms, one at 90 ms (past cover + grace at arrival). No ISR runs, so the
  // four distinct stamps fill the SCHED_QUEUE_LEN = 4 queue without overflow.
  stage_sched_frame(1, P, 0, now + 5'000);
  stage_sched_frame(2, P, 0, now - 25'000);
  stage_sched_frame(3, P, 0, now - 40'000);
  stage_sched_frame(4, P, 0, now - 90'000);
  interp_sched_rx_age_take(&mx, b);
  CHECK(mx == 90'000);
  CHECK(b[0] == 2); CHECK(b[1] == 1); CHECK(b[2] == 0); CHECK(b[3] == 1);
  // Window 2 is fresh: one 60 ms frame (the full queue drops its oldest stamp,
  // the census still counts the arrival) lands in the 50-70 bucket alone.
  stage_sched_frame(5, P, 0, now - 60'000);
  interp_sched_rx_age_take(&mx, b);
  CHECK(mx == 60'000);
  CHECK(b[0] == 0); CHECK(b[1] == 0); CHECK(b[2] == 1); CHECK(b[3] == 0);
  CHECK(interp_sched_q_overflow() >= 1);
  interp_sched_rx_age_take(&mx, b);
  CHECK(mx == INT32_MIN);
  CHECK((b[0] == 0 && b[1] == 0 && b[2] == 0 && b[3] == 0));
}

TEST_CASE("FW 22 scheduled: hand == leg parity on identical stamped knots (the parity anchor, scheduled path)") {
  reset_interp_test();
  seed_hand_encoder();
  write_pos_vel(hand_axis(), 0.52f, 0.0f, fake_mono_us());
  for (uint8_t i = 0; i < 6; ++i) { axes[i].pos_rev = 0.52f; axes[i].heartbeat_seen = true; }
  JbUdp::SetpointPayload sp;
  memset(&sp, 0, sizeof(sp)); sp.frame_knots = 3; sp.committed_knots = 3;
  for (int i = 0; i < 7; ++i) {
    sp.u0[i] = 0.50f; sp.u1[i] = 0.55f; sp.u2[i] = 0.60f;
    sp.v0[i] = 2.0f;  sp.v1[i] = 2.0f;  sp.v2[i] = 2.0f;
  }
  sp.flags = 0x3Fu;
  sp.t_origin_us = fake_wall_us() + 3'000u;       // played 3 ms after arrival
  interp_on_setpoint(1, reinterpret_cast<const uint8_t*>(&sp), sizeof(sp));
  int play_ticks = 0;
  for (int k = 0; k < 30; ++k) {                  // spans both Hermite spans, then the stop
    interp_isr();
    // Parity is a PLAY-phase claim: once the cover ends each group stops under its
    // OWN limits (hand 4500 rev/s² vs legs 250), so the stop curves differ by design.
    if (interp_hand_lane_active() && interp_sched_phase(1) == 1) {
      ++play_ticks;
      CHECK(interp_sched_phase(0) == 1);
      CHECK(axes[HAND_AXIS].target_pos_rev == axes[0].target_pos_rev);
      CHECK(axes[HAND_AXIS].target_vel_rps == axes[0].target_vel_rps);
      CHECK(interp_hand_a_cmd() == interp_leg_a_cmd(0));
    }
    fake_advance(INTERP_PERIOD_US);
  }
  CHECK(play_ticks >= 24);
  CHECK(interp_hand_lane_active());
}

TEST_CASE("FW 22 scheduled: cover exhaustion runs a C2 stop, holds, and refuses a discontinuous resume while armed") {
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  const uint64_t t0 = 1'100'000;
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  SchedRun r;
  const int K = 13;                                             // last frame; entry at knot 15 (Hand v ~ 0: the C2 path; K = 14 is a fast upstroke and C1 since the FW 39 grace)
  for (int k = 0; k <= K; ++k) r.ev.push_back({t0 + (uint64_t)k * 25'000u - 20'000u, k});
  const uint64_t t_exh = t0 + (uint64_t)K * 25'000u + (uint64_t)SCHED_EXHAUST_HAND_US;   // cover + grace
  float prev_a = 0.0f, prev_v = 0.0f, max_da = 0.0f, peak_a_stop = 0.0f;
  bool have_prev = false;
  sched_ticks(r, P, t0, t_exh + 500'000u, [&](uint64_t now) {
    if (!interp_hand_lane_active()) return;
    const float a = interp_hand_a_cmd(), v = axes[HAND_AXIS].target_vel_rps;
    if (have_prev) {
      if (std::fabs(a - prev_a) > max_da) max_da = std::fabs(a - prev_a);
      CHECK(std::fabs(v - prev_v) <= 0.002f * std::max(std::fabs(a), std::fabs(prev_a)) + 0.5f);   // no velocity step
    }
    if (now >= t_exh && std::fabs(a) > peak_a_stop) peak_a_stop = std::fabs(a);
    prev_a = a; prev_v = v; have_prev = true;
  });
  CHECK(interp_sched_stops() == 2);                               // legs + hand groups
  CHECK(interp_sched_phase(1) == 3);
  CHECK(max_da <= SCHED_STOP_JERK_HAND_RPS3 * 0.002f * 1.01f + 1.0f);
  {  // entry accel = the grace-extended span (K+1 → K+2) at s = SCHED_S_MAX_HAND
    const double s = SCHED_S_MAX_HAND, T = SEGMENT_T_S, d = P.p[K + 2] - P.p[K + 1];
    const double a_entry = ((6 - 12 * s) * d / T + (6 * s - 4) * P.v[K + 1] + (6 * s - 2) * P.v[K + 2]) / T;
    CHECK(peak_a_stop <= std::max((double)SCHED_STOP_ACCEL_HAND_RPS2, std::fabs(a_entry)) * 1.001 + 1.0);
  }
  CHECK(axes[HAND_AXIS].target_vel_rps == 0.0f);
  CHECK(interp_hand_a_cmd() == 0.0f);
  const float hold = axes[HAND_AXIS].target_pos_rev;

  // Arm WITHOUT an edge (the edge would clear the lane): the refusal needs out_en.
  s_output_enabled = true;
  s_output_enabled_prev = true;
  const int k_res = 40;                                         // the plan resumes elsewhere
  const uint64_t tnow = fake_wall_us();
  const uint64_t t0_res = tnow + 5'000u - (uint64_t)k_res * 25'000u;
  stage_sched_frame(900, P, k_res, t0_res);
  for (int j = 0; j < 20; ++j) {
    interp_isr();
    CHECK(axes[HAND_AXIS].target_pos_rev == doctest::Approx(hold).epsilon(1e-6));
    write_pos_vel(hand_axis(), hold, 0.0f, fake_mono_us());
    fake_advance(INTERP_PERIOD_US);
  }
  CHECK(interp_sched_refused() >= 1);
  CHECK(interp_sched_hold_latched());
  CHECK(interp_base_pos(HAND_AXIS) == (float)P.p[k_res]);       // the guard reads the refused command

  // Disarmed: nothing reaches the wire, so the next frame is accepted and unlatches.
  s_output_enabled = false;
  s_output_enabled_prev = false;
  stage_sched_frame(901, P, k_res + 2, t0_res);
  for (int j = 0; j < 15; ++j) { interp_isr(); fake_advance(INTERP_PERIOD_US); }
  CHECK_FALSE(interp_sched_hold_latched());
  CHECK(interp_sched_phase(1) == 1);
}

// ═══ FW 37 hand C1 stop (BUG-55) ═════════════════════════════════════════════
// A hand cover that ends with no newer frame gets a short grace first
// (HAND_C1_STOP_GRACE_US, the span-2 cubic continuing); if the Hand then still moves
// UP faster than HAND_C1_STOP_MIN_UP_VEL_RPS it stops there with a C1 entry at
// SCHED_STOP_ACCEL_HAND_RPS2, ramping out at SCHED_STOP_JERK_HAND_RPS3.
// Everything else (slow, downward, legs) keeps the grace + C2 stop. The plans are
// constant-acceleration knot sets, which the cubic Hermite reproduces exactly
// (also past s = 1, so the grace continuation is the same parabola).
static C2Plan make_const_acc_plan(double p0, double v0, double a) {
  C2Plan P{};
  const double T = SEGMENT_T_S;
  for (int k = 0; k < 64; ++k) {
    const double t = k * T;
    P.p[k] = p0 + v0 * t + 0.5 * a * t * t;
    P.v[k] = v0 + a * t;
    P.a[k] = a;
  }
  return P;
}
// The FW 37 C1 stop in double: entry (P, V) at t = 0 -> (p, v, a) at t.
static void c1_stop_ref(double P, double V, double t, double& p, double& v, double& a) {
  const double A = SCHED_STOP_ACCEL_HAND_RPS2, J = SCHED_STOP_JERK_HAND_RPS3;
  const double vr = A * A / (2 * J), t1 = (V - vr) / A, t2 = A / J;
  if (t < t1) { p = P + V * t - 0.5 * A * t * t; v = V - A * t; a = -A; return; }
  const double p1 = P + V * t1 - 0.5 * A * t1 * t1;
  if (t < t1 + t2) {
    const double r = t - t1;
    p = p1 + vr * r - 0.5 * A * r * r + J * r * r * r / 6; v = vr - A * r + 0.5 * J * r * r; a = -A + J * r;
    return;
  }
  p = p1 + A * A * A / (6 * J * J); v = 0; a = 0;
}
// One hand frame (knots 0..2 of P) stamped t0, landing 20 ms early; ticks to t_end.
struct HandTick { uint64_t now; uint8_t phase; float p, v, a; };
static std::vector<HandTick> run_one_hand_frame(const C2Plan& P, uint64_t t0, uint64_t t_end) {
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  SchedRun r;
  r.ev.push_back({t0 - 20'000u, 0});
  std::vector<HandTick> out;
  sched_ticks(r, P, t0, t_end, [&](uint64_t now) {
    if (!interp_hand_lane_active()) return;
    out.push_back({now, interp_sched_phase(1), axes[HAND_AXIS].target_pos_rev,
                   axes[HAND_AXIS].target_vel_rps, interp_hand_a_cmd()});
  });
  return out;
}

TEST_CASE("FW 37 hand C1 stop: a Hand at +150 rev/s whose cover ends rides the 14 ms short grace (FW 39), then a C1 entry at -4500 (BUG-55)") {
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_const_acc_plan(0.0, 60.0, 1000.0);    // knot 2: p 4.25, v 110, a +1000 (FW 39: the stop at +14 ms must fit the 10.501 clip)
  const uint64_t t0 = 1'100'000, t_c = t0 + (uint64_t)SCHED_COVER_US;   // t_c on the 2 ms tick grid
  const uint64_t t_d = t_c + HAND_C1_STOP_GRACE_US;               // the C1 decision instant
  REQUIRE(HAND_C1_STOP_GRACE_US == 14'000u);
  const auto ticks = run_one_hand_frame(P, t0, t_c + 200'000u);
  const double A = SCHED_STOP_ACCEL_HAND_RPS2, J = SCHED_STOP_JERK_HAND_RPS3;
  const double td = 2 * SEGMENT_T_S + HAND_C1_STOP_GRACE_US * 1e-6;   // the parabola continued to t_d
  const double Pd = 60.0 * td + 500.0 * td * td, V = 60.0 + 1000.0 * td;   // 5.89, 124
  const HandTick* last_cov = nullptr;
  const HandTick* first_stop = nullptr;
  int grace_ticks = 0;
  for (const auto& h : ticks) {
    if (h.now < t_d) {
      CHECK(h.phase == 1);
      if (h.now >= t_c) {                                          // the short grace: the span continues
        ++grace_ticks;
        double pr, vr, ar;
        plan_ref(P, t0, h.now, pr, vr, ar);
        CHECK(std::fabs(h.p - pr) < 2e-3);
        CHECK(std::fabs(h.v - vr) < 2e-2);
        CHECK(std::fabs(h.a - ar) < 1.0);
      }
      last_cov = &h;
      continue;
    }
    if (!first_stop) first_stop = &h;
    double pr, vr, ar;
    c1_stop_ref(Pd, V, (double)(h.now - t_d) * 1e-6, pr, vr, ar);
    CHECK(h.phase != 1);                                          // never PLAY past the short grace
    CHECK(std::fabs(h.p - pr) < 2e-3);
    CHECK(std::fabs(h.v - vr) < 2e-2);
    CHECK(std::fabs(h.a - ar) < 1.0);
  }
  CHECK(grace_ticks == (int)(HAND_C1_STOP_GRACE_US / INTERP_PERIOD_US));   // t_c, t_c + 2, ... t_d - 2 ms
  REQUIRE(last_cov != nullptr);
  REQUIRE(first_stop != nullptr);
  CHECK(last_cov->now == t_d - 2'000u);
  CHECK(first_stop->now == t_d);
  // C1 entry: the first stop sample IS the continued cubic's state at t_d, one tick
  // on from the last grace sample; only the acceleration steps.
  CHECK(first_stop->phase == 2);
  CHECK(first_stop->p == doctest::Approx(Pd).epsilon(1e-5));
  CHECK(first_stop->v == doctest::Approx(V).epsilon(1e-5));
  CHECK(first_stop->a == doctest::Approx(-A).epsilon(1e-6));
  CHECK(last_cov->a == doctest::Approx(1000.0).epsilon(1e-3));
  CHECK(std::fabs(first_stop->v - last_cov->v) < 1200.0 * 0.002 + 0.05);   // no velocity step
  CHECK(std::fabs(first_stop->p - (last_cov->p + 0.002 * last_cov->v)) < 0.01);
  // Ends at rest at the analytic height: V^2/(2A) + the ramp-out's A^3/(24 J^2).
  const HandTick& end = ticks.back();
  CHECK(end.phase == 3);
  CHECK(end.v == 0.0f);
  CHECK(end.a == 0.0f);
  const double analytic = Pd + V * V / (2 * A);
  CHECK(std::fabs(end.p - (analytic + A * A * A / (24 * J * J))) < 2e-3);
  CHECK(std::fabs(end.p - analytic) < 0.05);
  CHECK(end.p < 10.501f);                                        // inside the stroke clip
  CHECK(interp_sched_hand_c1_stops() == 1u);
  CHECK(interp_sched_stops() == 2u);                              // + the flat leg group (grace + C2)
  // FW 42 STOP record: the Hand's record is the C1 one, entered at the decision
  // instant (cover + short grace after the playing t_start); the legs' is C2.
  InterpStopRecord rh{}, rl{};
  interp_stop_record_take(1, &rh);
  interp_stop_record_take(0, &rl);
  CHECK((rh.flags & STOP_REC_HAND_C1) != 0);
  CHECK(rh.play_start_rel_us == -(int32_t)(SCHED_COVER_US + HAND_C1_STOP_GRACE_US));
  CHECK(rh.entry_wall_us == t_d);                                 // wall == mono in this test
  CHECK((rl.flags & STOP_REC_HAND_C1) == 0);
  CHECK(rl.play_start_rel_us == -(int32_t)SCHED_EXHAUST_LEG_US);
  CHECK(rl.seq > rh.seq);                                         // the Hand stopped first
}

// ═══ FW 42 STOP record (FEAT-46) ═════════════════════════════════════════════
TEST_CASE("FW 42 STOP record: a STOP captures the playing t_start, ring and queue; the next frame fills in; a later STOP overwrites and counts") {
  // FW 44: per-group grace. The Hand runs out of cover 10 ms before the legs
  // (cover + 20 ms vs cover + 30 ms), so its STOP record is written FIRST, at
  // its own entry time; the Hand's numbers are what FW 43 recorded for both
  // groups (it had one 20 ms grace), the legs' are the same shifted by 10 ms.
  reset_interp_test();
  const uint64_t OFF = 4'000'000;                                 // wall = mono + OFF: the record must map, not equate
  fake_set_clock(1'000'000 + OFF, 1'000'000);
  seed_hand_encoder();
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  const uint64_t t0 = 1'100'000 + OFF;                            // wall-domain stamps
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  fake_set_time_jump(fake_mono_us() + 50'000u, -25'000);          // a mapping step on record (time_base_last_jump)
  const uint64_t t_jump_mono = fake_mono_us() + 50'000u;
  SchedRun r;
  const int K = 13;                                               // C2 path for the Hand (see the cover-exhaustion case)
  for (int k = 0; k <= K; ++k) r.ev.push_back({t0 + (uint64_t)k * 25'000u - 20'000u, k});
  // A stamp gap: knot K+6 arrives 10 ms after knot K's stamp, 150 ms ahead of it.
  r.ev.push_back({t0 + (uint64_t)K * 25'000u + 10'000u, K + 6});
  const uint64_t origin_K = t0 + (uint64_t)K * 25'000u;
  const int64_t  EXH_H = SCHED_EXHAUST_HAND_US, EXH_L = SCHED_EXHAUST_LEG_US;
  REQUIRE(EXH_L - EXH_H == 10'000);                               // the Hand stops 10 ms before the legs
  const uint64_t entry_wall_h = origin_K + (uint64_t)EXH_H;
  const uint64_t entry_wall_l = origin_K + (uint64_t)EXH_L;
  const int64_t  entry_mono_h = (int64_t)(entry_wall_h - OFF);
  const int64_t  entry_mono_l = (int64_t)(entry_wall_l - OFF);
  sched_ticks(r, P, t0, entry_wall_l + 10'000u, [](uint64_t) {});
  REQUIRE(interp_sched_stops() == 2u);                            // Hand, then legs
  InterpStopRecord rl{}, rh{};
  interp_stop_record_take(0, &rl);
  interp_stop_record_take(1, &rh);                                // read once (marks it uplinked)
  CHECK(rh.seq != 0u);
  CHECK(rl.seq == rh.seq + 1u);                                   // the Hand's cover ends first, so its record is first
  // Both groups: the same knots, the queue and ring relative to each group's OWN entry.
  const struct { const InterpStopRecord* rec; int64_t exh; uint64_t entry_wall; int64_t entry_mono; } G[2] = {
    {&rh, EXH_H, entry_wall_h, entry_mono_h}, {&rl, EXH_L, entry_wall_l, entry_mono_l}};
  for (const auto& g : G) {
    const InterpStopRecord& x = *g.rec;
    CHECK(x.overwritten == 0u);
    CHECK(x.entry_wall_us == g.entry_wall);
    CHECK(x.play_start_rel_us == -(int32_t)g.exh);
    CHECK(x.q_depth == 1);                                        // knot K+6 sits queued, not yet due
    CHECK(x.q_head_rel_us == (int32_t)(6 * 25'000 - g.exh));
    REQUIRE(x.ring_n == 4);
    CHECK(x.ring_origin_rel_us[0] == (int32_t)(6 * 25'000 - g.exh));   // newest queued: K+6
    CHECK(x.ring_start_rel_us[0]  == (int32_t)(6 * 25'000 - g.exh));
    // Arrivals land on the 2 ms tick grid (odd knots' stamps sit 1 ms off it).
    CHECK(x.ring_arrive_rel_us[0] >= (int32_t)(10'000 - g.exh));
    CHECK(x.ring_arrive_rel_us[0] <  (int32_t)(12'000 - g.exh));
    for (int j = 1; j < 4; ++j) {                                 // then K, K-1, K-2
      const int32_t rel = -(int32_t)g.exh - (j - 1) * 25'000;
      CHECK(x.ring_origin_rel_us[j] == rel);
      CHECK(x.ring_start_rel_us[j] == rel);                       // no offset change while queued
      CHECK(x.ring_arrive_rel_us[j] >= rel - 20'000);             // each landed ~20 ms early
      CHECK(x.ring_arrive_rel_us[j] <  rel - 18'000);
    }
    CHECK((x.flags & STOP_REC_HAND_C1) == 0);
    CHECK((x.flags & STOP_REC_NEXT_VALID) == 0);
    REQUIRE((x.flags & STOP_REC_TB_VALID) != 0);
    CHECK(x.tb_rel_us == (int32_t)((int64_t)t_jump_mono - g.entry_mono));
    CHECK(x.tb_delta_us == -25'000);
  }

  // The next frame (knot K+4) is queued after the STOP: the net task fills it in.
  const uint64_t t_next_wall = fake_wall_us();
  stage_sched_frame(r.seq++, P, K + 4, t0);
  interp_stop_record_take(0, &rl);
  REQUIRE((rl.flags & STOP_REC_NEXT_VALID) != 0);
  CHECK(rl.next_origin_rel_us == (int32_t)(4 * 25'000 - EXH_L));
  CHECK(rl.next_start_rel_us  == (int32_t)(4 * 25'000 - EXH_L));
  CHECK(rl.next_arrive_rel_us == (int32_t)((int64_t)(t_next_wall - OFF) - entry_mono_l));
  const uint32_t seq1 = rl.seq;
  interp_stop_record_take(1, &rh);                                // the Hand's record is filled in against ITS entry
  REQUIRE((rh.flags & STOP_REC_NEXT_VALID) != 0);
  CHECK(rh.next_origin_rel_us == (int32_t)(4 * 25'000 - EXH_H));
  CHECK(rh.next_start_rel_us  == (int32_t)(4 * 25'000 - EXH_H));
  CHECK(rh.next_arrive_rel_us == (int32_t)((int64_t)(t_next_wall - OFF) - entry_mono_h));

  // Resume (disarmed, so accepted), play K+4 then K+6, then run out again: a
  // second STOP per group. The Hand slot was not read since the next frame, but
  // it WAS read after the first STOP, so neither slot counts an overwrite yet.
  sched_ticks(r, P, t0, entry_wall_l + 400'000u, [](uint64_t) {});
  REQUIRE(interp_sched_stops() == 4u);
  interp_stop_record_take(0, &rl);
  CHECK(rl.seq > seq1 + 1u);
  CHECK(rl.overwritten == 0u);
  CHECK(rl.play_start_rel_us == -(int32_t)EXH_L);
  // A third STOP with no read in between overwrites the Hand slot and counts it.
  const uint32_t h2 = interp_sched_stops();
  const uint64_t t0_res = fake_wall_us() + 5'000u - (uint64_t)(K + 20) * 25'000u;
  stage_sched_frame(r.seq++, P, K + 20, t0_res);                  // re-stamped 5 ms ahead: resumes
  sched_ticks(r, P, t0, entry_wall_l + 700'000u, [](uint64_t) {});
  REQUIRE(interp_sched_stops() == h2 + 2u);
  interp_stop_record_take(1, &rh);
  CHECK(rh.overwritten == 1u);                                    // the second Hand record was never read
  interp_stop_record_take(0, &rl);
  CHECK(rl.overwritten == 0u);                                    // the legs' second record was read
}

TEST_CASE("FW 37 hand C1 stop: one late knot landing inside the short grace is promoted, no stop starts (BUG-55)") {
  // Emit lead 0: one dropped knot ends the cover and the next frame lands a few ms
  // after its stamp. Inside HAND_C1_STOP_GRACE_US it is promoted as a normal PLAY
  // frame (the span-2 cubic was still continuing), armed or not: no stop, no refusal.
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_const_acc_plan(0.0, 90.0, 1200.0);
  const uint64_t t0 = 1'100'000, t_c = t0 + (uint64_t)SCHED_COVER_US;
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  SchedRun r;
  r.ev.push_back({t0 - 20'000u, 0});
  sched_ticks(r, P, t0, t_c + 4'000u, [](uint64_t) {});          // ticks through t_c + 2 ms
  REQUIRE(interp_sched_phase(1) == 1);                            // still the short grace
  s_output_enabled = true;                                        // armed, without an edge
  s_output_enabled_prev = true;
  stage_sched_frame(50, P, 2, t0);                                // stamped t_c, landing 4 ms late
  for (int j = 0; j < 10; ++j) {
    interp_isr();
    double pr, vr, ar;
    plan_ref(P, t0, fake_wall_us(), pr, vr, ar);
    CHECK(interp_sched_phase(1) == 1);
    CHECK(std::fabs(axes[HAND_AXIS].target_pos_rev - pr) < 2e-3);
    CHECK(std::fabs(axes[HAND_AXIS].target_vel_rps - vr) < 2e-2);
    write_pos_vel(hand_axis(), axes[HAND_AXIS].target_pos_rev, 0.0f, fake_mono_us());
    fake_advance(INTERP_PERIOD_US);
  }
  CHECK(interp_sched_refused() == 0u);
  CHECK_FALSE(interp_sched_hold_latched());
  CHECK(interp_sched_hand_c1_stops() == 0u);
  CHECK(interp_sched_stops() == 0u);
  s_output_enabled = false;
  s_output_enabled_prev = false;
}

TEST_CASE("FW 37 hand C1 stop: a Hand at +30 rev/s (below the threshold) keeps the 20 ms grace and the C2 stop") {
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_const_acc_plan(1.0, 30.0, 0.0);         // constant 30 rev/s up
  const uint64_t t0 = 1'100'000, t_c = t0 + (uint64_t)SCHED_COVER_US;
  const uint64_t t_x = t0 + (uint64_t)SCHED_EXHAUST_HAND_US;          // cover + grace
  REQUIRE(t_x - t_c == 20'000u);
  const auto ticks = run_one_hand_frame(P, t0, t_c + 300'000u);
  int grace_ticks = 0;
  for (const auto& h : ticks) {
    if (h.now >= t_c && h.now < t_x) {                            // the grace: the span continues
      ++grace_ticks;
      CHECK(h.phase == 1);
      CHECK(h.v == doctest::Approx(30.0).epsilon(1e-5));
      CHECK(std::fabs(h.a) < 1e-2);
      CHECK(h.p == doctest::Approx(P.p[2] + 30.0 * (double)(h.now - t_c) * 1e-6).epsilon(1e-5));
    }
    if (h.now >= t_x) CHECK(h.phase >= 2);
  }
  CHECK(grace_ticks == 10);
  // C2 stop from (3.1, 30, 0): jerk binds, D = sqrt(6 V / J), height V D / 2.
  const double D = std::sqrt(6.0 * 30.0 / SCHED_STOP_JERK_HAND_RPS3);
  CHECK(ticks.back().phase == 3);
  CHECK(ticks.back().v == 0.0f);
  CHECK(ticks.back().p == doctest::Approx(3.1 + 15.0 * D).epsilon(1e-4));
  CHECK(interp_sched_hand_c1_stops() == 0u);
  CHECK(interp_sched_stops() == 2u);
}

TEST_CASE("FW 37 hand C1 stop: a Hand moving DOWN at -160 rev/s keeps the grace and the C2 stop") {
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_const_acc_plan(10.0, -100.0, -1200.0);  // knot 2: p 3.5, v -160
  const uint64_t t0 = 1'100'000, t_c = t0 + (uint64_t)SCHED_COVER_US;
  const uint64_t t_x = t0 + (uint64_t)SCHED_EXHAUST_HAND_US;
  const auto ticks = run_one_hand_frame(P, t0, t_c + 300'000u);
  int grace_ticks = 0;
  for (const auto& h : ticks) {
    if (h.now >= t_c && h.now < t_x) {
      ++grace_ticks;
      double pr, vr, ar;
      plan_ref(P, t0, h.now, pr, vr, ar);                         // the parabola continues
      CHECK(h.phase == 1);
      CHECK(std::fabs(h.v - vr) < 2e-2);
      CHECK(std::fabs(h.a - ar) < 1.0);
    }
    if (h.now >= t_x) CHECK(h.phase >= 2);
  }
  CHECK(grace_ticks == 10);
  CHECK(ticks.back().phase == 3);
  CHECK(interp_sched_hand_c1_stops() == 0u);
  CHECK(interp_sched_stops() == 2u);
}

TEST_CASE("FW 37 hand C1 stop: a leg lane moving up at 60 rev/s keeps the LEG grace (30 ms since FW 44) and the C2 stop (hand-only change)") {
  reset_interp_test();
  for (uint8_t i = 0; i < 6; ++i) { axes[i].pos_rev = 1.0f; axes[i].heartbeat_seen = true; }
  const uint64_t t0 = 1'100'000, t_c = t0 + (uint64_t)SCHED_COVER_US;
  const uint64_t t_x = t0 + (uint64_t)SCHED_EXHAUST_LEG_US;
  JbUdp::SetpointPayload sp;
  memset(&sp, 0, sizeof(sp)); sp.frame_knots = 3; sp.committed_knots = 3;
  for (int i = 0; i < 6; ++i) {
    sp.u0[i] = 1.0f; sp.u1[i] = 2.5f; sp.u2[i] = 4.0f;
    sp.v0[i] = sp.v1[i] = sp.v2[i] = 60.0f;
  }
  sp.flags = 0x3Bu;                                               // U1|U2|V1|V2|SCHED, no HAND
  sp.t_origin_us = t0;
  interp_on_setpoint(1, reinterpret_cast<const uint8_t*>(&sp), sizeof(sp));
  int grace_ticks = 0;
  while (fake_wall_us() < t_c + 800'000u) {                      // the leg C2 stop at 250 rev/s^2 is ~0.36 s
    interp_isr();
    const uint64_t now = fake_wall_us();
    if (now >= t_c && now < t_x) {
      ++grace_ticks;
      CHECK(interp_sched_phase(0) == 1);
      CHECK(std::fabs(interp_leg_a_cmd(0)) < 1e-2);              // constant-velocity continuation
    }
    if (now >= t_x) CHECK(interp_sched_phase(0) >= 2);
    fake_advance(INTERP_PERIOD_US);
  }
  CHECK(grace_ticks == 15);                                      // 30 ms / 2 ms: the leg grace (FW 44; 10 through FW 43)
  CHECK(interp_sched_phase(0) == 3);
  CHECK(interp_sched_phase(1) == 0);                              // the hand group never ran
  CHECK(interp_sched_hand_c1_stops() == 0u);
  CHECK(interp_sched_stops() == 1u);
}

TEST_CASE("FW 37 hand C1 stop: the accepted price, a frame landing after the short grace is refused while armed") {
  // Emit lead 0: one dropped knot ends the cover, the next frame lands 1-15 ms
  // after its stamp. Before FW 37 it rode the 20 ms grace; a fast upward Hand now
  // rides only HAND_C1_STOP_GRACE_US (14 ms, FW 39), and a frame later than that meets the
  // C1 stop (da ~ 5700 rev/s^2 > the 1000 resume tolerance) -> latched hold.
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_const_acc_plan(0.0, 90.0, 1200.0);
  const uint64_t t0 = 1'100'000, t_c = t0 + (uint64_t)SCHED_COVER_US;
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  SchedRun r;
  r.ev.push_back({t0 - 20'000u, 0});
  sched_ticks(r, P, t0, t_c + 16'000u, [](uint64_t) {});         // ticks through t_c + 14 ms
  REQUIRE(interp_sched_phase(1) == 2);
  CHECK(interp_sched_hand_c1_stops() == 1u);
  s_output_enabled = true;                                        // armed, without an edge
  s_output_enabled_prev = true;
  stage_sched_frame(50, P, 2, t0);                                // stamped t_c, landing 16 ms late
  for (int j = 0; j < 5; ++j) {
    interp_isr();
    write_pos_vel(hand_axis(), axes[HAND_AXIS].target_pos_rev, 0.0f, fake_mono_us());
    fake_advance(INTERP_PERIOD_US);
  }
  CHECK(interp_sched_refused() >= 1u);
  CHECK(interp_sched_hold_latched());
  CHECK(interp_sched_phase(1) == 2);                              // still on the C1 stop
  s_output_enabled = false;
  s_output_enabled_prev = false;
}

TEST_CASE("FW 22 scheduled: HAS_SCHED without the full knot set, or on an unsynced clock, is demoted to legacy (counted)") {
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  stage_sched_frame(1, P, 0, fake_wall_us(), 0x2Fu);            // no HAS_V2
  interp_isr();
  CHECK(interp_sched_demoted() == 1);
  CHECK(interp_sched_phase(1) == 0);
  CHECK(interp_hand_lane_active());                              // latched through the legacy path
  CHECK(interp_hand_ff_gain_target() == 0.0f);                   // legacy targets K = 0
  fake_set_time_synced(false);
  stage_sched_frame(2, P, 1, fake_wall_us());
  interp_isr();
  CHECK(interp_sched_demoted() == 2);
  CHECK(interp_sched_phase(1) == 0);
  CHECK(interp_sched_frames() == 0);
}

TEST_CASE("FW 22 scheduled: a stamp beyond SCHED_MAX_FUTURE_US is refused and does not feed the staleness clock") {
  reset_interp_test();
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  const uint64_t before = interp_last_setpoint_us();
  stage_sched_frame(1, P, 0, fake_wall_us() + (uint64_t)SCHED_MAX_FUTURE_US + 10'000u);
  CHECK(interp_sched_frames() == 0);
  CHECK(interp_last_setpoint_us() == before);
}

// FW 50 (BUG-99 A1). FW 49 mapped the u64 stamp with signed arithmetic,
// mono + ((int64)t_origin − wall), which overflows for a stamp near 2^63 + wall.
// Probe (fw50 probe_a1_band.cpp, live-like wall 1.7959e15 us, 1 h uptime): the
// stamps 2^63 + wall + [−(mono − recv), ingest-to-promotion latency] wrap to a
// t_start near INT64_MIN, pass the future check, and are PROMOTED because the
// expiry test (now − t_start) overflows negative too — a group then plays u0
// frozen with vel_ff v0 until SETPOINT_STALE. On FW 49 this case FAILS (the frame
// is queued and the Hand group goes active); FW 50 drops it at ingest.
TEST_CASE("FW 50 BUG-99 A1: a stamp in the signed-overflow band near 2^63 + wall is dropped as out of range, never promoted") {
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  const uint64_t band0 = ((uint64_t)1 << 63);
  SUBCASE("2^63 + wall, promoted on the same tick under FW 49") {
    reset_interp_test();
    seed_hand_encoder();
    const uint64_t before = interp_last_setpoint_us();
    stage_sched_frame(1, P, 0, band0 + fake_wall_us());
    CHECK(interp_sched_frames() == 0);
    CHECK(interp_sched_future_drops() == 1);
    CHECK(interp_last_setpoint_us() == before);   // like a future drop: no staleness feed
    interp_isr();
    CHECK(interp_sched_phase(1) == 0);
    CHECK(interp_sched_phase(0) == 0);
    CHECK_FALSE(interp_hand_lane_active());
  }
  SUBCASE("2^63 + wall + 1.5 ms, promoted one interp tick later under FW 49") {
    reset_interp_test();
    seed_hand_encoder();
    stage_sched_frame(1, P, 0, band0 + fake_wall_us() + 1'500u);
    fake_advance(INTERP_PERIOD_US);
    interp_isr();
    CHECK(interp_sched_future_drops() == 1);
    CHECK(interp_sched_phase(1) == 0);
    CHECK_FALSE(interp_hand_lane_active());
  }
}

// FW 50: the bound's two edges, in the PAST direction (the future direction is
// already refused by SCHED_MAX_FUTURE_US, far inside 2^31). A stamp exactly
// SCHED_STAMP_RANGE_US old is still accepted (and then expires at promotion, as
// on FW 49); one microsecond older is dropped at ingest.
TEST_CASE("FW 50 BUG-99 A1: the stamp range edge is +-2^31 us off the wall (past side accepted at the edge, dropped beyond)") {
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  reset_interp_test();
  fake_set_clock((uint64_t)1'795'900'000'000'000ull, 3'600'000'000ull);   // live-like epoch, 1 h uptime
  const uint64_t edge = fake_wall_us() - (uint64_t)SCHED_STAMP_RANGE_US;
  stage_sched_frame(1, P, 0, edge);
  CHECK(interp_sched_frames() == 1);
  CHECK(interp_sched_future_drops() == 0);
  interp_isr();
  CHECK(interp_sched_expired() == 1);                // FW 49 behaviour: queued, then expired
  CHECK(interp_sched_phase(1) == 0);
  stage_sched_frame(2, P, 0, edge - 1u);
  CHECK(interp_sched_frames() == 1);
  CHECK(interp_sched_future_drops() == 1);
}

// ═══════════════════════════════════════════════════════════════════════════
//  FW 22 hand acceleration torque feedforward (U2b)
//    tau = fade * sat(Ks * J * 2pi * a_cmd + bias), HAND_TOR_SCALE 1000, drain on TX stop
// ═══════════════════════════════════════════════════════════════════════════
static void stage_sched_frame_ff(uint16_t seq, const C2Plan& P, int k, uint64_t t0, float K, float bias) {
  JbUdp::SetpointPayload sp;
  memset(&sp, 0, sizeof(sp)); sp.frame_knots = 3; sp.committed_knots = 3;
  for (int i = 0; i < 6; ++i) { sp.u0[i] = sp.u1[i] = sp.u2[i] = 0.5f; }
  sp.u0[6] = (float)P.p[k];     sp.u1[6] = (float)P.p[k + 1]; sp.u2[6] = (float)P.p[k + 2];
  sp.v0[6] = (float)P.v[k];     sp.v1[6] = (float)P.v[k + 1]; sp.v2[6] = (float)P.v[k + 2];
  sp.accel[6] = (float)P.a[k];
  sp.torque_ff[6] = bias;
  sp.hand_ff_gain = K;
  sp.flags = 0x3Fu;
  sp.t_origin_us = t0 + (uint64_t)k * 25'000u;
  interp_on_setpoint(seq, reinterpret_cast<const uint8_t*>(&sp), sizeof(sp));
}

struct FfTick { uint64_t now; float tau, a; bool hand_frame; int16_t tq; uint8_t buf[8]; };
// Frames arrive 24 ms before their stamp (emit lead 1); output ENABLED; the hand
// encoder parks on the command each tick unless `pre` overrides it.
static std::vector<FfTick> ff_run(const C2Plan& P, uint64_t t0, int nframes, float K, float bias, uint64_t to,
                                  const std::function<void(uint64_t)>& pre = nullptr,
                                  const std::function<void(uint64_t)>& post = nullptr) {
  std::vector<FfTick> out;
  int k = 0; uint16_t seq = 1;
  while (fake_wall_us() < to) {
    while (k < nframes && t0 + (uint64_t)k * 25'000u <= fake_wall_us() + 24'000u) stage_sched_frame_ff(seq++, P, k++, t0, K, bias);
    fake_clear_sent();
    interp_isr();
    FfTick t{}; t.now = fake_wall_us(); t.tau = interp_hand_tau_cmd(); t.a = interp_hand_a_cmd();
    for (size_t i = 0; i < fake_sent_count(); ++i)
      if (ODrive::axis_of(fake_sent_at(i).id) == HAND_AXIS) {
        t.hand_frame = true; memcpy(t.buf, fake_sent_at(i).buf, 8); memcpy(&t.tq, &t.buf[6], 2);
      }
    out.push_back(t);
    if (interp_hand_lane_active()) write_pos_vel(hand_axis(), axes[HAND_AXIS].target_pos_rev, 0.0f, fake_mono_us());
    if (pre) pre(fake_wall_us());
    if (post) post(fake_wall_us());
    fake_advance(INTERP_PERIOD_US);
  }
  return out;
}
static void ff_setup(const C2Plan& P) {
  reset_interp_test();
  seed_hand_encoder();
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  interp_set_output_enabled(true);
}
static float max_tau_step(const std::vector<FfTick>& v, size_t from = 1, size_t to = SIZE_MAX) {
  float m = 0.0f;
  for (size_t i = (from < 1 ? 1 : from); i < v.size() && i < to; ++i) m = std::max(m, std::fabs(v[i].tau - v[i - 1].tau));
  return m;
}

TEST_CASE("FW 22 hand torque FF: PLAY transmits tau = K*J*2pi*a_cmd at HAND_TOR_SCALE 1000, rate-bounded from 0") {
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  ff_setup(P);
  const uint64_t t0 = 1'100'000;
  const float K = 0.5f;
  const auto v = ff_run(P, t0, 44, K, 0.0f, t0 + 42u * 25'000u);
  CHECK(HAND_TOR_SCALE == 1000.0f);
  size_t checked = 0;
  for (const auto& t : v) {
    if (t.now < t0 + 300'000u) continue;              // Ks slew (100 ms) + fade (20 ms) long done
    REQUIRE(t.hand_frame);
    CHECK(std::fabs(t.tau - K * HAND_TORQUE_FF_J_2PI * t.a) < 1e-6f);
    CHECK(t.tq == (int16_t)lroundf(t.tau * HAND_TOR_SCALE));
    CHECK(axes[HAND_AXIS].target_torque_Nm == axes[HAND_AXIS].target_torque_Nm);   // finite
    ++checked;
  }
  CHECK(checked > 300);
  CHECK(interp_hand_ff_ks() == K);
  CHECK(interp_hand_ff_fade() == 1.0f);
  // Per-tick bound: K*J2pi*(plan jerk*dt ≈ 63 rev/s^2) + J2pi*1500*kstep ≈ 2.1e-3 + 1.0e-3 N m.
  CHECK(max_tau_step(v) < 4e-3f);
  CHECK(interp_hand_tau_clamp_ticks() == 0u);
  CHECK_FALSE(interp_hand_torque_clamp_take());
}

TEST_CASE("FW 22 hand torque FF: a LEGACY stream transmits tau == 0 exactly (bias + gain ignored) and never drains") {
  reset_interp_test();
  seed_hand_encoder();
  write_pos_vel(hand_axis(), 3.0f, 0.0f, fake_mono_us());
  interp_set_output_enabled(true);
  size_t hand_frames = 0;
  for (int n = 0; n < 60; ++n) {
    JbUdp::SetpointPayload sp;
    memset(&sp, 0, sizeof(sp)); sp.frame_knots = 3; sp.committed_knots = 3;
    for (int i = 0; i < 6; ++i) sp.u0[i] = sp.u1[i] = 0.5f;
    sp.u0[6] = 3.0f + 0.2f * n; sp.u1[6] = 3.2f + 0.2f * n; sp.v0[6] = 8.0f; sp.v1[6] = 8.0f;
    sp.accel[6] = 800.0f; sp.torque_ff[6] = 0.04f; sp.hand_ff_gain = 1.0f;
    sp.flags = 0x1u | 0x4u | 0x8u;                    // U1 | HAS_HAND | V1 — no HAS_SCHED
    interp_on_setpoint((uint16_t)(n + 1), reinterpret_cast<const uint8_t*>(&sp), sizeof(sp));
    for (int k = 0; k < 12; ++k) {
      fake_clear_sent();
      interp_isr();
      CHECK(interp_hand_tau_cmd() == 0.0f);
      CHECK(axes[HAND_AXIS].target_torque_Nm == 0.0f);
      for (size_t i = 0; i < fake_sent_count(); ++i)
        if (ODrive::axis_of(fake_sent_at(i).id) == HAND_AXIS) {
          ++hand_frames;
          CHECK(fake_sent_at(i).buf[6] == 0); CHECK(fake_sent_at(i).buf[7] == 0);
        }
      write_pos_vel(hand_axis(), axes[HAND_AXIS].target_pos_rev, 0.0f, fake_mono_us());
      fake_advance(INTERP_PERIOD_US);
    }
  }
  CHECK(hand_frames > 500);
  interp_set_output_enabled(false);
  // BUG-105 (FW 49): the suppress edge puts ONE hold frame out (vel_ff 0, tau 0);
  // it is the hold flush, not a drain, so the drain census stays 0.
  fake_clear_sent(); interp_isr();
  CHECK(fake_sent_count() == 1);
  REQUIRE(fake_sent_count() >= 1);
  CHECK(ODrive::axis_of(fake_sent_at(0).id) == HAND_AXIS);
  { int16_t v; memcpy(&v, &fake_sent_at(0).buf[4], 2); CHECK(v == 0); }
  CHECK(fake_sent_at(0).buf[6] == 0); CHECK(fake_sent_at(0).buf[7] == 0);
  fake_advance(INTERP_PERIOD_US);
  for (int k = 0; k < 10; ++k) { fake_clear_sent(); interp_isr(); CHECK(fake_sent_count() == 0); fake_advance(INTERP_PERIOD_US); }
  CHECK(interp_hand_drain_frames() == 0u);
}

TEST_CASE("FW 22 hand torque FF: the sum saturates at ±HAND_TORQUE_FF_CLAMP_NM and latches heartbeat bit 14 (read-and-clear)") {
  REQUIRE(HAND_MOTOR_MAX_POSITION > 8.6f);
  const C2Plan P = make_c2_plan(3000.0, 8, 5.4);
  ff_setup(P);
  const uint64_t t0 = 1'100'000;
  const auto v = ff_run(P, t0, 40, 1.5f, 0.0f, t0 + 38u * 25'000u);
  float peak = 0.0f;
  for (const auto& t : v) peak = std::max(peak, std::fabs(t.tau));
  CHECK(peak <= HAND_TORQUE_FF_CLAMP_NM + 1e-6f);
  CHECK(peak >= HAND_TORQUE_FF_CLAMP_NM - 1e-6f);
  CHECK(interp_hand_tau_clamp_ticks() > 0u);
  CHECK(interp_hand_torque_clamp_take());
  CHECK_FALSE(interp_hand_torque_clamp_take());
  CHECK((int16_t)lroundf(HAND_TORQUE_FF_CLAMP_NM * HAND_TOR_SCALE) == 234);
}

TEST_CASE("FW 22 hand torque FF: DRAIN — output disable re-sends the last frame with torque 0 (3 ticks), pos bit-identical, vel_ff 0 (BUG-105)") {
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  ff_setup(P);
  const uint64_t t0 = 1'100'000;
  uint64_t off_at = 0;
  const auto v = ff_run(P, t0, 44, 1.0f, 0.0f, t0 + 30u * 25'000u, nullptr, [&](uint64_t now) {
    if (off_at == 0 && now > t0 + 400'000u && std::fabs(interp_hand_tau_cmd()) > 0.02f) {
      off_at = now; interp_set_output_enabled(false);
    }
  });
  REQUIRE(off_at != 0);
  size_t i_off = 0;
  while (v[i_off].now != off_at) ++i_off;
  REQUIRE(v[i_off].hand_frame);
  CHECK(v[i_off].tq != 0);
  int16_t v_last; memcpy(&v_last, &v[i_off].buf[4], 2);
  REQUIRE(v_last != 0);                                      // a live vel_ff at the disarm
  for (int d = 1; d <= 3; ++d) {
    REQUIRE(v[i_off + d].hand_frame);
    CHECK(v[i_off + d].tq == 0);
    CHECK(memcmp(v[i_off + d].buf, v[i_off].buf, 4) == 0);   // pos f32 unchanged
    int16_t vq; memcpy(&vq, &v[i_off + d].buf[4], 2);
    CHECK(vq == 0);                                          // BUG-105 (FW 49): vel_ff 0 on a disarm too
    CHECK(v[i_off + d].tau == 0.0f);
  }
  CHECK(interp_hold_flush_edges() == 1u);                    // a Hand-only edge counts (FW 49)
  for (size_t i = i_off + 4; i < v.size(); ++i) CHECK_FALSE(v[i].hand_frame);
  CHECK(interp_hand_drain_frames() == 3u);
  CHECK(interp_hand_ff_ks() == 0.0f);
  CHECK(interp_hand_ff_fade() == 0.0f);
}

TEST_CASE("FW 22 hand torque FF: lead-clamp engage FADES tau to 0 (no step) and clear ramps it back") {
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  ff_setup(P);
  const uint64_t t0 = 1'100'000;
  const uint64_t e0 = t0 + 400'000u, e1 = t0 + 500'000u;
  const auto v = ff_run(P, t0, 44, 1.0f, 0.0f, t0 + 42u * 25'000u, [&](uint64_t now) {
    if (now >= e0 && now < e1) {
      double pr, vr, ar; plan_ref(P, t0, now + INTERP_PERIOD_US, pr, vr, ar);
      write_pos_vel(hand_axis(), (float)(pr - 3.0), 0.0f, fake_mono_us());   // 3 rev behind: lead clamp
    }
  });
  // fade 50 /s ⇒ 0.1·|raw| (≤ 0.1·J2pi·1500 ≈ 9.9e-3 N m) + K·J2pi·62 (≈ 4.1e-3) per tick
  CHECK(max_tau_step(v) < HAND_TORQUE_FF_J_2PI * (62.1f + 0.1f * 1500.0f) + 1e-4f);
  bool zero_seen = false;
  for (const auto& t : v) {
    if (t.now >= e0 + 30'000u && t.now < e1) { CHECK(t.tau == 0.0f); zero_seen = true; }
    if (t.now >= e1 + 40'000u && t.now < t0 + 40u * 25'000u) CHECK(std::fabs(t.tau - HAND_TORQUE_FF_J_2PI * t.a) < 1e-6f);
  }
  CHECK(zero_seen);
}

TEST_CASE("FW 22 hand torque FF: cover exhaustion → C2 stop → hold keeps tau continuous and ends at 0") {
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  ff_setup(P);
  const uint64_t t0 = 1'100'000;
  const float K = 1.0f;
  const uint32_t stops0 = interp_sched_stops();       // cumulative, global across BOTH groups
  const auto v = ff_run(P, t0, 20, K, 0.0f, t0 + 20u * 25'000u + 900'000u);
  CHECK(interp_sched_stops() - stops0 == 2u);         // hand group + the flat leg group both exhaust
  CHECK(interp_sched_phase(1) == 3);                  // HOLD
  const float bound = K * HAND_TORQUE_FF_J_2PI * (SCHED_STOP_JERK_HAND_RPS3 * (INTERP_PERIOD_US * 1e-6f)) + 5e-3f;
  CHECK(max_tau_step(v) < bound);
  CHECK(v.back().tau == 0.0f);
  CHECK(v.back().hand_frame);
}

// ═══════════════════════════════════════════════════════════════════════════
//  FW 31 — FRAME-AGE-AWARE LEG LEAD CLAMP (plans/archived/leg-lead-clamp-age-aware.md P1)
//  The 2026-10-24 staircase: a leg-bus encoder-frame drop froze axes[i].pos_rev
//  for 76-108 ms while the lead clamp kept anchoring to it, pinning the command at
//  stale fb + MAX_LEAD_REV and jumping 11-12 mm per frame. The anchor is now
//  dead-reckoned along the raw command while the frame is aged (leg_clamp_anchor).
//  Fixture: leg 0 present, output ENABLED (the engaged-tick census is gated on the
//  wire like the hand lane's), the recovery slew disarmed on a converged edge tick,
//  then a constant-velocity Hermite stream (u0 -> u1 per 25 ms, v0 = chord) at
//  LEG_V rev/s whose encoder frames the test either refreshes or withholds.
//  FW 57 (I-FW-24): these cases pin the LEAD CLAMP through the target cache, which
//  holds the stream's command before the Leg position choke. Where a case steps the
//  command (the 1 rev jumps below), the WIRE now ramps that step at the 9.25 rev/s
//  backstop (0.0185 rev per tick) and counts it; the "I-FW-24:" cases at the end
//  of this file pin the wire.
// ═══════════════════════════════════════════════════════════════════════════

static constexpr float LEG_V = 3.0f;   // rev/s (212 mm/s — the oval return stroke's order)

// Fresh encoder frame for leg 0: pos + a NOW stamp (what decode_into_cache writes).
static void leg0_frame(float pos) { write_pos_vel(axes[0], pos, LEG_V, fake_mono_us()); }

// Arm leg 0 streaming with output enabled and the slew already converged: the
// command sits AT the encoder on the enable edge, so the recovery slew's edge tick
// is the documented one-tick no-op and every later tick runs the plain ladder.
static void fw31_arm_leg0(float pos0) {
  reset_interp_test();
  axes[0].heartbeat_seen = true;
  leg0_frame(pos0);
  float u0[6] = {pos0, 0, 0, 0, 0, 0}, zeros[6] = {0, 0, 0, 0, 0, 0};
  stage(u0, nullptr, zeros, zeros, 1);
  interp_set_output_enabled(true);
  fake_advance(INTERP_PERIOD_US);
  interp_isr();                                  // enable edge: converged → disarmed
  REQUIRE_FALSE(s_recover_slewing);
}

// Stage the k-th 25 ms Hermite segment of the constant-velocity stream from pos0.
static void fw31_stage_segment(float pos0, int k, uint16_t seq) {
  const float a = pos0 + LEG_V * SEG_T * (float)k, b = a + LEG_V * SEG_T;
  float u0[6] = {a, 0, 0, 0, 0, 0}, u1[6] = {b, 0, 0, 0, 0, 0};
  float v0[6] = {LEG_V, 0, 0, 0, 0, 0}, zeros[6] = {0, 0, 0, 0, 0, 0};
  stage(u0, u1, v0, zeros, seq);
}

TEST_CASE("FW 31 lead clamp: a FRESH frame this tick anchors to the live encoder, bit-identical to FW 30") {
  fw31_arm_leg0(1.0f);
  // Command 1.0 rev ahead of a fresh encoder: FW 30 pins at fb + MAX_LEAD_REV. So
  // must FW 31 — the shift is exactly 0.0f on a frame tick, so anchor == fb and the
  // emitted value is the SAME float expression as before (fb + LEAD).
  float u0[6] = {2.0f, 0, 0, 0, 0, 0}, v0[6] = {2.0f, 0, 0, 0, 0, 0}, zeros[6] = {0, 0, 0, 0, 0, 0};
  fake_advance(INTERP_PERIOD_US);
  leg0_frame(1.0f);                              // fresh stamp this tick
  stage(u0, nullptr, v0, zeros, 2);
  interp_isr();
  CHECK(axes[0].target_pos_rev == 1.0f + MAX_LEAD_REV);          // exact, not Approx
  CHECK(axes[0].target_vel_rps == doctest::Approx(2.0f));        // vel_ff kept, as FW 30
  CHECK((interp_lead_clamp_mask() & 0x1u) != 0);
  CHECK(interp_leg_lead_clamp_ticks(0) == 1u);                   // on the wire → counted
  CHECK(interp_leg_stale_anchor_ticks(0) == 0u);                 // age 0 → no census
  // A leg NEVER seen (pos_timestamp_us == 0) is FW 30 exactly and counts nothing.
  CHECK(axes[1].pos_timestamp_us == 0u);
  CHECK(interp_leg_stale_anchor_ticks(1) == 0u);
  CHECK(interp_leg_lead_clamp_ticks(1) == 0u);
}

TEST_CASE("FW 31 lead clamp: through an encoder-frame gap the command COASTS (no pin, stale census counts, no step at the frame's return)") {
  // Frames stop at t0 with the leg at 1.0 moving at LEG_V; the stream keeps
  // advancing 0.006 rev/tick. FW 30 would pin at 1.10 after ~17 ticks and step
  // 0.3 rev when the frame returned; FW 31 must emit the raw command throughout.
  fw31_arm_leg0(1.0f);
  const float dt = INTERP_PERIOD_US * 1e-6f;
  uint16_t seq = 2;
  float prev = axes[0].target_pos_rev, max_step = 0.0f;
  // 100 ms gap = 50 ticks, four 25 ms segments; NO leg0_frame() calls inside.
  for (int tick = 0; tick < 50; ++tick) {
    if (tick % 12 == 0) fw31_stage_segment(1.0f, tick / 12, seq++);   // a knot every ~24 ms
    fake_advance(INTERP_PERIOD_US);
    interp_isr();
    const float raw = s_base_pos[0] + LEG_V * ((float)((double)(micros64() - s_base_ts_us) * 1e-6));
    // Emitted == the raw ladder output (Hermite of a straight line IS the line),
    // never the frozen-encoder pin at 1.10.
    CHECK(std::fabs(axes[0].target_pos_rev - raw) < 2e-3f);
    CHECK((interp_lead_clamp_mask() & 0x1u) == 0);
    max_step = std::max(max_step, std::fabs(axes[0].target_pos_rev - prev));
    prev = axes[0].target_pos_rev;
  }
  CHECK(prev > 1.0f + MAX_LEAD_REV + 0.1f);      // decisively PAST where FW 30 would have pinned
  CHECK(interp_leg_lead_clamp_ticks(0) == 0u);
  // Stale census: ticks with age > LEG_ANCHOR_STALE_US (30 ms) inside a 100 ms gap
  // = ticks 16..50 → 35 (±1 for the arm tick's phase).
  CHECK(interp_leg_stale_anchor_ticks(0) >= 34u);
  CHECK(interp_leg_stale_anchor_ticks(0) <= 36u);

  SUBCASE("the recovery-slew re-clamp uses the SAME dead-reckoned anchor (one derivation per tick)") {
    // Force the slew active and converged on the raw command mid-gap: with a bare
    // pos_rev re-clamp it would re-pin the emitted command at 1.10; against
    // anchor[i] it passes the coasted command through untouched.
    // Converged = the slew state sits ON this tick's raw command (within
    // RECOVER_SLEW_DONE_EPS_REV), so the ramp is a no-op and only the re-clamp acts.
    const float raw_next = s_base_pos[0] + LEG_V * ((float)((double)(micros64() + INTERP_PERIOD_US - s_base_ts_us) * 1e-6));
    s_recover_slewing = true;
    s_recover_pos[0] = raw_next;
    fake_advance(INTERP_PERIOD_US);
    interp_isr();
    CHECK(std::fabs(axes[0].target_pos_rev - raw_next) < 2e-3f);
    CHECK(axes[0].target_pos_rev > 1.0f + MAX_LEAD_REV + 0.1f);   // NOT re-pinned at 1.10
    s_recover_slewing = false;
  }

  SUBCASE("the frame returns with the leg ON the command: the anchor snaps to it, nothing steps") {
    fake_advance(INTERP_PERIOD_US);
    leg0_frame(prev + LEG_V * dt);               // the leg tracked the stream through the gap
    interp_isr();
    const float step = std::fabs(axes[0].target_pos_rev - prev);
    CHECK(step <= LEG_V * dt + 2e-3f);           // one tick of travel, no jump
    CHECK((interp_lead_clamp_mask() & 0x1u) == 0);
    CHECK(s_leg_dr[0] == 0.0f);                  // shift reset exactly
  }

  SUBCASE("the frame returns with the leg BOUND at 1.0: the clamp re-engages against the live encoder, as FW 30 would") {
    fake_advance(INTERP_PERIOD_US);
    leg0_frame(1.0f);                            // the leg never moved (bind-plus-gap)
    interp_isr();
    CHECK(axes[0].target_pos_rev == 1.0f + MAX_LEAD_REV);   // snapped back onto the band
    CHECK((interp_lead_clamp_mask() & 0x1u) != 0);
  }
}

TEST_CASE("FW 31 lead clamp: past MOTOR_FB_STALENESS_US the shift FREEZES and the clamp re-engages; a frame resets it") {
  fw31_arm_leg0(1.0f);
  uint16_t seq = 2;
  const int cap_ticks = (int)(MOTOR_FB_STALENESS_US / INTERP_PERIOD_US);   // 75
  float frozen_dr = -1.0f;
  for (int tick = 0; tick < cap_ticks + 40; ++tick) {   // 230 ms dark
    if (tick % 12 == 0) fw31_stage_segment(1.0f, tick / 12, seq++);
    fake_advance(INTERP_PERIOD_US);
    interp_isr();
    if (tick == cap_ticks + 2) frozen_dr = s_leg_dr[0];
  }
  // The shift stopped growing at the cap (≈ LEG_V * 0.150 = 0.45 rev)…
  CHECK(frozen_dr == doctest::Approx(LEG_V * 0.150f).epsilon(0.05));
  CHECK(s_leg_dr[0] == frozen_dr);
  // …so the band stopped following and the clamp is back on: emitted = fb + dr + LEAD.
  CHECK(axes[0].target_pos_rev == doctest::Approx(1.0f + frozen_dr + MAX_LEAD_REV).epsilon(1e-4));
  CHECK((interp_lead_clamp_mask() & 0x1u) != 0);
  CHECK(interp_leg_lead_clamp_ticks(0) > 0u);
  CHECK(interp_leg_stale_anchor_ticks(0) >= (uint32_t)(cap_ticks + 40 - 16));
  // A frame lands with the leg where the stream says it is → shift 0, anchor live, coast resumes.
  const float raw_now = s_base_pos[0] + LEG_V * ((float)((double)(micros64() + INTERP_PERIOD_US - s_base_ts_us) * 1e-6));
  fake_advance(INTERP_PERIOD_US);
  leg0_frame(raw_now);
  interp_isr();
  CHECK(s_leg_dr[0] == 0.0f);
  CHECK(std::fabs(axes[0].target_pos_rev - raw_now) < 2e-3f);
  CHECK((interp_lead_clamp_mask() & 0x1u) == 0);
}

TEST_CASE("FW 31 lead clamp: the engaged-tick census is gated on the wire; the stale census is not") {
  fw31_arm_leg0(1.0f);
  interp_set_output_enabled(false);              // suppressed stage
  float u0[6] = {2.0f, 0, 0, 0, 0, 0}, zeros[6] = {0, 0, 0, 0, 0, 0};
  uint16_t seq = 2;
  for (int tick = 0; tick < 30; ++tick) {        // FRESH frame every tick, command 1 rev ahead
    fake_advance(INTERP_PERIOD_US);
    leg0_frame(1.0f);
    stage(u0, nullptr, zeros, zeros, seq++);
    interp_isr();
  }
  CHECK((interp_lead_clamp_mask() & 0x1u) != 0);        // the verdict is still reported…
  CHECK(interp_leg_lead_clamp_ticks(0) == 0u);           // …but nothing reached the wire
  CHECK(interp_leg_stale_anchor_ticks(0) == 0u);         // fresh every tick → no census
  for (int tick = 0; tick < 30; ++tick) {        // now 60 ms DARK, still suppressed
    fake_advance(INTERP_PERIOD_US);
    stage(u0, nullptr, zeros, zeros, seq++);
    interp_isr();
  }
  CHECK(interp_leg_stale_anchor_ticks(0) >= 14u);        // age > 30 ms on ticks 16..30, ungated
  CHECK(interp_leg_lead_clamp_ticks(0) == 0u);
  interp_reset();                                        // quiescent reset zeroes both
  CHECK(interp_leg_stale_anchor_ticks(0) == 0u);
  CHECK(interp_leg_lead_clamp_ticks(0) == 0u);
}

TEST_CASE("FW 32 lead clamp: a command DISCONTINUITY while the frame is aged is RAMPED at vel_limit behind the clamp") {
  // FW 31's accepted trade, now closed: the dead-reckoned shift followed the RAW
  // command, so a step landing while no fresh frame had arrived was absorbed into the
  // anchor and emitted unclamped until the next frame (FW 31 emitted 2.0 on the first
  // tick below; FW 30 held 1.10). FW 32 bounds the shift's per-tick growth at
  // LEG_ANCHOR_SHIFT_SLEW_REV (vel_limit x tick, 0.024 rev): the step reaches the wire
  // as a vel_limit ramp one lead band ahead of the slewed anchor, and the NEXT fresh
  // frame re-clamps against the live encoder exactly as before. Logbook
  // 2026-10-25-leg-lead-clamp-age-aware-p2-bench § Design.
  fw31_arm_leg0(1.0f);
  float u0[6] = {2.0f, 0, 0, 0, 0, 0}, zeros[6] = {0, 0, 0, 0, 0, 0};
  fake_advance(INTERP_PERIOD_US);                // no frame this tick: the anchor is aged by one tick
  stage(u0, nullptr, zeros, zeros, 2);           // a 1 rev step
  interp_isr();
  CHECK(axes[0].target_pos_rev == doctest::Approx(1.0f + LEG_ANCHOR_SHIFT_SLEW_REV + MAX_LEAD_REV).epsilon(1e-5));   // FW 31: 2.0
  CHECK((interp_lead_clamp_mask() & 0x1u) != 0);
  float prev = axes[0].target_pos_rev;
  for (int k = 0; k < 10; ++k) {                 // still dark: the step ramps at the slew rate
    fake_advance(INTERP_PERIOD_US);
    interp_isr();
    CHECK(axes[0].target_pos_rev - prev == doctest::Approx(LEG_ANCHOR_SHIFT_SLEW_REV).epsilon(1e-3));
    CHECK((interp_lead_clamp_mask() & 0x1u) != 0);
    prev = axes[0].target_pos_rev;
  }
  fake_advance(INTERP_PERIOD_US);
  leg0_frame(1.0f);                              // the frame lands: the leg did not move
  interp_isr();
  CHECK(axes[0].target_pos_rev == 1.0f + MAX_LEAD_REV);   // re-clamped against the live encoder
  CHECK((interp_lead_clamp_mask() & 0x1u) != 0);
}

// ═══════════════════════════════════════════════════════════════════════════
//  BUG-19 (FW 35) suppress-edge HOLD FLUSH
//    On the first tick of a MOTOR_FB_STALE suppression (interp_set_output_enabled
//    (false, /*hold_flush=*/true)) each lane that was on the wire LAST tick gets
//    its last transmitted frame once more with vel_ff = 0: input_pos bytes
//    identical, leg torque_ff identical (gravity FF stays), nothing after. Before
//    FW 35 the suppressed tick sent nothing and the ODrive held the last vel_ff
//    (settling at input_pos + vel_ff/pos_gain — 0.05 rev on the 2026-10-27 bench).
// ═══════════════════════════════════════════════════════════════════════════
namespace jb73 {
struct LegFrame { bool seen = false; uint8_t buf[8] = {0}; };
static void capture(LegFrame out[7]) {
  for (int a = 0; a < 7; ++a) out[a] = LegFrame{};
  for (size_t i = 0; i < fake_sent_count(); ++i) {
    const SentFrame& f = fake_sent_at(i);
    if ((f.id & ODrive::CMD_ID_MASK) != CMD_SETPOS) continue;
    const uint8_t a = ODrive::axis_of(f.id);
    out[a].seen = true; memcpy(out[a].buf, f.buf, 8);
  }
}
static int16_t vel_of(const LegFrame& f) { int16_t v; memcpy(&v, &f.buf[4], 2); return v; }
static int16_t tor_of(const LegFrame& f) { int16_t t; memcpy(&t, &f.buf[6], 2); return t; }
// Two present legs streaming a live 40 Hz-style stream (a fresh frame every tick
// on the true ramp, so the ladder never decays) with real vel_ff and torque_ff,
// the encoder parked under the command (no lead clamp). Runs past the arm-edge
// recovery slew (which is FF-less) so the LAST streamed frames carry the stream's
// vel_ff/torque_ff — what the ODrive is holding when output drops.
static void stream_two_legs(LegFrame last[7]) {
  reset_interp_test();
  axes[0].heartbeat_seen = true;
  axes[1].heartbeat_seen = true;
  const float vel[2] = {0.6f, -0.8f};               // under RECOVER_SLEW_VEL_RPS so the slew converges
  float tq[6] = {0.20f, -0.15f, 0, 0, 0, 0};   // inside TORQUE_CLAMP (0.25)
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  axes[0].pos_rev = axes[1].pos_rev = 1.9f;         // encoder AT the stream start: the arm-edge slew is short
  interp_set_output_enabled(true);
  int after = 0;
  for (int k = 0; k < 2000 && after < 3; ++k) {
    const float t = (float)k * INTERP_PERIOD_US * 1e-6f;
    float u0[6] = {1.9f + vel[0] * t, 1.9f + vel[1] * t, 0.5f, 0.5f, 0.5f, 0.5f};   // mid-stroke: no stroke clamp
    float v0[6] = {vel[0], vel[1], 0, 0, 0, 0};
    stage(u0, nullptr, v0, zeros, (uint16_t)(k + 1), tq);
    fake_clear_sent();
    interp_isr();
    capture(last);
    axes[0].pos_rev = axes[0].target_pos_rev; axes[1].pos_rev = axes[1].target_pos_rev;
    fake_advance(INTERP_PERIOD_US);
    if (!s_recover_slewing) ++after;
  }
  REQUIRE_FALSE(s_recover_slewing);
  REQUIRE(last[0].seen); REQUIRE(last[1].seen);
  REQUIRE(vel_of(last[0]) != 0); REQUIRE(vel_of(last[1]) != 0);   // a real vel_ff is being held
  REQUIRE(tor_of(last[0]) != 0); REQUIRE(tor_of(last[1]) != 0);   // and the gravity torque_ff
}
}  // namespace jb73

TEST_CASE("BUG-19 hold flush: the fb-stale suppress edge re-sends each leg's last frame ONCE with vel_ff 0, pos + torque_ff kept") {
  using namespace jb73;
  LegFrame last[7], got[7];
  stream_two_legs(last);
  interp_set_output_enabled(false, true);          // MOTOR_FB_STALE suppression
  fake_clear_sent();
  interp_isr();                                    // the edge tick
  capture(got);
  CHECK(fake_sent_count_cmd(CMD_SETPOS) == 2);     // exactly the two present legs, one frame each
  for (int a = 0; a < 2; ++a) {
    REQUIRE(got[a].seen);
    CHECK(memcmp(got[a].buf, last[a].buf, 4) == 0);   // input_pos bit-identical (never a new position)
    CHECK(vel_of(got[a]) == 0);                       // vel_ff → 0: the ODrive now holds AT input_pos
    CHECK(tor_of(got[a]) == tor_of(last[a]));         // gravity torque_ff untouched
  }
  CHECK(fake_last_tx_class() == (int)TxCls::LEGS);
  CHECK(interp_hold_flush_edges() == 1u);
  for (int k = 0; k < 20; ++k) {                   // ONE edge, ONE frame: silence after
    fake_advance(INTERP_PERIOD_US);
    fake_clear_sent();
    interp_isr();
    CHECK(fake_sent_count() == 0);
  }
  CHECK(interp_hold_flush_edges() == 1u);
}

TEST_CASE("BUG-19 hold flush: never on a non-fb-stale disable, never during a cold-start move") {
  using namespace jb73;
  LegFrame last[7];
  SUBCASE("E-STOP / disarm / link-loss disable (hold_flush false) transmits nothing") {
    stream_two_legs(last);
    interp_set_output_enabled(false);              // the pre-FW 35 call shape
    fake_clear_sent();
    interp_isr();
    CHECK(fake_sent_count() == 0);
    CHECK(interp_hold_flush_edges() == 0u);
  }
  SUBCASE("hold_flush is ignored while output is ENABLED") {
    stream_two_legs(last);
    interp_set_output_enabled(true, true);
    CHECK_FALSE(s_hold_flush_ok);
  }
  SUBCASE("a cold-start move (TRAP_TRAJ-owned ODrives) starting on the edge tick suppresses the flush") {
    stream_two_legs(last);
    fake_set_deactivate(true);
    interp_set_output_enabled(false, true);
    fake_clear_sent();
    interp_isr();
    CHECK(fake_sent_count() == 0);
    fake_set_deactivate(false);
    fake_advance(INTERP_PERIOD_US);
    fake_clear_sent();
    interp_isr();                                  // the record is dead: no late flush either
    CHECK(fake_sent_count() == 0);
    CHECK(interp_hold_flush_edges() == 0u);
  }
  SUBCASE("a leg that turned present only at the edge has no record and is never flushed from zero") {
    stream_two_legs(last);
    axes[2].heartbeat_seen = true;                 // present now, never transmitted to
    interp_set_output_enabled(false, true);
    fake_clear_sent();
    interp_isr();
    LegFrame got[7]; capture(got);
    CHECK(got[0].seen); CHECK(got[1].seen);
    CHECK_FALSE(got[2].seen);
  }
}

TEST_CASE("BUG-19 hold flush: recovery then a second suppression flushes again (once per edge)") {
  using namespace jb73;
  LegFrame last[7], got[7];
  stream_two_legs(last);
  interp_set_output_enabled(false, true);
  fake_clear_sent(); interp_isr();
  CHECK(interp_hold_flush_edges() == 1u);
  // Feedback returns: output re-enables behind the recovery slew.
  interp_set_output_enabled(true);
  for (int k = 0; k < 5; ++k) {
    fake_advance(INTERP_PERIOD_US);
    fake_clear_sent(); interp_isr(); capture(last);
  }
  REQUIRE(last[0].seen);
  interp_set_output_enabled(false, true);
  fake_advance(INTERP_PERIOD_US);
  fake_clear_sent(); interp_isr(); capture(got);
  CHECK(interp_hold_flush_edges() == 2u);
  REQUIRE(got[0].seen);
  CHECK(memcmp(got[0].buf, last[0].buf, 4) == 0);   // the LAST transmitted (slewed) position
  CHECK(vel_of(got[0]) == 0);
}

TEST_CASE("BUG-19 hold flush: a tau == 0 Hand stream gets ONE hold frame (pos kept, vel_ff 0)") {
  using namespace jb73;
  reset_interp_test();
  seed_hand_encoder();
  write_pos_vel(hand_axis(), 1.0f, 0.0f, fake_mono_us());
  interp_set_output_enabled(true);
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  HandKnots hk{1.0f, 1.1f, 0.0f, 2.0f, 0.0f, 0.0f};   // a moving hand: v0 = 2 rev/s
  stage_hand(u0, nullptr, zeros, &hk, 1);
  LegFrame last[7], got[7];
  for (int k = 0; k < 3; ++k) {
    write_pos_vel(hand_axis(), axes[HAND_AXIS].target_pos_rev, 0.0f, fake_mono_us());
    fake_clear_sent(); interp_isr(); capture(last);
    fake_advance(INTERP_PERIOD_US);
  }
  REQUIRE(last[HAND_AXIS].seen);
  REQUIRE(vel_of(last[HAND_AXIS]) != 0);
  REQUIRE(tor_of(last[HAND_AXIS]) == 0);           // legacy: tau ≡ 0, so no FW 22 drain
  interp_set_output_enabled(false, true);
  fake_clear_sent(); interp_isr(); capture(got);
  REQUIRE(got[HAND_AXIS].seen);
  CHECK(memcmp(got[HAND_AXIS].buf, last[HAND_AXIS].buf, 4) == 0);
  CHECK(vel_of(got[HAND_AXIS]) == 0);
  CHECK(tor_of(got[HAND_AXIS]) == 0);
  for (int k = 0; k < 10; ++k) {
    fake_advance(INTERP_PERIOD_US);
    fake_clear_sent(); interp_isr();
    CHECK(fake_sent_count() == 0);
  }
}

TEST_CASE("BUG-19 hold flush: a tau != 0 Hand stream's FW 22 drain carries the hold (vel_ff 0, tau 0, pos kept)") {
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  ff_setup(P);
  const uint64_t t0 = 1'100'000;
  uint64_t off_at = 0;
  const auto v = ff_run(P, t0, 44, 1.0f, 0.0f, t0 + 30u * 25'000u, nullptr, [&](uint64_t now) {
    if (off_at == 0 && now > t0 + 400'000u && std::fabs(interp_hand_tau_cmd()) > 0.02f) {
      off_at = now; interp_set_output_enabled(false, true);
    }
  });
  REQUIRE(off_at != 0);
  size_t i_off = 0;
  while (v[i_off].now != off_at) ++i_off;
  REQUIRE(v[i_off].hand_frame);
  int16_t v_last; memcpy(&v_last, &v[i_off].buf[4], 2);
  REQUIRE(v_last != 0);                            // a real vel_ff mid-stroke
  for (int d = 1; d <= 3; ++d) {
    REQUIRE(v[i_off + d].hand_frame);
    int16_t vq; memcpy(&vq, &v[i_off + d].buf[4], 2);
    CHECK(memcmp(v[i_off + d].buf, v[i_off].buf, 4) == 0);   // input_pos bit-identical
    CHECK(vq == 0);                                          // vel_ff 0 (the pre-FW 35 drain re-sent v_last)
    CHECK(v[i_off + d].tq == 0);
  }
  for (size_t i = i_off + 4; i < v.size(); ++i) CHECK_FALSE(v[i].hand_frame);
  CHECK(interp_hand_drain_frames() == 3u);
  CHECK(interp_hold_flush_edges() == 1u);
}

// ═══════════════════════════════════════════════════════════════════════════
//  BUG-105 (FW 49): the Hand's vel_ff is zeroed on EVERY suppress edge
//    A Soft E-stop, a disarm or a link loss reaches the interp as
//    interp_set_output_enabled(false) with hold_flush false. Before FW 49 the
//    Hand then held its last vel_ff and settled at input_pos + vel_ff/35 (bench
//    2026-11-22: 0.284 rev at 10 rev/s). The Hand branch now keys off !out_en;
//    the Legs keep the MOTOR_FB_STALE-only scope.
// ═══════════════════════════════════════════════════════════════════════════
namespace bug105 {
// The BUG-19 block's frame capture, restated (that namespace carries a frozen
// old-form Item ID, tests/sim/no_legacy_item_ids.tsv, so it is not named here).
struct LegFrame { bool seen = false; uint8_t buf[8] = {0}; };
static void capture(LegFrame out[7]) {
  for (int a = 0; a < 7; ++a) out[a] = LegFrame{};
  for (size_t i = 0; i < fake_sent_count(); ++i) {
    const SentFrame& f = fake_sent_at(i);
    if ((f.id & ODrive::CMD_ID_MASK) != CMD_SETPOS) continue;
    const uint8_t a = ODrive::axis_of(f.id);
    out[a].seen = true; memcpy(out[a].buf, f.buf, 8);
  }
}
static int16_t vel_of(const LegFrame& f) { int16_t v; memcpy(&v, &f.buf[4], 2); return v; }
static int16_t tor_of(const LegFrame& f) { int16_t t; memcpy(&t, &f.buf[6], 2); return t; }
// A tau == 0 (legacy) Hand stream at v0 = 2 rev/s with leg 0 present and on the
// wire too, so the edge tick shows whether a LEG frame is flushed.
static void stream_hand_and_leg0(LegFrame last[7]) {
  reset_interp_test();
  seed_hand_encoder();
  write_pos_vel(hand_axis(), 1.0f, 0.0f, fake_mono_us());
  axes[0].heartbeat_seen = true;
  axes[0].pos_rev = 0.5f;
  interp_set_output_enabled(true);
  float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  HandKnots hk{1.0f, 1.1f, 0.0f, 2.0f, 0.0f, 0.0f};
  stage_hand(u0, nullptr, zeros, &hk, 1);
  for (int k = 0; k < 3; ++k) {
    write_pos_vel(hand_axis(), axes[HAND_AXIS].target_pos_rev, 0.0f, fake_mono_us());
    fake_clear_sent(); interp_isr(); capture(last);
    fake_advance(INTERP_PERIOD_US);
  }
  REQUIRE(last[0].seen);
  REQUIRE(last[HAND_AXIS].seen);
  REQUIRE(vel_of(last[HAND_AXIS]) != 0);           // a live vel_ff is being held
  REQUIRE(tor_of(last[HAND_AXIS]) == 0);           // tau == 0: no FW 22 drain
}
}  // namespace bug105

TEST_CASE("BUG-105: a disarm-style suppress puts ONE Hand hold frame out (last pos, vel_ff 0, tau 0) and no Leg frame") {
  using namespace bug105;
  LegFrame last[7], got[7];
  stream_hand_and_leg0(last);
  interp_set_output_enabled(false, false);         // Soft E-stop / disarm / link loss: NOT fb-stale
  fake_clear_sent(); interp_isr(); capture(got);
  CHECK(fake_sent_count_cmd(CMD_SETPOS) == 1);     // the Hand alone
  CHECK_FALSE(got[0].seen);                        // the Legs' flush scope is unchanged
  REQUIRE(got[HAND_AXIS].seen);
  CHECK(memcmp(got[HAND_AXIS].buf, last[HAND_AXIS].buf, 4) == 0);   // the LAST transmitted input_pos
  CHECK(vel_of(got[HAND_AXIS]) == 0);
  CHECK(tor_of(got[HAND_AXIS]) == 0);
  CHECK(fake_last_tx_class() == (int)TxCls::LEGS);
  CHECK(interp_hold_flush_edges() == 1u);
  CHECK(interp_hand_drain_frames() == 0u);
  for (int k = 0; k < 20; ++k) {                   // ONE edge, ONE frame
    fake_advance(INTERP_PERIOD_US);
    fake_clear_sent(); interp_isr();
    CHECK(fake_sent_count() == 0);
  }
  CHECK(interp_hold_flush_edges() == 1u);
}

TEST_CASE("BUG-105: a lane gap with output ENABLED puts no vel_ff 0 frame on the wire") {
  using namespace bug105;
  LegFrame last[7], got[7];
  stream_hand_and_leg0(last);
  // One tick on which the Hand lane does not reach the wire while output stays
  // enabled (the encoder-unseen skip: hand_tx false, out_en true).
  const uint64_t ts = hand_axis().pos_timestamp_us;
  hand_axis().pos_timestamp_us = 0;
  fake_clear_sent(); interp_isr(); capture(got);
  CHECK_FALSE(got[HAND_AXIS].seen);                // no Hand frame at all on the gap tick
  CHECK(got[0].seen);                              // the leg burst carries on
  hand_axis().pos_timestamp_us = ts;
  fake_advance(INTERP_PERIOD_US);
  write_pos_vel(hand_axis(), axes[HAND_AXIS].target_pos_rev, 0.0f, fake_mono_us());
  fake_clear_sent(); interp_isr(); capture(got);
  REQUIRE(got[HAND_AXIS].seen);                    // the stream resumes with its own vel_ff
  CHECK(vel_of(got[HAND_AXIS]) != 0);
  CHECK(interp_hold_flush_edges() == 0u);
}

TEST_CASE("BUG-105: a cold-start move starting on the suppress edge flushes nothing, now or later") {
  using namespace bug105;
  LegFrame last[7];
  stream_hand_and_leg0(last);
  fake_set_deactivate(true);
  interp_set_output_enabled(false, false);
  fake_clear_sent(); interp_isr();
  CHECK(fake_sent_count() == 0);
  fake_set_deactivate(false);
  fake_advance(INTERP_PERIOD_US);
  fake_clear_sent(); interp_isr();                 // the record is dead: no late flush
  CHECK(fake_sent_count() == 0);
  CHECK(interp_hold_flush_edges() == 0u);
}

TEST_CASE("BUG-105: no Hand record (never on the wire since output came on) means no Hand frame on the edge") {
  reset_interp_test();
  seed_hand_encoder();
  write_pos_vel(hand_axis(), 1.0f, 0.0f, fake_mono_us());
  interp_set_output_enabled(true);                 // armed, but no setpoint ever staged (the FW 34 shut's shape)
  for (int k = 0; k < 3; ++k) { fake_clear_sent(); interp_isr(); CHECK(fake_sent_count() == 0); fake_advance(INTERP_PERIOD_US); }
  interp_set_output_enabled(false, false);
  fake_clear_sent(); interp_isr();
  CHECK(fake_sent_count() == 0);
  CHECK(interp_hold_flush_edges() == 0u);
}

// The logbook's "Residual, not addressed" (2026-11-23): if the Hand lane went
// idle with output still enabled (s_hand_tx_prev false) while its last frame
// on the wire carried a live vel_ff, a later suppress edge would find no record
// and zero nothing. This case establishes what the lane actually does when its
// stream stops with output enabled: it does NOT go idle. It runs the Hermite
// segment out, Taylor-extrapolates MAX_EXTRAP_DT_S, decays vel_ff to 0 over
// EXTRAP_DECAY_DT_S, and then keeps transmitting the decayed hold (vel_ff 0)
// every tick, so the record stays live and the later edge still flushes. The
// recovery slew, when the stream began on an enable edge, ends the same way:
// it converges onto the hold and drops to vel_ff 0, still on the wire.
// (By code reading, the only ways hand_wire falls while out_en is true are the
// encoder-unseen skip, which needs pos_timestamp_us == 0 and so cannot recur
// after the first axis-6 feedback frame, a cold-start move, refused while
// mpc_active, and an absent axis, which cannot transmit at all. The lane latch
// itself is cleared only on the arm edge, where out_en was false a tick ago.)
TEST_CASE("BUG-105 residual: with output enabled a stopped Hand stream never idles; it decays vel_ff to 0 ON the wire, so the later edge still flushes") {
  using namespace bug105;
  LegFrame last[7], got[7];
  stream_hand_and_leg0(last);                      // live vel_ff on the wire; NO further frames staged
  // The lane's own wind-down is SEG_T + MAXEXT + DECAY (135 ms). This stream
  // started on an output-enable edge, so the recovery slew still owns the wire
  // command (vel_ff = the slew speed, <= RECOVER_SLEW_VEL_RPS) until it has
  // caught the decayed hold; the first run of this case, at 135 ms + 80 ms,
  // read the slew's 1.00 rev/s there. 1.5 s covers both.
  const int ticks = (int)((SEG_T + MAXEXT + DECAY + 1.5f) / (INTERP_PERIOD_US * 1e-6f));
  int16_t first_vel = 0, final_vel = 1;
  int zero_run = 0;
  for (int k = 0; k < ticks; ++k) {
    write_pos_vel(hand_axis(), axes[HAND_AXIS].target_pos_rev, 0.0f, fake_mono_us());   // encoder follows: no lead clamp
    fake_clear_sent(); interp_isr(); capture(got);
    REQUIRE(got[HAND_AXIS].seen);                  // every tick: the lane never idles while armed
    const int16_t v = vel_of(got[HAND_AXIS]);
    if (k == 0) first_vel = v;
    zero_run = (v == 0) ? zero_run + 1 : 0;
    final_vel = v;
    fake_advance(INTERP_PERIOD_US);
  }
  CHECK(first_vel != 0);                           // not vacuous: the stop began from a live vel_ff
  CHECK(final_vel == 0);                           // the decay reached vel_ff 0 on the wire
  CHECK(zero_run >= 20);                           // and the lane kept sending the vel_ff 0 hold
  CHECK(interp_hand_lane_active());
  CHECK(interp_hold_flush_edges() == 0u);          // no suppress edge yet
  memcpy(last[HAND_AXIS].buf, got[HAND_AXIS].buf, 8);
  // Now output drops: the record is live, so the edge still puts the hold out.
  interp_set_output_enabled(false, false);
  fake_clear_sent(); interp_isr(); capture(got);
  REQUIRE(got[HAND_AXIS].seen);
  CHECK(memcmp(got[HAND_AXIS].buf, last[HAND_AXIS].buf, 4) == 0);
  CHECK(vel_of(got[HAND_AXIS]) == 0);
  CHECK(interp_hold_flush_edges() == 1u);
  fake_advance(INTERP_PERIOD_US);
  fake_clear_sent(); interp_isr();
  CHECK(fake_sent_count() == 0);
}

// ═══════════════════════════════════════════════════════════════════════════
//  FW 50 (BUG-99) PINS of FW 49 behaviour. These DOCUMENT what the firmware does
//  today on three paths a review flagged; they do not fix anything (the
//  behaviour changes are owner decisions, out of FW 50's scope). A pin that
//  fails after a later edit means that edit changed one of these behaviours:
//  update the pin deliberately, with the decision that changed it.
// ═══════════════════════════════════════════════════════════════════════════

// Row 3 PIN: legacy Leg Mode 1 starvation. interp_isr clamps s to 1, so with no
// new frame the Leg command HOLDS p1 with velocity v1 (not zero) indefinitely
// (until the fault machine's SETPOINT_STALE). An ODrive in position mode settles
// that pair at p1 + v1/Kp: a static overshoot of |v1|/Kp <= 3.5/40 = 0.0875 rev
// at the VELFF cap. (The I-FW-10 case stages a frame WITHOUT u1 and never takes
// this branch.)
TEST_CASE("PIN (BUG-99 row 3): a starved legacy Mode 1 frame holds p1 with velocity v1, not zero") {
  reset_interp_test();
  for (uint8_t i = 0; i < 6; ++i) axes[i].pos_rev = 0.6f;   // encoder at p1 (no lead clamp)
  const float u0[6] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  const float u1[6] = {0.6f, 0.6f, 0.6f, 0.6f, 0.6f, 0.6f};
  const float v0[6] = {3.0f, 3.0f, 3.0f, 3.0f, 3.0f, 3.0f};
  const float v1[6] = {3.0f, 3.0f, 3.0f, 3.0f, 3.0f, 3.0f};   // still moving at the u1 knot
  stage_hand(u0, u1, v0, nullptr, 1, v1);                        // HAS_U1 | HAS_V1, legs only
  for (int t = 0; t < 100; ++t) { interp_isr(); fake_advance(INTERP_PERIOD_US); }   // 200 ms, 8 segments
  interp_isr();
  for (uint8_t i = 0; i < 6; ++i) {
    CHECK(axes[i].target_pos_rev == doctest::Approx(0.6f));   // held at p1
    CHECK(axes[i].target_vel_rps == doctest::Approx(3.0f));   // vel_ff v1, NOT zero
  }
  CHECK(interp_extrap_ticks() == 0);                          // never left Mode 1
  const float overshoot = 3.0f / ODriveDefaults::LEG_POS_GAINS[0];
  MESSAGE("row 3: static overshoot at the drive = v1/Kp = " << overshoot << " rev");
}

// Row 2 PIN: a time-base offset SLEW (set_wall_anchor: diff >> 4 when |diff| <=
// 20 ms, so at most 1.25 ms per 30 s anchor) moves every later stamp's t_start
// by the slew, and the first frame mapped across it is promoted against the
// outgoing curve with a discontinuity of about v x slew. sched_apply only COUNTS
// it (promo_over, dp/dv/da_max) during PLAY and accepts the step. A 1 ms slew is
// not even above TB_JUMP_NOTE_US, so the STOP record's jump field stays empty.
// Measured here (FW 49 = FW 50): the first frame across the slew is promoted
// where the Hand plan is at its acceleration peak (1500 rev/s^2), so the step is
// in VELOCITY, a x 1 ms = 1.5 rev/s (dp 0.0024 rev).
TEST_CASE("PIN (BUG-99 row 2): a 1 ms wall-offset slew mid-stream is promoted as a counted step (promo_over moves)") {
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  const uint64_t t0 = 1'100'000;
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  interp_set_output_enabled(true);
  SchedRun r;
  for (int k = 0; k < 40; ++k) r.ev.push_back({t0 + (uint64_t)k * 25'000u - 24'000u, k});   // emit lead 1
  sched_ticks(r, P, t0, t0 + 14u * 25'000u, [](uint64_t) {});
  REQUIRE(interp_sched_phase(1) == 1);
  CHECK(interp_sched_promo_over(1) == 0u);                     // clean stream: no step
  float dp0 = 0.0f, dv0 = 0.0f, da0 = 0.0f;
  interp_sched_promo_max(1, &dp0, &dv0, &da0);
  // One anchor's slew: the wall moves +1 ms against micros64.
  fake_set_clock(fake_wall_us() + 1'000u, fake_mono_us());
  float pmax_step = 0.0f, prev_p = axes[HAND_AXIS].target_pos_rev;
  sched_ticks(r, P, t0, t0 + 30u * 25'000u, [&](uint64_t) {
    const float p = axes[HAND_AXIS].target_pos_rev;
    if (std::fabs(p - prev_p) > pmax_step) pmax_step = std::fabs(p - prev_p);
    prev_p = p;
  });
  float dp = 0.0f, dv = 0.0f, da = 0.0f;
  interp_sched_promo_max(1, &dp, &dv, &da);
  MESSAGE("row 2: before slew dp_max=" << dp0 << " dv_max=" << dv0 << "; after a 1 ms slew promo_over="
          << interp_sched_promo_over(1) << " dp_max=" << dp << " rev dv_max=" << dv << " rev/s da_max=" << da
          << " stops=" << interp_sched_stops() << " max per-tick hand step=" << pmax_step);
  CHECK(interp_sched_promo_over(1) >= 1u);                     // counted ...
  CHECK(dv > SCHED_PROMO_TOL_VEL_HAND_RPS);                    // ... a real step ...
  CHECK(dv == doctest::Approx(1500.0f * 1e-3f).epsilon(0.05)); // ... of a x slew
  CHECK(interp_sched_phase(1) == 1);                           // ... and played on: no stop, no refusal
  CHECK(interp_sched_refused() == 0u);
  CHECK(interp_sched_promo_over(0) == 0u);                     // flat legs: zero velocity, zero step
}

// Row 1 PIN: a mid-stream demotion from scheduled to legacy. When time_synced()
// goes false the next HAS_SCHED frame is demoted (counted) and latched with
// ARRIVAL semantics: latch_from_staging clears the scheduled groups and the lane
// restarts at the frame's u0 at the arrival instant, though u0 is the knot for
// its stamp (here 24 ms later, emit lead 1). The Hand command steps by about
// v x lead. FW 50 adds only the console count (xfer=) of the transition.
// FW 52 (BUG-99 D3) FLIPS the FW 50 row-1 PIN. FW 49-51 demoted every HAS_SCHED
// frame to legacy arrival playback once time_synced() fell, stepping the Hand by
// about v x frame lead (FW 50 measured -1.712 rev at -71.6 rev/s). Now a stream
// whose scheduled group is active keeps mapping stamps with the HELD offset (up
// to TIME_OFFSET_HOLD_MAX_US since the last anchor): no demotion, no step.
// The D3 thresholds, DERIVED (2026-11-25, fw52-verify; they replace the first
// draft's reasoned 0.2 rev). What D3 must guarantee is that the Hand command stays
// C1 through a sync loss, its stop, and a refused entry: no position step. For a C1
// command with |v| <= V and |a| <= A, sampled every dt = INTERP_PERIOD_US:
//   first difference   |p[n] - p[n-1]|                <= V dt
//   second difference  |p[n] - 2 p[n-1] + p[n-2]|      <= A dt^2
// The plan (make_c2_plan(1500, 12, ...)) has |a| <= 1500 rev/s^2 and
// |v| <= 1500 x 12 x 0.025 / (2 pi) = 71.62 rev/s, and the stamped Hermite replays
// it exactly (C2 knots), so on PLAY: V dt = 0.1432 rev, A dt^2 = 0.0060 rev. The
// grace continues the last cubic (|a| grows at the plan's jerk, 1500 x 2 pi / 0.3 s
// = 31.4e3 rev/s^3, by < 0.7e3 over the 20 ms grace) and the C2 stop is bounded by
// SCHED_STOP_ACCEL_HAND_RPS2 (4500): A = 4500 covers every phase, A dt^2 = 0.018 rev.
// The FW 51 demotion step this replaces was v x 24 ms = 1.71 rev (FW 50 PIN). A float
// allowance of 1e-4 rev covers float32 rounding of positions of a few rev (ulp ~5e-7).
static constexpr float kFw52Dt     = INTERP_PERIOD_US * 1e-6f;
static constexpr float kFw52Eps    = 1e-4f;
static float fw52_plan_vmax(const C2Plan& P) { float m = 0; for (int k = 0; k < 64; ++k) m = std::max(m, (float)std::fabs(P.v[k])); return m; }
static float fw52_plan_amax(const C2Plan& P) { float m = 0; for (int k = 0; k < 64; ++k) m = std::max(m, (float)std::fabs(P.a[k])); return m; }

struct Fw52Steps {   // per-tick first and second differences of the Hand command
  float prev = 0, prev2 = 0; int n = 0; float d1 = 0, d2 = 0;
  void add(float p) {
    if (n >= 1) d1 = std::max(d1, std::fabs(p - prev));
    if (n >= 2) d2 = std::max(d2, std::fabs(p - 2.0f * prev + prev2));
    prev2 = prev; prev = p; ++n;
  }
};

// Sample the Hand command only once the lane is live (before the first HAS_HAND
// frame the target is the reset 0.0, not a command).
static void fw52_sample(Fw52Steps& st) { if (interp_hand_lane_active()) st.add(axes[HAND_AXIS].target_pos_rev); }

static Fw52Steps fw52_after_sync_loss(uint64_t anchor_age_us, uint64_t run_to_knot, uint32_t& dem_delta,
                                      uint32_t& held_delta, uint32_t& fut_delta, uint8_t& hand_phase_end,
                                      float& vmax, float& amax) {
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  vmax = fw52_plan_vmax(P); amax = fw52_plan_amax(P);
  const uint64_t t0 = 1'100'000;
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  interp_set_output_enabled(true);
  SchedRun r;
  for (int k = 0; k < 40; ++k) r.ev.push_back({t0 + (uint64_t)k * 25'000u - 24'000u, k});
  Fw52Steps st;
  sched_ticks(r, P, t0, t0 + 12u * 25'000u, [&](uint64_t) { fw52_sample(st); });
  REQUIRE(interp_sched_phase(1) == 1);
  fake_set_time_synced(false);
  fake_set_anchor_age_us(anchor_age_us);
  const uint32_t dem0 = interp_sched_demoted(), held0 = interp_sched_held_offset(),
                 fut0 = interp_sched_future_drops();
  sched_ticks(r, P, t0, t0 + run_to_knot * 25'000u, [&](uint64_t) { fw52_sample(st); });
  dem_delta = interp_sched_demoted() - dem0;
  held_delta = interp_sched_held_offset() - held0;
  fut_delta = interp_sched_future_drops() - fut0;
  hand_phase_end = interp_sched_phase(1);
  return st;
}

TEST_CASE("FW 52 D3 (flips the FW 50 row-1 PIN): a sync loss mid-stream keeps the scheduled Hand on the held offset, no demotion, no step") {
  uint32_t dem = 0, held = 0, fut = 0; uint8_t ph = 0; float V = 0, A = 0;
  const Fw52Steps st = fw52_after_sync_loss(100'000'000ull, 20, dem, held, fut, ph, V, A);   // 100 s: unsynced, inside the hold
  MESSAGE("D3 held offset: max |dp| " << st.d1 << " rev (bound V dt = " << V * kFw52Dt
          << "), max |d2p| " << st.d2 << " (bound A dt^2 = " << A * kFw52Dt * kFw52Dt << "); FW 51 stepped ~1.71 rev");
  CHECK(dem == 0u);                 // nothing demoted
  CHECK(held == 8u);                // frames 13..20 arrive after the loss (k x 25 - 24 ms in [300, 500) ms): all held
  CHECK(fut == 0u);
  CHECK(ph == 1);                   // still PLAYING scheduled
  CHECK(interp_sched_mode_xfers() == 0u);
  CHECK(st.d1 <= V * kFw52Dt + kFw52Eps);                  // the plan replayed exactly: |v| <= V
  CHECK(st.d2 <= A * kFw52Dt * kFw52Dt + kFw52Eps);        // and C1 with |a| <= A
}

TEST_CASE("FW 52 D3: past TIME_OFFSET_HOLD_MAX_US the frames are DROPPED (never demoted): the group stops on its own curve") {
  // Frame 12 (stamp 300 ms) is the last one in; its cover + grace ends at 370 ms
  // (SCHED_EXHAUST_HAND_US = 70 ms), then the C2 stop. Run to 450 ms (knot 18) so
  // the stop is reached and finished inside the window.
  uint32_t dem = 0, held = 0, fut = 0; uint8_t ph = 0; float V = 0, A = 0;
  const Fw52Steps st = fw52_after_sync_loss(TIME_OFFSET_HOLD_MAX_US, 18, dem, held, fut, ph, V, A);
  MESSAGE("D3 drop: max |dp| " << st.d1 << " rev, max |d2p| " << st.d2 << " (bound "
          << SCHED_STOP_ACCEL_HAND_RPS2 * kFw52Dt * kFw52Dt << ")");
  CHECK(dem == 0u);
  CHECK(held == 0u);
  CHECK(fut == 6u);                 // frames 13..18 (arrivals 301..426 ms) are unmappable: dropped, counted
  CHECK(ph != 0);                   // the scheduled group still owns the lane ...
  CHECK(ph != 1);                   // ... and has run out into its stop / hold
  CHECK(st.d2 <= SCHED_STOP_ACCEL_HAND_RPS2 * kFw52Dt * kFw52Dt + kFw52Eps);   // C1 through grace and stop
  // |v| bound through the grace and the stop: the plan's V, plus what the grace's
  // continued cubic can add (|a| <= A + J_plan g, over g = 20 ms), plus a
  // jerk-limited stop's overshoot a^2 / (2 J_stop) from an entry |a| <= A + J_plan g.
  const float g = (float)(SCHED_EXHAUST_HAND_US - SCHED_COVER_US) * 1e-6f;
  const float j_plan = A * 2.0f * (float)M_PI / (12.0f * SEGMENT_T_S);
  const float a_in = A + j_plan * g;
  const float v_bound = V + A * g + 0.5f * j_plan * g * g + a_in * a_in / (2.0f * SCHED_STOP_JERK_HAND_RPS3);
  CHECK(st.d1 <= v_bound * kFw52Dt + kFw52Eps);
}

TEST_CASE("FW 52 D3: with the output DISABLED an unsynced frame is still demoted to legacy (nothing reaches the wire)") {
  reset_interp_test();
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  const uint64_t t0 = 1'100'000;
  interp_set_output_enabled(false);
  fake_set_time_synced(false);
  fake_set_anchor_age_us(1'000'000);
  const uint32_t dem0 = interp_sched_demoted();
  fake_set_clock(t0, t0);
  stage_sched_frame(1, P, 0, t0);
  CHECK(interp_sched_demoted() - dem0 == 1u);
  CHECK(interp_sched_held_offset() == 0u);
}

TEST_CASE("FW 52 D3: a legacy -> scheduled entry while the output is on is checked like a resume; a discontinuous one is refused into a latched stop") {
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  const float V = fw52_plan_vmax(P);
  const uint64_t t0 = 1'100'000;
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  interp_set_output_enabled(true);
  fake_set_time_synced(false);          // no anchor and no scheduled group: frames play legacy
  fake_set_anchor_age_us(UINT64_MAX);
  SchedRun r;
  for (int k = 0; k < 40; ++k) r.ev.push_back({t0 + (uint64_t)k * 25'000u - 24'000u, k});
  Fw52Steps st;
  sched_ticks(r, P, t0, t0 + 6u * 25'000u, [&](uint64_t) { fw52_sample(st); });
  REQUIRE(interp_sched_phase(1) == 0);
  REQUIRE(interp_hand_lane_active());
  REQUIRE(interp_sched_demoted() == 7u);   // frames 0..6 (arrivals <= 126 ms) all played legacy
  const uint32_t ref0 = interp_sched_refused();
  fake_set_time_synced(true);           // the anchor arrives mid-stream
  fake_set_anchor_age_us(0);
  // Measure continuity from here (the samples before stay as the differences' seed):
  // the legacy lane's OWN frame handovers kink (FW 21 arrival playback restarts at u0
  // at an arrival that is off the tick grid: up to 0.07 rev second difference at
  // ~68 rev/s, measured 2026-11-25), which is the pre-FW 52 legacy behaviour D3
  // retires, not the entry under test. From 150 ms the legacy lane only extrapolates
  // frame 6, then the entry and the stop follow.
  st.d1 = st.d2 = 0.0f;
  // Frames 7, 8, 9 (arrivals 151, 176, 201 ms; stamps 175, 200, 225 ms) are scheduled
  // and due inside [150, 250) ms. The legacy lane plays each frame from its ARRIVAL,
  // i.e. 24 ms ahead of the stamp clock, so at the stamp of frame 7 the new curve sits
  // ~v x 24 ms from the legacy command: the ENTRY is refused (1) into a latched C2 stop
  // from the legacy (p, v); frames 8 and 9 then meet the latched-hold rule (their plan
  // runs away from a stopping Hand, past the 0.05 rev / 8 rev/s RESUME tolerances): 2
  // more. Exactly 3.
  sched_ticks(r, P, t0, t0 + 10u * 25'000u, [&](uint64_t) { fw52_sample(st); });
  MESSAGE("D3 entry: refused " << (interp_sched_refused() - ref0) << ", max |dp| " << st.d1
          << " rev, max |d2p| " << st.d2 << " rev");
  CHECK(interp_sched_refused() - ref0 == 3u);
  CHECK(interp_sched_hold_latched());
  CHECK(interp_sched_phase(1) != 0);            // the Hand group owns the lane ...
  CHECK(interp_sched_phase(1) != 1);            // ... stopping / holding, not playing the jump
  CHECK(interp_sched_phase(0) == 1);            // the flat Legs entry is continuous: accepted, playing
  // No step across the legacy extrapolation, the refused entry and the stop: C1 with
  // |a| <= the stop's limit (4500; the legacy Taylor extrapolation of the plan has
  // |a| <= 1500 + the plan jerk over < 25 ms), and never more than the plan's own
  // per-tick travel (the extrapolation follows the plan, |v| <= V; the stop only slows
  // the Hand). Measured: entry at 176 ms from v = 56 rev/s, HOLD at 208 ms.
  CHECK(st.d2 <= SCHED_STOP_ACCEL_HAND_RPS2 * kFw52Dt * kFw52Dt + kFw52Eps);
  CHECK(st.d1 <= V * kFw52Dt + kFw52Eps);
  // The latch clears the usual way: with the output disabled the next frame (10,
  // stamp 250 ms) is accepted and the Hand group plays again.
  interp_set_output_enabled(false);
  sched_ticks(r, P, t0, t0 + 11u * 25'000u, [](uint64_t) {});
  CHECK(interp_sched_phase(1) == 1);
}

TEST_CASE("FW 52 D3: a CONTINUOUS legacy -> scheduled entry is accepted (no refusal, PLAY)") {
  // The same stream, but the legacy lane plays each frame AT its stamp (arrival =
  // stamp), so at the entry the scheduled curve equals the legacy command.
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  const uint64_t t0 = 1'100'000;
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  interp_set_output_enabled(true);
  fake_set_time_synced(false);
  fake_set_anchor_age_us(UINT64_MAX);
  SchedRun r;
  for (int k = 0; k < 40; ++k) r.ev.push_back({t0 + (uint64_t)k * 25'000u, k});
  sched_ticks(r, P, t0, t0 + 6u * 25'000u + 2'000u, [](uint64_t) {});
  REQUIRE(interp_sched_phase(1) == 0);
  const uint32_t ref0 = interp_sched_refused();
  fake_set_time_synced(true);
  fake_set_anchor_age_us(0);
  sched_ticks(r, P, t0, t0 + 10u * 25'000u, [](uint64_t) {});
  CHECK(interp_sched_refused() - ref0 == 0u);
  CHECK(interp_sched_phase(1) == 1);
  CHECK(!interp_sched_hold_latched());
}

// ── FW 50 (FEAT-64): the ENCODER_AGE arithmetic ──────────────────────────────
// encoder_age_us16 (axis_state.h) is what send_telemetry runs per axis on the stamps its
// snapshot already read. Pins: the plain age, the zero age, the saturation edge (at and
// one either side of ENCODER_AGE_MAX), the no-sample sentinel (a stamp of 0), a stamp
// ahead of now (reads 0, never wraps to ~65535), and a stamp from a real write_pos_vel
// through snapshot_pos_vel, the exact path telemetry takes.
TEST_CASE("FEAT-64 encoder_age_us16: plain, saturating, no-sample and ahead-of-now") {
  const uint64_t now = 5000000000ull;   // 83 min of uptime: well past any 32-bit wrap
  CHECK(encoder_age_us16(now, now - 4800) == 4800);                       // a typical 4.8 ms sample
  CHECK(encoder_age_us16(now, now) == 0);
  CHECK(encoder_age_us16(now, now - (JbUdp::ENCODER_AGE_MAX - 1)) == JbUdp::ENCODER_AGE_MAX - 1);
  CHECK(encoder_age_us16(now, now - JbUdp::ENCODER_AGE_MAX) == JbUdp::ENCODER_AGE_MAX);       // at the ceiling
  CHECK(encoder_age_us16(now, now - (JbUdp::ENCODER_AGE_MAX + 1)) == JbUdp::ENCODER_AGE_MAX); // saturates, not 0xFFFF
  CHECK(encoder_age_us16(now, now - 65536) == JbUdp::ENCODER_AGE_MAX);    // a u16 truncation would read 0
  CHECK(encoder_age_us16(now, 1) == JbUdp::ENCODER_AGE_MAX);              // ancient stamp, 64-bit span
  CHECK(encoder_age_us16(now, 0) == JbUdp::ENCODER_AGE_NONE);             // no sample yet this boot
  CHECK(encoder_age_us16(0, 0) == JbUdp::ENCODER_AGE_NONE);
  CHECK(encoder_age_us16(now, now + 7) == 0);                             // stamp ahead of now: 0, no wrap
  CHECK(JbUdp::ENCODER_AGE_NONE != JbUdp::ENCODER_AGE_MAX);               // the sentinel is not a saturated age

  // The telemetry path: write the cache, snapshot it, age it.
  AxisState a;
  float p, v; uint64_t ts;
  snapshot_pos_vel(a, p, v, ts);
  CHECK(encoder_age_us16(now, ts) == JbUdp::ENCODER_AGE_NONE);            // a fresh AxisState has no sample
  write_pos_vel(a, 0.25f, 0.0f, now - 5500);
  snapshot_pos_vel(a, p, v, ts);
  CHECK(encoder_age_us16(now, ts) == 5500);
}

// ═══ FW 54 (PROTOCOL 15) deep frames: the wire depth and N-knot playback (U2a) ═══
// A frame declares frame_knots N in [3, 7] and committed_knots C in [2, N]; the
// scheduler plays its N-1 Hermite spans: cover (N-1)T, exhaustion (N-1)T + the
// group's grace, the Hand C1 decision on the LAST span at (N-1)T + 14 ms, expiry
// at promotion at the frame's own (N-1)T. Ingest accepts every structurally valid
// depth N = 3..7 (U2b lifted the U2a cap, SCHED_FRAME_KNOTS_ACCEPT_MAX) with
// committed_knots C <= SCHED_COMMITTED_KNOTS_ACCEPT_MAX (4, audit fix 3). Most
// N = 7 cases below queue their frames through the REAL fill (sched_frame_fill)
// and the real ordered queue via queue_deep_frame (written while U2a still capped
// ingest at 3); the depth gate, the committed cap, the malformed-frame drops and
// one I-FW-20 case go through interp_on_setpoint itself (the audit fix 3 and 6
// cases). Every FW 53 case above runs unchanged with 3/3 frames.

// A full SetpointPayload: hand knots k..k+nk-1 of P, legs flat at 0.5 at rest.
static JbUdp::SetpointPayload deep_payload(const C2Plan& P, int k, uint64_t t0, uint8_t nk, uint8_t ck,
                                           uint32_t flags = 0x3Fu) {
  JbUdp::SetpointPayload sp;
  memset(&sp, 0, sizeof(sp));
  sp.frame_knots = nk; sp.committed_knots = ck;
  float* U[7] = { sp.u0, sp.u1, sp.u2, sp.u3, sp.u4, sp.u5, sp.u6 };
  float* V[7] = { sp.v0, sp.v1, sp.v2, sp.v3, sp.v4, sp.v5, sp.v6 };
  for (int j = 0; j < nk; ++j) {
    for (int i = 0; i < 6; ++i) { U[j][i] = 0.5f; V[j][i] = 0.0f; }
    U[j][6] = (float)P.p[k + j]; V[j][6] = (float)P.v[k + j];
  }
  sp.accel[6] = (float)P.a[k];
  sp.flags = flags;
  sp.t_origin_us = t0 + (uint64_t)k * 25'000u;
  return sp;
}
// Queue a deep frame without ingest: the real fill, the real ordered queue
// (fake wall == mono, so t_start = the stamp, as ingest maps it).
static void queue_deep_frame(const C2Plan& P, int k, uint64_t t0, uint8_t nk, uint8_t ck) {
  const JbUdp::SetpointPayload sp = deep_payload(P, k, t0, nk, ck);
  REQUIRE(sched_depth_valid(sp.frame_knots, sp.committed_knots, sp.flags));
  SchedFrame f;
  sched_frame_fill(f, sp, (int64_t)sp.t_origin_us, 0.0f, true);
  uint8_t n = s_sq_n;
  REQUIRE(n < SCHED_QUEUE_LEN);
  uint8_t pos = n;
  while (pos > 0 && s_sq[pos - 1].t_start_us > f.t_start_us) { s_sq[pos] = s_sq[pos - 1]; --pos; }
  s_sq[pos] = f;
  s_sq_n = (uint8_t)(n + 1);
  atomic_write_u64(&s_last_setpoint_us, micros64());
}
// Tick from now to t_end (the encoder parked on the command, as sched_ticks).
static std::vector<HandTick> run_ticks_to(uint64_t t_end) {
  std::vector<HandTick> out;
  while (fake_wall_us() < t_end) {
    interp_isr();
    if (interp_hand_lane_active()) {
      write_pos_vel(hand_axis(), axes[HAND_AXIS].target_pos_rev, 0.0f, fake_mono_us());
      out.push_back({fake_wall_us(), interp_sched_phase(1), axes[HAND_AXIS].target_pos_rev,
                     axes[HAND_AXIS].target_vel_rps, interp_hand_a_cmd()});
    }
    fake_advance(INTERP_PERIOD_US);
  }
  return out;
}

TEST_CASE("FW 54 depth gate: structural validity is frame_knots in [3,7], committed_knots in [2,frame_knots], full knot flags above 3") {
  for (uint8_t nk = 0; nk <= 9; ++nk)
    for (uint8_t ck = 0; ck <= 9; ++ck) {
      const bool want = nk >= 3 && nk <= 7 && ck >= 2 && ck <= nk;
      CHECK(sched_depth_valid(nk, ck, 0x3Fu) == want);
    }
  CHECK(sched_depth_valid(3, 3, 0x0u));        // a 3-knot frame needs no flags (legacy frames are 3/3)
  CHECK(sched_depth_valid(7, 4, 0x1Bu));       // HAS_U1|HAS_U2|HAS_V1|HAS_V2 is enough for depth
  CHECK_FALSE(sched_depth_valid(7, 4, 0x3Fu & ~0x10u));   // a deep frame without HAS_V2
  CHECK_FALSE(sched_depth_valid(4, 3, 0x3Fu & ~0x1u));    // ... or without HAS_U1
  CHECK(sched_cover_us(7) == 150'000);
  CHECK(sched_exhaust_us(HAND_AXIS, 7) == 170'000);
  CHECK(sched_exhaust_us(0, 7) == 180'000);
  CHECK(hand_c1_decide_us(7) == 164'000);
}

TEST_CASE("FW 54 depth gate: a 3/3 frame is accepted; an out-of-range depth is dropped whole like a non-finite frame") {
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  const uint64_t t0 = fake_wall_us() + 10'000u;
  struct Bad { uint8_t nk, ck; };
  const Bad bad[] = { {0, 0}, {2, 2}, {8, 4}, {3, 1}, {3, 4}, {255, 3} };
  uint16_t seq = 1;
  for (const Bad& b : bad) {
    const uint32_t frames = interp_sched_frames();
    const uint64_t last = interp_last_setpoint_us();
    const JbUdp::SetpointPayload sp = deep_payload(P, 0, t0, 3, 3);
    JbUdp::SetpointPayload x = sp; x.frame_knots = b.nk; x.committed_knots = b.ck;
    interp_on_setpoint(seq++, reinterpret_cast<const uint8_t*>(&x), sizeof(x));
    CHECK(interp_sched_frames() == frames);            // not queued
    CHECK(interp_last_setpoint_us() == last);          // the staleness clock is NOT fed
    CHECK(s_sq_n == 0);
    fake_advance(1'000);
  }
  // A legacy frame (no HAS_SCHED) is held to the same contract: 0/0 never latches.
  {
    JbUdp::SetpointPayload x = deep_payload(P, 0, t0, 3, 3, 0x0Fu);
    x.frame_knots = 0; x.committed_knots = 0;
    interp_on_setpoint(seq++, reinterpret_cast<const uint8_t*>(&x), sizeof(x));
    interp_isr();
    CHECK_FALSE(interp_have_latched());
  }
  // 3/3 and 3/2 are accepted and queued.
  const uint32_t frames = interp_sched_frames();
  JbUdp::SetpointPayload ok = deep_payload(P, 0, t0, 3, 3);
  interp_on_setpoint(seq++, reinterpret_cast<const uint8_t*>(&ok), sizeof(ok));
  CHECK(interp_sched_frames() == frames + 1);
  ok = deep_payload(P, 1, t0, 3, 2);
  interp_on_setpoint(seq++, reinterpret_cast<const uint8_t*>(&ok), sizeof(ok));
  CHECK(interp_sched_frames() == frames + 2);
  CHECK(s_sq_n == 2);
  CHECK(s_sq[0].nk == 3); CHECK(s_sq[0].ck == 3);
  CHECK(s_sq[1].nk == 3); CHECK(s_sq[1].ck == 2);
}

TEST_CASE("FW 54 accepted depth (U2b lifted the U2a cap): every valid depth 3..7 is queued through ingest, and a 7/4 frame plays its 6T cover") {
  // U2a held SCHED_FRAME_KNOTS_ACCEPT_MAX at 3 until the leg guard reference
  // (I-FW-21) and the tentative-region promotion rule (I-FW-20) landed; U2b
  // lifted it with both, so the cap no longer refuses any structurally valid frame.
  CHECK(SCHED_FRAME_KNOTS_ACCEPT_MAX == SCHED_MAX_FRAME_KNOTS);
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  const uint64_t t0 = fake_wall_us() + 10'000u;
  uint16_t seq = 1;
  for (uint8_t nk = 3; nk <= 7; ++nk) {
    for (uint8_t ck = 2; ck <= nk; ++ck) {
      if (ck > SCHED_COMMITTED_KNOTS_ACCEPT_MAX) continue;        // the committed cap: its own case below
      const uint32_t frames = interp_sched_frames();
      JbUdp::SetpointPayload x = deep_payload(P, 0, t0, nk, ck);
      REQUIRE(sched_depth_valid(x.frame_knots, x.committed_knots, x.flags));
      interp_on_setpoint(seq++, reinterpret_cast<const uint8_t*>(&x), sizeof(x));
      CHECK(interp_sched_frames() == frames + 1);
      REQUIRE(s_sq_n == 1);
      CHECK(s_sq[0].nk == nk);
      CHECK(s_sq[0].ck == ck);
      s_sq_n = 0;                                                 // drop it: the next depth queues alone
    }
  }
  // A 7/4 frame through ingest plays past where a 3-knot frame runs out (70/80 ms).
  JbUdp::SetpointPayload x = deep_payload(P, 0, t0, 7, 4);
  interp_on_setpoint(seq++, reinterpret_cast<const uint8_t*>(&x), sizeof(x));
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  run_ticks_to(t0 + 120'000u);
  CHECK(interp_sched_phase(0) == 1);
  CHECK(interp_sched_phase(1) == 1);
  CHECK(interp_sched_stops() == 0u);
}

// FW 54 audit fix 3: committed_knots above SCHED_COMMITTED_KNOTS_ACCEPT_MAX (4) is
// dropped at the REAL ingest (interp_on_setpoint) like any invalid depth: not queued,
// the staleness clock and the seq high-water untouched (the same seq is then
// accepted, so the high-water did not move). 3/3 and 7/4 pass.
TEST_CASE("FW 54 committed-count cap: C > 4 is dropped whole at ingest (5/5, 7/5, 7/7); 3/3, 4/4 and 7/4 are queued") {
  CHECK(SCHED_COMMITTED_KNOTS_ACCEPT_MAX == 4);
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  const uint64_t t0 = fake_wall_us() + 10'000u;
  uint16_t seq = 10;
  struct D { uint8_t nk, ck; };
  const D bad[] = { {5, 5}, {6, 5}, {7, 5}, {7, 6}, {7, 7} };
  {   // seed the high-water and the staleness clock with one accepted frame
    JbUdp::SetpointPayload x = deep_payload(P, 0, t0, 3, 3);
    interp_on_setpoint(seq, reinterpret_cast<const uint8_t*>(&x), sizeof(x));
    REQUIRE(s_sq_n == 1);
    s_sq_n = 0;
  }
  for (const D& b : bad) {
    CAPTURE((int)b.nk); CAPTURE((int)b.ck);
    fake_advance(1'000);
    const uint32_t frames = interp_sched_frames();
    const uint64_t last = interp_last_setpoint_us();
    JbUdp::SetpointPayload x = deep_payload(P, 0, t0, b.nk, b.ck);
    REQUIRE(sched_depth_valid(x.frame_knots, x.committed_knots, x.flags));   // structurally valid ...
    interp_on_setpoint((uint16_t)(seq + 1), reinterpret_cast<const uint8_t*>(&x), sizeof(x));
    CHECK(interp_sched_frames() == frames);                     // ... but not accepted
    CHECK(s_sq_n == 0);
    CHECK(interp_last_setpoint_us() == last);
    CHECK(s_last_sp_seq == seq);                                // high-water unmoved
  }
  const D good[] = { {3, 3}, {4, 4}, {7, 4} };
  for (const D& g : good) {
    CAPTURE((int)g.nk); CAPTURE((int)g.ck);
    fake_advance(1'000);
    JbUdp::SetpointPayload x = deep_payload(P, 0, t0, g.nk, g.ck);
    ++seq;
    interp_on_setpoint(seq, reinterpret_cast<const uint8_t*>(&x), sizeof(x));
    REQUIRE(s_sq_n == 1);
    CHECK(s_sq[0].ck == g.ck);
    CHECK(s_last_sp_seq == seq);
    s_sq_n = 0;
  }
}

TEST_CASE("FW 54 fill: a 7/4 payload fills exactly its seven knots per axis (u0..u6, v0..v6) and its depth") {
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  JbUdp::SetpointPayload sp = deep_payload(P, 3, 1'000'000u, 7, 4);
  for (int i = 0; i < 6; ++i) { sp.u5[i] = 0.25f + 0.01f * i; sp.v6[i] = -1.0f - i; }
  SchedFrame f;
  sched_frame_fill(f, sp, 1234, 0.5f, true);
  CHECK(f.t_start_us == 1234);
  CHECK(f.nk == 7); CHECK(f.ck == 4);
  for (int k = 0; k < 7; ++k) {
    CHECK(f.p[k][6] == (float)P.p[3 + k]);
    CHECK(f.v[k][6] == (float)P.v[3 + k]);
  }
  for (int i = 0; i < 6; ++i) { CHECK(f.p[5][i] == 0.25f + 0.01f * i); CHECK(f.v[6][i] == -1.0f - i); }
  CHECK(f.hand_ff_gain == 0.5f);
  CHECK(f.has_hand);
}

// THE 2 ms TICK ACROSS A SPAN BOUNDARY (stated per the U2a brief). Frame stamped
// t0, N = 7. Tick n at t = n*2 ms. Knot boundaries kT = 25k ms are not on the 2 ms
// grid except at 50, 100 and 150 ms; take k = 1: the tick at 24 ms plays span 0
// (Hermite(u0,v0,u1,v1)) at s = 0.96, the tick at 26 ms plays span 1
// (Hermite(u1,v1,u2,v2)) at s = 0.04. Both spans meet at knot 1 with the SAME
// (p, v) by construction (each Hermite interpolates its end knots' p and v), so
// position and velocity are continuous across the boundary; acceleration is
// continuous iff the plan's acceleration is continuous at the knot, which holds
// for these C2 knot sets (accel linear between knots). So what must be continuous
// from the 24 ms tick to the 26 ms tick is: p (step = v*dt to first order), v
// (step = a*dt), and a (step = jerk*dt, bounded by the plan's knot jerk); and
// every tick must equal the analytic knot Hermite (plan_ref) at its own time,
// whichever span it falls in, through all six spans (0..150 ms). On a boundary
// that IS a tick (50/100/150 ms), the tick takes the LATER span at s = 0 (the span
// test is t < (k+1)T), which equals the earlier span at s = 1 to float rounding.
TEST_CASE("FW 54 N=7 playback: one 7-knot frame plays all six spans, p/v/a continuous at every knot, equal to the knot Hermite") {
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  const uint64_t t0 = fake_wall_us() + 4'000u;
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  queue_deep_frame(P, 0, t0, 7, 4);
  const auto ticks = run_ticks_to(t0 + 150'000u);
  int checked = 0, boundaries = 0;
  float max_dp = 0.0f, max_dv = 0.0f, max_da = 0.0f;
  for (size_t j = 0; j < ticks.size(); ++j) {
    const HandTick& h = ticks[j];
    if (h.now < t0) continue;
    CHECK(h.phase == 1);                                          // PLAY through the whole 6T cover
    double pr, vr, ar;
    plan_ref(P, t0, h.now, pr, vr, ar);
    CHECK(std::fabs(h.p - pr) < 2e-3);
    CHECK(std::fabs(h.v - vr) < 2e-2);
    CHECK(std::fabs(h.a - ar) < 1.0);
    ++checked;
    if (j > 0 && ticks[j - 1].now >= t0) {
      const HandTick& g = ticks[j - 1];
      const int span_prev = (int)((g.now - t0) / 25'000u), span_now = (int)((h.now - t0) / 25'000u);
      const double dt = (double)(h.now - g.now) * 1e-6;
      const float dp = (float)std::fabs(h.p - g.p - 0.5 * (g.v + h.v) * dt);   // trapezoid residual
      const float dv = (float)std::fabs(h.v - g.v - 0.5 * (g.a + h.a) * dt);
      const float da = std::fabs(h.a - g.a);
      if (span_now != span_prev) {                                // a tick pair straddling knot span_now
        ++boundaries;
        if (dp > max_dp) max_dp = dp;
        if (dv > max_dv) max_dv = dv;
        if (da > max_da) max_da = da;
      }
    }
  }
  CHECK(checked >= 74);
  CHECK(boundaries == 5);                                         // knots 1..5 (knot 6 is the cover end)
  // plan jerk ~ 1500*2pi/12/0.025 ~ 31 400 rev/s^3: |da| per 2 ms tick <= ~63 rev/s^2;
  // a v step would show as dv >> jerk*dt^2, a p step as dp >> jerk*dt^3.
  CHECK(max_da < 70.0f);
  CHECK(max_dv < 0.02f);
  CHECK(max_dp < 2e-4f);
  CHECK(interp_sched_stops() == 0u);
  CHECK(interp_sched_phase(0) == 1);                              // the legs play the same 6T cover
}

TEST_CASE("FW 54 N=7 exhaustion: no successor, the Hand runs out at 6T + 20 ms and the legs at 6T + 30 ms (C2 stop from the last span)") {
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_const_acc_plan(5.0, 20.0, -400.0);       // slowing upstroke: v(6T) = 20 - 60 = -40 rev/s, C2 territory
  const uint64_t t0 = fake_wall_us() + 4'000u;
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  queue_deep_frame(P, 0, t0, 7, 4);
  const uint64_t t_hand = t0 + 170'000u, t_legs = t0 + 180'000u;
  auto ticks = run_ticks_to(t_hand + 2'000u);
  // The stop entry, read on the first stopped tick (HOLD later overwrites ep/ev):
  // the last span continued to s_max, exactly at 6T + 20 ms (not the noticing tick).
  REQUIRE(interp_sched_phase(1) == 2);
  CHECK(s_sg[SG_HAND].ev[HAND_AXIS] == doctest::Approx(20.0 - 400.0 * 0.170).epsilon(1e-4));
  CHECK(s_sg[SG_HAND].ep[HAND_AXIS] == doctest::Approx(5.0 + 20.0 * 0.170 - 200.0 * 0.170 * 0.170).epsilon(1e-5));
  CHECK(s_sg[SG_HAND].ea[HAND_AXIS] == doctest::Approx(-400.0).epsilon(1e-3));
  for (const auto& h : run_ticks_to(t0 + 400'000u)) ticks.push_back(h);
  bool saw_hand_stop = false;
  for (const auto& h : ticks) {
    if (h.now < t_hand) CHECK(h.phase == 1);
    if (h.now >= t_hand && h.now < t_hand + 2'000u) {              // the first stopped tick
      saw_hand_stop = true;
      CHECK(h.phase == 2);
    }
    if (h.now >= t0 + 150'000u && h.now < t_hand) {               // the grace: the last span (5 -> 6) continues
      const double t = (double)(h.now - t0) * 1e-6;
      CHECK(h.p == doctest::Approx(5.0 + 20.0 * t - 200.0 * t * t).epsilon(1e-5));
      CHECK(h.v == doctest::Approx(20.0 - 400.0 * t).epsilon(1e-4));
    }
  }
  CHECK(saw_hand_stop);
  CHECK(interp_sched_hand_c1_stops() == 0u);
  // The legs: still PLAY at 6T + 28 ms, stopped from 6T + 30 ms.
  reset_interp_test();
  seed_hand_encoder();
  const uint64_t t1 = fake_wall_us() + 4'000u;
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  queue_deep_frame(P, 0, t1, 7, 4);
  run_ticks_to(t1 + 178'000u);
  CHECK(interp_sched_phase(0) == 1);
  CHECK(interp_sched_phase(1) >= 2);
  run_ticks_to(t1 + 182'000u);
  CHECK(interp_sched_phase(0) >= 2);
  CHECK(interp_sched_stops() == 2u);
  (void)t_legs;
}

TEST_CASE("FW 54 N=7 Hand C1: judged on the LAST span only; fast up at 64 ms but slow at the end keeps the C2 stop") {
  reset_interp_test();
  seed_hand_encoder();
  // v(t) = 120 - 800 t: +68.8 rev/s at 64 ms (a 3-knot frame would C1-stop there),
  // -11.2 rev/s at 164 ms (the 7-knot frame's C1 instant): no C1, C2 at 170 ms.
  const C2Plan P = make_const_acc_plan(0.5, 120.0, -800.0);
  const uint64_t t0 = fake_wall_us() + 4'000u;
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  queue_deep_frame(P, 0, t0, 7, 4);
  const auto ticks = run_ticks_to(t0 + 300'000u);
  for (const auto& h : ticks) if (h.now < t0 + 170'000u) CHECK(h.phase == 1);
  CHECK(interp_sched_hand_c1_stops() == 0u);
  CHECK(interp_sched_stops() == 2u);
}

TEST_CASE("FW 54 N=7 Hand C1: a Hand fast up through the last span enters the C1 stop at 6T + 14 ms from the continued last span") {
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_const_acc_plan(0.5, 55.0, 0.0);          // +55 rev/s throughout (> 50)
  const uint64_t t0 = fake_wall_us() + 4'000u;
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  queue_deep_frame(P, 0, t0, 7, 4);
  const uint64_t t_c1 = t0 + 164'000u;
  auto ticks = run_ticks_to(t_c1 + 2'000u);
  // The C1 entry, read on the first stopped tick: the continued last span at 6T + 14 ms.
  REQUIRE(interp_sched_phase(1) == 2);
  CHECK(s_sg[SG_HAND].c1_stop);
  CHECK(s_sg[SG_HAND].ep[HAND_AXIS] == doctest::Approx(0.5 + 55.0 * 0.164).epsilon(1e-5));
  CHECK(s_sg[SG_HAND].ev[HAND_AXIS] == doctest::Approx(55.0).epsilon(1e-5));
  for (const auto& h : run_ticks_to(t0 + 400'000u)) ticks.push_back(h);
  for (const auto& h : ticks) {
    if (h.now < t_c1) CHECK(h.phase == 1);                        // not at 64 ms: no 3-knot C1 instant
    if (h.now >= t_c1 && h.now < t_c1 + 2'000u) CHECK(h.phase == 2);
  }
  CHECK(interp_sched_hand_c1_stops() == 1u);
  CHECK(interp_sched_phase(1) == 3);
}

TEST_CASE("FW 54 N=7 expiry at promotion: a queued 7-knot frame is promotable up to its own 6T, a 3-knot one only to 2T") {
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_const_acc_plan(2.0, 0.0, 0.0);           // at rest: continuity is not the question
  const uint64_t t0 = fake_wall_us();
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  // A 7-knot frame stamped 100 ms in the past: inside its own 150 ms cover.
  queue_deep_frame(P, 0, t0 - 100'000u, 7, 4);
  interp_isr();
  CHECK(interp_sched_expired() == 0u);
  CHECK(interp_sched_phase(1) == 1);
  // A 3-knot frame stamped 100 ms in the past: its 50 ms cover is gone.
  reset_interp_test();
  seed_hand_encoder();
  const uint64_t t1 = fake_wall_us();
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  queue_deep_frame(P, 0, t1 - 100'000u, 3, 3);
  interp_isr();
  CHECK(interp_sched_expired() == 1u);
  CHECK(interp_sched_phase(1) == 0);
}

TEST_CASE("FW 54 N=7 handover: on-time 7-knot successors hand over on the same cubic, every promotion exact") {
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  const uint64_t t0 = fake_wall_us() + 4'000u;
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  int checked = 0;
  for (int k = 0; k < 12; ++k) {
    queue_deep_frame(P, k, t0, 7, 4);                             // promoted at its stamp, superseding k-1
    for (const auto& h : run_ticks_to(t0 + (uint64_t)(k + 1) * 25'000u)) {
      if (h.now < t0) continue;
      CHECK(h.phase == 1);
      CHECK(s_sg[SG_HAND].nk == 7);
      double pr, vr, ar;
      plan_ref(P, t0, h.now, pr, vr, ar);
      CHECK(std::fabs(h.p - pr) < 2e-3);
      CHECK(std::fabs(h.v - vr) < 2e-2);
      CHECK(std::fabs(h.a - ar) < 1.0);
      ++checked;
    }
  }
  CHECK(checked >= 148);
  CHECK(s_sg[SG_HAND].frame_t_start_us == (int64_t)(t0 + 11u * 25'000u));   // the newest frame plays
  CHECK(interp_sched_stops() == 0u);
  CHECK(interp_sched_expired() == 0u);
  CHECK(interp_sched_phase(1) == 1);
}

// ═══ FW 54 U2b: the promotion rule (I-FW-20) and the leg guard reference (I-FW-21) ═══
// Queue any payload past ingest (the real fill and ordered queue, as queue_deep_frame).
static void queue_sp(const JbUdp::SetpointPayload& sp) {
  REQUIRE(sched_depth_valid(sp.frame_knots, sp.committed_knots, sp.flags));
  SchedFrame f;
  sched_frame_fill(f, sp, (int64_t)sp.t_origin_us, 0.0f, (sp.flags & 0x4u) != 0);
  uint8_t n = s_sq_n;
  REQUIRE(n < SCHED_QUEUE_LEN);
  uint8_t pos = n;
  while (pos > 0 && s_sq[pos - 1].t_start_us > f.t_start_us) { s_sq[pos] = s_sq[pos - 1]; --pos; }
  s_sq[pos] = f;
  s_sq_n = (uint8_t)(n + 1);
  atomic_write_u64(&s_last_setpoint_us, micros64());
}
// A Legs-only frame (no HAS_HAND): every leg on u = 0.5 + v t, knot k+j at t = (k+j)T,
// plus `off` on every knot index >= off_from (a re-aim that moved those knots).
static float leg_knot(int kk, float v, float off, int off_from) {
  return 0.5f + v * 0.025f * (float)kk + ((kk >= off_from) ? off : 0.0f);
}
static JbUdp::SetpointPayload leg_payload(int k, uint64_t t0, uint8_t nk, uint8_t ck, float v,
                                          float off = 0.0f, int off_from = 1000) {
  JbUdp::SetpointPayload sp;
  memset(&sp, 0, sizeof(sp));
  sp.frame_knots = nk; sp.committed_knots = ck;
  float* U[7] = { sp.u0, sp.u1, sp.u2, sp.u3, sp.u4, sp.u5, sp.u6 };
  float* V[7] = { sp.v0, sp.v1, sp.v2, sp.v3, sp.v4, sp.v5, sp.v6 };
  for (int j = 0; j < nk; ++j)
    for (int i = 0; i < 6; ++i) { U[j][i] = leg_knot(k + j, v, off, off_from); V[j][i] = v; }
  sp.flags = 0x3Bu;                                               // HAS_U1|U2|V1|V2|SCHED, no HAS_HAND
  sp.t_origin_us = t0 + (uint64_t)k * 25'000u;
  return sp;
}
// Armed without an edge (as the FW 37 refusal case): refusals need the output on.
static void u2b_arm(const C2Plan& P, uint64_t& t0) {
  reset_interp_test();
  seed_hand_encoder();
  t0 = fake_wall_us() + 4'000u;
  write_pos_vel(hand_axis(), (float)P.p[0], 0.0f, fake_mono_us());
  s_output_enabled = true;
  s_output_enabled_prev = true;
}
static void u2b_disarm() { s_output_enabled = false; s_output_enabled_prev = false; }

// I-FW-20 on the HAND group. Frame F stamped t0, 7/4: committed knots u0..u3 (to
// 75 ms), tentative u4..u6. The Hand's committed region plus grace ends at
// 3T + 20 ms = 95 ms. THE TICK ACROSS THE BOUNDARY: ticks fall every 2 ms from t0,
// so 94 ms is the last committed tick and 96 ms the first tentative one. What must
// hold: a successor whose plan moved knots >= 4 (Q, +0.3 rev: a re-aim the stalled
// stream never delivered) is promoted at 94 ms exactly as FW 53 promotes inside its
// grace (PLAY, no refusal; the step counted in promo_step, the F2 class), and the
// same successor at 96 ms is REFUSED: the group stops at once from F's own state at
// 96 ms, latches, the refused u0 becomes the base command, s_sched_refused and
// tent_refused move by one. A same-plan successor in the tentative region passes
// the RESUME test and plays on; with no successor F runs out on its own clock.
TEST_CASE("FW 54 deep cover (I-FW-20), Hand: committed region accepts, tentative region resume-tests, exhaustion at 6T+grace") {
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  C2Plan Q = P;
  for (int k = 4; k < 64; ++k) Q.p[k] += 0.3;
  uint64_t t0 = 0;
  SUBCASE("94 ms: committed region plus grace, a discontinuous successor is promoted (a counted step)") {
    u2b_arm(P, t0);
    queue_deep_frame(P, 0, t0, 7, 4);
    run_ticks_to(t0 + 94'000u);
    queue_deep_frame(Q, 3, t0, 7, 4);
    interp_isr();
    CHECK(interp_sched_phase(1) == 1);
    CHECK(s_sg[SG_HAND].frame_t_start_us == (int64_t)(t0 + 75'000u));
    CHECK(interp_sched_refused() == 0u);
    CHECK(interp_sched_tent_refused(1) == 0u);
    CHECK(interp_sched_promo_step(1) == 1u);
    CHECK_FALSE(interp_sched_hold_latched());
    u2b_disarm();
  }
  SUBCASE("96 ms: tentative region, the same successor is refused into a latched stop from F's state") {
    u2b_arm(P, t0);
    queue_deep_frame(P, 0, t0, 7, 4);
    run_ticks_to(t0 + 96'000u);
    queue_deep_frame(Q, 3, t0, 7, 4);
    interp_isr();
    CHECK(interp_sched_phase(1) == 2);
    CHECK(interp_sched_hold_latched());
    CHECK(interp_sched_refused() == 1u);
    CHECK(interp_sched_tent_refused(1) == 1u);
    CHECK(interp_sched_promo_step(1) == 0u);
    CHECK(interp_base_pos(HAND_AXIS) == (float)Q.p[3]);           // the refused u0 (the latched Hand guard reads it)
    CHECK(s_sg[SG_HAND].frame_t_start_us == (int64_t)t0);         // still keyed to F (FW 53 latched hold)
    CHECK(s_sg[SG_HAND].t0_us == (int64_t)(t0 + 96'000u));        // the stop starts at the refusing tick
    double pr, vr, ar;
    plan_ref(P, t0, t0 + 96'000u, pr, vr, ar);
    CHECK(std::fabs(s_sg[SG_HAND].ep[HAND_AXIS] - pr) < 2e-3);    // ... from F's own state there
    CHECK(std::fabs(s_sg[SG_HAND].ev[HAND_AXIS] - vr) < 2e-2);
    CHECK_FALSE(s_sg[SG_HAND].c1_stop);                           // +30 rev/s there: the C2 stop
    for (const auto& h : run_ticks_to(t0 + 100'000u)) CHECK(h.phase >= 2);
    // A later discontinuous frame meets FW 53's latched-hold rule (not the tentative one).
    queue_deep_frame(Q, 4, t0, 7, 4);
    interp_isr();
    CHECK(interp_sched_hold_latched());
    CHECK(interp_sched_refused() == 2u);
    CHECK(interp_sched_tent_refused(1) == 1u);
    u2b_disarm();
  }
  SUBCASE("120 ms: tentative region, a same-plan successor passes the RESUME test and plays on") {
    u2b_arm(P, t0);
    queue_deep_frame(P, 0, t0, 7, 4);
    run_ticks_to(t0 + 120'000u);
    queue_deep_frame(P, 4, t0, 7, 4);
    interp_isr();
    CHECK(interp_sched_phase(1) == 1);
    CHECK(s_sg[SG_HAND].frame_t_start_us == (int64_t)(t0 + 100'000u));
    CHECK(interp_sched_refused() == 0u);
    CHECK(interp_sched_promo_step(1) == 0u);
    u2b_disarm();
  }
  SUBCASE("no successor: PLAY until the last span's C1 instant, 6T + 14 ms (the Hand moves up at ~68 rev/s there)") {
    u2b_arm(P, t0);
    queue_deep_frame(P, 0, t0, 7, 4);
    for (const auto& h : run_ticks_to(t0 + 164'000u)) if (h.now >= t0) CHECK(h.phase == 1);
    interp_isr();
    CHECK(interp_sched_phase(1) == 2);
    CHECK(s_sg[SG_HAND].c1_stop);
    CHECK(interp_sched_refused() == 0u);
    u2b_disarm();
  }
}

// FW 54 audit fix 1 (BLOCKING). sched_apply runs before sched_advance, so in the
// tick where the playing 7/4 frame's elapsed time first reaches its C1 decision
// instant (6T + 14 ms = 164 ms) the group is still in PLAY. F is stamped 1 ms off
// the tick grid, so that tick is at 165 ms. A successor failing the RESUME test
// there used to stop from the continued cubic at 165 ms (up to 2 ms later than the
// C1 path's own exact instant). Now: past the decision instant the tentative
// refusal takes the existing C1 path at exactly t0 + 164 ms, so its entry instant,
// entry state and final position equal the ordinary C1 exhaustion stop's, bit for
// bit. Tick before (163 ms): an ordinary I-FW-20 refusal at the refusing tick (C1
// from the state there, lower). Tick after (167 ms): the C1 stop already started at
// the 165 ms tick; the refusal meets the FW 53 latched-hold rule, stop unchanged.
struct Fix1Out { int64_t entry; float ep, ev, fp; bool c1; uint32_t refused; bool latched; };
static Fix1Out fix1_run(int64_t refuse_el_us) {   // < 0: no successor (the ordinary C1 stop)
  const C2Plan P = make_const_acc_plan(0.5, 60.0, 300.0);        // up, accelerating: 109 rev/s at 164 ms
  C2Plan Q = P;
  for (int k = 0; k < 64; ++k) Q.p[k] += 0.3;                     // a discontinuous successor
  uint64_t t0 = 0;
  u2b_arm(P, t0);
  const uint64_t tf = t0 + 1'000u;                                // F's stamp: ticks at odd ms of F's clock
  queue_deep_frame(P, 0, tf, 7, 4);
  Fix1Out o{};
  if (refuse_el_us >= 0) {
    run_ticks_to(tf + (uint64_t)refuse_el_us);                    // every tick before the refusing one
    queue_deep_frame(Q, 5, tf, 7, 4);                             // stamped tf + 125 ms: promotable to 275 ms
    run_ticks_to(tf + (uint64_t)refuse_el_us + 1u);               // the refusing tick
  } else {
    run_ticks_to(tf + 166'000u);                                  // through the 165 ms tick
  }
  REQUIRE(interp_sched_phase(1) == 2);
  o.entry = s_sg[SG_HAND].t0_us - (int64_t)tf;
  o.ep = s_sg[SG_HAND].ep[HAND_AXIS];
  o.ev = s_sg[SG_HAND].ev[HAND_AXIS];
  o.c1 = s_sg[SG_HAND].c1_stop;
  run_ticks_to(tf + 400'000u);
  REQUIRE(interp_sched_phase(1) == 3);
  o.fp = s_sg[SG_HAND].ep[HAND_AXIS];
  o.refused = interp_sched_refused();
  o.latched = interp_sched_hold_latched();
  u2b_disarm();
  return o;
}
TEST_CASE("FW 54 audit fix 1: a tentative refusal past the Hand C1 decision instant takes the C1 path at exactly (N-1)T + 14 ms") {
  const Fix1Out ord = fix1_run(-1);
  REQUIRE(ord.c1);
  CHECK(ord.entry == 164'000);
  CHECK(ord.refused == 0u);
  SUBCASE("the decision tick (165 ms): entry instant, state and final position are the ordinary C1 stop's") {
    const Fix1Out at = fix1_run(165'000);
    CHECK(at.c1);
    CHECK(at.entry == 164'000);
    CHECK(at.ep == ord.ep);
    CHECK(at.ev == ord.ev);
    CHECK(at.fp == ord.fp);
    CHECK(at.refused == 1u);
    CHECK(at.latched);
  }
  SUBCASE("the tick after (167 ms): the ordinary C1 stop already runs; the refusal latches, stop unchanged") {
    const Fix1Out after = fix1_run(167'000);
    CHECK(after.c1);
    CHECK(after.entry == 164'000);
    CHECK(after.ep == ord.ep);
    CHECK(after.fp == ord.fp);
    CHECK(after.refused == 1u);
    CHECK(after.latched);
  }
  SUBCASE("the tick before (163 ms): an I-FW-20 refusal at the refusing tick, C1 from there, ending lower") {
    const Fix1Out before = fix1_run(163'000);
    CHECK(before.c1);
    CHECK(before.entry == 163'000);
    CHECK(before.fp < ord.fp);
    CHECK(before.refused == 1u);
    CHECK(before.latched);
  }
}

// I-FW-20 on the LEG group: Legs-only 7/4 frames at 2 rev/s. The Legs' committed
// region plus grace ends at 3T + 30 ms = 105 ms (104 ms committed, 106 ms tentative).
// The changed plan moves knots >= 4 by 0.05 rev (> the Legs' RESUME position tolerance).
TEST_CASE("FW 54 deep cover (I-FW-20), Legs: committed region accepts to 3T + 30 ms, tentative region resume-tests, exhaustion at 6T + 30 ms") {
  const C2Plan P = make_c2_plan(0.0, 12, 0.0);                    // the Hand is not in these frames
  uint64_t t0 = 0;
  auto start = [&]() { u2b_arm(P, t0); queue_sp(leg_payload(0, t0, 7, 4, 2.0f)); };
  SUBCASE("104 ms: promoted with a counted step") {
    start();
    run_ticks_to(t0 + 104'000u);
    queue_sp(leg_payload(3, t0, 7, 4, 2.0f, 0.05f, 4));
    interp_isr();
    CHECK(interp_sched_phase(0) == 1);
    CHECK(interp_sched_promo_step(0) == 1u);
    CHECK(interp_sched_refused() == 0u);
    u2b_disarm();
  }
  SUBCASE("106 ms: refused, latched; the refused u0 is the leg guard's reference through the stop") {
    start();
    run_ticks_to(t0 + 106'000u);
    const JbUdp::SetpointPayload q = leg_payload(3, t0, 7, 4, 2.0f, 0.05f, 4);
    queue_sp(q);
    interp_isr();
    CHECK(interp_sched_phase(0) == 2);
    CHECK(interp_sched_hold_latched());
    CHECK(interp_sched_refused() == 1u);
    CHECK(interp_sched_tent_refused(0) == 1u);
    CHECK(interp_sched_phase(1) == 0);
    for (int i = 0; i < 6; ++i) CHECK(interp_base_pos(i) == q.u0[i]);
    run_ticks_to(t0 + 300'000u);
    CHECK(interp_sched_phase(0) == 3);
    for (int i = 0; i < 6; ++i) CHECK(interp_base_pos(i) == q.u0[i]);
    u2b_disarm();
  }
  SUBCASE("130 ms: a same-plan successor plays on") {
    start();
    run_ticks_to(t0 + 130'000u);
    queue_sp(leg_payload(4, t0, 7, 4, 2.0f));
    interp_isr();
    CHECK(interp_sched_phase(0) == 1);
    CHECK(interp_sched_refused() == 0u);
    CHECK(interp_sched_promo_step(0) == 0u);
    u2b_disarm();
  }
  SUBCASE("no successor: PLAY at 178 ms, stopped at 180 ms") {
    start();
    run_ticks_to(t0 + 180'000u);
    CHECK(interp_sched_phase(0) == 1);
    interp_isr();
    CHECK(interp_sched_phase(0) >= 2);
    CHECK(interp_sched_stops() == 1u);
    CHECK(interp_sched_refused() == 0u);
    u2b_disarm();
  }
}

// A 60 ms- and a 120 ms-late successor at N=7/C=4 (design A.5 ii/iii). F, stamped
// t0, plays alone through a stall; the newest frame at the stall's end:
//   60 ms late:  stamped t0 + 75 (k = 3), lands at t0 + 88  (88 < 95: committed + grace);
//   120 ms late: stamped t0 + 125 (k = 5), lands at t0 + 148 (148 >= 95: tentative).
// (i) unchanged plan: no STOP, and p, v, a at every tick from 6 ms before the
//     landing through 10 ms after equal the analytic plan (the same cubic: the
//     promotion is continuous in all three);
// (ii) the plan's knots >= 4 moved inside the stall: at 60 ms late the successor
//     is promoted with a counted step (the committed region: FW 53's grace class,
//     F2, no STOP); at 120 ms late it is refused into a latched stop at the landing
//     tick, p and v continuous with F there.
TEST_CASE("FW 54 late successor at N=7/C=4 (Hand): 60 ms late rides the committed region, 120 ms late is resume-tested") {
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  C2Plan Q = P;
  for (int k = 4; k < 64; ++k) Q.p[k] += 0.3;
  struct Late { int k; uint64_t land; bool tentative; };
  const Late cases[] = { {3, 88'000u, false}, {5, 148'000u, true} };
  for (const Late& c : cases) {
    for (int changed = 0; changed < 2; ++changed) {
      CAPTURE(c.k);
      CAPTURE(changed);
      uint64_t t0 = 0;
      u2b_arm(P, t0);
      queue_deep_frame(P, 0, t0, 7, 4);
      auto ticks = run_ticks_to(t0 + c.land);
      queue_deep_frame(changed ? Q : P, c.k, t0, 7, 4);
      for (const auto& h : run_ticks_to(t0 + c.land + 10'000u)) ticks.push_back(h);
      if (!changed) {
        CHECK(interp_sched_phase(1) == 1);
        CHECK(s_sg[SG_HAND].frame_t_start_us == (int64_t)(t0 + (uint64_t)c.k * 25'000u));
        CHECK(interp_sched_promo_step(1) == 0u);
        CHECK(interp_sched_refused() == 0u);
        CHECK(interp_sched_stops() == 0u);
        float max_da = 0.0f;
        int n = 0;
        for (size_t j = 0; j < ticks.size(); ++j) {
          const HandTick& h = ticks[j];
          if (h.now + 6'000u < t0 + c.land) continue;
          double pr, vr, ar;
          plan_ref(P, t0, h.now, pr, vr, ar);
          CHECK(std::fabs(h.p - pr) < 2e-3);
          CHECK(std::fabs(h.v - vr) < 2e-2);
          CHECK(std::fabs(h.a - ar) < 1.0);
          if (n++ > 0) max_da = std::max(max_da, std::fabs(h.a - ticks[j - 1].a));
        }
        CHECK(n >= 8);
        CHECK(max_da < 70.0f);                                    // jerk * 2 ms, as the U2a handover case
      } else if (!c.tentative) {
        CHECK(interp_sched_phase(1) == 1);
        CHECK(interp_sched_promo_step(1) == 1u);
        CHECK(interp_sched_refused() == 0u);
        CHECK_FALSE(interp_sched_hold_latched());
      } else {
        CHECK(interp_sched_phase(1) >= 2);
        CHECK(interp_sched_hold_latched());
        CHECK(interp_sched_refused() == 1u);
        CHECK(interp_sched_tent_refused(1) == 1u);
        CHECK(interp_base_pos(HAND_AXIS) == (float)Q.p[c.k]);
        const HandTick* before = nullptr;
        const HandTick* at = nullptr;
        for (const auto& h : ticks) {
          if (h.now + 2'000u == t0 + c.land) before = &h;
          if (h.now == t0 + c.land) at = &h;
        }
        REQUIRE(before != nullptr);
        REQUIRE(at != nullptr);
        CHECK(at->phase == 2);                                    // stopping AT the landing tick
        CHECK(std::fabs(at->p - before->p - before->v * 0.002f) < 0.01f);
        CHECK(std::fabs(at->v - before->v) < 1.0f);
      }
      u2b_disarm();
    }
  }
}

// I-FW-21 (proposed amendment of I-FW-2): interp_base_pos() is the leg guard's whole
// input (fault_machine.cpp compares it with the encoder). Legs at 4 rev/s.
// (a) 3-knot frames, on time and then stalled through span 1, the grace, the stop
//     and the hold: the reference is the promoted u0 at EVERY tick (FW 53's).
// (b) one 7/4 frame alone: knot max(k-1, 0) while span k plays, knot 4 through the
//     last span's grace, kept through STOP and HOLD.
TEST_CASE("FW 54 leg guard reference (I-FW-21): u0 for every 3-knot instant; knot max(k-1,0) while a 7-knot frame plays span k") {
  const C2Plan P = make_c2_plan(0.0, 12, 0.0);
  uint64_t t0 = 0;
  SUBCASE("3/3: the promoted u0, on time and through a stall (FW 53 bit for bit)") {
    u2b_arm(P, t0);
    for (int k = 0; k < 4; ++k) queue_sp(leg_payload(k, t0, 3, 3, 4.0f));
    int checked = 0;
    while (fake_wall_us() < t0 + 300'000u) {
      interp_isr();
      if (fake_wall_us() >= t0) {
        const int kp = std::min(3, (int)((fake_wall_us() - t0) / 25'000u));
        for (int i = 0; i < 6; ++i) CHECK(interp_base_pos(i) == leg_knot(kp, 4.0f, 0.0f, 1000));
        ++checked;
      }
      fake_advance(INTERP_PERIOD_US);
    }
    CHECK(checked >= 148);
    CHECK(interp_sched_phase(0) == 3);                            // ran out at 75 + 80 ms and holds
    u2b_disarm();
  }
  SUBCASE("7/4 alone: the knot before the played span, kept through STOP/HOLD") {
    u2b_arm(P, t0);
    queue_sp(leg_payload(0, t0, 7, 4, 4.0f));
    int checked = 0;
    while (fake_wall_us() < t0 + 300'000u) {
      interp_isr();
      if (fake_wall_us() >= t0) {
        const int span = std::min(5, (int)((fake_wall_us() - t0) / 25'000u));
        const int r = std::max(span - 1, 0);
        for (int i = 0; i < 6; ++i) CHECK(interp_base_pos(i) == leg_knot(r, 4.0f, 0.0f, 1000));
        ++checked;
      }
      fake_advance(INTERP_PERIOD_US);
    }
    CHECK(checked >= 148);
    CHECK(interp_sched_phase(0) == 3);
    u2b_disarm();
  }
}

// FW 54 audit fix 2: the base command a REFUSAL leaves (fault_machine.cpp's leg
// guard compares interp_base_pos() with the encoder, MAX_DEVIATION_REV 1.0) is the
// refused frame's knot sched_guard_ref_knot(nk, now - t_start), not its u0. Legs at
// 8 rev/s: F (7/4, stamped t0) plays; Q (stamped t0 + 25 ms, a re-aim 0.05 rev off
// from absolute knot 5 on) lands el ms after its stamp in F's tentative region and is
// refused. The encoder is modelled as tracking the scheduled command exactly; the
// deviation is the max over the stop and 100 ms of hold. `off_all` moves every knot
// of Q (a plan genuinely far from the encoder).
struct Fix2Out { float ref, dev, dev_u0; };
static Fix2Out fix2_run(uint64_t el_us, float off_all) {
  const C2Plan P = make_c2_plan(0.0, 12, 0.0);
  uint64_t t0 = 0;
  u2b_arm(P, t0);
  queue_sp(leg_payload(0, t0, 7, 4, 8.0f));
  run_ticks_to(t0 + 25'000u + el_us);
  JbUdp::SetpointPayload q = leg_payload(1, t0, 7, 4, 8.0f, 0.05f, 5);
  if (off_all != 0.0f) q = leg_payload(1, t0, 7, 4, 8.0f, off_all, 0);
  queue_sp(q);
  interp_isr();
  REQUIRE(interp_sched_tent_refused(0) == 1u);
  Fix2Out o{interp_base_pos(0), 0.0f, 0.0f};
  while (interp_sched_phase(0) != 3) {
    float p, v, a;
    sched_eval_axis(s_sg[SG_LEGS], 0, (int64_t)fake_mono_us(), p, v, a);
    o.dev = std::max(o.dev, std::fabs(interp_base_pos(0) - p));
    o.dev_u0 = std::max(o.dev_u0, std::fabs(q.u0[0] - p));         // FW 54 as reviewed: the refused u0
    CHECK(interp_base_pos(0) == o.ref);                             // held through the stop
    fake_advance(INTERP_PERIOD_US);
    interp_isr();
  }
  o.dev = std::max(o.dev, std::fabs(interp_base_pos(0) - s_sg[SG_LEGS].ep[0]));
  o.dev_u0 = std::max(o.dev_u0, std::fabs(q.u0[0] - s_sg[SG_LEGS].ep[0]));
  u2b_disarm();
  return o;
}
TEST_CASE("FW 54 audit fix 2: a refused deep frame's guard reference is its I-FW-21 knot (no false trip); a far plan still trips; 3/3 reads u0") {
  SUBCASE("7/4 refused 100 ms after its stamp at 8 rev/s: knot 3 of Q, inside the guard") {
    const Fix2Out o = fix2_run(100'000u, 0.0f);
    CHECK(o.ref == leg_knot(1 + 3, 8.0f, 0.05f, 5));               // span 4 played -> knot 3
    CHECK(o.dev < MAX_DEVIATION_REV);
    CHECK(o.dev < o.dev_u0 - 0.5f);
    fprintf(stderr, "[fix2] el 100 ms: ref %.3f dev %.3f rev (refused u0 would be %.3f)\n", o.ref, o.dev, o.dev_u0);
  }
  SUBCASE("7/4 refused 140 ms after its stamp: the refused u0 would trip (> 1.0), knot 4 does not") {
    const Fix2Out o = fix2_run(140'000u, 0.0f);
    CHECK(o.ref == leg_knot(1 + 4, 8.0f, 0.05f, 5));
    CHECK(o.dev_u0 > MAX_DEVIATION_REV);
    CHECK(o.dev < MAX_DEVIATION_REV);
    fprintf(stderr, "[fix2] el 140 ms: ref %.3f dev %.3f rev (refused u0 would be %.3f)\n", o.ref, o.dev, o.dev_u0);
  }
  SUBCASE("a refused plan 1.5 rev from the encoder still trips at the unchanged threshold") {
    const Fix2Out o = fix2_run(100'000u, 1.5f);
    CHECK(o.dev > MAX_DEVIATION_REV);
    fprintf(stderr, "[fix2] far plan: ref %.3f dev %.3f rev\n", o.ref, o.dev);
  }
  SUBCASE("3/3: a frame refused in the stop is read at its u0 (FW 53)") {
    const C2Plan P = make_c2_plan(0.0, 12, 0.0);
    uint64_t t0 = 0;
    u2b_arm(P, t0);
    queue_sp(leg_payload(0, t0, 3, 3, 8.0f));
    run_ticks_to(t0 + 90'000u);                                     // exhausted at 80 ms: in the stop
    REQUIRE(interp_sched_phase(0) == 2);
    const JbUdp::SetpointPayload q = leg_payload(2, t0, 3, 3, 8.0f, 0.05f, 0);   // stamped 50 ms, el 40 ms
    queue_sp(q);
    interp_isr();
    CHECK(interp_sched_hold_latched());
    for (int i = 0; i < 6; ++i) CHECK(interp_base_pos(i) == q.u0[i]);
    for (uint64_t el = 0; el < 50'000u; el += 1'000u) CHECK(sched_guard_ref_knot(3, (int64_t)el) == 0);
    u2b_disarm();
  }
}

// ═══ FW 54 (U5) STOP_EVENT, proposed I-FW-22 ═════════════════════════════════
// "Every STOP, refusal and resume edge MUST be sent on the event port within
// 2 ms of the ISR edge, carrying the stop's final position." Driven end to end
// through the real ISR ring and the real net-task sender (stop_event_tx.h) with
// a capturing send; the socket half (PORT_EVENT, own seq) is test_udp_link's.
// THE NET TASK IS MODELLED AT ITS WORST PHASE: one pass 1 ms after each ISR tick
// and one just before the next, so the first copy of an edge leaves 1 ms after
// the tick that took it. What must hold, per case: final_p is bit-for-bit the
// position the scheduler then holds (the same stop_eval / hand_c1_stop_eval
// call at D), the first copy leaves <= 2 ms after the ISR tick, three copies
// share one ev_seq, the counters equal the heartbeat's getters at the edge, and
// nothing at all is sent while nothing changes.
#include "stop_event_tx.h"
namespace u5 {
static std::vector<JbUdp::StopEventPayload> sent;
static StopEventTx tx;
static bool capture(JbUdp::StopEventPayload* p) { sent.push_back(*p); return true; }
static void net_pass() { tx.service(fake_mono_us(), interp_stop_event_pop, capture); }
static void reset() { sent.clear(); tx.reset(); }
static void run_to(uint64_t t_end, bool net = true) {
  while (fake_wall_us() < t_end) {
    interp_isr();
    if (interp_hand_lane_active())
      write_pos_vel(hand_axis(), axes[HAND_AXIS].target_pos_rev, 0.0f, fake_mono_us());
    fake_advance(1'000u); if (net) net_pass();
    fake_advance(1'000u); if (net) net_pass();
  }
}
// First copies (repeat 0) of one group's events, in ev_seq order.
static std::vector<JbUdp::StopEventPayload> firsts(int group = -1) {
  std::vector<JbUdp::StopEventPayload> out;
  for (const auto& e : sent) if (e.repeat == 0 && (group < 0 || e.group == group)) out.push_back(e);
  return out;
}
static bool has(const JbUdp::StopEventPayload& e, uint8_t f) { return (e.flags & f) != 0; }
// The three copies of one event: same content but repeat / tx_mono_us; at the
// first pass, +2 ms and +5 ms after it (passes fall on the 1 ms grid).
static void check_copies(uint32_t seq) {
  std::vector<JbUdp::StopEventPayload> c;
  for (const auto& e : sent) if (e.ev_seq == seq) c.push_back(e);
  REQUIRE(c.size() == 3u);
  for (uint8_t r = 0; r < 3; ++r) {
    CHECK(c[r].repeat == r);
    JbUdp::StopEventPayload a = c[r], b = c[0];
    a.repeat = b.repeat = 0; a.tx_mono_us = b.tx_mono_us = 0;
    CHECK(memcmp(&a, &b, sizeof(a)) == 0);
  }
  CHECK(c[0].tx_mono_us - c[0].isr_mono_us <= 2'000u);
  CHECK(c[1].tx_mono_us == c[0].tx_mono_us + 2'000u);
  CHECK(c[2].tx_mono_us == c[0].tx_mono_us + 5'000u);
}
static C2Plan hold_plan(float p) {
  C2Plan H{};
  for (int k = 0; k < 64; ++k) { H.p[k] = p; H.v[k] = 0.0; H.a[k] = 0.0; }
  return H;
}
}  // namespace u5

TEST_CASE("FW 54 STOP_EVENT (I-FW-22): a Hand C1 stop at speed carries the C1 curve's end, the position the scheduler holds") {
  const C2Plan P = make_const_acc_plan(0.0, 60.0, 1000.0);        // ~124 rev/s up at the C1 instant
  uint64_t t0 = 0;
  u2b_arm(P, t0);
  u5::reset();
  queue_deep_frame(P, 0, t0, 3, 3);
  u5::run_to(t0 + 64'000u);
  CHECK(u5::sent.empty());                                         // nothing while it plays
  u5::run_to(t0 + 66'000u);                                        // the ISR at t0+64 ms takes the edge
  REQUIRE(u5::sent.size() == 1u);
  const JbUdp::StopEventPayload e = u5::sent[0];
  CHECK(e.kind == JbUdp::StopEventKind::C1_STOP);
  CHECK(e.group == 1);
  CHECK(e.ev_seq == 1u);
  CHECK(e.repeat == 0);
  CHECK(e.entry_mono_us == t0 + (uint64_t)hand_c1_decide_us(3));
  CHECK(e.isr_mono_us == e.entry_mono_us);                         // the decision instant is on the tick grid
  CHECK(e.tx_mono_us - e.isr_mono_us <= 2'000u);                  // I-FW-22
  CHECK(e.entry_wall_us == e.entry_mono_us);                       // wall == mono in this harness
  CHECK(e.play_t_start_wall_us == t0);
  CHECK(u5::has(e, JbUdp::StopEventFlags::C1_CURVE));
  CHECK(u5::has(e, JbUdp::StopEventFlags::OUTPUT_ENABLED));
  CHECK(u5::has(e, JbUdp::StopEventFlags::PLAY_VALID));
  CHECK_FALSE(u5::has(e, JbUdp::StopEventFlags::FRAME_VALID));
  CHECK_FALSE(u5::has(e, JbUdp::StopEventFlags::LATCHED));
  CHECK(e.stop_d_s == s_sg[SG_HAND].stop_D);
  CHECK(e.entry_p[6] == s_sg[SG_HAND].ep[HAND_AXIS]);
  CHECK(e.entry_v[6] == s_sg[SG_HAND].ev[HAND_AXIS]);
  // The heartbeat's counters, read at the edge.
  CHECK(e.sched_stops == interp_sched_stops());
  CHECK(e.sched_hand_c1_stops == interp_sched_hand_c1_stops());
  CHECK(e.sched_refused == interp_sched_refused());
  CHECK(e.sched_stops == 1u);
  CHECK(e.g_stops == 1u);
  // final_p against the C1 curve in double (entry = the continued parabola at 64 ms).
  const double td = hand_c1_decide_us(3) * 1e-6, Pd = 60.0 * td + 500.0 * td * td, V = 60.0 + 1000.0 * td;
  double pe, ve, ae;
  c1_stop_ref(Pd, V, 1.0, pe, ve, ae);
  CHECK(std::fabs(e.final_p[6] - pe) < 2e-3);
  for (int i = 0; i < 6; ++i) CHECK(e.final_p[i] == 0.0f);         // the other group's slots
  // Run through D into HOLD: the scheduler holds exactly final_p.
  u5::run_to(t0 + 300'000u);
  REQUIRE(interp_sched_phase(1) == 3);
  CHECK(s_sg[SG_HAND].ep[HAND_AXIS] == e.final_p[6]);
  CHECK(axes[HAND_AXIS].target_pos_rev == doctest::Approx(e.final_p[6]).epsilon(1e-6));
  u5::check_copies(1);
  // The legs (flat at 0.5 in the same frame) exhaust at 3-knot cover + leg grace: one C2 event.
  const auto L = u5::firsts(0);
  REQUIRE(L.size() == 1u);
  CHECK(L[0].kind == JbUdp::StopEventKind::C2_STOP);
  CHECK(L[0].ev_seq == 2u);
  CHECK(L[0].entry_mono_us == t0 + (uint64_t)SCHED_EXHAUST_LEG_US);
  CHECK(L[0].sched_stops == 2u);
  for (int i = 0; i < 6; ++i) CHECK(L[0].final_p[i] == s_sg[SG_LEGS].ep[i]);
  CHECK(L[0].final_p[6] == 0.0f);
  u5::check_copies(2);
  CHECK(u5::sent.size() == 6u);                                    // two edges x three copies; HOLD sends nothing
  u2b_disarm();
}

TEST_CASE("FW 54 STOP_EVENT (I-FW-22): a Hand C2 stop carries stop_eval at D; a moving Leg stop likewise") {
  uint64_t t0 = 0;
  SUBCASE("Hand at 40 rev/s (below the C1 threshold): grace + C2 stop") {
    const C2Plan P = make_const_acc_plan(0.0, 40.0, 0.0);
    u2b_arm(P, t0);
    u5::reset();
    queue_deep_frame(P, 0, t0, 3, 3);
    u5::run_to(t0 + 300'000u);
    const auto H = u5::firsts(1);
    REQUIRE(H.size() == 1u);
    const JbUdp::StopEventPayload& e = H[0];
    CHECK(e.kind == JbUdp::StopEventKind::C2_STOP);
    CHECK_FALSE(u5::has(e, JbUdp::StopEventFlags::C1_CURVE));
    CHECK(e.entry_mono_us == t0 + (uint64_t)SCHED_EXHAUST_HAND_US);
    CHECK(e.isr_mono_us == e.entry_mono_us);
    CHECK(e.tx_mono_us - e.isr_mono_us <= 2'000u);
    CHECK(e.entry_p[6] == doctest::Approx(40.0 * SCHED_EXHAUST_HAND_US * 1e-6).epsilon(1e-4));
    CHECK(e.entry_v[6] == doctest::Approx(40.0).epsilon(1e-4));
    CHECK(e.stop_d_s > 0.0f);
    float p, v, a;
    stop_eval(e.entry_p[6], e.entry_v[6], e.entry_a[6], e.stop_d_s, e.stop_d_s, p, v, a);
    CHECK(e.final_p[6] == p);
    const double Dd = e.stop_d_s;                                  // closed form, A = 0 at entry
    CHECK(std::fabs(e.final_p[6] - (e.entry_p[6] + Dd * 40.0 * 0.5)) < 1e-4);
    REQUIRE(interp_sched_phase(1) == 3);
    CHECK(s_sg[SG_HAND].ep[HAND_AXIS] == e.final_p[6]);
    CHECK(e.sched_stops == 1u);                                    // the Hand's 70 ms exhaustion came first
    u5::check_copies(e.ev_seq);
    u2b_disarm();
  }
  SUBCASE("Legs-only frame at 2 rev/s: leg grace + C2 stop, every leg's final_p held") {
    const C2Plan P = make_c2_plan(0.0, 12, 0.0);
    u2b_arm(P, t0);
    u5::reset();
    queue_sp(leg_payload(0, t0, 3, 3, 2.0f));
    u5::run_to(t0 + 300'000u);
    CHECK(u5::firsts(1).empty());                                  // the Hand never played
    const auto L = u5::firsts(0);
    REQUIRE(L.size() == 1u);
    const JbUdp::StopEventPayload& e = L[0];
    CHECK(e.kind == JbUdp::StopEventKind::C2_STOP);
    CHECK(e.ev_seq == 1u);
    CHECK(e.entry_mono_us == t0 + (uint64_t)SCHED_EXHAUST_LEG_US);
    CHECK(e.tx_mono_us - e.isr_mono_us <= 2'000u);
    REQUIRE(interp_sched_phase(0) == 3);
    for (int i = 0; i < 6; ++i) {
      CHECK(e.entry_v[i] == doctest::Approx(2.0).epsilon(1e-4));
      CHECK(e.final_p[i] > e.entry_p[i]);                          // it still travels while braking
      CHECK(s_sg[SG_LEGS].ep[i] == e.final_p[i]);
    }
    CHECK(e.final_p[6] == 0.0f);
    CHECK(e.sched_stops == interp_sched_stops());
    u5::check_copies(1);
    u2b_disarm();
  }
}

TEST_CASE("FW 54 STOP_EVENT (I-FW-22): the I-FW-20 tentative-refusal stop is one event, LATCHED, with the refused frame's stamp") {
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  C2Plan Q = P;
  for (int k = 4; k < 64; ++k) Q.p[k] += 0.3;
  uint64_t t0 = 0;
  u2b_arm(P, t0);
  u5::reset();
  queue_deep_frame(P, 0, t0, 7, 4);
  u5::run_to(t0 + 96'000u);
  CHECK(u5::sent.empty());
  queue_deep_frame(Q, 3, t0, 7, 4);
  u5::run_to(t0 + 98'000u);                                        // the ISR at 96 ms refuses
  REQUIRE(interp_sched_phase(1) == 2);
  const auto H = u5::firsts(1);
  REQUIRE(H.size() == 1u);
  const JbUdp::StopEventPayload e = H[0];
  CHECK(e.kind == JbUdp::StopEventKind::TENT_REFUSAL_STOP);
  CHECK(e.entry_mono_us == t0 + 96'000u);
  CHECK(e.isr_mono_us == t0 + 96'000u);
  CHECK(e.tx_mono_us - e.isr_mono_us <= 2'000u);
  CHECK(e.play_t_start_wall_us == t0);
  CHECK(e.edge_frame_t_start_wall_us == t0 + 75'000u);
  CHECK(u5::has(e, JbUdp::StopEventFlags::LATCHED));
  CHECK(u5::has(e, JbUdp::StopEventFlags::FRAME_VALID));
  CHECK(u5::has(e, JbUdp::StopEventFlags::PLAY_VALID));
  CHECK(e.sched_stops == 0u);                                      // not an exhaustion (U2b's note)
  CHECK(e.sched_stops == interp_sched_stops());
  CHECK(e.sched_refused == 1u);
  CHECK(e.sched_refused == interp_sched_refused());
  CHECK(e.g_tent_refused == 1u);
  CHECK(e.g_refused == 1u);
  CHECK(e.g_stops == 1u);
  // A later discontinuous frame meets the latched hold: counted, but the latch
  // was already up, so no new edge (per latch transition, not per frame).
  queue_deep_frame(Q, 4, t0, 7, 4);
  u5::run_to(t0 + 300'000u);
  CHECK(interp_sched_refused() == 2u);
  CHECK(u5::firsts(1).size() == 1u);
  REQUIRE(interp_sched_phase(1) == 3);
  CHECK(s_sg[SG_HAND].ep[HAND_AXIS] == e.final_p[6]);
  u5::check_copies(e.ev_seq);
  u2b_disarm();
}

TEST_CASE("FW 54 STOP_EVENT (I-FW-22): the first refusal of a stop is an edge, later ones are not; a continuous hold frame resumes") {
  const C2Plan P = make_const_acc_plan(0.0, 40.0, 0.0);
  C2Plan Q = P;
  for (int k = 0; k < 64; ++k) Q.p[k] += 0.3;                      // the plan walked on, 0.3 rev away
  uint64_t t0 = 0;
  u2b_arm(P, t0);
  u5::reset();
  queue_deep_frame(P, 0, t0, 3, 3);
  u5::run_to(t0 + 76'000u);                                        // C2 stop entered at 70 ms
  auto H = u5::firsts(1);
  REQUIRE(H.size() == 1u);
  const JbUdp::StopEventPayload stop = H[0];
  CHECK(stop.kind == JbUdp::StopEventKind::C2_STOP);
  queue_deep_frame(Q, 3, t0, 3, 3);                                // stamped 75 ms, lands 76 ms: in the STOP
  u5::run_to(t0 + 78'000u);
  H = u5::firsts(1);
  REQUIRE(H.size() == 2u);
  const JbUdp::StopEventPayload ref = H[1];
  CHECK(ref.kind == JbUdp::StopEventKind::REFUSAL);
  CHECK(ref.ev_seq == stop.ev_seq + 1u);
  CHECK(ref.isr_mono_us == t0 + 76'000u);
  CHECK(ref.tx_mono_us - ref.isr_mono_us <= 2'000u);
  CHECK(ref.entry_mono_us == stop.entry_mono_us);                  // the same curve as its stop ...
  CHECK(ref.entry_p[6] == stop.entry_p[6]);
  CHECK(ref.entry_v[6] == stop.entry_v[6]);
  CHECK(ref.stop_d_s == stop.stop_d_s);
  CHECK(ref.final_p[6] == stop.final_p[6]);                        // ... so the same final position
  CHECK(ref.edge_frame_t_start_wall_us == t0 + 75'000u);
  CHECK(u5::has(ref, JbUdp::StopEventFlags::LATCHED));
  CHECK(ref.sched_refused == 1u);
  CHECK(ref.g_refused == 1u);
  queue_deep_frame(Q, 4, t0, 3, 3);                                // refused again: no edge
  u5::run_to(t0 + 200'000u);
  CHECK(interp_sched_refused() == 2u);
  CHECK(u5::firsts(1).size() == 2u);
  REQUIRE(interp_sched_phase(1) == 3);
  CHECK(interp_sched_hold_latched());
  // The forwarder's hold frame: every knot at final_p, v = 0, stamped now.
  const uint64_t th = fake_wall_us();
  queue_deep_frame(u5::hold_plan(stop.final_p[6]), 0, th, 3, 3);
  u5::run_to(th + 4'000u);
  CHECK(interp_sched_phase(1) == 1);                               // PLAY again
  CHECK_FALSE(s_sg[SG_HAND].latched);
  H = u5::firsts(1);
  REQUIRE(H.size() == 3u);
  const JbUdp::StopEventPayload res = H[2];
  CHECK(res.kind == JbUdp::StopEventKind::RESUME);
  CHECK(res.isr_mono_us == th);
  CHECK(res.tx_mono_us - res.isr_mono_us <= 2'000u);
  CHECK(u5::has(res, JbUdp::StopEventFlags::IN_HOLD));
  CHECK_FALSE(u5::has(res, JbUdp::StopEventFlags::LATCHED));
  CHECK(res.edge_frame_t_start_wall_us == th);
  CHECK(res.final_p[6] == stop.final_p[6]);
  CHECK(res.entry_p[6] == stop.final_p[6]);
  CHECK(res.stop_d_s == 0.0f);
  CHECK(res.g_resumes == 1u);
  CHECK(res.g_refused == 2u);
  CHECK(res.sched_refused == interp_sched_refused());
  u5::run_to(th + 10'000u);                                        // past the +5 ms copy
  u5::check_copies(res.ev_seq);
  u2b_disarm();
}

TEST_CASE("FW 54 STOP_EVENT (I-FW-22): two edges inside one net-task period are both delivered; a full ring is counted and leaves a seq gap") {
  uint64_t t0 = 0;
  SUBCASE("net task stalled across the Hand C1 and the leg C2 edges: one pass sends both, in order") {
    const C2Plan P = make_const_acc_plan(0.0, 60.0, 1000.0);
    u2b_arm(P, t0);
    u5::reset();
    queue_deep_frame(P, 0, t0, 3, 3);
    u5::run_to(t0 + 100'000u, /*net=*/false);
    CHECK(u5::sent.empty());
    u5::net_pass();
    REQUIRE(u5::sent.size() == 2u);
    CHECK(u5::sent[0].ev_seq == 1u);
    CHECK(u5::sent[0].kind == JbUdp::StopEventKind::C1_STOP);
    CHECK(u5::sent[1].ev_seq == 2u);
    CHECK(u5::sent[1].kind == JbUdp::StopEventKind::C2_STOP);
    CHECK(u5::sent[0].ev_overflow == 0u);
    u2b_disarm();
  }
  SUBCASE("nine edges before any pop: eight delivered, the ninth counted, its ev_seq skipped") {
    u2b_arm(make_c2_plan(0.0, 12, 0.0), t0);
    u5::reset();
    SchedGroup& g = s_sg[SG_HAND];
    g.active = true; g.phase = SCHED_HOLD; g.ep[HAND_AXIS] = 1.25f; g.t0_us = 5;
    for (int k = 0; k < 9; ++k) ev_emit(SG_HAND, JbUdp::StopEventKind::REFUSAL, g, 7, true, 3, true);
    CHECK(interp_stop_event_overflow() == 1u);
    u5::net_pass();
    REQUIRE(u5::sent.size() == 8u);
    for (uint32_t k = 0; k < 8; ++k) { CHECK(u5::sent[k].ev_seq == k + 1u); CHECK(u5::sent[k].final_p[6] == 1.25f); }
    CHECK(u5::sent[7].ev_overflow == 1u);
    ev_emit(SG_HAND, JbUdp::StopEventKind::REFUSAL, g, 7, true, 3, true);
    u5::sent.clear();
    u5::net_pass();
    REQUIRE(u5::firsts().size() == 1u);
    CHECK(u5::firsts()[0].ev_seq == 10u);                          // 9 was the dropped one
    g.active = false;
    u2b_disarm();
  }
}

TEST_CASE("FW 54 STOP_EVENT (I-FW-22): nothing is sent while nothing changes (on-time 3-knot successors, then a steady HOLD)") {
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  uint64_t t0 = 0;
  u2b_arm(P, t0);
  u5::reset();
  for (int k = 0; k < 12; ++k) {
    queue_deep_frame(P, k, t0, 3, 3);                              // each queued 4 ms ahead of its stamp
    u5::run_to(t0 + (uint64_t)k * 25'000u + 21'000u);
  }
  CHECK(u5::sent.empty());
  CHECK(interp_sched_stops() == 0u);
  CHECK(interp_sched_phase(1) == 1);
  u5::run_to(t0 + 12u * 25'000u + 400'000u);                       // the stream ends: one edge per group
  CHECK(u5::firsts(1).size() == 1u);
  CHECK(u5::firsts(0).size() == 1u);
  const size_t n = u5::sent.size();
  CHECK(n == 6u);
  u5::run_to(fake_wall_us() + 500'000u);                           // HOLD: silence
  CHECK(u5::sent.size() == n);
  u2b_disarm();
}

// FW 54 audit fix 4: EVERY edge out of STOP/HOLD into PLAY emits RESUME (I-FW-22).
// Both groups run out and HOLD; a disarm then an arm edge (the ISR sees both)
// re-arms the Legs' restart and deactivates the Hand group; the next frame is
// promoted through the Legs' restart branch and the Hand's fall-through. Each
// group's last event is then a RESUME at the promoting tick, keyed to the frame.
TEST_CASE("FW 54 audit fix 4: the arm-edge restart out of HOLD emits RESUME for the Legs (restart) and the Hand (fall-through)") {
  const C2Plan P = make_const_acc_plan(0.0, 40.0, 0.0);
  uint64_t t0 = 0;
  u2b_arm(P, t0);
  u5::reset();
  queue_deep_frame(P, 0, t0, 3, 3);                               // legs flat at 0.5, the Hand at 40 rev/s
  u5::run_to(t0 + 300'000u);
  REQUIRE(interp_sched_phase(0) == 3);
  REQUIRE(interp_sched_phase(1) == 3);
  const size_t n_stops = u5::firsts().size();                     // the two exhaustion stops
  CHECK(n_stops == 2u);
  s_output_enabled = false;
  u5::run_to(fake_wall_us() + 4'000u);
  s_output_enabled = true;
  u5::run_to(fake_wall_us() + 4'000u);
  REQUIRE(s_sg[SG_LEGS].restart);
  REQUIRE_FALSE(s_sg[SG_HAND].active);
  CHECK(u5::firsts().size() == n_stops);                          // the edges themselves send nothing
  const uint32_t rearms = s_sched_slew_rearms;
  const uint32_t resumes = s_sched_resumes;
  const uint64_t th = fake_wall_us();
  queue_deep_frame(u5::hold_plan(s_sg[SG_HAND].ep[HAND_AXIS]), 0, th, 3, 3);
  u5::run_to(th + 4'000u);
  CHECK(interp_sched_phase(0) == 1);
  CHECK(interp_sched_phase(1) == 1);
  CHECK(s_sched_slew_rearms == rearms + 1u);                      // the Legs took the restart branch
  CHECK(s_sched_resumes == resumes);                       // heartbeat: continuous resumes only
  for (int gi = 0; gi < 2; ++gi) {
    CAPTURE(gi);
    const auto E = u5::firsts(gi);
    REQUIRE(E.size() == 2u);
    CHECK(E[1].kind == JbUdp::StopEventKind::RESUME);
    CHECK(E[1].isr_mono_us == th);
    CHECK(E[1].edge_frame_t_start_wall_us == th);
    CHECK(u5::has(E[1], JbUdp::StopEventFlags::IN_HOLD));
    CHECK(E[1].g_resumes == 1u);
  }
  CHECK(u5::has(u5::firsts(0)[1], JbUdp::StopEventFlags::PLAY_VALID));         // the Legs group stayed active
  CHECK_FALSE(u5::has(u5::firsts(1)[1], JbUdp::StopEventFlags::PLAY_VALID));    // the Hand group had died
  u2b_disarm();
}

// FW 54 audit fix 8: StopEventTx evicts the oldest slot when more than
// STOP_EVENT_TX_SLOTS events are popped in one pass (the ISR can preempt the pop
// loop and push more). An event evicted in the SAME pass it was popped had not
// had its first copy yet; it now gets that copy at eviction, so every edge is sent
// at least once (its repeats are what is abandoned, counted in repeats_dropped).
namespace fix8 {
static uint32_t next_seq = 0, last_seq = 0;
static bool pop(JbUdp::StopEventPayload* out) {
  if (next_seq > last_seq) return false;
  memset(out, 0, sizeof(*out));
  out->ev_seq = next_seq++;
  return true;
}
}  // namespace fix8
TEST_CASE("FW 54 audit fix 8: more than 8 edges popped in one net-task pass are each sent at least once") {
  u5::reset();
  fix8::next_seq = 1; fix8::last_seq = 11;                        // 11 edges in one pass
  u5::tx.service(1'000'000u, fix8::pop, u5::capture);
  for (uint32_t s = 1; s <= 11; ++s) {
    CAPTURE(s);
    int firsts = 0;
    for (const auto& e : u5::sent) if (e.ev_seq == s && e.repeat == 0) ++firsts;
    CHECK(firsts == 1);
  }
  CHECK(u5::tx.repeats_dropped == 3u);
  CHECK(u5::tx.n == STOP_EVENT_TX_SLOTS);
  // The 8 kept events still get their +2 / +5 ms repeats.
  u5::tx.service(1'002'000u, fix8::pop, u5::capture);
  u5::tx.service(1'005'000u, fix8::pop, u5::capture);
  for (uint32_t s = 4; s <= 11; ++s) {
    int n = 0;
    for (const auto& e : u5::sent) if (e.ev_seq == s) ++n;
    CHECK(n == 3);
  }
  u5::reset();
}

// FW 54 audit fix 6: malformed deep frames THROUGH THE REAL INGEST (interp_on_setpoint):
// a NaN / Inf in a deep Knot (k >= 3) on a leg or the Hand, an old 240 B (PROTOCOL 14)
// datagram, and a short datagram whose bytes claim 7 Knots are each dropped whole
// without touching the scheduler queue or groups, the staleness clock or the seq
// high-water (the same seq is accepted right after).
TEST_CASE("FW 54 audit fix 6: deep-Knot NaN/Inf, an old 240 B datagram and a short 7-Knot datagram are dropped at ingest, state untouched") {
  reset_interp_test();
  seed_hand_encoder();
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  const uint64_t t0 = fake_wall_us() + 10'000u;
  uint16_t seq = 20;
  {
    JbUdp::SetpointPayload x = deep_payload(P, 0, t0, 3, 3);
    interp_on_setpoint(seq, reinterpret_cast<const uint8_t*>(&x), sizeof(x));
    REQUIRE(s_sq_n == 1);
  }
  const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
  struct Bad { const char* what; int knot; int axis; bool vel; float val; uint16_t len; };
  const Bad bad[] = {
    {"hand u3 NaN", 3, 6, false, nan, JbUdp::SETPOINT_SIZE},
    {"hand v6 Inf", 6, 6, true, inf, JbUdp::SETPOINT_SIZE},
    {"leg 2 u5 -Inf", 5, 2, false, -inf, JbUdp::SETPOINT_SIZE},
    {"leg 0 v4 NaN", 4, 0, true, nan, JbUdp::SETPOINT_SIZE},
    {"old 240 B datagram", -1, 0, false, 0.0f, 240u},
    {"short datagram claiming 7 Knots", -1, 0, false, 0.0f, (uint16_t)(JbUdp::SETPOINT_SIZE - 1u)},
  };
  for (const Bad& b : bad) {
    CAPTURE(b.what);
    fake_advance(1'000);
    const uint32_t frames = interp_sched_frames();
    const uint64_t last = interp_last_setpoint_us();
    const uint8_t qn = s_sq_n;
    const int64_t q0 = s_sq[0].t_start_us;
    const uint8_t ph0 = interp_sched_phase(0), ph1 = interp_sched_phase(1);
    JbUdp::SetpointPayload x = deep_payload(P, 1, t0, 7, 4);
    REQUIRE(x.frame_knots == 7);
    if (b.knot >= 0) {
      float* U[7] = { x.u0, x.u1, x.u2, x.u3, x.u4, x.u5, x.u6 };
      float* V[7] = { x.v0, x.v1, x.v2, x.v3, x.v4, x.v5, x.v6 };
      (b.vel ? V : U)[b.knot][b.axis] = b.val;
    }
    interp_on_setpoint((uint16_t)(seq + 1), reinterpret_cast<const uint8_t*>(&x), b.len);
    CHECK(interp_sched_frames() == frames);
    CHECK(s_sq_n == qn);
    CHECK(s_sq[0].t_start_us == q0);
    CHECK(interp_last_setpoint_us() == last);
    CHECK(s_last_sp_seq == seq);
    CHECK(interp_sched_phase(0) == ph0);
    CHECK(interp_sched_phase(1) == ph1);
  }
  // The clean 7/4 frame with the same seq is accepted: nothing above moved the high-water.
  JbUdp::SetpointPayload ok = deep_payload(P, 1, t0, 7, 4);
  interp_on_setpoint((uint16_t)(seq + 1), reinterpret_cast<const uint8_t*>(&ok), sizeof(ok));
  CHECK(s_sq_n == 2);
  CHECK(s_last_sp_seq == (uint16_t)(seq + 1));
}

// FW 54 audit fix 6: one I-FW-20 behaviour case entered through the REAL ingest
// (interp_on_setpoint: the depth gate, the isfinite drop, the stamp mapping and the
// ordered queue) rather than queue_deep_frame: the U2b Hand case's 94 ms / 96 ms pair.
TEST_CASE("FW 54 audit fix 6: I-FW-20 through real ingest, a stepped 7/4 successor is promoted at 94 ms and refused at 96 ms") {
  const C2Plan P = make_c2_plan(1500.0, 12, 5.0);
  C2Plan Q = P;
  for (int k = 4; k < 64; ++k) Q.p[k] += 0.3;
  for (int tentative = 0; tentative < 2; ++tentative) {
    CAPTURE(tentative);
    uint64_t t0 = 0;
    u2b_arm(P, t0);
    JbUdp::SetpointPayload f = deep_payload(P, 0, t0, 7, 4);
    interp_on_setpoint(1, reinterpret_cast<const uint8_t*>(&f), sizeof(f));
    REQUIRE(s_sq_n == 1);
    run_ticks_to(t0 + (tentative ? 96'000u : 94'000u));
    JbUdp::SetpointPayload q = deep_payload(Q, 3, t0, 7, 4);
    interp_on_setpoint(2, reinterpret_cast<const uint8_t*>(&q), sizeof(q));
    REQUIRE(s_sq_n == 1);
    interp_isr();
    if (!tentative) {
      CHECK(interp_sched_phase(1) == 1);
      CHECK(s_sg[SG_HAND].frame_t_start_us == (int64_t)(t0 + 75'000u));
      CHECK(interp_sched_promo_step(1) == 1u);
      CHECK(interp_sched_refused() == 0u);
    } else {
      CHECK(interp_sched_phase(1) == 2);
      CHECK(interp_sched_hold_latched());
      CHECK(interp_sched_tent_refused(1) == 1u);
      CHECK(interp_base_pos(HAND_AXIS) == (float)Q.p[3]);
      CHECK(s_sg[SG_HAND].t0_us == (int64_t)(t0 + 96'000u));
    }
    u2b_disarm();
  }
}

// ═══════════════════════════════════════════════════════════════════════════
//  I-FW-24 (FW 57 U1): the Leg position choke, leg_position_tx()
//    Every Leg Set_Input_Pos lies within V_b x max(dt, T) (+1e-6) of the last
//    frame sent to that Leg (V_b 9.25 rev/s stream, 2.5 rev/s lane; dt measured,
//    capped at LEG_TX_GAP_US), or (stream) moves toward the clamp anchor inside
//    the lead band, or after a gap/invalidation is measured from the encoder;
//    past the bound it is clamped onto it and counted, never dropped.
// ═══════════════════════════════════════════════════════════════════════════
namespace ifw24 {
struct Wire { bool seen = false; float pos = 0.0f; float vel = 0.0f; float tor = 0.0f; uint8_t buf[8] = {0}; };
// The last Set_Input_Pos recorded for `axis`, decoded back to the Jugglebot convention.
static Wire last_to(uint8_t axis) {
  Wire w;
  for (size_t k = 0; k < fake_sent_count(); ++k) {
    const SentFrame& f = fake_sent_at(k);
    if ((f.id & ODrive::CMD_ID_MASK) != CMD_SETPOS || ODrive::axis_of(f.id) != axis) continue;
    float p; int16_t vi, ti;
    memcpy(&p, &f.buf[0], 4); memcpy(&vi, &f.buf[4], 2); memcpy(&ti, &f.buf[6], 2);
    w.seen = true; memcpy(w.buf, f.buf, 8);
    w.pos = ODrive::leg_sign(axis, p);
    w.vel = ODrive::leg_sign(axis, (float)vi / LEG_VEL_SCALE);
    w.tor = ODrive::leg_sign(axis, (float)ti / LEG_TOR_SCALE);
  }
  return w;
}
// Leg 0 present with a FRESH encoder at `enc`, and one frame already sent at `p0`
// (from the encoder, so inside the bound): the record every case starts from.
static void prime(float p0, float enc) {
  reset_interp_test();
  axes[0].heartbeat_seen = true;
  write_pos_vel(axes[0], enc, 0.0f, fake_mono_us());
  const LegTxOutcome o = leg_position_tx(0, p0, 0.0f, 0.0f, LegTxWho::STREAM, enc, fake_mono_us());
  REQUIRE(o.sent);
  REQUIRE_FALSE(o.clamped);
  fake_clear_sent();
}
static constexpr float B_STREAM_TICK = LEG_STREAM_SLEW_RPS * INTERP_PERIOD_US * 1e-6f;   // 0.0185
static constexpr float B_LANE_TICK   = LEG_LANE_SLEW_RPS   * INTERP_PERIOD_US * 1e-6f;   // 0.005
}  // namespace ifw24

TEST_CASE("I-FW-24: the owner's numbers: 0.0185 rev per 500 Hz tick for the stream, 0.005 for the lane, 6 ms gap") {
  using namespace ifw24;
  CHECK(B_STREAM_TICK == doctest::Approx(0.0185f).epsilon(1e-6));
  CHECK(B_LANE_TICK == doctest::Approx(0.005f).epsilon(1e-6));
  CHECK(LEG_TX_GAP_US == 6000u);
  CHECK(LEG_STREAM_SLEW_RPS < ODriveDefaults::LEG_VEL_LIMIT_RPS);
}

TEST_CASE("I-FW-24: the planned peak Leg speed at the configured Sitting limit stays under the stream backstop") {
  // trajectory_op.leg_vel_limit_mmps (600) at the largest mm_to_rev is 8.50 rev/s;
  // the backstop is 9.25. Raising the Sitting limit past about 653 mm/s fails HERE:
  // raise jugglebot_odrive_defaults.leg_stream_backstop_rps with it (YAML comment).
  float worst = 0.0f;
  for (int i = 0; i < 6; ++i) worst = std::max(worst, Geometry::MM_TO_REV[i]);
  const float peak_rps = TrajOp::LEG_VEL_LIMIT_MMPS * worst;
  CHECK(peak_rps == doctest::Approx(8.4956f).epsilon(1e-3));
  CHECK(peak_rps < LEG_STREAM_SLEW_RPS);

  // And through the REAL ISR: a Leg streamed at that peak speed, with late and
  // early ticks (1.5 to 2.5 ms), is never clamped and every step is inside its bound.
  using namespace ifw24;
  reset_interp_test();
  axes[0].heartbeat_seen = true;
  axes[0].pos_rev = 1.0f;
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  interp_set_output_enabled(true);
  float p_cmd = 1.0f; float v_cmd = 0.0f;
  bool have_prev = false; float prev = 0.0f; uint64_t prev_us = 0;
  int fast_frames = 0;
  for (int k = 0; k < 900; ++k) {
    // Hold still until the arm-edge recovery slew hands back, then run at the peak.
    if (!s_recover_slewing && k > 10) v_cmd = peak_rps;
    float u0[6] = {p_cmd, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
    float v0[6] = {v_cmd, 0, 0, 0, 0, 0};
    stage(u0, nullptr, v0, zeros, (uint16_t)(k + 1));
    fake_clear_sent();
    interp_isr();
    const Wire w = last_to(0);
    REQUIRE(w.seen);
    const uint64_t now = fake_mono_us();
    if (have_prev) {
      const uint64_t dt = std::max<uint64_t>(now - prev_us, INTERP_PERIOD_US);
      CHECK(std::fabs(w.pos - prev) <= LEG_STREAM_SLEW_RPS * dt * 1e-6f + LEG_TX_SLEW_EPS_REV);
      if (std::fabs(w.pos - prev) > 0.8f * peak_rps * INTERP_PERIOD_US * 1e-6f) ++fast_frames;
    }
    have_prev = true; prev = w.pos; prev_us = now;
    axes[0].pos_rev = axes[0].target_pos_rev;         // the Leg tracks: no lead clamp
    const uint64_t step = (k % 3 == 0) ? 2500u : ((k % 3 == 1) ? 1500u : 2000u);
    fake_advance(step);
    p_cmd += v_cmd * step * 1e-6f;
    if (p_cmd > 3.5f) break;                          // stay inside the stroke
  }
  CHECK(fast_frames > 50);                            // the peak really was flown
  CHECK(interp_leg_slew_clamps(0) == 0u);
}

TEST_CASE("I-FW-24: a frame inside the bound goes out bit for bit") {
  using namespace ifw24;
  prime(1.0f, 1.0f);
  fake_advance(INTERP_PERIOD_US);
  const LegTxOutcome o = leg_position_tx(0, 1.0f + 0.018f, 7.5f, 0.12f, LegTxWho::STREAM, 1.0f, fake_mono_us());
  CHECK(o.sent); CHECK_FALSE(o.clamped); CHECK(o.r != TxResult::FAILED);
  const ODrive::CanFrame want = ODrive::encode_leg_setpoint(0, 1.0f + 0.018f, 7.5f, 0.12f);
  REQUIRE(fake_sent_count() == 1);
  CHECK(fake_sent_at(0).id == want.id);
  CHECK(memcmp(fake_sent_at(0).buf, want.buf, 8) == 0);
  CHECK(fake_last_tx_class() == (int)TxCls::LEGS);
  CHECK(interp_leg_slew_clamps(0) == 0u);
}

TEST_CASE("I-FW-24: a far frame is clamped onto the bound and counted (stream 9.25 rev/s, lane 2.5 rev/s)") {
  using namespace ifw24;
  SUBCASE("stream: 0.0 from 2.194 goes out at 2.194 - 0.0185, vel_ff -9.25") {
    prime(2.194f, 2.194f);
    fake_advance(INTERP_PERIOD_US);
    const LegTxOutcome o = leg_position_tx(0, 0.0f, -1.0f, 0.3f, LegTxWho::STREAM, 2.194f, fake_mono_us());
    CHECK(o.sent); CHECK(o.clamped);
    const Wire w = last_to(0);
    CHECK(w.pos == doctest::Approx(2.194f - B_STREAM_TICK).epsilon(1e-6));
    CHECK(w.vel == doctest::Approx(-LEG_STREAM_SLEW_RPS).epsilon(1e-3));
    CHECK(w.tor == doctest::Approx(0.3f).epsilon(1e-3));               // torque_ff unchanged
    CHECK(interp_leg_slew_clamps(0) == 1u);
    CHECK(interp_leg_slew_excess_max(0) == doctest::Approx(2.194f - B_STREAM_TICK).epsilon(1e-4));
    CHECK(interp_leg_lane_slew_clamps() == 0u);
    // Clamp and continue: the next tick ramps on from the clamped frame.
    fake_advance(INTERP_PERIOD_US);
    leg_position_tx(0, 0.0f, 0.0f, 0.0f, LegTxWho::STREAM, 2.194f, fake_mono_us());
    CHECK(last_to(0).pos == doctest::Approx(2.194f - 2.0f * B_STREAM_TICK).epsilon(1e-6));
    CHECK(interp_leg_slew_clamps(0) == 2u);
  }
  SUBCASE("lane: 0.0 from 2.194 goes out at 2.189, and rule 3 never applies to the lane") {
    prime(2.194f, 2.194f);
    fake_advance(INTERP_PERIOD_US);
    leg_position_tx(0, 0.0f, 0.0f, 0.0f, LegTxWho::LANE, 2.194f, fake_mono_us());
    CHECK(last_to(0).pos == doctest::Approx(2.194f - B_LANE_TICK).epsilon(1e-6));
    CHECK(last_to(0).vel == doctest::Approx(-LEG_LANE_SLEW_RPS).epsilon(1e-3));
    CHECK(interp_leg_lane_slew_clamps() == 1u);
    // A lane frame at cruise (exactly 0.005 per tick) is on the bound and passes.
    fake_clear_sent();
    fake_advance(INTERP_PERIOD_US);
    const LegTxOutcome o = leg_position_tx(0, 2.194f - 2.0f * B_LANE_TICK, -2.5f, 0.0f, LegTxWho::LANE, 2.194f, fake_mono_us());
    CHECK_FALSE(o.clamped);
  }
}

TEST_CASE("I-FW-24: the bound scales with the measured interval, floored at one tick and capped at the gap") {
  using namespace ifw24;
  SUBCASE("a late tick (3 ms) admits 9.25 x 3 ms") {
    prime(1.0f, 1.0f);
    fake_advance(3000);
    CHECK_FALSE(leg_position_tx(0, 1.0f + 0.0277f, 0, 0, LegTxWho::STREAM, 1.0f, fake_mono_us()).clamped);
    prime(1.0f, 1.0f);
    fake_advance(3000);
    CHECK(leg_position_tx(0, 1.0f + 0.03f, 0, 0, LegTxWho::STREAM, 1.0f, fake_mono_us()).clamped);
    CHECK(last_to(0).pos == doctest::Approx(1.0f + LEG_STREAM_SLEW_RPS * 0.003f).epsilon(1e-6));
  }
  SUBCASE("an early tick (1 ms) still gets one full tick of travel") {
    prime(1.0f, 1.0f);
    fake_advance(1000);
    CHECK_FALSE(leg_position_tx(0, 1.0f + 0.0184f, 0, 0, LegTxWho::STREAM, 1.0f, fake_mono_us()).clamped);
  }
  SUBCASE("at the gap (6 ms) the record still holds; past it the encoder is the reference") {
    prime(1.0f, 1.0f);
    fake_advance(LEG_TX_GAP_US);
    CHECK_FALSE(leg_position_tx(0, 1.0f + 0.055f, 0, 0, LegTxWho::STREAM, 1.0f, fake_mono_us()).clamped);
    prime(1.0f, 1.0f);
    fake_advance(7000);
    write_pos_vel(axes[0], 1.2f, 0.0f, fake_mono_us());          // the Leg moved meanwhile
    // 1.25 is 0.25 from the old frame but 0.05 from the encoder: measured from the encoder.
    CHECK_FALSE(leg_position_tx(0, 1.25f, 0, 0, LegTxWho::STREAM, 1.2f, fake_mono_us()).clamped);
    prime(1.0f, 1.0f);
    fake_advance(7000);
    write_pos_vel(axes[0], 1.2f, 0.0f, fake_mono_us());
    const uint32_t lane_c0 = interp_leg_lane_slew_clamps(), re0 = interp_leg_lane_reanchors();
    const uint32_t leg_c0 = interp_leg_slew_clamps(0);
    CHECK(leg_position_tx(0, 1.0f, 0, 0, LegTxWho::LANE, 1.2f, fake_mono_us()).clamped);
    CHECK(last_to(0).pos == doctest::Approx(1.2f - LEG_LANE_SLEW_RPS * LEG_TX_GAP_US * 1e-6f).epsilon(1e-6));
    // Audit note 7: measured from the encoder after a gap, a lane clamp is a re-anchor,
    // counted apart, never as a lane slew clamp (the bench's "zero clamps" criterion).
    CHECK(interp_leg_lane_reanchors() == re0 + 1u);
    CHECK(interp_leg_lane_slew_clamps() == lane_c0);
    CHECK(interp_leg_slew_clamps(0) == leg_c0);
    // Inside the gap the same far lane frame is still a lane clamp (a bug by construction).
    fake_advance(INTERP_PERIOD_US);
    CHECK(leg_position_tx(0, 0.0f, 0, 0, LegTxWho::LANE, 1.2f, fake_mono_us()).clamped);
    CHECK(interp_leg_lane_slew_clamps() == lane_c0 + 1u);
  }
}

TEST_CASE("I-FW-24: the first frame after arming, an invalidation or a ladder is measured from the encoder") {
  using namespace ifw24;
  SUBCASE("never sent (boot, arming): reference = anchor") {
    reset_interp_test();
    axes[0].heartbeat_seen = true;
    write_pos_vel(axes[0], 2.0f, 0.0f, fake_mono_us());
    CHECK_FALSE(leg_position_tx(0, 2.05f, 0, 0, LegTxWho::STREAM, 2.0f, fake_mono_us()).clamped);
    reset_interp_test();
    axes[0].heartbeat_seen = true;
    write_pos_vel(axes[0], 2.0f, 0.0f, fake_mono_us());
    CHECK(leg_position_tx(0, 0.5f, 0, 0, LegTxWho::STREAM, 2.0f, fake_mono_us()).clamped);
    CHECK(last_to(0).pos == doctest::Approx(2.0f - LEG_STREAM_SLEW_RPS * LEG_TX_GAP_US * 1e-6f).epsilon(1e-6));
  }
  SUBCASE("leg_position_tx_invalidate forgets the record inside the gap") {
    prime(1.0f, 1.0f);
    fake_advance(INTERP_PERIOD_US);
    write_pos_vel(axes[0], 1.5f, 0.0f, fake_mono_us());
    leg_position_tx_invalidate(0);
    CHECK_FALSE(leg_position_tx(0, 1.51f, 0, 0, LegTxWho::LANE, 1.5f, fake_mono_us()).clamped);
  }
  SUBCASE("after a ladder (U2: no per-tick invalidation) the gap rule measures from the encoder") {
    // U1 invalidated every Leg on each cold-start tick; U2 removed that (it would make
    // every lane frame measure from the encoder). A ladder that still sends directly
    // runs far longer than LEG_TX_GAP_US with the stream suppressed, so the stream's
    // first frame after it is measured from the encoder by the gap alone.
    prime(1.0f, 1.0f);
    float zeros[6] = {0, 0, 0, 0, 0, 0};
    float u0[6] = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f};
    stage(u0, nullptr, zeros, zeros, 1);
    REQUIRE(s_ltx_valid[0]);
    fake_set_activate(true);
    interp_isr();
    CHECK(s_ltx_valid[0]);                                        // the record is not touched
    fake_set_activate(false);
    fake_advance(LEG_TX_GAP_US + INTERP_PERIOD_US);               // the ladder took longer than the gap
    write_pos_vel(axes[0], 2.0f, 0.0f, fake_mono_us());           // it moved the Leg to 2.0
    CHECK_FALSE(leg_position_tx(0, 2.01f, 0, 0, LegTxWho::STREAM, 2.0f, fake_mono_us()).clamped);
  }
  SUBCASE("a stale encoder when the reference must be the encoder: nothing sent, counted") {
    prime(1.0f, 1.0f);
    fake_advance(MOTOR_FB_STALENESS_US + 1000);
    const LegTxOutcome o = leg_position_tx(0, 1.0f, 0, 0, LegTxWho::STREAM, 1.0f, fake_mono_us());
    CHECK_FALSE(o.sent); CHECK(o.r == TxResult::FAILED);
    CHECK(fake_sent_count() == 0);
    CHECK(interp_leg_tx_refused(0) == 1u);
  }
  SUBCASE("a stale encoder inside the gap does not matter (the BUG-19 hold flush re-sends the record)") {
    prime(1.0f, 1.0f);
    axes[0].pos_timestamp_us = 1;                                 // ancient
    fake_advance(INTERP_PERIOD_US);
    CHECK(leg_position_tx(0, 1.0f, 0, 0, LegTxWho::STREAM, 1.0f, fake_mono_us()).sent);
    CHECK(interp_leg_tx_refused(0) == 0u);
  }
}

TEST_CASE("I-FW-24: rule 3, a stream frame moving toward the encoder inside the lead band passes unclamped") {
  using namespace ifw24;
  // The re-enable slew's first frame and the FW 31/32 anchor snap: the last frame
  // was a full lead band ahead, the new one sits on the encoder.
  prime(1.0f, 1.0f);
  fake_advance(INTERP_PERIOD_US);
  REQUIRE_FALSE(leg_position_tx(0, 1.0f + 0.0185f, 0, 0, LegTxWho::STREAM, 0.92f, fake_mono_us()).clamped);
  fake_advance(INTERP_PERIOD_US);
  CHECK_FALSE(leg_position_tx(0, 0.92f, 0, 0, LegTxWho::STREAM, 0.92f, fake_mono_us()).clamped);
  CHECK(last_to(0).pos == doctest::Approx(0.92f));
  // Moving AWAY from the encoder by the same amount is clamped.
  prime(1.0f, 1.0f);
  fake_advance(INTERP_PERIOD_US);
  CHECK(leg_position_tx(0, 1.0f + 0.09f, 0, 0, LegTxWho::STREAM, 1.0f, fake_mono_us()).clamped);
}

TEST_CASE("I-FW-24: rule 3 never admits a frame that crosses the encoder (audit finding 1)") {
  using namespace ifw24;
  SUBCASE("ref = anchor + 0.10, p = anchor - 0.10: clamped onto the bound, not a 0.20 rev reversal") {
    prime(1.0f, 1.0f);
    fake_advance(INTERP_PERIOD_US);
    REQUIRE_FALSE(leg_position_tx(0, 1.0f + 0.0185f, 0, 0, LegTxWho::STREAM, 1.0f, fake_mono_us()).clamped);
    // The encoder has moved up under it: anchor 0.9185, last frame 0.10 above it.
    const float a = 0.9185f;
    fake_advance(INTERP_PERIOD_US);
    const LegTxOutcome o = leg_position_tx(0, a - 0.10f, 0, 0, LegTxWho::STREAM, a, fake_mono_us());
    CHECK(o.clamped);
    CHECK(last_to(0).pos == doctest::Approx(1.0185f - B_STREAM_TICK).epsilon(1e-6));
    CHECK(interp_leg_slew_clamps(0) == 1u);
  }
  SUBCASE("a smaller crossing (p 0.03 past the encoder) is clamped too") {
    prime(1.0f, 1.0f);
    fake_advance(INTERP_PERIOD_US);
    leg_position_tx(0, 1.0185f, 0, 0, LegTxWho::STREAM, 0.95f, fake_mono_us());
    fake_advance(INTERP_PERIOD_US);
    CHECK(leg_position_tx(0, 0.92f, 0, 0, LegTxWho::STREAM, 0.95f, fake_mono_us()).clamped);
  }
  SUBCASE("FW 31/32 anchor snap backwards with the lead clamp on: p = a + LEAD stays between, passes") {
    // The lead clamp held the command ahead of the anchor; a fresh encoder frame snaps
    // the anchor 0.05 back, and the clamped command follows it down (0.09 of lead here:
    // exactly MAX_LEAD_REV sits on a float ulp of the band, true before and after the fix).
    prime(1.0f, 1.0f);
    fake_advance(INTERP_PERIOD_US);
    leg_position_tx(0, 1.0185f, 0, 0, LegTxWho::STREAM, 0.9285f, fake_mono_us());
    const float a_new = 0.8785f;
    fake_advance(INTERP_PERIOD_US);
    const LegTxOutcome o = leg_position_tx(0, a_new + 0.09f, 0, 0, LegTxWho::STREAM, a_new, fake_mono_us());
    CHECK_FALSE(o.clamped);
    CHECK(last_to(0).pos == doctest::Approx(a_new + 0.09f));
    CHECK(interp_leg_slew_clamps(0) == 0u);
  }
  SUBCASE("below the anchor, a snap up toward it is still admitted (mirror image)") {
    prime(1.0f, 1.0f);
    fake_advance(INTERP_PERIOD_US);
    leg_position_tx(0, 1.0f - 0.0185f, 0, 0, LegTxWho::STREAM, 1.08f, fake_mono_us());
    fake_advance(INTERP_PERIOD_US);
    CHECK_FALSE(leg_position_tx(0, 1.06f, 0, 0, LegTxWho::STREAM, 1.08f, fake_mono_us()).clamped);   // 0.02 below, between
  }
}

TEST_CASE("I-FW-24: NaN, Inf and out-of-range input never reach the wire as such") {
  using namespace ifw24;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  SUBCASE("a NaN position holds the last frame, vel_ff 0, counted") {
    prime(1.0f, 1.0f);
    fake_advance(INTERP_PERIOD_US);
    const LegTxOutcome o = leg_position_tx(0, nan, 3.0f, 0.1f, LegTxWho::STREAM, 1.0f, fake_mono_us());
    CHECK(o.sent); CHECK(o.clamped);
    CHECK(last_to(0).pos == doctest::Approx(1.0f));
    CHECK(last_to(0).vel == 0.0f);
    CHECK(interp_leg_slew_clamps(0) == 1u);
  }
  SUBCASE("+Inf and a huge value are clipped to the stroke, then ramped") {
    prime(1.0f, 1.0f);
    fake_advance(INTERP_PERIOD_US);
    leg_position_tx(0, inf, 0, 0, LegTxWho::STREAM, 1.0f, fake_mono_us());
    CHECK(last_to(0).pos == doctest::Approx(1.0f + B_STREAM_TICK).epsilon(1e-6));
    fake_advance(INTERP_PERIOD_US);
    leg_position_tx(0, 1e9f, 0, 0, LegTxWho::STREAM, 1.0f, fake_mono_us());
    CHECK(last_to(0).pos == doctest::Approx(1.0f + 2.0f * B_STREAM_TICK).epsilon(1e-6));
  }
  SUBCASE("a negative value is clipped to 0 then ramped") {
    prime(0.05f, 0.05f);
    fake_advance(INTERP_PERIOD_US);
    leg_position_tx(0, -5.0f, 0, 0, LegTxWho::STREAM, 0.05f, fake_mono_us());
    CHECK(last_to(0).pos == doctest::Approx(0.05f - B_STREAM_TICK).epsilon(1e-5));
  }
  SUBCASE("NaN vel_ff / torque_ff go out as 0; a NaN anchor after a gap refuses") {
    prime(1.0f, 1.0f);
    fake_advance(INTERP_PERIOD_US);
    leg_position_tx(0, 1.01f, nan, inf, LegTxWho::STREAM, 1.0f, fake_mono_us());
    CHECK(last_to(0).vel == 0.0f); CHECK(last_to(0).tor == 0.0f);
    fake_clear_sent();
    fake_advance(7000);
    write_pos_vel(axes[0], 1.0f, 0.0f, fake_mono_us());
    CHECK_FALSE(leg_position_tx(0, 1.0f, 0, 0, LegTxWho::STREAM, nan, fake_mono_us()).sent);
    CHECK(fake_sent_count() == 0);
  }
  SUBCASE("the Hand is not a Leg: nothing sent") {
    reset_interp_test();
    CHECK_FALSE(leg_position_tx(HAND_AXIS, 1.0f, 0, 0, LegTxWho::STREAM, 1.0f, fake_mono_us()).sent);
    CHECK(fake_sent_count() == 0);
  }
}

TEST_CASE("I-FW-24: a FAILED send leaves the record on the last frame that reached the wire") {
  using namespace ifw24;
  // Design section 4's walk-through: tick k+1 FAILS, tick k+2 steps two ticks of
  // travel from tick k's frame over the 4 ms since it.
  prime(1.0f, 1.0f);
  fake_advance(INTERP_PERIOD_US);
  fake_set_send_fail_index(0);
  CHECK(leg_position_tx(0, 1.0f + B_STREAM_TICK, 0, 0, LegTxWho::STREAM, 1.0f, fake_mono_us()).r == TxResult::FAILED);
  fake_advance(INTERP_PERIOD_US);
  CHECK_FALSE(leg_position_tx(0, 1.0f + 2.0f * B_STREAM_TICK, 0, 0, LegTxWho::STREAM, 1.0f, fake_mono_us()).clamped);
}

TEST_CASE("I-FW-24: through the ISR, a stream discontinuity is ramped at the backstop; the cache keeps the stream's command") {
  using namespace ifw24;
  // A stream running at 1.0 jumps to a target 0.08 away, inside the lead band of the
  // encoder (still at 1.0) so the lead clamp lets it through: the choke ramps it at
  // 9.25 rev/s and counts.
  reset_interp_test();
  axes[0].heartbeat_seen = true;
  axes[0].pos_rev = 1.0f;
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  interp_set_output_enabled(true);
  for (int k = 0; k < 40; ++k) {                       // settle; the arm-edge slew converges
    float u0[6] = {1.0f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
    stage(u0, nullptr, zeros, zeros, (uint16_t)(k + 1));
    interp_isr(); fake_advance(INTERP_PERIOD_US);
  }
  REQUIRE_FALSE(s_recover_slewing);
  REQUIRE(interp_leg_slew_clamps(0) == 0u);
  float u1[6] = {1.08f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
  stage(u1, nullptr, zeros, zeros, 100);
  fake_clear_sent();
  interp_isr();
  CHECK(last_to(0).pos == doctest::Approx(1.0f + B_STREAM_TICK).epsilon(1e-6));
  CHECK(axes[0].target_pos_rev == doctest::Approx(1.08f));       // the stream's command, as FW 56
  CHECK(s_leg_tx_pos[0] == doctest::Approx(1.0f + B_STREAM_TICK).epsilon(1e-6));
  CHECK(interp_leg_slew_clamps(0) == 1u);
}

// ═══════════════════════════════════════════════════════════════════════════
//  FW 57 U2: THE LEG LANE (lane_goal / lane_tick / the deferred Stow as a client)
//    Bridge-generated Leg ramps: accelerate at the goal's rate, cruise at
//    2.5 rev/s (0.005 rev per 500 Hz tick, the choke's lane bound), brake at
//    LANE_DEC_RPS2 = 30 rev/s^2 onto the goal at rest. Every frame through the
//    choke as LegTxWho::LANE; ownership excludes the stream.
// ═══════════════════════════════════════════════════════════════════════════
namespace lane {
static constexpr float DT    = INTERP_PERIOD_US * 1e-6f;
static constexpr float A_DEC = LANE_DEC_RPS2;
static constexpr float B     = LEG_LANE_SLEW_RPS * INTERP_PERIOD_US * 1e-6f + LEG_TX_SLEW_EPS_REV;
struct Trace {
  std::vector<float> wire[NUM_LEGS];      // every Set_Input_Pos per Leg, in order (decoded)
  std::vector<float> pos[NUM_LEGS], vel[NUM_LEGS];   // the lane state after each tick
  std::vector<uint8_t> at;                // lane_at_goal_mask() after each tick
  int ticks = 0;
};
static void decode_into(Trace& t) {
  for (size_t k = 0; k < fake_sent_count(); ++k) {
    const SentFrame& f = fake_sent_at(k);
    if ((f.id & ODrive::CMD_ID_MASK) != CMD_SETPOS) continue;
    const uint8_t ax = ODrive::axis_of(f.id);
    if (ax >= NUM_LEGS) continue;
    float p; memcpy(&p, &f.buf[0], 4);
    t.wire[ax].push_back(ODrive::leg_sign(ax, p));
  }
  fake_clear_sent();
}
// One 500 Hz tick (`dt_us` late or early as asked). The encoder follows the lane
// (a perfectly tracking drive), stamped fresh, unless `track` is false.
static void tick(Trace& t, uint64_t dt_us = INTERP_PERIOD_US, bool track = true) {
  fake_advance(dt_us);
  interp_isr();
  decode_into(t);
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    t.pos[i].push_back(lane_pos(i)); t.vel[i].push_back(lane_vel(i));
    if (track && (lane_owned_mask() & (1u << i))) write_pos_vel(axes[i], lane_pos(i), lane_vel(i), fake_mono_us());
  }
  t.at.push_back(lane_at_goal_mask());
  ++t.ticks;
}
static int run_until(Trace& t, uint8_t mask, int max_ticks) {
  for (int k = 0; k < max_ticks; ++k) { tick(t); if ((lane_at_goal_mask() & mask) == mask) return k + 1; }
  return -1;
}
static void present(uint8_t mask, const float enc[NUM_LEGS]) {
  for (uint8_t i = 0; i < NUM_LEGS; ++i)
    if (mask & (1u << i)) { axes[i].heartbeat_seen = true; write_pos_vel(axes[i], enc[i], 0.0f, fake_mono_us()); }
}
static float max_wire_step(const std::vector<float>& w, float from) {
  float m = 0.0f, prev = from;
  for (float p : w) { m = std::max(m, std::fabs(p - prev)); prev = p; }
  return m;
}
}  // namespace lane

TEST_CASE("lane: the owner's numbers, 0.005 rev per tick at cruise and a 30 rev/s^2 brake, equal to the freeze's") {
  CHECK(LEG_LANE_SLEW_RPS * INTERP_PERIOD_US * 1e-6f == doctest::Approx(0.005f));
  CHECK(LANE_DEC_RPS2 == 30.0f);
  CHECK(LANE_DEC_RPS2 == ODriveDefaults::TRAP_DEC_LIMIT_RPS2);
  CHECK(STOW_ACCEL_RPS2 == 10.0f);                 // owner Q3: the deferred Stow keeps 10
}

TEST_CASE("lane: rest to a goal and back to rest, no frame step above 0.005 rev, landing exactly at rest") {
  using namespace lane;
  reset_interp_test();
  float enc[6] = {0.0f, 0, 0, 0, 0, 0};
  present(0x1, enc);
  float g[6] = {2.2f, 0, 0, 0, 0, 0};
  lane_goal(0x1, g, 30.0f);
  Trace t;
  const int n = run_until(t, 0x1, 2000);
  // 2.2 rev: 83 ms to 2.5 rev/s (0.104 rev), 0.80 s cruise, 82 ms brake: 0.96 s.
  REQUIRE(n > 0);
  CHECK(n >= 470); CHECK(n <= 495);
  CHECK(t.wire[0].size() == (size_t)n);            // one frame per tick, from the first tick
  CHECK(max_wire_step(t.wire[0], 0.0f) <= B);
  CHECK(t.wire[0].back() == 2.2f);                 // exact, at rest
  CHECK(lane_vel(0) == 0.0f);
  CHECK(*std::max_element(t.vel[0].begin(), t.vel[0].end()) == doctest::Approx(2.5f));
  CHECK(interp_leg_slew_clamps(0) == 0u);
  CHECK(interp_leg_lane_slew_clamps() == 0u);
  // The goal behind, from rest: back to 0.0 the same way.
  float z[6] = {0, 0, 0, 0, 0, 0};
  lane_goal(0x1, z, 30.0f);
  Trace r;
  const int m = run_until(r, 0x1, 2000);
  REQUIRE(m > 0);
  CHECK(max_wire_step(r.wire[0], 2.2f) <= B);
  CHECK(r.wire[0].back() == 0.0f);
  CHECK(interp_leg_slew_clamps(0) == 0u);
  // Arrived and still owned: the lane keeps holding the goal frame at rest.
  Trace h; tick(h);
  REQUIRE(h.wire[0].size() == 1u);
  CHECK(h.wire[0][0] == 0.0f);
}

TEST_CASE("lane: acceleration and brake at their rates; the brake from cruise takes 0.104 rev in 83 ms") {
  using namespace lane;
  reset_interp_test();
  float enc[6] = {0.0f, 0, 0, 0, 0, 0};
  present(0x1, enc);
  float g[6] = {2.2f, 0, 0, 0, 0, 0};
  lane_goal(0x1, g, 30.0f);
  Trace t;
  const int n = run_until(t, 0x1, 2000);
  REQUIRE(n > 0);
  const std::vector<float>& v = t.vel[0];
  CHECK(v[0] == doctest::Approx(30.0f * DT));     // first tick: one acceleration increment
  CHECK(v[1] == doctest::Approx(2.0f * 30.0f * DT));
  // Every per-tick change is at most one increment at 30 rev/s^2, except the landing
  // tick (at most LANE_ARRIVE_DV_TICKS decrements, a 0.12 rev/s step at most).
  for (size_t k = 1; k + 1 < v.size(); ++k)
    CHECK(std::fabs(v[k] - v[k - 1]) <= 30.0f * DT * 1.001f);
  CHECK(std::fabs(v.back() - v[v.size() - 2]) <= LANE_ARRIVE_DV_TICKS * A_DEC * DT * 1.001f);
  // The brake: from the last cruise tick to rest.
  size_t last_cruise = 0;
  for (size_t k = 0; k < v.size(); ++k) if (v[k] >= 2.5f - 1e-4f) last_cruise = k;
  const float brake_dist = 2.2f - t.pos[0][last_cruise];
  const float brake_ms   = (float)(v.size() - 1 - last_cruise) * 2.0f;
  CHECK(brake_dist == doctest::Approx(2.5f * 2.5f / (2.0f * 30.0f)).epsilon(0.05));   // 0.104 rev
  CHECK(brake_ms   == doctest::Approx(2.5f / 30.0f * 1000.0f).epsilon(0.05));         // 83 ms
}

TEST_CASE("lane: a goal changed mid-move, nearer than the stopping distance, overshoots at the brake rate and lands") {
  using namespace lane;
  reset_interp_test();
  float enc[6] = {0.5f, 0, 0, 0, 0, 0};
  present(0x1, enc);
  float g[6] = {2.2f, 0, 0, 0, 0, 0};
  lane_goal(0x1, g, 30.0f);
  Trace t;
  for (int k = 0; k < 200; ++k) tick(t);          // cruising at 2.5 rev/s by now
  REQUIRE(lane_vel(0) == doctest::Approx(2.5f));
  const float p_change = lane_pos(0);
  float g2[6] = {p_change + 0.05f, 0, 0, 0, 0, 0}; // inside the 0.104 rev stopping distance
  lane_goal(0x1, g2, 30.0f);
  const int n = run_until(t, 0x1, 2000);
  REQUIRE(n > 0);
  CHECK(max_wire_step(t.wire[0], 0.5f) <= B);
  float peak = 0.0f;
  for (float p : t.pos[0]) peak = std::max(peak, p);
  CHECK(peak <= p_change + 0.104f + 0.006f);       // the apex: the stopping distance, no more
  CHECK(peak > g2[0]);                             // it did overshoot (nothing stepped)
  CHECK(lane_pos(0) == g2[0]);
  CHECK(lane_vel(0) == 0.0f);
  const std::vector<float>& v = t.vel[0];
  for (size_t k = 1; k + 1 < v.size(); ++k) CHECK(std::fabs(v[k] - v[k - 1]) <= 30.0f * DT * 1.001f);
  CHECK(interp_leg_slew_clamps(0) == 0u);
}

TEST_CASE("lane: a goal behind a moving Leg (the RETURN shape) reverses through the brake, apex within 0.104 rev") {
  using namespace lane;
  reset_interp_test();
  float enc[6] = {0.0f, 0, 0, 0, 0, 0};
  present(0x1, enc);
  float g[6] = {2.2f, 0, 0, 0, 0, 0};
  lane_goal(0x1, g, 30.0f);
  Trace t;
  for (int k = 0; k < 250; ++k) tick(t);
  REQUIRE(lane_vel(0) == doctest::Approx(2.5f));
  const float p_change = lane_pos(0);
  float z[6] = {0, 0, 0, 0, 0, 0};
  lane_goal(0x1, z, 30.0f);                        // Stow, behind the rising Leg
  const int n = run_until(t, 0x1, 2000);
  REQUIRE(n > 0);
  float peak = 0.0f;
  for (float p : t.pos[0]) peak = std::max(peak, p);
  CHECK(peak <= p_change + 0.104f + 0.006f);
  CHECK(peak <= 2.2f);                             // never past the Active target
  CHECK(max_wire_step(t.wire[0], 0.0f) <= B);
  CHECK(*std::min_element(t.vel[0].begin(), t.vel[0].end()) == doctest::Approx(-2.5f));
  const std::vector<float>& v = t.vel[0];
  for (size_t k = 1; k + 1 < v.size(); ++k) CHECK(std::fabs(v[k] - v[k - 1]) <= 30.0f * DT * 1.001f);
  CHECK(lane_pos(0) == 0.0f);
  CHECK(lane_vel(0) == 0.0f);
}

TEST_CASE("lane: six Legs with different distances start on one tick and arrive without any step above the bound") {
  using namespace lane;
  reset_interp_test();
  float enc[6] = {0.0f, 0.02f, 0.0f, 0.5f, 1.0f, 2.3f};
  present(0x3F, enc);
  float g[6] = {2.2f, 2.1f, 2.3f, 0.4f, 1.0f, 2.25f};   // up, up, up, a short way down, nowhere, a short way down
  lane_goal(0x3F, g, 30.0f);
  Trace t;
  tick(t);
  CHECK(lane_owned_mask() == 0x3F);
  for (uint8_t i = 0; i < NUM_LEGS; ++i) CHECK(t.wire[i].size() == 1u);   // all on the first tick
  const int n = run_until(t, 0x3F, 2000);
  REQUIRE(n > 0);
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    CAPTURE(i);
    CHECK(max_wire_step(t.wire[i], enc[i]) <= B);
    CHECK(t.wire[i].back() == ODrive::clip_position(i, g[i]));
    CHECK(interp_leg_slew_clamps(i) == 0u);
  }
  CHECK(interp_leg_lane_slew_clamps() == 0u);
}

TEST_CASE("lane: late and early ticks step by the measured interval and stay inside the choke's bound") {
  using namespace lane;
  reset_interp_test();
  float enc[6] = {0.0f, 0, 0, 0, 0, 0};
  present(0x1, enc);
  float g[6] = {2.0f, 0, 0, 0, 0, 0};
  lane_goal(0x1, g, 30.0f);
  Trace t;
  const uint64_t jitter[4] = {2000, 2600, 1400, 2000};
  for (int k = 0; k < 1200 && (lane_at_goal_mask() & 1u) == 0u; ++k) tick(t, jitter[k % 4]);
  CHECK((lane_at_goal_mask() & 1u) != 0u);
  CHECK(interp_leg_slew_clamps(0) == 0u);          // never past V x max(dt, T)
  CHECK(max_wire_step(t.wire[0], 0.0f) <= LEG_LANE_SLEW_RPS * 2600e-6f + LEG_TX_SLEW_EPS_REV);
}

TEST_CASE("lane: refuses to start on a stale encoder, reports it, and starts once the encoder is fresh") {
  using namespace lane;
  reset_interp_test();
  float enc[6] = {1.0f, 0, 0, 0, 0, 0};
  present(0x1, enc);
  fake_advance(MOTOR_FB_STALENESS_US + 10'000);    // the encoder is 160 ms old
  float g[6] = {0.0f, 0, 0, 0, 0, 0};
  lane_goal(0x1, g, 30.0f);
  Trace t;
  tick(t, INTERP_PERIOD_US, /*track=*/false);
  CHECK(lane_owned_mask() == 0u);
  CHECK(lane_refused_mask() == 0x1u);
  CHECK(interp_lane_start_refused(0) == 1u);
  CHECK(t.wire[0].empty());                        // nothing on the wire
  SUBCASE("an absent Leg is refused too") {
    lane_goal(0x2, g, 30.0f);
    tick(t, INTERP_PERIOD_US, false);
    CHECK((lane_owned_mask() & 0x2u) == 0u);
    CHECK(interp_lane_start_refused(1) == 1u);
  }
  SUBCASE("a fresh encoder and a new goal: taken, the refusal cleared") {
    write_pos_vel(axes[0], 1.0f, 0.0f, fake_mono_us());
    lane_goal(0x1, g, 30.0f);
    tick(t);
    CHECK(lane_owned_mask() == 0x1u);
    CHECK(lane_refused_mask() == 0u);
    REQUIRE(t.wire[0].size() == 1u);
    CHECK(std::fabs(t.wire[0][0] - 1.0f) <= B);    // starts at the encoder, at rest
  }
}

TEST_CASE("lane: ownership excludes the stream (and its hold flush) and is released at the end") {
  using namespace lane;
  reset_interp_test();
  axes[0].heartbeat_seen = axes[1].heartbeat_seen = true;
  axes[0].pos_rev = axes[1].pos_rev = 1.0f;
  float zeros[6] = {0, 0, 0, 0, 0, 0};
  float u0[6] = {1.0f, 1.0f, 0, 0, 0, 0};
  interp_set_output_enabled(true);
  for (int k = 0; k < 40; ++k) {                   // a converged stream on Legs 0 and 1
    stage(u0, nullptr, zeros, zeros, (uint16_t)(k + 1));
    interp_isr(); fake_advance(INTERP_PERIOD_US);
  }
  REQUIRE_FALSE(s_recover_slewing);
  fake_clear_sent();
  float g[6] = {1.2f, 0, 0, 0, 0, 0};
  lane_goal(0x1, g, 30.0f);                        // the lane takes Leg 0 from the stream's last frame
  Trace t;
  uint16_t seq = 100;
  for (int k = 0; k < 400 && (lane_at_goal_mask() & 1u) == 0u; ++k) {
    stage(u0, nullptr, zeros, zeros, seq++);       // the stream keeps commanding 1.0 for both
    const size_t before0 = t.wire[0].size(), before1 = t.wire[1].size();
    tick(t);
    CHECK(t.wire[0].size() == before0 + 1);        // exactly one frame to Leg 0: the lane's
    CHECK(t.wire[0].back() == lane_pos(0));
    CHECK(t.wire[1].size() == before1 + 1);        // Leg 1 still streams
    CHECK(axes[0].target_pos_rev == lane_pos(0));  // the cache shows the lane's command
  }
  REQUIRE((lane_at_goal_mask() & 1u) != 0u);
  CHECK(t.wire[0].back() == 1.2f);
  CHECK(max_wire_step(t.wire[0], 1.0f) <= B);
  // A suppress edge with the hold flush allowed: Leg 1 is flushed, Leg 0 (lane) is not.
  interp_set_output_enabled(false, /*hold_flush=*/true);
  const size_t w0 = t.wire[0].size();
  Trace f; tick(f);
  CHECK(f.wire[1].size() == 1u);
  CHECK(f.wire[0].size() == 1u);                   // the lane's own holding frame only
  CHECK(f.wire[0][0] == 1.2f);
  (void)w0;
  // Release: no more lane frames; the stream takes Leg 0 back when output returns.
  lane_release(0x1);
  Trace r; tick(r);
  CHECK(lane_owned_mask() == 0u);
  CHECK(r.wire[0].empty());
  interp_set_output_enabled(true);
  stage(u0, nullptr, zeros, zeros, seq++);
  Trace s; tick(s);
  CHECK_FALSE(s.wire[0].empty());                  // the stream again
}

TEST_CASE("lane: the deferred Stow keeps its 10 rev/s^2 rise and 2.5 rev/s descent and now brakes onto Stow") {
  using namespace lane;
  reset_interp_test();
  float enc[6] = {1.0f, 0, 0, 0, 0, 0};
  present(0x1, enc);
  interp_set_output_enabled(true);
  interp_begin_stow();
  Trace t;
  int n = 0;
  while (!interp_stow_complete() && n < 2000) { tick(t); ++n; }
  REQUIRE(interp_stow_complete());
  const std::vector<float>& v = t.vel[0];
  CHECK(v[0] == doctest::Approx(-10.0f * DT));    // the old ramp: 10 rev/s^2 from rest
  CHECK(v[1] == doctest::Approx(-20.0f * DT));
  CHECK(*std::min_element(v.begin(), v.end()) == doctest::Approx(-2.5f));   // the old cruise speed
  // New: the last 0.104 rev is a brake at 30 rev/s^2 to rest, not a 2.5 rev/s snap.
  for (size_t k = 1; k + 1 < v.size(); ++k) CHECK(std::fabs(v[k] - v[k - 1]) <= 30.0f * DT * 1.001f);
  CHECK(std::fabs(v[v.size() - 2]) <= LANE_ARRIVE_DV_TICKS * A_DEC * DT * 1.001f);
  int braking = 0;
  for (size_t k = 1; k < v.size(); ++k) if (std::fabs(v[k]) < std::fabs(v[k - 1]) - 1e-6f) ++braking;
  CHECK(braking >= 38);                            // about 83 ms of braking ticks
  CHECK(t.wire[0].back() == 0.0f);
  CHECK(max_wire_step(t.wire[0], 1.0f) <= B);
  // 1.0 rev: 0.25 s rise (0.3125 rev), 0.23 s cruise, 0.08 s brake: about 0.57 s.
  CHECK(n >= 275); CHECK(n <= 295);
  // Ends: the lane lets go of the Legs at the next tick and sends nothing more.
  interp_end_stow();
  Trace e; tick(e);
  CHECK(lane_owned_mask() == 0u);
  CHECK(e.wire[0].empty());
}

// ── FW 57 U3: lane_stop (the freeze), lane_release_at_rest, lane_seed ─────────
TEST_CASE("U3 lane_stop: a freeze mid-move brakes at 30 rev/s^2 onto pos + v|v|/60, holds, and lets go at rest") {
  using namespace lane;
  reset_interp_test();
  float enc[6] = {0.0f, 0, 0, 0, 0, 0};
  present(0x1, enc);
  float g[6] = {2.2f, 0, 0, 0, 0, 0};
  lane_goal(0x1, g, 30.0f);
  Trace t;
  for (int k = 0; k < 200; ++k) tick(t);              // cruising at 2.5 rev/s
  REQUIRE(lane_vel(0) == doctest::Approx(2.5f));
  const float p0 = lane_pos(0);
  REQUIRE(lane_stop(0, 0.0f, 2.2f, true));
  lane_release_at_rest(0x1);                          // the ladder's end right after (end_ladder)
  Trace s;
  int n = 0;
  while ((lane_owned_mask() & 0x1) && n < 200) { tick(s); ++n; }
  CHECK_FALSE((lane_owned_mask() & 0x1));               // released on its landing tick
  CHECK(n >= 40); CHECK(n <= 45);                     // 83 ms of brake
  CHECK(max_wire_step(s.wire[0], p0) <= B);
  for (size_t k = 1; k < s.vel[0].size(); ++k)        // never faster than the brake, landing aside
    CHECK(s.vel[0][k - 1] - s.vel[0][k] <= 2.0f * 30.0f * 0.002f + 1e-4f);
  CHECK(s.wire[0].back() == doctest::Approx(p0 + 6.25f / 60.0f).epsilon(0.01));
  CHECK(interp_leg_lane_slew_clamps() == 0u);
  Trace h; tick(h); tick(h);
  CHECK(h.wire[0].empty());                           // released: the drive holds the landing frame
}

TEST_CASE("I-FW-25 (audit finding 2): the lane's tail after a ladder is owned, and the stream skipping it is counted") {
  using namespace lane;
  reset_interp_test();
  leg_stow_gate_init();
  float enc[6] = {0.0f, 0, 0, 0, 0, 0};
  present(0x1, enc);
  float g[6] = {2.2f, 0, 0, 0, 0, 0};
  lane_goal(0x1, g, 30.0f);
  Trace t;
  for (int k = 0; k < 200; ++k) tick(t);
  REQUIRE(lane_stop(0, 0.0f, 2.2f, true));
  lane_release_at_rest(0x1);                          // end_ladder: the registry has no ladder
  interp_set_output_enabled(true);                    // an arm got through: the stream is live
  LadderSnapshot a; ladder_snapshot(a);
  Trace s;
  int n = 0;
  while ((lane_owned_mask() & 0x1) && n < 200) {
    CHECK((ladder_owned_mask() & 0x1) == 0x1);        // owned for as long as the lane drives it
    tick(s); ++n;
  }
  LadderSnapshot b; ladder_snapshot(b);
  CHECK(b.stream_suppressed_ticks - a.stream_suppressed_ticks >= (uint32_t)(n - 1));
  CHECK(b.stream_suppressed_ticks - a.stream_suppressed_ticks <= (uint32_t)n);
  for (int k = 0; k < 5; ++k) tick(s);                // let go: the stream has it, nothing counted
  LadderSnapshot c; ladder_snapshot(c);
  CHECK(c.stream_suppressed_ticks == b.stream_suppressed_ticks);
  CHECK(ladder_owned_mask() == 0);
  interp_set_output_enabled(false);
}

TEST_CASE("U3 lane_stop: clamped to the segment; without the stopping distance the goal is the encoder") {
  using namespace lane;
  reset_interp_test();
  float enc[6] = {0.0f, 0, 0, 0, 0, 0};
  present(0x1, enc);
  float g[6] = {1.0f, 0, 0, 0, 0, 0};
  lane_goal(0x1, g, 30.0f);
  Trace t;
  run_until(t, 0x1, 1000);
  REQUIRE(lane_pos(0) == 1.0f);
  // At rest on 1.0: the stop with the stopping distance stays put.
  REQUIRE(lane_stop(0, 0.0f, 2.0f, true));
  tick(t);
  CHECK_FALSE((lane_owned_mask() & 0x1));
  CHECK(t.wire[0].back() == 1.0f);
  // Not owned, stopping_distance false: the goal is the measured position (the
  // deferred-Stow CONFIRM freeze), clamped to the segment; reached by a ramp.
  write_pos_vel(axes[0], 1.3f, 0.0f, fake_mono_us());
  REQUIRE(lane_stop(0, 0.0f, 1.2f, false));
  Trace u;
  for (int k = 0; k < 200 && !(u.ticks > 0 && !(lane_owned_mask() & 0x1)); ++k) tick(u, INTERP_PERIOD_US, false);
  CHECK(u.wire[0].back() == 1.2f);                    // clamped to the segment's high end
  CHECK(max_wire_step(u.wire[0], 1.0f) <= B);
  CHECK_FALSE((lane_owned_mask() & 0x1));
  CHECK(!lane_stop(6, 0.0f, 1.0f, true));
  CHECK(!lane_stop(0, NAN, 1.0f, true));
}

TEST_CASE("U3 lane_stop: a Leg the lane does not own is braked from its MEASURED speed, not stopped dead") {
  using namespace lane;
  reset_interp_test();
  float enc[6] = {0, 0, 0, 1.5f, 0, 0};
  present(0x8, enc);
  write_pos_vel(axes[3], 1.5f, -2.5f, fake_mono_us());  // descending under another commander
  REQUIRE(lane_stop(3, 0.0f, 2.0f, true));
  Trace t;
  tick(t, INTERP_PERIOD_US, false);
  REQUIRE(t.wire[3].size() == 1u);
  CHECK(t.wire[3][0] < 1.5f);                         // the first frame continues the descent
  CHECK(t.wire[3][0] >= 1.5f - B);
  int n = 1;
  while ((lane_owned_mask() & 0x8) && n < 200) { tick(t, INTERP_PERIOD_US, false); ++n; }
  CHECK(t.wire[3].back() == doctest::Approx(1.5f - 6.25f / 60.0f).epsilon(0.01));
  CHECK(max_wire_step(t.wire[3], 1.5f) <= B);
  // Stale encoder on a Leg not owned: refused, nothing sent.
  reset_interp_test();
  present(0x8, enc);
  fake_advance(MOTOR_FB_STALENESS_US + 10000);
  REQUIRE(lane_stop(3, 0.0f, 2.0f, true));
  Trace r; tick(r, INTERP_PERIOD_US, false);
  CHECK(r.wire[3].empty());
  CHECK((lane_refused_mask() & 0x8) != 0);
}

TEST_CASE("U3 lane_release_at_rest finishes a ramp; lane_release cuts it; a later goal cancels the release") {
  using namespace lane;
  reset_interp_test();
  float enc[6] = {0.0f, 0, 0, 0, 0, 0};
  present(0x3, enc);
  float g[6] = {0.5f, 0.5f, 0, 0, 0, 0};
  lane_goal(0x3, g, 30.0f);
  lane_release_at_rest(0x1);                          // Leg 0: let go once it lands
  lane_release(0x2);                                  // Leg 1: the later call wins, the goal is dropped
  Trace t;
  tick(t);
  CHECK(lane_owned_mask() == 0x1);
  run_until(t, 0x0, 400);
  for (int k = 0; k < 400 && (lane_owned_mask() & 0x1); ++k) tick(t);
  CHECK_FALSE((lane_owned_mask() & 0x1));
  CHECK(t.wire[0].back() == 0.5f);
  CHECK(t.wire[1].empty());
  // A goal after a release at rest cancels it.
  lane_goal(0x1, g, 30.0f);
  lane_release_at_rest(0x1);
  float g2[6] = {0.8f, 0, 0, 0, 0, 0};
  lane_goal(0x1, g2, 30.0f);
  Trace u;
  run_until(u, 0x1, 400);
  tick(u);
  CHECK((lane_owned_mask() & 0x1) != 0);              // still owned at rest on 0.8
  CHECK(u.wire[0].back() == 0.8f);
}

TEST_CASE("U3 lane_seed: one frame at the encoder, from the encoder (record forgotten), unclipped in range") {
  using namespace lane;
  reset_interp_test();
  float enc[6] = {0, 0.7f, 0, 0, 0, 0};
  present(0x2, enc);
  LegTxOutcome o = lane_seed(1);
  CHECK(o.sent);
  CHECK(o.pos == 0.7f);
  Trace t; decode_into(t);
  REQUIRE(t.wire[1].size() == 1u);
  CHECK(t.wire[1][0] == 0.7f);
  write_pos_vel(axes[1], -0.05f, 0.0f, fake_mono_us());   // below the clip floor (on the stop)
  o = lane_seed(1);
  CHECK(o.sent);
  CHECK(o.pos == -0.05f);                             // FW 57 A: a Leg on its stop is seeded where it is
  CHECK(interp_leg_slew_clamps(1) == 0u);             // measured from the encoder, not the last frame
  fake_advance(MOTOR_FB_STALENESS_US + 10000);
  o = lane_seed(1);
  CHECK_FALSE(o.sent);                                // stale encoder: nothing
}

// FW 57 U5: leg_stow_gate.o is linked for the ladder registry leg_interp.cpp counts through;
// its shared descent monitor asks fault_can_bus_down(), which this driver never exercises.
namespace CanBridge { bool fault_can_bus_down() { return false; } }
