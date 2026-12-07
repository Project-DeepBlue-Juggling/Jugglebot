// =============================================================================
//  test_can_selftest.cpp — the `cantest` self-test logic (FW 57 U9, BUG-193), EXECUTED
// =============================================================================
//  Pure header (can_selftest.h): the interlock, the frame-count parser, the verdict, and the
//  runner against a fake port. The fake records the order of loopback(true/false) so the
//  restore-on-every-exit property is pinned, including an exit by exception from the port.
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "can_selftest.h"

using namespace CanBridge;

namespace {
struct FakePort {
  bool lb = false;
  int  lb_on = 0, lb_off = 0;
  bool in_loop_errors = false, normal_errors = false, has_partner = true, drop_rx = false, throw_in_send = false;
  uint32_t rx = 0, bit1 = 0, tec_inc = 0;
  uint32_t sent_normal = 0, sent_loop = 0;
  std::vector<uint32_t> ids;
  void loopback(bool on) { lb = on; on ? ++lb_on : ++lb_off; }
  bool send(uint32_t id, uint8_t) {
    if (throw_in_send && lb) throw std::runtime_error("port failure inside the loopback window");
    ids.push_back(id);
    if (lb) { ++sent_loop; if (!drop_rx) ++rx; if (in_loop_errors) { ++bit1; ++tec_inc; } }
    else    { ++sent_normal; if (normal_errors) { ++bit1; ++tec_inc; } }
    return true;
  }
  uint32_t rx_count() { return rx; }
  bool partner() { return has_partner; }
  CantestCounts counts() { CantestCounts c{}; c.bit1 = bit1; c.tec_inc = tec_inc; return c; }
  void settle() {}
  void pace() {}
};
}  // namespace

TEST_CASE("cantest_allowed: the busoff_sim interlock plus drives Idle") {
  CHECK(cantest_allowed(false, 0, 0, true));
  CHECK_FALSE(cantest_allowed(true, 0, 0, true));      // stream armed
  CHECK_FALSE(cantest_allowed(false, 0x08, 0, true));  // a Leg owned by a ladder
  CHECK_FALSE(cantest_allowed(false, 0, 1, true));     // a ladder active
  CHECK_FALSE(cantest_allowed(false, 0, 0, false));    // a drive not Idle
}

TEST_CASE("cantest_parse_n: default, range, junk") {
  uint32_t n = 0;
  CHECK(cantest_parse_n("", n));   CHECK(n == CANTEST_DEFAULT_N);
  CHECK(cantest_parse_n("1", n));  CHECK(n == 1);
  CHECK(cantest_parse_n("200", n)); CHECK(n == 200);
  CHECK_FALSE(cantest_parse_n("0", n));
  CHECK_FALSE(cantest_parse_n("201", n));
  CHECK_FALSE(cantest_parse_n("12x", n));
  CHECK_FALSE(cantest_parse_n("-5", n));
}

TEST_CASE("cantest_loop_state: errors win, then every frame self-received, else unproven") {
  CHECK(cantest_loop_state(true,  10, 10) == CantestLoop::ERRORING);
  CHECK(cantest_loop_state(false, 10, 10) == CantestLoop::PROVED);
  CHECK(cantest_loop_state(false, 10, 2)  == CantestLoop::UNPROVEN);
  CHECK(cantest_loop_state(false, 0, 0)   == CantestLoop::UNPROVEN);   // nothing sent proves nothing
}

TEST_CASE("cantest_verdict: the cells") {
  CHECK(cantest_verdict(CantestLoop::PROVED,   true)  == CantestVerdict::TRANSCEIVER_OR_BUS);
  CHECK(cantest_verdict(CantestLoop::ERRORING, true)  == CantestVerdict::CONTROLLER_OR_PIN);
  CHECK(cantest_verdict(CantestLoop::PROVED,   false) == CantestVerdict::NOT_REPRODUCED);
  CHECK(cantest_verdict(CantestLoop::ERRORING, false) == CantestVerdict::LOOPBACK_ONLY);
  CHECK(cantest_verdict(CantestLoop::UNPROVEN, true)  == CantestVerdict::NORMAL_ERRORING_UNSEPARATED);
  CHECK(cantest_verdict(CantestLoop::UNPROVEN, false) == CantestVerdict::NOT_REPRODUCED);
}

TEST_CASE("verdict text: an unproven loopback never names the controller") {
  const std::string t = cantest_verdict_text(CantestVerdict::NORMAL_ERRORING_UNSEPARATED);
  CHECK(t.find("PROVED NOTHING") != std::string::npos);
  CHECK(t.find("CONTROLLER or") == std::string::npos);
  const std::string k = cantest_skipped_text(CantestLoop::UNPROVEN);
  CHECK(k.find("PROVED NOTHING") != std::string::npos);
  CHECK(k.find("CONTROLLER") == std::string::npos);
  CHECK(std::string(cantest_skipped_text(CantestLoop::ERRORING)).find("CONTROLLER") != std::string::npos);
}

TEST_CASE("the test ID is outside every assigned id range") {
  CHECK(CANTEST_ID == 0x7C0);
  CHECK(CANTEST_ID != 0x7D0);   // Ball Butler block starts 0x7D0
  CHECK(((CANTEST_ID >> 5) & 0x3F) == 62);   // ODrive node 62; nodes in use are 0..8
}

TEST_CASE("clean run: loopback then normal, mode restored, not reproduced") {
  FakePort p;
  const CantestResult r = cantest_run(p, 20);
  CHECK(p.lb_on == 1);  CHECK(p.lb_off == 1);  CHECK_FALSE(p.lb);
  CHECK(r.loop_sent == 20);  CHECK(r.loop_rx == 20);
  CHECK(p.sent_loop == 20);  CHECK(p.sent_normal == 20);
  for (uint32_t id : p.ids) CHECK(id == CANTEST_ID);
  CHECK(r.verdict == CantestVerdict::NOT_REPRODUCED);
}

TEST_CASE("normal-mode errors with a clean loopback: transceiver or bus") {
  FakePort p; p.normal_errors = true;
  const CantestResult r = cantest_run(p, 10);
  CHECK(r.verdict == CantestVerdict::TRANSCEIVER_OR_BUS);
  CHECK(r.norm_delta.bit1 == 10);  CHECK(r.norm_delta.tec_inc == 10);
  CHECK_FALSE(p.lb);
}

TEST_CASE("loopback errors and normal errors: controller or pin") {
  FakePort p; p.in_loop_errors = true; p.normal_errors = true;
  CHECK(cantest_run(p, 10).verdict == CantestVerdict::CONTROLLER_OR_PIN);
  CHECK_FALSE(p.lb);
}

// The 2026-12-08 hardware case: loopback frames complete but are not counted as received, with zero
// errors. That is UNPROVEN, not a controller failure (it used to read as one on every healthy bus).
TEST_CASE("frames never self-received, no errors: loopback unproven, not a controller verdict") {
  FakePort p; p.drop_rx = true;
  const CantestResult r = cantest_run(p, 10);
  CHECK_FALSE(r.loop_err);
  CHECK(r.loop == CantestLoop::UNPROVEN);
  CHECK(r.loop_rx == 0);
  CHECK(r.verdict == CantestVerdict::NOT_REPRODUCED);
  CHECK_FALSE(p.lb);
}

TEST_CASE("unproven loopback with normal-mode errors: nothing separated") {
  FakePort p; p.drop_rx = true; p.normal_errors = true;
  const CantestResult r = cantest_run(p, 10);
  CHECK(r.loop == CantestLoop::UNPROVEN);
  CHECK(r.verdict == CantestVerdict::NORMAL_ERRORING_UNSEPARATED);
}

TEST_CASE("unproven loopback with no partner: the skipped line says it proved nothing") {
  FakePort p; p.drop_rx = true; p.has_partner = false;
  const CantestResult r = cantest_run(p, 10);
  CHECK(r.norm_skipped);
  CHECK(std::string(cantest_skipped_text(r.loop)).find("PROVED NOTHING") != std::string::npos);
}

TEST_CASE("no partner on the bus: the normal pass is skipped") {
  FakePort p; p.has_partner = false;
  const CantestResult r = cantest_run(p, 10);
  CHECK(r.norm_skipped);  CHECK(p.sent_normal == 0);  CHECK(p.sent_loop == 10);
  CHECK_FALSE(p.lb);
}

TEST_CASE("controller mode is restored when the port throws inside the loopback window") {
  FakePort p; p.throw_in_send = true;
  CHECK_THROWS_AS(cantest_run(p, 10), std::runtime_error);
  CHECK(p.lb_on == 1);
  CHECK(p.lb_off == 1);   // the guard's destructor ran during unwinding
  CHECK_FALSE(p.lb);
}
