#pragma once
// =============================================================================
//  can_selftest.h — the `cantest` console self-test (FW 57 U9, serves BUG-193)
// =============================================================================
//  WHAT IT SEPARATES. A bus that goes BUS_OFF in bit1-dominant storms could be the
//  bridge's CAN controller, its transceiver, or the bus (connector, loom,
//  termination, a node holding it dominant). Per bus, two passes:
//    (a) INTERNAL LOOPBACK on that controller (FlexCAN CTRL1.LPB, MCR.SRXDIS clear,
//        via the vendored FlexCAN_T4::enableLoopBack(); verified in
//        lib/FlexCAN_T4/FlexCAN_T4.tpp: it enters freeze, sets LPB and clears
//        SRXDIS, exits freeze; enableLoopBack(false) restores exactly the state
//        begin() leaves, SRXDIS set and LPB clear). In LPB the controller's TX pin
//        stays recessive and the receive path is fed internally, so the pass
//        excludes the transceiver and the bus.
//    (b) NORMAL MODE: the same N frames onto the real bus, error counters by kind
//        read before and after.
//  VERDICT (cantest_verdict, pure):
//    loopback clean, normal erroring  -> TRANSCEIVER_OR_BUS
//    loopback erroring, normal erroring -> CONTROLLER_OR_PIN
//    loopback erroring, normal clean  -> LOOPBACK_ONLY (controller suspect, odd)
//    both clean                       -> NOT_REPRODUCED
//  Limit: it cannot tell the transceiver from the loom, and a storm that is not
//  running during the test is NOT_REPRODUCED; run it while the counters move.
//
//  TEST FRAME ID: 0x7C0, DLC 8, standard frame. ODrive CAN ids are (node << 5 | cmd):
//  0x7C0 is node 62 cmd 0, and the nodes in use are 0..8 (legs, Hand, Ball Butler
//  pitch/hand) plus the Platform Teensy ids 0x6E0..0x6F0, 0x7DE/0x7DF, Ball Butler
//  0x7D0..0x7D9, cone 0x7E0..0x7E7, time sync 0x7DD (protocol_config.h). Nothing is
//  assigned in 0x7C0..0x7CF, no ODrive has node 62, so no node acts on it.
//
//  RESTORE ON EVERY EXIT. The loopback window is held by CantestLoopGuard, an RAII
//  object whose destructor calls port.loopback(false); the runner has no early
//  return inside the window. Header-only and port-templated so a native test drives
//  it with fakes (tests/firmware/native/test_can_selftest.cpp).
// =============================================================================
#include <cstdint>

namespace CanBridge {

constexpr uint32_t CANTEST_ID        = 0x7C0;
constexpr uint32_t CANTEST_MIN_N     = 1;
constexpr uint32_t CANTEST_MAX_N     = 200;   // 200 frames at 1 kHz = 200 ms of bus
constexpr uint32_t CANTEST_DEFAULT_N = 100;

// Error counts by kind, the kinds the heartbeat carries (bit0, bit1, ack, crc, form,
// stuff) plus the live transmit/receive error counters.
struct CantestCounts {
  uint32_t bit0, bit1, ack, crc, form, stuff;
  uint32_t tec, rec;       // live TXERRCNT / RXERRCNT (levels, not cumulative)
  uint32_t tec_inc;        // cumulative positive TEC steps (the 1 kHz delta sum; survives TEC's decay)
};

// after - before for the cumulative kinds; TEC/REC report the after level.
inline CantestCounts cantest_delta(const CantestCounts& b, const CantestCounts& a) {
  CantestCounts d;
  d.bit0 = a.bit0 - b.bit0;   d.bit1 = a.bit1 - b.bit1;   d.ack = a.ack - b.ack;
  d.crc = a.crc - b.crc;      d.form = a.form - b.form;   d.stuff = a.stuff - b.stuff;
  d.tec = a.tec;              d.rec = a.rec;              d.tec_inc = a.tec_inc - b.tec_inc;
  return d;
}
// A pass is "erroring" when any wire-error kind advanced or the TEC took any positive step.
inline bool cantest_erroring(const CantestCounts& d) {
  return (d.bit0 | d.bit1 | d.ack | d.crc | d.form | d.stuff | d.tec_inc) != 0;
}

enum class CantestVerdict : uint8_t {
  NOT_REPRODUCED = 0, TRANSCEIVER_OR_BUS = 1, CONTROLLER_OR_PIN = 2, LOOPBACK_ONLY = 3,
};
inline CantestVerdict cantest_verdict(bool loopback_erroring, bool normal_erroring) {
  if (!loopback_erroring) return normal_erroring ? CantestVerdict::TRANSCEIVER_OR_BUS
                                                 : CantestVerdict::NOT_REPRODUCED;
  return normal_erroring ? CantestVerdict::CONTROLLER_OR_PIN : CantestVerdict::LOOPBACK_ONLY;
}
inline const char* cantest_verdict_text(CantestVerdict v) {
  switch (v) {
    case CantestVerdict::TRANSCEIVER_OR_BUS: return "loopback clean, normal mode erroring: TRANSCEIVER or BUS (loom, connector, termination, a node)";
    case CantestVerdict::CONTROLLER_OR_PIN:  return "loopback AND normal mode erroring: CONTROLLER or its Teensy pin";
    case CantestVerdict::LOOPBACK_ONLY:      return "loopback erroring, normal mode clean: controller suspect, repeat";
    default:                                 return "both clean: NOT REPRODUCED (run it while the counters are moving)";
  }
}

// The interlock, the same as busoff_sim: refused while a stream is armed or any ladder runs.
// drives_idle is the caller's check that no Leg or Hand axis reports a non-IDLE state.
inline bool cantest_allowed(bool mpc_active, uint8_t ladder_owned_mask, uint32_t ladder_active_bits,
                            bool drives_idle) {
  return !mpc_active && ladder_owned_mask == 0 && ladder_active_bits == 0 && drives_idle;
}

// Parse the optional frame count: empty -> default; else 1..200. Returns false when out of range.
inline bool cantest_parse_n(const char* arg, uint32_t& n) {
  if (arg == nullptr || *arg == '\0') { n = CANTEST_DEFAULT_N; return true; }
  uint32_t v = 0;
  for (const char* p = arg; *p; ++p) {
    if (*p < '0' || *p > '9' || v > 100000u) return false;
    v = v * 10u + (uint32_t)(*p - '0');
  }
  if (v < CANTEST_MIN_N || v > CANTEST_MAX_N) return false;
  n = v;
  return true;
}

// Holds loopback on for its lifetime and restores normal mode on EVERY exit path.
template <class Port>
struct CantestLoopGuard {
  Port& p;
  explicit CantestLoopGuard(Port& port) : p(port) { p.loopback(true); }
  ~CantestLoopGuard() { p.loopback(false); }
  CantestLoopGuard(const CantestLoopGuard&) = delete;
  CantestLoopGuard& operator=(const CantestLoopGuard&) = delete;
};

struct CantestResult {
  uint32_t n;
  uint32_t loop_sent, loop_rx;       // frames queued / self-received in loopback
  CantestCounts loop_delta, norm_delta;
  bool norm_skipped;                 // no bus partner seen: a frame nobody can ACK would error by itself
  bool loop_err, norm_err;
  CantestVerdict verdict;
};

// Port requirements: void loopback(bool); bool send(uint32_t id, uint8_t seq) (true = accepted);
// uint32_t rx_count() (test frames received so far); bool partner() (a frame was seen on the bus recently); CantestCounts counts();
// void settle() (let the service task fold the error snapshots in, ~50 ms); void pace() (1 ms).
template <class Port>
CantestResult cantest_run(Port& port, uint32_t n) {
  CantestResult r{};
  r.n = n;
  {
    CantestCounts b = port.counts();
    const uint32_t rx0 = port.rx_count();
    {
      CantestLoopGuard<Port> guard(port);
      for (uint32_t i = 0; i < n; ++i) { if (port.send(CANTEST_ID, (uint8_t)i)) ++r.loop_sent; port.pace(); }
      port.settle();
    }                                    // destructor: normal mode restored here
    r.loop_rx = port.rx_count() - rx0;
    r.loop_delta = cantest_delta(b, port.counts());
    // Frames queued but never self-received means the controller did not complete them: erroring.
    r.loop_err = cantest_erroring(r.loop_delta) || r.loop_rx < r.loop_sent;
  }
  r.norm_skipped = !port.partner();
  if (!r.norm_skipped) {
    CantestCounts b = port.counts();
    for (uint32_t i = 0; i < n; ++i) { port.send(CANTEST_ID, (uint8_t)i); port.pace(); }
    port.settle();
    r.norm_delta = cantest_delta(b, port.counts());
    r.norm_err = cantest_erroring(r.norm_delta);
  }
  // No partner on the bus: the normal pass is skipped and the verdict rests on loopback alone.
  r.verdict = cantest_verdict(r.loop_err, r.norm_err);
  return r;
}

}  // namespace CanBridge
