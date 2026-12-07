// ladder_event_tx.h — FW 57 U5 (I-FW-25): the net task's LADDER_EVENT sender, the
// STOP_EVENT sender's twin (stop_event_tx.h; same I-FW-22 repeat schedule): each pass
// pops every ladder abort / abnormal-end / refusal record (ladder_event_pop) and sends
// it at once, then again at +2 and +5 ms with the SAME ev_seq, so one or two lost
// datagrams cost nothing and the host deduplicates on ev_seq. Header-only and HAL-free
// (the pop and the send are function pointers) so the native test drives it.
#pragma once

#include <cstdint>
#include "udp_protocol.h"

namespace CanBridge {

constexpr uint8_t  LADDER_EVENT_COPIES = 3;
constexpr uint32_t LADDER_EVENT_REPEAT_US[LADDER_EVENT_COPIES] = { 0u, 2000u, 5000u };
constexpr uint8_t  LADDER_EVENT_TX_SLOTS = 8;   // events with repeats still owed (== the ISR ring)

struct LadderEventTx {
  typedef bool (*PopFn)(JbUdp::LadderEventPayload* out);
  // Sends one copy (the sender fills the link fields); false = not sent.
  typedef bool (*SendFn)(JbUdp::LadderEventPayload* p);

  struct Slot { JbUdp::LadderEventPayload p; uint64_t t_first_us; uint8_t sent; };
  Slot     slot[LADDER_EVENT_TX_SLOTS];
  uint8_t  n = 0;             // slots in use, oldest first
  uint32_t repeats_dropped = 0;   // an event's remaining repeats abandoned for a newer one (all slots busy)
  uint32_t send_fails = 0;        // copies the socket refused (the next copy still follows)

  void reset() { n = 0; repeats_dropped = 0; send_fails = 0; }

  void service(uint64_t now_us, PopFn pop, SendFn send) {
    JbUdp::LadderEventPayload p;
    while (pop(&p)) {
      if (n == LADDER_EVENT_TX_SLOTS) {   // evict the oldest event: drop its repeats
        // FW 56 audit fix 8: more than LADDER_EVENT_TX_SLOTS pops in one pass (the
        // ISR can preempt this loop) would evict an event popped in THIS pass, whose
        // first copy has not gone: send it now, so every edge leaves at least once.
        if (slot[0].sent == 0) {
          slot[0].p.repeat = 0;
          slot[0].p.tx_mono_us = now_us;
          if (!send(&slot[0].p)) ++send_fails;
        }
        for (uint8_t j = 1; j < n; ++j) slot[j - 1] = slot[j];
        --n;
        ++repeats_dropped;
      }
      slot[n].p = p; slot[n].t_first_us = now_us; slot[n].sent = 0;
      ++n;
    }
    for (uint8_t k = 0; k < n;) {
      Slot& s = slot[k];
      if (now_us >= s.t_first_us + LADDER_EVENT_REPEAT_US[s.sent]) {
        s.p.repeat = s.sent;
        s.p.tx_mono_us = now_us;
        if (!send(&s.p)) ++send_fails;
        ++s.sent;   // one copy per pass per event; a failed copy is consumed, the next one follows
      }
      if (s.sent >= LADDER_EVENT_COPIES) {
        for (uint8_t j = (uint8_t)(k + 1); j < n; ++j) slot[j - 1] = slot[j];
        --n;
        continue;
      }
      ++k;
    }
  }
};

}  // namespace CanBridge
