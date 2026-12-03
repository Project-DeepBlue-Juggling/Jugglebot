// =============================================================================
//  udp_link.cpp — UDP framing / dispatch / TX implementation
// =============================================================================
#include "udp_link.h"

#include <QNEthernet.h>
#include "freertos_shim.h"
#include "canbridge_config.h"
#include "udp_protocol.h"
#include "net_ethernet.h"
#include "time_base.h"

using namespace qindesign::network;

namespace CanBridge {

// ── Sockets + peer ────────────────────────────────────────────────────────────
static EthernetUDP s_stream;
static EthernetUDP s_rpc;
static const IPAddress kJetsonIP(JETSON_IP[0], JETSON_IP[1], JETSON_IP[2], JETSON_IP[3]);

// ── lwIP serialisation ────────────────────────────────────────────────────────
static SemaphoreHandle_t s_net_mtx = nullptr;
struct NetLock {
  NetLock()  { if (s_net_mtx) xSemaphoreTakeRecursive(s_net_mtx, portMAX_DELAY); }
  ~NetLock() { if (s_net_mtx) xSemaphoreGiveRecursive(s_net_mtx); }
};

// ── Handlers ──────────────────────────────────────────────────────────────────
static FrameHandler s_h_setpoint = nullptr;
static FrameHandler s_h_heartbeat = nullptr;
static FrameHandler s_h_rpc = nullptr;
static FrameHandler s_h_rpc_resp = nullptr;

void udp_on_setpoint(FrameHandler h)      { s_h_setpoint = h; }
void udp_on_heartbeat_j2t(FrameHandler h) { s_h_heartbeat = h; }
void udp_on_rpc_request(FrameHandler h)   { s_h_rpc = h; }
void udp_on_rpc_response(FrameHandler h)  { s_h_rpc_resp = h; }

// ── Sequence counters + stats ─────────────────────────────────────────────────
static uint16_t s_seq_stream_tx = 0;
static uint16_t s_seq_rpc_tx = 0;
static uint16_t s_seq_event_tx = 0;   // FW 56 (the stall work, formerly called FW 54) (U5): STOP_EVENT has its own uplink sequence
// FW 56 (U5): downlink sequence holes are counted PER SOURCE PORT. Until FW 53
// one tracker spanned every datagram on the stream socket, which was right
// while one host socket sent everything with one counter (teensy_link's client
// numbers SETPOINT and HEARTBEAT_J2T from a single _tx_seq_stream). A second
// host sender (the stream forwarder process: its own socket, its own counter)
// would turn every interleave into a "gap". Per MESSAGE TYPE would be wrong
// today for the same reason the other way round (one shared counter: every
// heartbeat between two setpoints would read as a setpoint hole), so the key is
// the sender, i.e. the source port. With one sender this is FW 53's count
// exactly; s_stats.seq_gaps (HeartbeatT2J.dn_seq_gaps) is the sum over ports.
// A port seen for the first time (or after eviction from the 4 slots, LRU)
// starts a new epoch: its first frame is free, as the first frame was before.
// Net task only (drain_socket and the STOP_EVENT sender both run there).
struct DnSeqSlot { uint16_t port; uint16_t last; uint32_t gaps; uint32_t used; bool live; };
static constexpr uint8_t DN_SEQ_SLOTS = 4;
static DnSeqSlot s_dn_seq[DN_SEQ_SLOTS] = {};
static uint32_t  s_dn_seq_use = 0;
static UdpStats s_stats = {0, 0, 0, 0, 0};
static volatile uint32_t s_last_rtt_us = 0;
static volatile uint32_t s_rtt_jitter_us = 0;
static volatile uint64_t s_last_rx_us = 0;
// FW 52 (BUG-99 D5): single writer (task_net, drain_socket), console reader.
static volatile uint32_t s_foreign_src_drops = 0;
static volatile uint32_t s_foreign_src_last  = 0;
static bool is_jetson(const IPAddress& a) { return a == kJetsonIP; }

// RX scratch (sized to the max frame; one buffer, RX is single-task).
static uint8_t s_rx_buf[JbUdp::MAX_FRAME];
static uint8_t s_tx_buf[JbUdp::MAX_FRAME];

// Per-socket, per-wake RX drain budget (mirrors can_buses.cpp CAN_RX_DRAIN_BUDGET).
// Bounds how many frames a single udp_link_service() may pop+dispatch from ONE
// socket before yielding. Without it, drain_socket's unbounded loop lets task_net
// (PRIO_UDP_RX=4) spin under a UDP flood — each iteration dispatching handlers
// inline (incl. interp_on_setpoint's PRIMASK IRQ-off publish) — starving the
// prio-3 fault machine, prio-2 homing, and prio-1 diag. The budget also bounds the
// number of interp_on_setpoint IRQ-off windows opened per wake. Overflow (budget
// hit with a frame still queued) is counted in s_stats.drain_cap_hits and the
// backlog is drained on the next service() tick, not dropped.
static constexpr uint8_t UDP_RX_DRAIN_BUDGET = 8;

// RPC socket receive queue (FW 22, 2026-09-28). QNEthernet's EthernetUDP
// defaults to a queue of ONE packet and, when full, OVERWRITES the oldest with
// the newest — so of the RPC requests landing in one 1 kHz task_net tick only
// the last survived. Harmless for one synchronous caller, silently lossy for two
// callers in the same millisecond (a non-idempotent RPC is never retried, so it
// surfaced as an RpcTimeout), and fatal to the pipelined firmware-update DATA
// path (4 back-to-back NOPs got 2 acks). A queue no deeper than the drain budget
// empties in the SAME tick it is filled, so this adds no latency; the cost is at
// most that many retained frame buffers of heap.
static constexpr size_t RPC_RX_QUEUE_CAPACITY = 8;
static_assert(RPC_RX_QUEUE_CAPACITY <= UDP_RX_DRAIN_BUDGET,
              "a queued RPC must be drained in the tick it arrives (no added latency)");

// Stream socket receive queue (FW 40, 2026-11-06, FEAT-41). Until FW 39 the stream
// socket kept the library default of ONE packet. The host sends two kinds of
// datagram to it — the 40 Hz SETPOINT stream and its own 10 Hz HEARTBEAT_J2T —
// so whenever both landed inside one 1 kHz task_net tick the older one was
// OVERWRITTEN before the drain saw it. A heartbeat arriving just after a
// setpoint therefore deleted that setpoint: the firmware's scheduled-frame
// census ran 1.3-1.5 % short of the host's sent count in three Sittings
// (2026-11-03/04/05), and every STOP with a clean host stream needed exactly
// one missing frame (logbook 2026-11-06-jb174-stream-socket-queue). Same remedy
// as the RPC socket: a queue no deeper than the drain budget, emptied in the
// tick it fills, FIFO, so order and latency are unchanged. What was overwritten
// is now delivered; the library's own overwrite count is uplinked
// (udp_link_stream_queue_dropped) so a recurrence is a number, not an inference.
static constexpr size_t STREAM_RX_QUEUE_CAPACITY = 8;
static_assert(STREAM_RX_QUEUE_CAPACITY <= UDP_RX_DRAIN_BUDGET,
              "a queued stream frame must be drained in the tick it arrives (no added latency)");

void udp_link_init() {
  if (!s_net_mtx) s_net_mtx = xSemaphoreCreateRecursiveMutex();
  NetLock lk;
  s_stream.setReceiveQueueCapacity(STREAM_RX_QUEUE_CAPACITY);
  s_stream.begin(JbUdp::PORT_STREAM);
  s_rpc.setReceiveQueueCapacity(RPC_RX_QUEUE_CAPACITY);
  s_rpc.begin(JbUdp::PORT_RPC);
}

static void track_downlink_seq(uint16_t src_port, uint16_t seq) {
  uint8_t k = DN_SEQ_SLOTS;
  for (uint8_t j = 0; j < DN_SEQ_SLOTS; ++j)
    if (s_dn_seq[j].live && s_dn_seq[j].port == src_port) { k = j; break; }
  if (k == DN_SEQ_SLOTS) {   // a new sender: a free slot, else the least recently used one
    uint8_t v = 0;
    for (uint8_t j = 0; j < DN_SEQ_SLOTS; ++j) {
      if (!s_dn_seq[j].live) { v = j; break; }
      if (s_dn_seq[j].used < s_dn_seq[v].used) v = j;
    }
    k = v;
    s_dn_seq[k] = DnSeqSlot{ src_port, seq, 0, 0, true };
  } else {
    if (seq != (uint16_t)(s_dn_seq[k].last + 1)) { s_dn_seq[k].gaps++; s_stats.seq_gaps++; }
    s_dn_seq[k].last = seq;
  }
  s_dn_seq[k].used = ++s_dn_seq_use;
}

void udp_dn_seq_ports(uint16_t ports[2], uint32_t gaps[2]) {
  int8_t a = -1, b = -1;   // the two most recently used live slots, newest first
  for (uint8_t j = 0; j < DN_SEQ_SLOTS; ++j) {
    if (!s_dn_seq[j].live) continue;
    if (a < 0 || s_dn_seq[j].used > s_dn_seq[a].used) { b = a; a = (int8_t)j; }
    else if (b < 0 || s_dn_seq[j].used > s_dn_seq[b].used) b = (int8_t)j;
  }
  ports[0] = (a >= 0) ? s_dn_seq[a].port : 0; gaps[0] = (a >= 0) ? s_dn_seq[a].gaps : 0;
  ports[1] = (b >= 0) ? s_dn_seq[b].port : 0; gaps[1] = (b >= 0) ? s_dn_seq[b].gaps : 0;
}

// Drain one socket; dispatch valid frames. `is_rpc` selects the channel.
// Bounded to UDP_RX_DRAIN_BUDGET frames per call so a UDP flood can't spin task_net
// unboundedly (see the budget comment above). The QNEthernet RX (parsePacket/read)
// stays inside a TIGHT NetLock scope; decode + dispatch run UNLOCKED below — we do
// NOT hold NetLock across the handler chain (interp_on_setpoint's PRIMASK IRQ-off
// publish, etc.), keeping the net critical section to QNEthernet calls only.
static void drain_socket(EthernetUDP& sock, bool is_rpc) {
  uint8_t n = 0;
  for (; n < UDP_RX_DRAIN_BUDGET; ++n) {
    int len;
    uint16_t src_port = 0;   // FW 56: the sender's port keys the downlink seq tracker
    {
      NetLock lk;
      len = sock.parsePacket();
      if (len <= 0) break;   // socket drained (empty-exit) → n < budget, no cap hit
      if (len > (int)sizeof(s_rx_buf)) { sock.read((uint8_t*)nullptr, 0); s_stats.crc_errors++; continue; }
      // FW 52 (BUG-99 D5, A3): only the Jetson talks to the bridge (owner,
      // 2026-11-25). A datagram from any other source is dropped BEFORE decode,
      // so it can never reach a setpoint, heartbeat or RPC handler. Counted in
      // crc_errors (uplinked as dn_crc_errors: a host-visible symptom) and in
      // foreign_src with its address (the [diag] console line).
      const IPAddress src = sock.remoteIP();
      if (!is_jetson(src)) {
        sock.read((uint8_t*)nullptr, 0);
        s_stats.crc_errors++;
        s_foreign_src_drops = s_foreign_src_drops + 1;
        s_foreign_src_last = ((uint32_t)src[0] << 24) | ((uint32_t)src[1] << 16) |
                             ((uint32_t)src[2] << 8) | (uint32_t)src[3];
        continue;
      }
      src_port = sock.remotePort();
      sock.read(s_rx_buf, len);
    }
    JbUdp::Header hdr;
    const uint8_t* payload = nullptr;
    if (!JbUdp::decode_frame(s_rx_buf, (uint16_t)len, &hdr, &payload)) {
      s_stats.crc_errors++;
      continue;
    }
    s_stats.rx_frames++;
    atomic_write_u64(&s_last_rx_us, micros64());   // 64-bit monotonic; read as an interval by the link-health watchdog

    if (!is_rpc) track_downlink_seq(src_port, hdr.seq);

    switch (hdr.msg_type) {
      case JbUdp::MsgType::SETPOINT:
        s_stats.rx_setpoints++;   // FW 40: every valid SETPOINT datagram, before any interp guard
        if (s_h_setpoint) s_h_setpoint(hdr.seq, payload, hdr.length);
        break;
      case JbUdp::MsgType::HEARTBEAT_J2T:
        if (s_h_heartbeat) s_h_heartbeat(hdr.seq, payload, hdr.length);
        break;
      case JbUdp::MsgType::RPC_REQUEST:
        if (s_h_rpc) s_h_rpc(hdr.seq, payload, hdr.length);
        break;
      case JbUdp::MsgType::RPC_RESPONSE:
        if (s_h_rpc_resp) s_h_rpc_resp(hdr.seq, payload, hdr.length);
        break;
      default:
        // Echo path: any otherwise-unhandled valid frame is echoed back
        // to the sender verbatim, exercising the framing+CRC round-trip end to
        // end (the UDP-echo stress test). Recognised typed frames never reach here.
        {
          NetLock lk;
          sock.beginPacket(sock.remoteIP(), sock.remotePort());
          sock.write(s_rx_buf, len);
          sock.endPacket();
          s_stats.tx_frames++;
        }
        break;
    }
  }
  // Budget-bound exit: the loop ran the full budget without an empty-exit break, so
  // a burst may still be queued. Count it and drain the remainder on the next tick
  // (not dropped). We deliberately do NOT parsePacket() again to confirm a pending
  // frame — that call would pop and DISCARD it. Mirrors CAN_RX_DRAIN_BUDGET's
  // cap_hits; benign over-count by one only in the exact-multiple-then-empty case.
  if (n == UDP_RX_DRAIN_BUDGET) s_stats.drain_cap_hits++;
}

void udp_link_service() {
  // Pump lwIP UNDER NetLock. QNEthernet's lwIP is NO_SYS=1 — non-reentrant, no
  // internal locking — yet Ethernet.loop() walks the SAME pbuf pool / UDP PCB /
  // ENET rings that send_to() touches under NetLock. task_net (PRIO_UDP_RX=4)
  // preempts the prio-3 TX tasks, so task_telem could be mid-send_to() (holding
  // NetLock) when this pump runs; without the lock here, that races the pool →
  // pbuf/heap corruption or a hardfault. Own TIGHT scope, SEPARATE from the two
  // drain_socket() calls, so the lock releases between pump and drain and a pending
  // prio-3 TX can interleave. NetLock is recursive → drain_socket's inner take nests.
  //
  // Control-system note: the 500 Hz interp is an IntervalTimer NVIC ISR at a hardware
  // priority ABOVE the FreeRTOS syscall ceiling and makes NO FreeRTOS calls; its CAN
  // TX is FlexCAN (not UDP/NetLock). So this longer net critical section is preempted
  // THROUGH by the interp with zero jitter impact — keep NetLock scopes tight
  // (QNEthernet calls only), never across dispatch.
  { NetLock lk; net_ethernet_service(); }   // pump lwIP (RX/timeouts) under the lock
  drain_socket(s_stream, /*is_rpc=*/false);
  drain_socket(s_rpc,    /*is_rpc=*/true);
}

static bool send_to(EthernetUDP& sock, uint16_t port, uint8_t msg_type,
                    uint16_t* seq_ctr, const uint8_t* payload, uint16_t len) {
  // Take the lock FIRST: the seq increment, the encode into the SHARED s_tx_buf,
  // and the transmit must be one atomic step. Multiple tasks (telemetry,
  // heartbeat, RPC) call this concurrently; encoding into the shared buffer or
  // racing the seq++ outside the lock corrupts frames / loses sequence numbers.
  NetLock lk;
  const uint16_t seq = (*seq_ctr)++;
  const uint16_t total = JbUdp::encode_frame(msg_type, seq, payload, len,
                                             s_tx_buf, sizeof(s_tx_buf));
  if (total == 0) return false;
  if (!sock.beginPacket(kJetsonIP, port)) return false;
  sock.write(s_tx_buf, total);
  const bool ok = sock.endPacket();
  if (ok) s_stats.tx_frames++;
  return ok;
}

bool udp_send_stream(uint8_t msg_type, const uint8_t* payload, uint16_t len) {
  return send_to(s_stream, JbUdp::PORT_STREAM, msg_type, &s_seq_stream_tx, payload, len);
}

bool udp_send_rpc(uint8_t msg_type, const uint8_t* payload, uint16_t len) {
  return send_to(s_rpc, JbUdp::PORT_RPC, msg_type, &s_seq_rpc_tx, payload, len);
}

// FW 56 (U5): STOP_EVENT to kJetsonIP:PORT_EVENT, from the stream socket (UDP
// needs no socket per destination), on its own sequence counter.
bool udp_send_event(uint8_t msg_type, const uint8_t* payload, uint16_t len) {
  return send_to(s_stream, JbUdp::PORT_EVENT, msg_type, &s_seq_event_tx, payload, len);
}

UdpStats udp_link_stats()      { return s_stats; }
uint32_t udp_foreign_src_drops() { return s_foreign_src_drops; }
uint32_t udp_foreign_src_last()  { return s_foreign_src_last; }
// FW 40 (FEAT-41): packets QNEthernet overwrote in the stream socket's receive
// queue since boot (its droppedReceiveCount). 0 is the invariant with the queue
// at STREAM_RX_QUEUE_CAPACITY; non-zero means frames arrived faster than the
// drain for a whole queue's worth. Under NetLock: the count is written by
// whichever task pumps lwIP.
uint32_t udp_link_stream_queue_dropped() {
  NetLock lk;
  return s_stream.droppedReceiveCount();
}
uint32_t udp_last_rtt_us()     { return s_last_rtt_us; }
uint32_t udp_rtt_jitter_us()   { return s_rtt_jitter_us; }
uint64_t udp_last_rx_us()      { return atomic_read_u64(&s_last_rx_us); }

void udp_note_rtt(uint32_t rtt_us) {
  // EMA jitter estimate around the RTT mean (alpha = 1/4).
  if (s_last_rtt_us != 0) {
    const int32_t d = (int32_t)rtt_us - (int32_t)s_last_rtt_us;
    const uint32_t adiff = (uint32_t)(d < 0 ? -d : d);
    s_rtt_jitter_us = s_rtt_jitter_us - (s_rtt_jitter_us >> 2) + (adiff >> 2);
  }
  s_last_rtt_us = rtt_us;
}

}  // namespace CanBridge
