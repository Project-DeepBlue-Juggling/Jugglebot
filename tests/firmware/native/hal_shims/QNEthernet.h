#pragma once
// =============================================================================
//  QNEthernet.h — HOST fake for QNEthernet (native udp_link harness)
// =============================================================================
//  Stands in for ssilverman/QNEthernet when udp_link.cpp (and its 1-line
//  net_ethernet_service forwarder) is compiled on the build host and tested as a
//  real binary. Provides ONLY what udp_link.cpp reaches:
//
//    * IPAddress (Arduino-style, global scope);
//    * qindesign::network::EthernetClass with a global `Ethernet` (loop());
//    * qindesign::network::EthernetUDP with begin/parsePacket/read/beginPacket/
//      write/endPacket/remoteIP/remotePort.
//
//  Every method calls netlockprobe::require_held() at entry: this is the LOCK
//  COVERAGE probe. A call made outside NetLock (the unlocked-pump regression)
//  records a violation the driver asserts is zero — the regression witness.
//
//  The socket also carries a test-only staging queue (bind registers it by port
//  so the driver can push pending packets) to drive the RX drain-budget test.
//  Host-only: validates lock coverage + the drain budget, NOT true preemptive
//  reentrancy (an on-hardware gap — see README.md).
// =============================================================================

#include <cstdint>
#include <cstddef>
#include <cstring>
#include <map>
#include <vector>

#include "net_lock_probe.h"

// ── IPAddress (Arduino-style, global — QNEthernet re-exports the core type) ───
class IPAddress {
 public:
  IPAddress() : a_(0), b_(0), c_(0), d_(0) {}
  IPAddress(uint8_t a, uint8_t b, uint8_t c, uint8_t d)
      : a_(a), b_(b), c_(c), d_(d) {}
  // FW 52 (BUG-99 D5): the Arduino IPAddress API udp_link.cpp's source check uses.
  bool operator==(const IPAddress& o) const { return a_ == o.a_ && b_ == o.b_ && c_ == o.c_ && d_ == o.d_; }
  bool operator!=(const IPAddress& o) const { return !(*this == o); }
  uint8_t operator[](int i) const { return i == 0 ? a_ : i == 1 ? b_ : i == 2 ? c_ : d_; }
  uint8_t a_, b_, c_, d_;
};

namespace qindesign {
namespace network {

// ── Ethernet (only loop() is exercised, via net_ethernet_service) ─────────────
class EthernetClass {
 public:
  void setDHCPEnabled(bool) {}
  bool begin(IPAddress, IPAddress, IPAddress) { return true; }
  bool linkState() { netlockprobe::require_held(); return true; }
  // The lwIP pump. MUST run under NetLock post-fix; require_held() is the witness.
  void loop() { netlockprobe::require_held(); ++loops_; }
  unsigned loops_ = 0;
};
inline EthernetClass Ethernet;   // C++17 inline var → single instance, header-only

// Port → socket registry so the driver can reach udp_link.cpp's file-static
// s_stream/s_rpc (bound in udp_link_init) to stage packets and inspect TX.
// Declared before EthernetUDP::begin() uses it (pointer-to-incomplete is fine).
class EthernetUDP;
inline std::map<uint16_t, EthernetUDP*>& _registry() {
  static std::map<uint16_t, EthernetUDP*> m;
  return m;
}

// ── EthernetUDP (per-instance staged RX queue + TX capture) ───────────────────
class EthernetUDP {
 public:
  // ―― firmware-facing API (each asserts NetLock coverage) ――
  // Records the requested RX queue depth so a test can assert it (the real
  // library's default is ONE packet; see udp_link.cpp RPC_RX_QUEUE_CAPACITY).
  void setReceiveQueueCapacity(size_t capacity) {
    netlockprobe::require_held();
    rx_queue_capacity_ = capacity;
  }
  size_t receive_queue_capacity() const { return rx_queue_capacity_; }
  // The library's overwrite count (QNEthernetUDP.cpp recvFunc: a push into a
  // FULL queue bumps droppedReceiveCount_ and overwrites the OLDEST packet).
  uint32_t droppedReceiveCount() const { netlockprobe::require_held(); return dropped_; }

  bool begin(uint16_t port) {
    netlockprobe::require_held();
    port_ = port;
    _registry()[port] = this;
    return true;
  }

  // Advance to the next staged packet and return its size (0 when drained).
  int parsePacket() {
    netlockprobe::require_held();
    if (next_ < pending_.size()) {
      cur_src_ = srcs_[next_];
      cur_src_port_ = (next_ < src_ports_.size()) ? src_ports_[next_] : 5005;
      cur_ = pending_[next_++];
      return (int)cur_.size();
    }
    cur_.clear();
    return 0;
  }

  // Copy the current packet into `buf` (a null/zero read discards, as the
  // firmware does for an oversized frame).
  int read(uint8_t* buf, size_t len) {
    netlockprobe::require_held();
    if (!buf || len == 0) return 0;
    const size_t n = (len < cur_.size()) ? len : cur_.size();
    memcpy(buf, cur_.data(), n);
    return (int)n;
  }

  bool beginPacket(IPAddress, uint16_t port) {
    netlockprobe::require_held();
    tx_cur_port_ = port;   // FW 54 (U5): the destination port of the datagram being built
    tx_cur_.clear();
    return true;
  }
  size_t write(const uint8_t* d, size_t len) {
    netlockprobe::require_held();
    tx_bytes_ += len;
    if (d) tx_cur_.insert(tx_cur_.end(), d, d + len);
    return len;
  }
  bool endPacket() {
    netlockprobe::require_held();
    ++tx_packets_;
    sent_.push_back({tx_cur_port_, tx_cur_});   // FW 54 (U5): every datagram, with its destination port
    return true;
  }
  // The current packet source (the Jetson, 192.168.42.1, unless staged otherwise).
  IPAddress remoteIP()  { netlockprobe::require_held(); return cur_src_; }
  uint16_t  remotePort() { netlockprobe::require_held(); return cur_src_port_; }

  // ―― test-only staging / inspection ――
  void stage(const uint8_t* d, int len) { stage_from(jetson(), d, len); }
  // FW 52 (BUG-99 D5): stage a packet from an arbitrary source address.
  void stage_from(IPAddress src, const uint8_t* d, int len) {
    pending_.emplace_back(d, d + len); srcs_.push_back(src); src_ports_.resize(srcs_.size() - 1, 5005); src_ports_.push_back(5005);
  }
  // FW 54 (U5): stage a Jetson packet from a given SOURCE port (a second host sender).
  void stage_port(uint16_t src_port, const uint8_t* d, int len) {
    stage_from(jetson(), d, len); src_ports_.back() = src_port;
  }
  struct Sent { uint16_t port; std::vector<uint8_t> bytes; };
  const std::vector<Sent>& sent() const { return sent_; }
  static IPAddress jetson() { return IPAddress(192, 168, 42, 1); }
  // Deliver one packet the way the real receive callback does: bounded by the
  // queue capacity, a full queue losing its OLDEST undrained packet (counted).
  // stage() above stays unbounded for the drain-budget tests.
  void deliver(const uint8_t* d, int len) {
    if (pending_.size() - next_ >= rx_queue_capacity_) {
      pending_.erase(pending_.begin() + (long)next_);
      srcs_.erase(srcs_.begin() + (long)next_);
      if (src_ports_.size() > next_) src_ports_.erase(src_ports_.begin() + (long)next_);
      ++dropped_;
    }
    pending_.emplace_back(d, d + len);
    srcs_.push_back(jetson());
    src_ports_.resize(srcs_.size(), 5005);
  }
  int  remaining() const { return (int)pending_.size() - (int)next_; }
  int  consumed()  const { return (int)next_; }
  unsigned tx_packets() const { return tx_packets_; }
  void clear() { pending_.clear(); srcs_.clear(); src_ports_.clear(); cur_.clear(); next_ = 0; tx_packets_ = 0; tx_bytes_ = 0; dropped_ = 0; sent_.clear(); }

 private:
  uint16_t port_ = 0;
  size_t rx_queue_capacity_ = 1;   // the library default
  uint32_t dropped_ = 0;
  std::vector<std::vector<uint8_t>> pending_;
  std::vector<uint8_t> cur_;
  std::vector<IPAddress> srcs_;
  IPAddress cur_src_ = IPAddress(192, 168, 42, 1);
  std::vector<uint16_t> src_ports_;   // per staged packet (5005 = the host's one stream socket)
  uint16_t cur_src_port_ = 5005;
  uint16_t tx_cur_port_ = 0;
  std::vector<uint8_t> tx_cur_;
  std::vector<Sent> sent_;
  size_t next_ = 0;
  unsigned tx_packets_ = 0;
  size_t tx_bytes_ = 0;
};

}  // namespace network
}  // namespace qindesign
