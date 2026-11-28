// =============================================================================
//  stall_chain.cpp — the REAL firmware under a Hand delivery stall (replay driver)
// =============================================================================
//  Not a doctest suite: a deterministic replay binary driven over stdin by
//  tests/firmware/test_stall_stop_guard_chain.py and tools/probes/stall_chain_probe.py.
//  It #includes BOTH the real leg_interp.cpp and the real fault_machine.cpp (the
//  test_fault_machine arrangement, build.py) so ONE fake clock steps the 500 Hz
//  interpolator tick and the 10 Hz fault task:
//
//    cover exhaustion (50 ms + Hand grace 20 ms; a C1 stop at 64 ms when the Hand
//    moves up faster than 50 rev/s) -> hold latched, later frames refused as
//    discontinuous -> the plan walks away -> the guard reads the newest REFUSED
//    frame's u0 against the age-extrapolated held encoder -> exceed ticks (fresh
//    anchor only) -> the 10 Hz fault task latches an E-STOP MAX_DEVIATION.
//
//  stdin:   H_US ENC0 END_US NK CK        (H_US < 0: no host hold; FW 54: NK = frame_knots, CK = committed_knots)
//           ARRIVAL_US STAMP_US P0..P(NK-1) V0..V(NK-1)     (one line per delivered frame, any order)
//  stdout:  key=value lines (see the end of main).
//  Plant: the Hand encoder reads the interpolated command ENC_LAG_US (4 ms) ago.
//  A frame whose ARRIVAL_US >= t_stop + H_US is replaced by a HOLD frame (same
//  stamp, constant position = the held command at that tick) — the host hold.
// =============================================================================
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <vector>
#include <algorithm>

#include "axis_state.h"
#include "odrive_protocol.h"
#include "canbridge_config.h"
#include "udp_protocol.h"
#include "fake_hal.h"
#include "leg_stow_gate.h"

#include "leg_interp.cpp"
#include "fault_machine.cpp"

using namespace CanBridge;

struct Ev { uint64_t arrival, stamp; double p[7], v[7]; };

int main() {
  long long H_us; double enc0; long long t_end_abs;
  int NK, CK;
  if (std::scanf("%lld %lf %lld %d %d", &H_us, &enc0, &t_end_abs, &NK, &CK) != 5) return 2;
  if (NK < 3 || NK > 7 || CK < 2 || CK > NK) return 4;
  std::vector<Ev> ev;
  { unsigned long long a, s; Ev e; bool ok = true;
    while (ok && std::scanf("%llu %llu", &a, &s) == 2) {
      for (int k = 0; k < NK && ok; ++k) ok = std::scanf("%lf", &e.p[k]) == 1;
      for (int k = 0; k < NK && ok; ++k) ok = std::scanf("%lf", &e.v[k]) == 1;
      if (ok) { e.arrival = a; e.stamp = s; ev.push_back(e); } } }
  if (ev.empty()) return 3;
  std::stable_sort(ev.begin(), ev.end(), [](const Ev& a, const Ev& b) { return a.arrival < b.arrival; });

  const uint64_t TICK = INTERP_PERIOD_US, POLL = 100'000, ENC_LAG = 4'000;
  uint64_t now = ev[0].arrival - ev[0].arrival % TICK + TICK;
  fake_reset(); leg_stow_gate_init();
  for (uint8_t i = 0; i < NUM_AXES; ++i) { axes[i].heartbeat_seen = false; axes[i].pos_rev = 0; axes[i].vel_rps = 0; axes[i].pos_timestamp_us = 0; }
  fault_machine_init(); interp_reset(); fault_set_mpc_active(false);
  fake_set_clock(now, now);
  fault_set_mpc_active(true);
  fake_set_udp_last_rx_us(fake_mono_us());
  axes[HAND_AXIS].heartbeat_seen = true;
  axes[HAND_AXIS].last_heartbeat_us = axes[HAND_AXIS].last_rx_us = fake_mono_us();
  write_pos_vel(hand_axis(), (float)enc0, 0.0f, fake_mono_us());
  fault_step();                                   // enables the output (the first fault task)

  struct H { uint64_t t; float p, v; };
  std::vector<H> hist;
  float fb = (float)enc0, fbv = 0.0f, prev_cmd_v = 0.0f, hold_pos = 0.0f;
  bool have_hold = false;
  size_t ei = 0;
  uint64_t t_stop = 0, t_exceed = 0, t_latch = 0, last_rx = now;
  bool stop = false, c1 = false, latched_fault = false, immediate = false, ever_latched = false;
  float v_stop = 0.0f;
  uint32_t over_prev = 0, refused0 = 0;
  uint64_t poll_next = (now / POLL + 1) * POLL;
  const uint64_t t_end = (uint64_t)t_end_abs;
  uint32_t refused_after_stop = 0;
  uint32_t stale_skips0 = interp_hand_dev_stale_skips();

  while (now < t_end) {
    while (ei < ev.size() && ev[ei].arrival <= now) {
      const Ev& e = ev[ei++];
      JbUdp::SetpointPayload sp; std::memset(&sp, 0, sizeof(sp));
      const bool hold = (H_us >= 0 && stop && e.arrival >= t_stop + (uint64_t)H_us);
      if (hold && !have_hold) { hold_pos = axes[HAND_AXIS].target_pos_rev; have_hold = true; }
      float* U[7] = {sp.u0, sp.u1, sp.u2, sp.u3, sp.u4, sp.u5, sp.u6};
      float* V[7] = {sp.v0, sp.v1, sp.v2, sp.v3, sp.v4, sp.v5, sp.v6};
      for (int k = 0; k < NK; ++k) {
        U[k][6] = hold ? hold_pos : (float)e.p[k];
        V[k][6] = hold ? 0.0f : (float)e.v[k];
      }
      sp.frame_knots = (uint8_t)NK; sp.committed_knots = (uint8_t)CK;
      sp.flags = 0x3Fu; sp.t_origin_us = e.stamp;
      interp_on_setpoint((uint16_t)ei, reinterpret_cast<const uint8_t*>(&sp), sizeof(sp));
      last_rx = e.arrival;
    }
    fake_set_udp_last_rx_us(last_rx);
    const uint32_t r0 = interp_sched_refused();
    const uint32_t s0 = interp_sched_stops(), tr0 = interp_sched_tent_refused(SG_HAND);
    interp_isr();
    // FW 54: the Hand group's STOP phase is the event (an immediate stop at a tentative-region refusal is not an
    // exhaustion, so s_sched_stops does not move for it). c1 reads the group's own flag (same TU).
    if (!stop && (interp_sched_stops() != s0 || interp_sched_tent_refused(SG_HAND) != tr0 || interp_sched_phase(1) == 2)) {
      stop = true; t_stop = now; c1 = s_sg[SG_HAND].c1_stop; v_stop = prev_cmd_v; immediate = (interp_sched_stops() == s0);
      over_prev = interp_hand_dev_over_ticks();
    }
    if (interp_hand_lane_active()) {
      hist.push_back({now, axes[HAND_AXIS].target_pos_rev, axes[HAND_AXIS].target_vel_rps});
      prev_cmd_v = axes[HAND_AXIS].target_vel_rps;
      while (hist.size() > 1 && hist[1].t <= now - ENC_LAG) hist.erase(hist.begin());
      fb = hist[0].p; fbv = hist[0].v;
    }
    write_pos_vel(hand_axis(), fb, fbv, fake_mono_us());
    if (stop) refused_after_stop += interp_sched_refused() - r0;
    if (stop && s_sg[SG_HAND].latched) ever_latched = true;
    if (stop && !t_exceed && interp_hand_dev_over_ticks() > over_prev) t_exceed = now;
    if (now >= poll_next) {                       // the 10 Hz fault task, same clock
      axes[HAND_AXIS].last_heartbeat_us = axes[HAND_AXIS].last_rx_us = fake_mono_us();
      fault_step();
      if (!latched_fault && fault_state() == JbUdp::FaultState::MAX_DEVIATION) { latched_fault = true; t_latch = now; }
      poll_next += POLL;
    }
    fake_advance(TICK); now += TICK;
  }
  std::printf("stop=%d\nc1=%d\nt_stop_us=%llu\nv_stop=%.3f\nrefused_after_stop=%u\nexceed=%d\nt_exceed_us=%llu\n"
              "latched=%d\nt_latch_us=%llu\ndev_max=%.4f\nover_ticks=%u\nstale_skips=%u\nhold_latched=%d\nphase=%d\n"
              "promo_step=%u\ntent_refused=%u\nrefused_total=%u\nimmediate=%d\never_latched=%d\n",
              (int)stop, (int)c1, (unsigned long long)t_stop, v_stop, refused_after_stop, (int)(t_exceed != 0),
              (unsigned long long)t_exceed, (int)latched_fault, (unsigned long long)t_latch,
              (double)interp_hand_dev_max(), interp_hand_dev_over_ticks(), interp_hand_dev_stale_skips() - stale_skips0,
              (int)interp_sched_hold_latched(), (int)interp_sched_phase(1),
              interp_sched_promo_step(SG_HAND), interp_sched_tent_refused(SG_HAND), interp_sched_refused(), (int)immediate, (int)ever_latched);
  (void)refused0; (void)hold_pos;
  return 0;
}
