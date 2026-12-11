---
id: PWAY-12
kind: pathway
title: 'Stream delivery: no Attempt lost to a host delay'
status: active
created: '2026-11-29'
updated: '2026-12-11T00:45:00Z'
owners: []
priority: high
effort: l
hardware: robot
owner: hands
radius: normative
area: can-bridge
blocked_by: []
links:
- map/bug-teensy-bridge-node-forwards-only-the-newest-waiting-knot.md
- map/feature-install-the-host-hold-within-one-tick-of-a-firmware.md
- map/bug-40-hz-setpoint-stream-starved-past-the-firmware-s-70-ms.md
- map/feature-solver-worker-on-sched-fifo-take-the-catch-solve-out-of-the.md
destination: '3,000 two-ball Catches made on the robot with no Attempt lost to a firmware STOP, a refused lane or a Hand MAX_DEVIATION latch caused by late delivery of the Knot stream, at the bridge or at the emitter, and a late frame can no longer latch the Guard.'
---

Plans plans/active/stream-delivery-contract.md and plans/active/emitter-process.md (the emitter's move into its own process). Three layers: prevent (the forwarding path leaves the rclpy process), tolerate (FW 56 frames of 7 Knots, 4 committed; the deep frames exist on main but are off, Setpoint frames fly at 3 Knots / 3 committed) and fail soft (the firmware reports a STOP at once and the forwarder holds). Evidence and the design are in the plan and its logbook entry.

## Status (2026-12-11)

- Shown on the robot since the landing on 2026-12-06: FW 56, stream forwarder on at SCHED_FIFO 20, frames 3 / 3. Bridge-node stalls were ridden with no STOP, refused lane or hold: 36 (max 61.2 ms) on 2026-12-07, 35 (max 106.5 ms, mid-Attempt) on 2026-12-09 18:58, 6 and 17 on the later 2026-12-09 launches, 11 (max 48.0 ms) on 2026-12-10. No Hand MAX_DEVIATION latch came from delivery.
- Two two-ball Attempts were lost to a late stream, both late at the emitter in `trajectory_node`, not at the bridge: 2026-12-06 15:53 (step backstop false trip, BUG-184, fixed on main 2026-12-10) and 2026-12-07 rotating Columns Attempt 2 (emitter wake gap 50 ms, forward gap 79.2 ms, bridge loop gap 6.2 ms; END LANE_REFUSED, lane recovery in 1.4 s, no Guard latch; BUG-185 covers the refused hold).
- Count rule (owner, 2026-12-11): the 3,000 counts Catches made, across Attempts and Sittings, from the last Attempt ended by late delivery of the Knot stream (currently 2026-12-07). Missed Catches and mechanical drops are not counted and do not reset it, because this Pathway deals only with software delivery. Since 2026-12-07, 48 two-ball Attempts ran clean.
- Count on 2026-12-11: 886 Catches in 48 two-ball Attempts since the Attempt lost on 2026-12-07, against 3,000 (per-Throw CAUGHT lines in the launch logs of 2026-12-07 to 2026-12-10; 76, 20, 540, 176 and 74 by launch).
- Emitter diagnosis (2026-12-11): the 17 emitter wake gaps over 45 ms cannot be pinned on one cause, so the pre-registered fallback applies. By the grid-snap argument the time is lost inside the tick (inferred; no stack was captured mid-stall). Decided: design the move of the emitter into its own process (owner reviews before any build); add per-tick timing and a stall watchdog to `trajectory_node`; drop `get_freeze_count` from the 1 Hz probe.
- Next: the emitter design, the two small changes above, and BUG-185. Emitter-side lateness is inside this Pathway (owner, 2026-12-11). IDEA-35 (per-goal frame depth) is the cover meanwhile.
