---
id: BUG-184
kind: bug
title: Emitter step backstop compares frames 2 Knots apart against a one-Knot bound after a skipped tick, freezing the Hand mid-Throw
status: complete
created: '2026-12-06'
updated: '2026-12-09T23:40:51Z'
owners: []
priority: high
effort: s
hardware: robot
owner: hands
radius: subsystem
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-06-sitting-debrief-2.md
- logbook/2026-12-06-emitter-backstop-time-base.md
- logbook/2026-12-10-hop-branch-lands.md
filed_by: claude
---

The emitter's per-tick step backstop compares the new frame with the last shipped frame against a one-Knot bound, but after a skipped tick the two frames are 2 Knots apart. It then trips on a healthy plan.

## Found
- Rotating Columns Attempt 3, 2026-12-06 15:53:49: the emitter skipped one tick, so it compared frames 50 ms apart against a 25 ms bound (5.780 rev against 5.000 rev) at Ball 1's Throw release, froze the Hand mid-stroke and the Attempt ended LANE_REFUSED.
- Delivery on the wire was on time (bridge loop gap 6.2 ms, frame age at most 14.9 ms), so this is not the Hand step handover that plan stream-delivery-contract.md open question 5 accepted. Option A stands.
- The same backstop tripped on 2026-11-06 (Hand, 5.310 rev) and 2026-12-02 (Leg, 0.354 rev against 0.3).

## Wanted
- In `trajectory_node._emit_once`, scale the Leg and Hand step bounds by the Knots elapsed since the last shipped frame. The 200 rev/s Hand bound and the Leg velocity bounds stay unchanged; only the time base is corrected.
- Owner approved this fix on 2026-12-06. Build it on a held branch for a Sitting check.

Evidence: `logbook/2026-12-06-sitting-debrief-2.md`.

## Sitting

- setup: level, armed, bb-fed
- branch: offline/fixes-2026-12-06-int
- why: the emitter's step backstop now scales its bound by the Knots since the last shipped frame (cap = frame depth minus 1, owner decision); only a fed Columns flight shows that a skipped tick at a Throw release no longer freezes the Hand and ends the Attempt LANE_REFUSED.
- do:
  - On the sheet, build once for the branch: `cd ros_ws && colcon build --packages-select jugglebot_interfaces jugglebot` (a new service field and a new message), start every node from one fresh launch, and after the Sitting rebuild from main if the branch is not landed.
  - Fly one fed Columns goal (`ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: columns, apex_m: 0.95, separation_mm: 125.0, dwell_s: 0.27, num_cycles: 21}" --feedback`), then one rotating Columns goal (`ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: columns_rotating, apex_m: 0.95, separation_mm: 125.0, dwell_s: 0.27, num_cycles: 74}" --feedback`), up to 3 Attempts each.
  - After each goal read the launch log: `grep -E "emitter (hand )?step" launch.log` and `grep LANE_REFUSED launch.log`; count the wake gaps over 45 ms ridden in `max_emit_gap_ms` on `/trajectory/status`.
  - If a wake gap above 75 ms falls in a Throw stroke, look for a `(2 knot)` trip there and note the Hand speed (the cap's accepted cost, for the owner).
- pass: no `emitter hand step` or `emitter step` freeze line and no LANE_REFUSED in either goal, with the count of wake gaps over 45 ms ridden written down.
- record: both result lines word for word, every `emitter ... froze to hold` line with its `(N knot)` text, the number of wake gaps over 45 ms, the end code per Attempt.
- minutes: 25

## Sitting result (2026-12-07 12:05)

- verdict: pass
- notes (split into bullets):
  - (sheet 2026-12-07-robot, step 10) [derived: launch 1: 0 emitter freeze lines in both goals; 1 LANE_REFUSED in rotating Attempt 2 (lines 14389-14454: emitter stalled about 50 ms, 75 ms between frames, Hand cover lapsed mid-motion, Hand refused the resume); wake gaps of 45 ms or more: 3 in step 8, 2 in step 10.
  - Derived fail by the letter (one LANE_REFUSED); the owner flipped it to pass at the debrief (the backstop never false-tripped; the LANE_REFUSED is the BUG-185 mechanism)]

## Progress

- 2026-12-07: Fix built and gated on the held branch offline/fixes-2026-12-06-int (entry logbook/2026-12-06-emitter-backstop-time-base.md); awaits a robot Sitting. Cap is frame depth minus 1 (owner).
- 2026-12-07: Open owner question: at 7-Knot frames the cap of frame depth minus 1 tolerates a 150 ms gap. Owner wants to discuss before frames go to 7.
- 2026-12-07: Passed at the Sitting of 2026-12-07 (owner flip from a derived fail): 0 emitter freeze lines, 5 wake gaps of 45 ms or more ridden (47, 47, 54, 50, 46 ms). The code is on the held branch offline/fixes-2026-12-06-int and lands with it. The one LANE_REFUSED is BUG-185. (detail in logbook/2026-12-07-sitting-debrief.md)
- 2026-12-10: Landed on main 2026-12-10 with offline/hc-land-2026-12-10 (the Hop branch plus BUG-205 and the owner's human Catch defaults), after its Sitting pass; --full gate PASS.
