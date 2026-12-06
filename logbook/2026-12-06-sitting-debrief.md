---
title: "Robot Sitting 2026-12-06 debrief: the stall work's first robot flight passed (571 Throws, no end caused by a delivery delay, 29 bridge stalls ridden); Columns record 78 Catches; rotating Columns 56 at 5 deg and 28 of 36 at 10 deg; five Items closed"
type: investigation
date: 2026-12-06
status: complete
phase: "Sitting debrief"
related_plan: stream-delivery-contract.md
related_issues: []
files_changed:
  - logbook/2026-12-06-sitting-debrief.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - docs/records.md
  - temp/learn/jugglebot/memory_v2.csv
  - map/sheets/2026-12-06-robot.results.yaml
  - plans/active/pattern-progression.md
---

# Robot Sitting 2026-12-06 debrief

Sheet `2026-12-06-robot`, flown 12:38 to 13:12, one launch: log
`~/.ros/log/2026-12-06-12-38-04-665360-jetson-3583715/launch.log`, bag
`~/Desktop/rosbags/2026-12-06_12-38-04`, 29 bridge-node stall dumps
`temp/logs/stall_teensy_bridge_node_2026-12-06T*.txt`. It flew the robot build
`sitting/fw56-robot-r1` (9eeba4fc): can-bridge FW 56 / PROTOCOL 15, Setpoint frames 7 Knots deep with
4 committed, the stream forwarder with hold on. The board was rolled back to FW 55 afterwards; the
owner read 55 / 14 before the flash and after the roll-back (stated, not pasted). 28 Attempts, 571
Throws: 16 fed Columns (337 Throws), 6 rotating Columns at 5 deg, 6 at 10 deg.

## Summary

| Item | Step | Measured | Verdict |
|---|---|---|---|
| FEAT-78 | 13 | 337 fed Columns Throws; ends 26 MISSED_CATCH, 2 ABORTED_NO_RELEASE; LANE_REFUSED 0, MAX_DEVIATION 0; every STOP_EVENT `latched 0`; forwarder loop gap 17.8 ms max; both Stows ended Idle | pass, closed |
| FEAT-76 | 13 | 4 Stows ended Idle, peak Leg current setpoint 3.5 A (bar 6 A); Columns to 14.9 A, no Guard trip; Leg 1 last by 0.3 to 0.7 s; Tilt and Soft E-stop Stows not flown | pass (owner flip from inconclusive), closed |
| BUG-78 | 13 | planned Leg acceleration at most 4924 mm/s2 over 385 Catches, tilt at most 0.22 deg above hold, no guard latch; Leg 2 Base joint audibly lifted and reseated | pass (owner flip from fail), closed |
| BUG-163 | 13 | same data; 94.7 % of the 5200 mm/s2 limit | pass (owner flip from fail), closed |
| BUG-174 | 13 | inspection found nothing, paint line intact; Leg 0 flew 571 Throws at up to 11.3 A with no fault line | pass (owner flip from fail: closed as not reproduced) |
| BUG-178 | 13 | 15 Empty starts, 1 Holding start; the alternation was not flown | data |
| IDEA-12 | 17 | 10 deg best 28 Catches of 30 (gate 36); 5 deg best 56 of 57 | fail |

Records: fixed Columns 78 Catches of 79 Throws (was 73), rotating Columns 56 of 57 (was 26).

## Big picture

The stall work flew on the robot for the first time and did its job. In 571 Throws no Attempt ended
on a firmware stop, a refused lane or a Hand guard trip, where the 2026-11-30 flight of the same
Patterns lost its best Attempts to exactly those. The bridge node stalled 29 times, up to 68 ms, and
none of it reached the Hand or the Legs, because the Setpoints now leave through a separate
real-time process whose own loop never gapped more than 17.8 ms. Two records fell on the way: 78
Catches in fixed Columns and 56 in rotating Columns.

What the flight did not show is the deeper frame or the hold. The worst delivery gap was 62.5 ms,
inside what 3-Knot frames already cover, and no hold ever formed. Those two rest on the bench
Sittings of 2026-12-05. The deeper frame also has a cost: human Catch plans fewer lobs at that depth
and the Catch re-aim has 25 ms less time. The owner's decision follows that evidence: merge the stall
work to `main` with the forwarder on by default and the frames left at 3 Knots.

Rotating Columns did not make its full turn at 10 degrees (28 of 36), but nothing about the rotation
stopped it. The loss rate matches fixed Columns, about 5 ends per 100 Throws, so a 36-Catch run is
roughly a one in eight chance per Attempt. Every Attempt of the day ended on a lost ball: a Throw
that landed too far outward for the 15 mm of Catch authority, a mid-air collision, or a ball lost
with the Hand on aim. Lowering that rate is what moves every Columns gate now, not delivery.

Leg 2's Base joint audibly lifted and reseated on some hard Catches. The owner asked for it to be
documented and no more. One Hand stall at 69.8 A was a ball trapped under the Hand.

Next: land the stall work on `main` (with three small text fixes), flash FW 56, and fly from `main`.
IDEA-12 needs more 10 degree Attempts or a lower loss rate. BUG-183 (new) covers the two Attempts
that ended as a Throw that never left the Hand.

## Discussion

**What carried the flight.** The 2026-11-30 baseline bag (FW 53, forwarding inside the bridge node)
shows a forward gap of 137 ms, 3 expired frames and a Hand C1 stop. Today: forward gap 62.5 ms, 0
expired, 0 stale, 0 refused, 0 C1 stops, 67,097 Setpoints sent and 67,097 received. In 28 of the 29
stall dumps the bridge node's main thread sits idle in the rclpy wait, with no repeating culprit:
the process was not being scheduled. So the credit belongs to the forwarder process. The emitter's
own wake gaps (24 warnings, 46 to 54 ms) still reach the firmware, and they were inside the cover.

**Every firmware STOP was by design.** 56 STOP_EVENT lines are 28 events: two Leg stops at the
disarm edges before the two Stows, and 26 Hand stops at the start of Attempts that open with a Feed under a plan with no
Hand track (the BUG-119 kind, Hand at rest at 0.061 rev), each followed by a RESUME within 1.7 s and
before the first Throw. No hold frame was sent, which is right: each next Hand frame passed the
resume test. The forwarder counted 168 events, three copies of each.

**Three ends sat within a second of a stall, and the stall caused none.** In Attempts 2, 5 and 8 the
ball was already lost before the stall. For Attempt 8 the unit first suspected the stall had starved
the Cup evidence window; the timing withdraws that (the miss precedes the stall by 0.95 s).

**Withdrawn: the sim's LIMIT_ACC end near 70 Throws.** The 79-Throw Attempt showed no such end.
What grows with time into an Attempt is the solve time (plan median 85 ms in the first 5 s, 157 ms at
40 to 50 s). With 4 committed Knots a Splice must land 100 ms ahead of the wire where `main` needs
75 ms, and 9 re-aims were refused because the reply outran that deadline. None ended an Attempt.

**Withdrawn: a steady drift of Ball 2 toward negative x.** The owner saw it in Attempts 1, 3 and 7.
The landings show a bias of about 15 mm and a tail, with no ramp, and the 69 Throws of the two long
Attempts are white (mean 1.5 mm, lag-1 autocorrelation near 0). What is real is an outward tail
along the pair axis on both balls: the ending Throw landed 70 to 102 mm outward in 6 of the 14 fixed
Columns ends, four of them Ball 2 at its negative-x Site. A re-aim ask above 60 mm is almost always
fatal against 15 mm of outward authority. Eight ends were lost with the ball within 40 mm of aim.

**Rotating Columns.** No stop or lapse in 12 Attempts. Landing error median 27 mm at 5 deg and 30 mm
at 10 deg against 28 mm fixed; ends per 100 Throws 4.2, 6.6 and 4.7. Six Attempts cannot separate
those. The rotation adds re-aim refusals (0.21 per re-aim against 0.04), which sat on the ending
Catch in 3 of 12 Attempts. The empty Memory showed no learning over 211 rows (median error 27 to 31
mm throughout), which fits the standing reading that the scatter is white.

**The two ABORTED_NO_RELEASE ends** are a lost Catch that got no verdict because its Cup evidence
window read NOT LIVE, after which the Schedule threw from an empty Cup. BUG-33's relabel needs an
EMPTY read, so it did not fire. Filed as BUG-183.

**Found in the stall work, to fix with the merge.**
- The emitter wake-gap warning still quotes FW 55's cover (70 and 80 ms); FW 56 at depth 7 covers
  about 170 and 180 ms. The text must follow the configured depth.
- Every STOP warning prints a gauge as `lost (total N)`; it goes negative while the true loss was 0.
- The plan's S7 text asks for 150 Attempts where FEAT-78 asked for 150 Throws, and its "emitter tick
  CPU under 2 ms" has no instrument in the log or the bag.
- An owner decision, not made here: the plan accepts a Hand position step of 0.0689 rev where a
  Catch hands to a fresh-origin REST; the robot showed up to 0.226 rev (7.4 mm). FW 53 showed 0.148
  rev with six times the velocity step, so this is no regression, but the stated envelope is wrong.

**Owner decisions (2026-12-06).**
- BUG-78 and BUG-163 pass: an audible lift that reseats does not count as a Base joint moving.
- FEAT-76 passes on four powered Stows; the Tilt and Soft E-stop Stows are accepted as unflown.
- BUG-174 is closed as not reproduced; it reopens if Leg 0 faults again.
- The stall work merges to `main` with the forwarder on by default and 3-Knot frames.

## Trapped-Ball scan

`temp/logs/trapped_2026-12-06_12-38-04.txt`. One Hand stall: 12:51:45.10, 69.8 A, position 1.55
against command 0.36 rev, TRAPPED MARKER COINCIDES (a marker under the Hand at (-42, 53, 0) mm for
0.82 s, traced to Ball 196). It ended Columns Attempt 11, where the owner saw Ball 2 jam under the
Hand. BUG-84 is confirmed for this event. Seven further under-Hand dwells of 0.3 to 1.0 s and three
on the Platform, none with a stall.

## Paperwork

- Sheet closed. Closed: FEAT-78, FEAT-76, BUG-78, BUG-163, BUG-174. Open with notes: IDEA-12 (fail),
  BUG-178 (data). Progress notes on BUG-84, BUG-75, BUG-74, FEAT-72. FEAT-31 is held by the Night
  Shift, so its note (the solve-time growth above) lives here only.
- Filed: BUG-183.
- Nothing merged by this commit. The held branch `night-shift/2026-11-29-BUG-163` is superseded
  (its Item says so) and was not landed. The stall work lands as its own gated commits.
- Records and Memory: merged from `temp/runtime` and committed first. The merge also brought in the
  rows of the robot flights of 2026-12-05 17:42 to 18:57, which had not been merged back.
- `plans/active/pattern-progression.md`: the P8 row of the status table now says flown twice, gate not met (it
  read "not started").

## Estimates

```
sheet                  launches   wall     hand  data-based    data err   hand err
2026-12-06-robot              1     35      205          74       +112%      +488%
next sheet: data-based = hand-written x 0.36 (median wall/hand-written over 14 sheet(s))
```

## Verification

- Records commit (2026-12-06, `pytest tests/sim/test_runtime_records.py tests/sim/test_docs_links.py -q`):
  48 passed.
- This commit (2026-12-06,
  `pytest tests/sim/test_logbook_front_matter.py tests/sim/test_logbook_index.py tests/sim/test_docs_links.py tests/sim/test_no_legacy_item_ids.py tests/sim/test_map_items.py tests/sim/test_map_items_rated.py tests/sim/test_sitting_sections.py tests/sim/test_plans_index.py tests/sim/test_mapkit_sheet.py -q`):
  550 passed, 42 skipped. Documentation, map and records files only, so the named tests stand in for the gate;
  nothing was merged.
