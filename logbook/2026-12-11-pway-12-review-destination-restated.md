---
title: "PWAY-12 review: Destination restated in Catches (3,000), emitter-side lateness added as PS8 with its diagnosis (the fallback side: design the emitter move), PS2 retired, BUG-89 closed, FEAT-40 dropped"
type: documentation
date: 2026-12-11
status: complete
phase: "stream delivery contract, PS8"
related_plan: stream-delivery-contract.md
related_issues: []
files_changed:
  - map/pathway-stream-delivery-no-attempt-lost-to-a-host-delay.md
  - plans/active/stream-delivery-contract.md
  - map/bug-40-hz-setpoint-stream-starved-past-the-firmware-s-70-ms.md
  - map/bug-teensy-bridge-node-forwards-only-the-newest-waiting-knot.md
  - map/feature-install-the-host-hold-within-one-tick-of-a-firmware.md
  - map/idea-per-goal-setpoint-frame-depth-7-knots-4-committed-for.md
---

# PWAY-12 review: Destination restated, PS8 opened, emitter diagnosis

## Discussion

The owner's pre-registered criterion (2026-12-11): if the emitter wake gaps cannot be attributed to one cause from the 2026-12-07 and 2026-12-09 data, design the move of the emitter into the stream process. The read-only diagnosis (17 gaps over 45 ms, all 46 to 54 ms) landed on the fallback side.

The emitter is its own thread (`trajectory_emitter`) on a 25 ms grid at ordinary priority, not an rclpy timer. A delay inside a tick of 20 to 45 ms snaps the next wake to the grid, which gives a wake gap of about 50 ms. So the time is lost inside the tick, after the wake, never in the sleep.

| Gap | Launch | Gap ms | State | In GC-probe window |
|---|---|---|---|---|
| 1 to 4 | 2026-12-06 | 46-50 | 3 in Attempts (CATCH install, check), 1 idle | 2 yes, 1 borderline, 1 no |
| 5 to 12 | 2026-12-07 | 46-54 | 6 in Attempts (re-aim, installs), 2 idle; gap 8 is the LANE_REFUSED | 6 yes, 2 no (incl. gap 8) |
| 13 to 14 | 2026-12-09 18:58 | 48-51 | CATCH install, REST install | 1 yes, 1 no |
| 15 to 16 | 2026-12-09 22:35 | 50 | installs; idle | 1 yes, 1 no |

(The start-up gap of 54 ms on 2026-12-06 is excluded. The other lost Attempt, 2026-12-06 15:53:49, was a skipped tick under 45 ms and also lies outside the GC window.)

| Cause | Verdict |
|---|---|
| GIL held by the 1 Hz GC probe (`gc.get_freeze_count()`) | Strongest lead: 10 or 11 of 16 gaps in its window against 1 in 5 by chance (p about 2.5e-4); explains neither Attempt-ending event; not shown inside `trajectory_node` (no watchdog there) |
| GIL held by other executor-thread work | Plausible: 11 of 11 in-Attempt gaps overlap a handler (the findings file's count; the condensed table above groups one gap differently); both Attempt-ending events sit at the end of a `check_segment` call; undetermined |
| OS preemption of the emitter | Cannot be excluded; the box is CPU-contended during every solve; undetermined |
| A callback blocking the tick | Ruled out: the tick is its own thread |
| GC pause | Ruled out: n = 0 and collections flat at every gap |
| Logging I/O under the GIL | Weak, not excluded |
| Box-wide freeze | Not the usual cause: 1 of 17 gaps lines up with a bridge stall |

Not checked: thread stacks mid-stall (no instrument exists in `trajectory_node`).

Why the move beats chasing one cause: the lead that fits most gaps does not fit the two events that ended Attempts, and the rest (GIL contention in the executor thread, preemption) cannot be separated without an instrument that does not exist. Every candidate shares one property: the emitter shares a process and a GIL with the executor. A separate process removes that whole class at once and mirrors the forwarder, which removed the bridge's. The cost is a second process to supervise and a design to review first. Rejected for now: five committed Knots (the Setpoint frame depth is IDEA-35's question).

Owner decisions: (1) design the move out of `trajectory_node` into its own process, owner reviews before any build; (2) add per-tick timing and the stall watchdog to `trajectory_node`, a separate small change; (3) drop `get_freeze_count` from the 1 Hz probe, a separate small change.

## What changed

**Destination.** Emitter-side lateness is inside PWAY-12 (owner, 2026-12-11). The Destination is 3,000 Catches made, across Attempts and Sittings, from the last Attempt ended by late delivery of the Knot stream (2026-12-07). Missed Catches and mechanical drops are not counted and do not reset it, because this Pathway deals only with software delivery. Count on 2026-12-11: 886 Catches in 48 two-ball Attempts since that Attempt (per-Throw CAUGHT lines in the launch logs of 2026-12-07 to 2026-12-10).

**Plan and Items.** PS2 is `retired` (never flown as written; flown as FEAT-72). PS7's closing text now says what is done and open. PS8 is new. BUG-89 is complete, FEAT-40 is dropped (superseded by the FW 56 STOP event and the forwarder hold), BUG-58 is reframed to the emitter side, and IDEA-35 (per-goal Setpoint frame depth) is filed as cover while the emitter move is designed.

**Evidence (raw launch logs under `~/.ros/log`, FW 56, forwarder on, frames 3 / 3).** Bridge-node stalls ridden with no STOP, refused lane or hold: 36 (max 61.2 ms) on 2026-12-07, 35 (max 106.5 ms, mid-Attempt) on 2026-12-09 18:58, 6 + 17 later that day, 11 (max 48.0 ms) on 2026-12-10. No Hand MAX_DEVIATION from delivery. Two Attempts lost to a late stream, both late at the emitter: 2026-12-06 15:53 (BUG-184, fixed) and 2026-12-07 rotating Attempt 2 (wake gap 50 ms, forward gap 79.2 ms, bridge loop gap 6.2 ms, LANE_REFUSED). Clean since: 48 two-ball Attempts.

**Housekeeping.** Origin branches offline/stall-fw54-int, offline/stall-fw56-int, -r2 and -r3 and three sitting/fw56-* branches (bench-2026-12-04, bench-r3, robot-r1) were deleted 2026-12-11 (the first four fully merged; the three held only the 7 / 4 build settings). sitting/fw56-bench-r2 is still on origin.

Verification (2026-12-11, tier 3, named tests, run after the last `python -m mapkit gen`): `python -m mapkit check --full` printed `map-write check: clean`; `python -m pytest tests/sim/test_plans_index.py tests/sim/test_logbook_front_matter.py tests/sim/test_logbook_index.py tests/sim/test_docs_links.py tests/sim/test_no_legacy_item_ids.py tests/sim/test_map_items.py tests/sim/test_glossary_avoid_words.py $(ls tests/sim/test_mapkit*.py) -q -p no:cacheprovider` gave **345 passed in 124.62 s**.

**Follow-up, same day.** The owner approved the design direction: a standalone emitter process spawned by `trajectory_node`, in phases, every flag default off. It is written up as `plans/active/emitter-process.md` (phases PE0 to PE4). Owner answers recorded there: play-to-rest on planner death is the leaning, reviewed before any process code; the catch-up overrun rule is tried in PE0 behind `emit_catch_up`; whether to stop before the process phase is decided after the PE0 Sitting; one more tick of teleop latency is accepted. One audit pass on the plan found the planner-death sequencing contradictory and it was fixed before the commit. Named tests after the fixes (2026-12-11): `python -m pytest tests/sim/test_plans_index.py tests/sim/test_docs_links.py tests/sim/test_glossary_avoid_words.py tests/sim/test_map_items.py tests/sim/test_mapkit*.py -q -p no:cacheprovider`: 303 passed in 110.60 s.
