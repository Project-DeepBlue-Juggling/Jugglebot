---
title: "human_exchange: a Ball the robot threw is never a human Throw, decided by WHERE its flight began (the Fit's ascending Catch-plane crossing inside the Cup box + 75 mm, or a start below 500 mm), not by a time window; the OWN_THROW window kept as a named, counted backstop (OWN-THROW-BACKSTOP). Replay: 14/14 robot Throws back and 103/103 owner lobs classed right, origin gap 571 mm. Unflown."
type: bugfix
date: 2026-12-12
status: complete
phase: "Human Catch"
related_plan: human-partner-juggling.md
related_issues: [BUG-214, IDEA-16]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/exchange.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - sim/human_exchange_gate.py
  - tests/motion/test_skills_human_catch_policy.py
  - tests/ros/test_skill_node_human_exchange.py
  - tools/probes/own_throw_origin_replay.py
subsystem:
  - motion
  - tracking
---

# Own Throws are never human Throws: identity by origin, not a time window

## What and why

Owner ask (2026-12-12): for human/robot three-Ball juggling, the robot must disregard every Ball it threw as a Catch target. On 2026-12-12 the Tracker reported the robot's own Throw back as a human lob 14 times of 14 (BUG-214). The only guard was the policy's OWN_THROW time window (install to release + 1.356 s), which declines a genuine partner lob in that time too. In a three-Ball cascade the robot's Throw and the partner's lob are in the air together, so no rule that keys on time after the robot's release can be the answer.

New contract **I-HX-OWN-1**: in `human_exchange`, a Tracker key's first event is classified by where its flight began (`exchange.flight_origin`), at one enforcement point (`HumanCatchPolicy._own_throw`):

- **origin** = the Fit's ascending crossing of its own Landing height (the Catch plane, 830 mm). Every Fit crosses that plane twice: up where the Ball was launched, down at the Landing. The event already carries the Landing position and velocity, so the origin is closed-form (`lob_origin_xy`, the Partner point estimator's own function). No message change.
- **CUP**: the origin is at most `own_origin_margin_mm` (75 mm) outside the +-150 mm Cup box. Declined OWN_THROW for good, at any time.
- **FLOOR**: otherwise, the Fit is below `own_floor_z_mm` (500 mm) at the flight's first sample (`flight_start`, now passed into `HumanThrowEvt.flight_start_s`): a bounce. Declined the same way.
- **PERSON**: otherwise, a human Throw. **UNKNOWN**: no origin (a Fit that is not finite, or not descending at the Landing); only the window can decline it.

The OWN_THROW window stays as a backstop (`human_exchange_own_throw_window`, default true; the owner has not approved removing it). Every decline now says which rule fired (`rule identity (I-HX-OWN-1): the flight began at the Cup (origin ...)` or `rule window: ...`). A window decline of a PERSON origin carries `OWN-THROW-BACKSTOP` in its line and is counted (`HumanCatchPolicy.own_backstop`), and the goal's result line gains `own Balls declined: identity N, OWN-THROW-BACKSTOP K, window M`. Such a key is a partner lob, so `own_track_ids` no longer offers it to the miss scorer.

## Replay (empirical probe before the tests)

`tools/probes/own_throw_origin_replay.py` reads each key's first `/human_throws` revision, puts it in the Robot frame using the bag's own `/robot_frame`, and calls the same `flight_origin` the policy calls. Outputs go to `temp/probes/own_throw_origin/<bag>.csv`.

| bag | population | n keys | class | origin from W (min / med / max) | outside the Cup box (min) | Fit z at first sample |
|---|---|---|---|---|---|---|
| 2026-12-12_16-22-40 | robot Throws back (the 14 ids the window declined) | 14 | CUP 14 | 4 / 5 / 7 mm | 0 (inside) | 1082-1262 mm |
| 2026-12-12_16-22-40 | every other key (owner lobs) | 27 | PERSON 27 | 571 / 653 / 780 mm | 327 mm | 1258-1441 mm |
| 2026-12-11_18-36-50 | every key (owner lobs; Columns Throws are announced and make no events) | 76 | PERSON 76 | 630 / 778 / 900 mm | 386 mm | 1083-1566 mm |

Separation: the robot's origins sit at the Cup (at most 7 mm from the wait Site, where the stand-still Throw's Cup stood). The nearest owner lob's origin is 571 mm from W and 327 mm outside the box. The 75 mm margin leaves 75 mm for the robot side and 252 mm for the owner side. The PRE phantoms (the seated Ball made visible by the PRE carry, ids 31 and 90) and the static object (id 41) produced no `/human_throws` event at all: they only polluted the miss scorer, which 6e9e0e93 fixed. Had one produced an event, its origin would be at the Cup, so CUP. Neither bag holds a bounce event; the floor test is covered by a synthetic case only.

## Discussion

**Why identity, not a better window.** A window answers "when was it first seen", and in a cascade the answer is ambiguous by construction: the partner's lob and the robot's Throw overlap. Where a flight began is not ambiguous. The robot launches only from the Cup, and the Cup cannot leave the +-150 mm box, because the planner refuses every Site outside it (`SETTLE_SITE`). A person throws from the Partner point, and the owner-confirmed bounds hold that point at least 150 mm outside the same box (`ExchangeBounds.keepout_mm`). So the rule is anchored to two existing hard bounds, not to a new tuning number. The margin is half the keep-out.

**Why the box and not the live Cup position.** The ask suggested a radius about the live Cup. The policy does not hold the Cup pose history: the node would need a per-tick ring of commanded Cup positions, in the right frame and at the flight's start time. That is new plumbing with its own failure modes (stale pose, frame mix-up, Tilt). The box is the envelope of every live Cup position, enforced by the planner. On the human side the confirmed bound is already stated against the box, not against the live Cup. The data does not need the tighter test: the robot side is 7 mm from W and the owner side 571 mm. If a later Pattern lets a person throw from inside the box + 75 mm, the live-Cup radius is the refinement, and it would change only `flight_origin`'s inputs.

**Why the ascending plane crossing and not the first sample.** The Tracker first sees the robot's Ball 0.11 to 0.20 s after release, by which time it has drifted about 100 mm toward the person. For a Throw from a Cup at the box edge, that drift would eat the margin. Run the Fit backwards to the plane and the drift is gone (4 to 7 mm from W measured). The same holds for a track born late, even on the descending branch: its ascending crossing still lies at its true origin. A person's lob runs backwards away from the robot, which only widens the gap.

**Why the policy owns the test and not the Tracker.** The Tracker side would stop the event at the source. But the Tracker has no Cup pose or Robot frame model, and the Robot frame is the skill's. Its human-Throw path also serves every consumer, while the rule is meaningful only in `human_exchange`. The policy already sees every event first (before association), already declines OWN_THROW, and is where the decline's consequences live: I-LEARN-3 row forgetting and the miss scorer's track. One enforcement point, next to its consumers. Plain `human_catch` (no exchange config) is untouched.

**Ruled out.** (1) Removing the window now: the owner has not approved it. It stays as a backstop, and `OWN-THROW-BACKSTOP` counts what it adds beyond identity. (2) Start-velocity shape rules: robot Throws rise at about 4.2 m/s, owner lobs at 3.2 to 4.3 m/s, so the populations overlap. (3) Announcing the MAGAZINE release now: see below.

**The MAGAZINE announcement (b), not done here.** `_release_physics` returns None for a MAGAZINE terminal, so `_maybe_announce` publishes nothing for the Throw back or the `magazine` Pattern. Announcing it would make the Tracker bind the flight to an announced Ball, so no human event would be published at all and the miss would be scored on a bound track. It would also change the `magazine` Pattern: a FlightLatch per release, announced-ball identity gates (`announced_gate_mm`, speed ratio), the BB and possession subscribers that read `thrower_name`, and that Pattern's Learner rows through the tracker correlation. It also cannot replace the identity rule: the measured Ball leaves about 100 ms later and higher than the plan's knot (exchange diagnosis B), and a missed binding falls back to the human path. With I-HX-OWN-1 the announcement is a refinement, not a safety need. It needs its own unit and a `magazine` gate run (left, below).

**What the window would have to become for the cascade.** Nothing that keys on time. Either `own_throw_window` false (identity alone), or the window restricted to UNKNOWN origins (events whose Fit gives no origin), which never occurred in 117 keys. The decision should come from one Sitting's `OWN-THROW-BACKSTOP` count with the window on: 0 means the window adds nothing.

## Fix

- `exchange.py`: `flight_origin` (classifier, pure) and `FlightOrigin` with the `ORIGIN_*` classes. `ExchangeConfig` gains `own_origin_margin_mm` 75, `own_floor_z_mm` 500 and `own_throw_window` True, all PROPOSED.
- `human_catch.py`: `HumanThrowEvt.flight_start_s`. `_own_throw` runs identity first and the window second, decided once per key at its first event. `own_rule()`, the counters `own_identity` / `own_window` / `own_backstop`, and decline text naming the rule. `own_track_ids` leaves backstop keys out.
- `skill_node.py`: three new `human_exchange_*` parameters (`own_origin_margin_mm`, `own_floor_z_mm`, `own_throw_window`), `flight_start` passed into the event, a per-rule tally, and the result line's `own Balls declined:` (printed only when non-zero, so an exchange goal with no own Ball prints the same line as before).
- `skill_node.py` treats an unset (zero) `flight_start` stamp as unknown, and `flight_origin` skips the floor test for a first sample more than 5 s before the Landing (`FLIGHT_START_MAX_AGE_S`), so a bogus stamp can never make a FLOOR.
- Tests: four new policy tests built from the replayed shapes (an own Ball from the Cup at W rising 4.2 m/s; an owner lob from 650 mm out at z 1250; a bounce from z 30). Four older exchange tests used a vertical drop onto W as a stand-in for a human lob (or a vertical drop at (400, 300) for the own Ball), and their origin is at the Cup, so now they read as the robot's: they now use a real lob shape (`_lob_to`, `_own_ball`). The Partner-point-too-near test moved its lob from (100, 200) to (-50, 290), because a lob from 50 mm outside the Cup box is now the robot's own Ball. The node test of the own Ball checks the identity wording and the result line tally.
- `sim/human_exchange_gate.py`: the gate also requires every own decline to come from the identity rule (`own_identity == own_declined`).
- `INVARIANTS.md`: the new row I-HX-OWN-1. I-EXCH-1's window is now named a backstop.
- Columns, Ball Butler, `magazine` and plain `human_catch` paths are not touched (no announcement change).

## Verification

- Probe (2026-12-12, `python tools/probes/own_throw_origin_replay.py ~/Desktop/rosbags/2026-12-12_16-22-40/2026-12-12_16-22-40_0.mcap --own-ids 15,32,42,55,59,67,74,78,82,88,91,94,97,101` and the same on `2026-12-11_18-36-50_0.mcap`): the table above, 0 misclassified.
- Scoped tests (2026-12-12, `flock /tmp/jugglebot-tests.lock python -m pytest tests -q -k "human or exchange or tracker or announce or magazine" -p no:cacheprovider -n 4`): **985 passed, 3 skipped in 713.41 s**, including `tests/sim/test_human_exchange_gate.py` with the new identity expectation.
- Logbook readers (2026-12-12, `python -m pytest -q tests/sim/test_logbook_front_matter.py tests/sim/test_no_legacy_item_ids.py tests/sim/test_docs_links.py tests/sim/test_logbook_index.py`): 46 passed, 2 failed, both in `test_logbook_index.py`. The INDEX is stale because `python -m mapkit gen` is left to the integration.
- Not run: `./run_tests.sh` and `--full`, which are owed before this merges (tier 1, `ros_ws/` and `sim/`).

## Unflown / left

- Unflown: the identity rule on the robot, the `OWN-THROW-BACKSTOP` count, the FLOOR test (synthetic only, no bounce event in any bag).
- Owner decisions: the margin (75 mm) and floor (500 mm) are PROPOSED. Removing the window (`human_exchange_own_throw_window:=false`) should wait for one Sitting with backstop count 0.
- MAGAZINE announcement (b): its own unit, with a `magazine` gate run.
