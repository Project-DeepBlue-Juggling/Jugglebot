---
title: "human_exchange after its first flight: no padded RETURN REST after a Throw back (ready at release + ~0.9 s instead of ~2.5 s), the release mapped onto ROS time with both clocks read after the install (was ~50 ms early), the OWN_THROW window followed to the floor, and the miss scored on the own Ball's track instead of the track with the most samples. Unflown."
type: bugfix
date: 2026-12-12
status: complete
phase: "Human Catch"
related_plan: human-partner-juggling.md
related_issues: [IDEA-16, BUG-214]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/exchange.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - sim/human_exchange_gate.py
  - tests/ros/test_skill_node_human_exchange.py
  - tests/motion/test_skills_human_catch_policy.py
  - tests/motion/test_skills_nominate_human_exchange.py
subsystem:
  - motion
---

# human_exchange: the ready gap, the release clock and the miss's track

The first flight of `human_exchange` (Sitting 2026-12-12 robot) showed three defects.

**1. The padded RETURN REST (owner decision, "skip the padded rest").** After each Throw back the goal sat in RETURNING for about 1.8 s with nothing moving. The REST's period is `max(return_s 1.0, the opening-REST period >= FLOOR_LIFT_S 1.5 s)`, and every lob seen in that time was declined BUSY for good (4 lobs). Now, when the Throw back's record ends at rest, Level, at the wait Site, with the Hand measured within 0.05 rev of REST, and W is not about to move, the goal goes straight to WAITING (`HumanCatchPolicy.throw_done(ready_at_w=True)`, `skill_node._hx_ready_at_w`). Otherwise the RETURN REST runs as before. Plain `human_catch` has no Throw back, so it never takes this path.

**2. The release clock (bug).** `_hx_install` mapped the wire's release with `now`, the tick's time read before the blocking install. So the release, the record end, the miss window and the OWN_THROW window were about 50 ms early. It now reads both clocks after the install returns, as the `magazine` Pattern does. One consumer depended on the error without saying so: THROWN fired at `t_end + _HX_END_MARGIN_S`, and the early `t_end` used up that 50 ms margin. The margin is back, and the skip relies on it (see below).

**3. The miss's track (bug).** `_hx_miss` scored `max(samples, key=len)`. Twice a phantom won: the seated Ball's PRE track, or a static object, kept alive as coasting or frozen samples. That gave 2 wild readings and 1 NO_TRACK out of 14. `exchange.pick_flight_track` now scores the track that rule H declined as this Throw's OWN_THROW key. If there is none, it scores a plausible free flight: rising after the release, first seen within 0.4 s and 200 mm of the release Site, fitted g within 25 % of 9810. A track is never chosen by sample count alone.

## Discussion

**Why the padded REST existed.** The RETURN REST is shared with `human_catch`. There it moves the Platform from the Catch rest back to W. `FLOOR_LIFT_S` is the floor of the opening REST, sized to bring a Hand left away from REST back home inside the firmware's 0.05 rev lane-resume tolerance. After a Throw back, the MAGAZINE's POST has already done all of this: Level, Hand at REST, at W. So the REST only held the Platform still.

**What was checked before removing it** (one control cycle, written out in `_hx_ready_at_w`'s docstring):
- In WAITING no executor is live and the emitter holds the record's last knot. This is the same as WAITING after a RETURN REST.
- The next CATCH is dispatched at least `_HX_END_MARGIN_S` after the MAGAZINE's record end, so `install_is_fresh` plans it FRESH from that terminal rest. Nothing splices onto the MAGAZINE, so MAGAZINE_NEEDS_REST does not arise. This needed fix 2: without it the margin was zero.
- The goal is Level only, so its CATCH looks up its levelling frame live and slews the few-mrad difference between the MAGAZINE's seed frame and W's inside its own gated window. I-LEVEL-3's inherited frame applies only to a HELD Catch. I-LEVEL-4 and I-LEVEL-7 describe a REST that now simply does not run.
- The lane resume that `FLOOR_LIFT_S` protects concerns a Hand away from REST, and `_hx_ready_at_w` refuses exactly that case.
- The sim gate plans every next CATCH from the MAGAZINE terminal through the real install chain: 18/18 Catches, none refused.

Two hidden dependencies surfaced:
- The last Throw back's miss used to be scored during the REST. The goal's end now waits for `t_score`.
- The OWN_THROW window used to be backed up by the REST's BUSY declines. It ended at release + 0.831 + 0.3 = 1.131 s. The Ball measured on 2026-12-12 (Apex 80 mm high) would reach the floor at release + 1.138 s if the partner dropped it, and the REST no longer covers that. The window now follows the own Ball to z 0: release + 0.4447 + 0.6108 + 0.3 = 1.356 s, which covers the measured drop by 0.22 s. The cost is that a partner lob first seen before release + 1.356 s is declined OWN_THROW, which means a re-lob within about 0.35 s of the partner's own Catch.

**Unflown:**
- the skip on hardware (the Hand at the record end, and the first CATCH from a MAGAZINE terminal on the robot);
- the frame slew inside that CATCH;
- whether z 0 is the floor (assumed from the Tracker's coast stopping at z -1 mm);
- the picker on live `/balls`.

## Verification

- Sim gate (`python sim/skills_gate.py --pattern human_exchange --seeds 0 1 2 --n-throws 6`, run 2026-12-12). Before: PASS, crossing p50/max 7.77/8.42 mm, release to WAITING about 2.28 s (cycle 0: release 3.764, WAITING 6.048). After: PASS, same crossing, release to WAITING p50 0.832 s, max 0.834 s, RETURN REST skipped 18/18, OWN_THROW declined 36, planned 0.
- Scoped tests (`flock /tmp/jugglebot-tests.lock python -m pytest tests/ -q -k "exchange or human_catch" -n 4 --dist loadfile`, run 2026-12-12): **622 passed in 516.72 s**. The logbook front-matter and legacy-ID tests (`pytest tests/sim/test_logbook_front_matter.py tests/sim/test_no_legacy_item_ids.py -q`, 2026-12-12): 32 passed. `logbook/INDEX.md` is not regenerated in this commit.
