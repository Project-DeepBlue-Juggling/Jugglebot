---
title: "Offline work after the Sitting of 2026-12-02: Empty start and Holding start named, two measuring probes for BUG-160 and BUG-78, Leg 0's encoder step sized from Mocap, the Holding-start gap diagnosed"
type: investigation
date: 2026-12-03
status: complete
phase: "Sitting follow-up"
related_plan: learner-efficacy.md
related_issues: []
files_changed:
  - GLOSSARY.md
  - CLAUDE.md
  - docs/glossary.md
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/schedule.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/report.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/sites.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tools/probes/feed_site_offset.py
  - tools/probes/catch_tilt_vs_hold.py
  - tools/probes/README.md
  - tests/sim/test_feed_site_offset.py
  - tests/motion/test_catch_tilt_vs_hold_probe.py
  - sim/skills_gate.py
  - tools/probes/columns_golden.py
  - tools/probes/emit_lead_admissibility.py
  - tests/fixtures/columns_schedule_golden_2026-11-06.json
---

# Offline work after the Sitting of 2026-12-02

## Summary

**Names (owner, 2026-12-03).** The two openings of a fed Attempt are the **Empty start** (Cup
empty, Ball Butler's Feed of Ball 1 comes first) and the **Holding start** (the Cup already holds
Ball 1, thrown to the other Site as a Hop while Ball Butler feeds Ball 2). They are named for the
state of the Hand. The glossary carries both; the old names are on its Avoid lines. The launch log
and the identifiers follow in two commits, names only: the end line's suffix reads `· Empty start`,
the entry tag and the per-Throw tag read `Holding start`. The start line keeps its `(reload)` label,
which four tools parse, and `Skill.entry_hop` keeps its name because it is a key of the golden
fixture. Old launch logs still parse.

**Two probes, so two criteria can be judged.**
- `tools/probes/feed_site_offset.py <bag> <launch.log>` measures Ball 2's Feed from raw Mocap
  against the schedule Site, in the Robot frame of that Attempt (BUG-160). On 2026-12-02: launch 1
  median 9.5 mm with 2 of 22 Attempts lost to the Feed, launch 2 median 5.8 mm with none lost. The
  executor's own Fit differs from the raw bag by a near-constant vector of about 10 mm; the cause is
  not established.
- `tools/probes/catch_tilt_vs_hold.py <bag> <launch.log>` reads the Platform tilt against the planned
  hold per Catch (BUG-78). On 2026-12-02 the worst excess is 0.26 and 0.40 deg against the 3.5 deg
  bar. At the Leg 1 lift of launch 2 the Mocap Platform pose departs from the pose the Leg encoders
  imply by 1.17 and 1.63 deg (launch median 0.22 deg), a flag for BUG-163 and not yet a detector.

**Leg 0 (BUG-174).** Leg length from the Mocap Platform pose minus length from the encoder, per rest,
has a noise floor under 0.02 rev when the Robot frame is re-read per rest. In the morning fault Leg 0
steps +0.090 rev (6.4 mm) in one step at the freeze, flat through the fast moves before it. That fits
frozen or lost counts better than a slow slip, but slip of the coupling against an electrical dropout
is not separated: the paint mark and the cable-wiggle check decide it. In the evening fault there is no step at the freeze; an offset of 0.06 to
0.08 rev appears only in the recovery descent. The fault-free launches show no slow drift.

**Holding start (BUG-178).** Every Holding start follows a failed Attempt, so part of the gap is
selection: against Empty starts that also followed a failure it is 3 of 19 against 5 of 11. What
selection does not explain is new on 2026-12-02: the held ball is lost at one of its first Catches,
5 of 19 against 1 of 31. Both openings compile the same schedule from skill 0 on, so the cross-Site
Throw and the Feed timing are ruled out; the Holding start alone skips the pre-level move and the
seated-ball settle check. Two causes are not separated (a run of failures that feeds itself, or a
badly seated held ball), so no fix is made. The Item's Sitting section now alternates, after failed
Attempts, taking the ball out and leaving it in.

## Verification

- 2026-12-03, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full` on the combined tree: parallel 12532 passed, 53 skipped,
  1 xfailed; serial 18 passed.
- 2026-12-03, `python tools/probes/columns_golden.py --check`: OK, 227 cases identical (the rename changes no schedule).
- 2026-12-03, `pytest tests/sim/test_feed_site_offset.py -q`: 7 passed. `pytest tests/motion/test_catch_tilt_vs_hold_probe.py -q`: 8 passed.
- One audit pass on the batch: no behaviour finding; three narrative findings applied.
