---
title: "Learner efficacy plan archived and PWAY-2 closed: the Learner work is delivered, fewer Attempts lost to Throw accuracy was not demonstrated"
type: refactor
date: 2026-12-06
status: resolved
phase: "learner-efficacy archive (PWAY-2 close)"
related_plan: learner-efficacy.md
related_entries:
  - 2026-11-28-learner-efficacy-close-out.md
  - 2026-12-06-sitting-debrief.md
  - 2026-12-06-sitting-debrief-2.md
files_changed:
  - plans/archived/learner-efficacy.md
  - map/pathway-learner-generalisation.md
  - map/feature-bench-hand-launch-baseline-launch-scatter-of-a-settled-a.md
  - map/feature-bench-hand-launch-scatter-harness-a-throw-with-the-robot-s.md
  - map/idea-learner-context-cannot-tell-a-throw-from-rest-from-a-carried.md
  - plans/archived/learner-generalisation.md
  - tools/probes/release_settle_bag_probe.py
  - map/bug-two-ball-throws-land-about-9-mm-toward-the-partner-site-an.md
  - map/feature-learner-a-noise-aware-shrinkage-estimator-in-place-of-the.md
  - map/idea-the-oval-on-the-shared-memory-compile-the-oval-on-compile.md
subsystem:
  - learner
tags:
  - docs
---

# Learner efficacy archived, PWAY-2 closed

**What and why.** The plan's own archive condition (E7: BUG-158 and BUG-78's trial flown) is met: BUG-158 passed 2026-11-28 and BUG-78 passed at the Sitting of 2026-12-06 by owner ruling (16 fed Columns Attempts at 15 mm outward Catch authority, planned Leg acceleration at most 4924 mm/s^2 over 385 installed Catches, tilt at most 0.22 deg above hold, no Guard latch; Leg 2 Base joint audibly lifted on some hard Catches, documented, not acted on). The plan moved to `plans/archived/learner-efficacy.md` (filename unchanged), PE5 is complete, and PWAY-2 is closed.

**Owner decisions (2026-12-06).**
1. Bounce-outs (E5's last clause) are not pursued and no Item is filed. BUG-78's 300 Hz replay of 2026-11-25 found no feature separating the 32 final missed Catches from 338 caught entries.
2. The four § 8 residue items inherited from `learner-generalisation.md` are dropped, none filed.
3. Orphans: BUG-79 (arrival pull) moved to the two-ball-oval Pathway, which carries `plans/parked/carry-ring-zvd.md`, because the 2026-12-03 bag analysis shows the Platform still moves 91 mm/s beyond its command at release (a Platform ring matter, not a Learner one). FEAT-65 and IDEA-31 are parentless, status unchanged.

**Outcome, stated plainly.** PWAY-2 delivered what a Learner can deliver. The accuracy outcome is bounded by this Hand's launch-scatter floor (about 15 mm/s per axis) and the 15 mm outward Catch authority (the largest flown that held; 25 mm separated Leg 1). The Destination's first clause, "Fewer Attempts are lost to Throw accuracy", was **not demonstrated**: the two Sittings of 2026-12-06 (28 Attempts and 571 Throws in the first; 27 Columns Attempts and 567 Throws in the second) lost about 5 Attempts per 100 Throws, to a lost ball in nearly every case (each debrief records two ABORTED_NO_RELEASE ends, BUG-183), against a mean run of about 22 Throws, about 4.5 per 100, in the endurance set of 2026-11-06 (a rough comparison, not like for like); the rate is not lower. The Learner's first flight after the merge (2026-11-28) ran with no refusal (BUG-158), and the second debrief of 2026-12-06 records no new effect. Loss-rate work is carried by BUG-74 (in progress), BUG-186 (inbox) and PWAY-8.

**Verification.** (2026-12-06, worktree of origin/main at ee9a4cad plus this change, after `python -m mapkit gen` and `python -m mapkit check`: clean): `pytest tests/sim/test_plans_index.py tests/sim/test_logbook_front_matter.py tests/sim/test_logbook_index.py tests/sim/test_docs_links.py tests/sim/test_no_legacy_item_ids.py tests/sim/test_mapkit*.py tests/sim/test_map_items.py tests/sim/test_release_settle_blocks.py -q -p no:cacheprovider -n 4`: **350 passed in 46.12 s**. Run without the box lock: `flock` was not granted in 15 minutes behind peer gate runs, and these tests assert no wall clock. Tier 2 for the probe docstring: `grep -rln release_settle_bag_probe tests tools` found `tests/sim/test_release_settle_blocks.py` (run above) and `tools/probes/README.md` (prose).
