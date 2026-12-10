---
title: "BUG-208: the learned human Catch Landing correction can no longer turn a Throw the Fit alone could plan into a SETTLE_SITE refusal. When the Fit Landing is within the 35 mm edge reach and the corrected Landing is not, the Catch aims at the box edge nearest the corrected Landing (HumanCatchPolicy.corrected_aim; I-LEARN-3 amended)."
type: bugfix
date: 2026-12-10
status: complete
phase: "Human Catch"
related_plan: human-partner-juggling.md
related_issues: [BUG-208, IDEA-16]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tests/motion/test_skills_human_catch_policy.py
---

# The learned correction never causes a refusal (BUG-208)

## What and why

The human Catch policy corrects the Fit's Landing (the learned correction, capped at 60 mm, and the drag term) and only then applies the edge aim: inside the 150 mm box the Catch aims as is, up to 35 mm outside it aims at the nearest box edge, and farther out the lob is refused SETTLE_SITE. At the Sitting of 2026-12-10 the correction averaged (+13, +46) mm and moved two lobs the Fit alone could plan out of reach: lob 30 (Fit (-68, 150), corrected 39 mm outside) and lob 146 (Fit 12 mm outside, corrected 61 mm outside). Both were refused.

The rule now lives in one method, `HumanCatchPolicy.corrected_aim`, used by the first plan (`_claim`) and by the re-aim (`reaim_target`). When the uncorrected Fit Landing is within the edge reach and the corrected Landing is beyond it, the Catch aims at the box-edge point nearest the corrected Landing, and the log line says "correction bounded, BUG-208". Every other case is unchanged: a Fit that is itself beyond reach is still refused. No limit or default changed. The learner's rows are still built from the Fit at plan time (`plan_fit_mm`), so recording is unaffected. A counter `correction_bounded` counts the first plans it touched.

## What to expect

Little. The rule would have turned 2 of the 12 refusals of 2026-12-10 into attempts (2 of 92 lobs). For lob 30 the Ball crossed about 60 mm from where the box-edge aim would have been, so that attempt would probably have missed. The value is the invariant: the correction has authority over the aim, never over whether a lob is taken.

One existing assertion changed on purpose: in `test_learned_landing_runs_before_the_drag_k_and_the_edge_aim` a Fit at -140 mm corrected to -200 mm used to be refused and now aims at -150 mm.

The recorded-lob replays (`sim/human_catch_gate.py`, `tools/probes/human_catch_colinear_sweep.py`) use no learned law, so they give no before/after count.

## Verification

Full gate (`flock /tmp/jugglebot-tests.lock ./run_tests.sh --full -q`, run 2026-12-10 on the fix branch): **PASS**, parallel 944 s and serial 79 s, total 1023 s, both phases rc 0. The policy file alone (`pytest tests/motion/test_skills_human_catch_policy.py`, 2026-12-10): 142 passed in 1.70 s, five of them new `test_bug208_*` tests.
