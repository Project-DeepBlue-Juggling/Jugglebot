---
title: "Cup-frame ball track probe: the failed human Catches of 2026-12-09 are rim strikes, not bounce-outs (13-16 of 21; one ambiguous in-then-out); the frame is good to about 15-20 mm"
type: investigation
date: 2026-12-10
status: complete
phase: "Offline analysis"
related_plan: human-partner-juggling.md
related_issues: [IDEA-34, BUG-205]
files_changed:
  - tools/probes/cup_frame_ball_track.py
  - tests/sim/test_cup_frame_ball_track.py
  - tools/probes/README.md
  - logbook/2026-12-10-cup-frame-ball-track-probe.md
  - logbook/INDEX.md
---

# Cup-frame ball track probe

## What and why

`tools/probes/cup_frame_ball_track.py` answers whether a failed human Catch entered the Cup and came back out (a bounce-out) or struck the rim from outside. That is the premise of IDEA-34: a Cup colinear with the arrival, to cut bounce-outs.

**How it works.**
- It chains one Ball's unlabelled Mocap markers at the full 300 Hz rate, by ballistic gating in the Platform frame.
- It times samples with the Mocap message stamp; the bag's log time is bursty and unusable.
- It expresses the Ball in the Cup frame, with the Cup riding the Hand at 32.567 mm/rev and a 20 ms lag on Hand telemetry.
- It classifies each failure as IN_THEN_OUT, IN_STAYED, RIM_STRIKE or CLEAN_MISS.

The outputs go to `temp/probes/cup_frame_ball_track/`.

## Result, launch 2 of 2026-12-09 (22:35)

| Class | Failed Throws (of 21) |
|---|---|
| RIM_STRIKE | 13-16 |
| IN_STAYED (a late roll-in after the Hand parks) | 3-5 |
| IN_THEN_OUT | 1 |
| CLEAN_MISS | 1-2 |

Every failure reaches the Cup's seat level 54-87 mm from its axis (median about 62), so it arrives over the rim. The one IN_THEN_OUT is 70 mm out at the seat level. That reads as rim contact followed by a drop, and it flips class with the seat offset. **No failure demonstrably enters the Cup and leaves**, so bounce-outs are not the failure class: aim error is.

## Discussion: limits

- **Frame validation is only partial.** Settled caught Balls rest at one Cup-frame point to about 2 mm. But the seat offset fitted from resting caught Balls swings 22 mm between selections, because caught Balls roll in the Cup before they settle. That puts lateral uncertainty at about 15-20 mm.
- **Validation counts.** All 32 resting Balls passed at 72%, against an 80% bar. The 5 settled ones passed at 80%. The 2026-12-06 bag failed at 67%, so its classes are not used.
- **Rim radius.** The 35 mm rim radius is the sim's capture radius, not a measurement; `--rim-r` sets it.
- **Resolution.** Per-frame travel is about 20 mm at 5.9 m/s, so a single rim contact is not resolvable per Throw. The population result, a ring of arrivals 54-87 mm out, is robust to the offset choice.
- **Config seat offset.** The configured seat offset (8, 23, -25) did not match where caught Balls rest, about (-8, -30, -20) from it. Worth a check if the sim's Cup seat is used for analysis.

## Verification

- 2026-12-10: `pytest tests/sim/test_cup_frame_ball_track.py tests/sim/test_docs_links.py tests/sim/test_no_legacy_item_ids.py -q` gave 35 passed.
- The readers after the rebase are cited in the commit message.
