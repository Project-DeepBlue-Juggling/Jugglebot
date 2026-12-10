---
id: BUG-205
kind: bug
title: The human Catch result undercounts Catches whose Cup window is NOT LIVE although it holds SEATED samples
status: complete
created: '2026-12-10'
updated: '2026-12-09T23:00:56Z'
owners: []
priority: high
effort: s
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- bug-a-lost-catch-whose-cup-evidence-window-is-not-live-gets-no
- idea-jp-17-three-ball-cascade-with-the-owner-as-the-second-hand
- logbook/2026-12-09-sitting-debrief-2.md
- logbook/2026-12-10-human-catch-undercount.md
filed_by: claude
---

Found by the debrief of the Sitting of 2026-12-09 (sheet 2026-12-09-robot-2, launch 22:35, seven human_catch goals).

## Finding

The human_catch result line undercounts real Catches. 22 Throws read NOT_CONFIRMED; 21 of them because the Cup evidence window was "NOT LIVE" (a gap over 50 ms between valid Cup-sensor samples in the node's history, `MISSED_CATCH_MAX_GAP_S` in executor.py). 16 of those 21 hold 2-41 SEATED samples inside the window by the node's own history, and the bag's Cup-sensor stream is complete there, so the gaps are host-side receive jitter.

By the Cup sensor goal 7 caught 12 of 16, not 7; goals 4-6 were low by 3 each.

Same rule as BUG-183, seen from the Catch side: the gap clause protects a MISSED verdict (an EMPTY reading over a gappy window must not call a miss), but it is also applied to the SEATED side, where one SEATED sample is a safe positive.

## Proposed fix

Proposed fix (no threshold, limit or guard): count a human Catch when the window holds any SEATED sample, whatever `live` says; keep `live` for the MISSED branch and for Feed counting. Tests: a 60 ms gap window with 3 SEATED counts 1; a 60 ms gap window with 0 SEATED still abstains. Balls that rim out and roll into the parked Cup seat after +0.5 s, outside the window, so they stay non-Catches.

Evidence: scratchpad analysis of the debrief, launch.log CATCH-EVIDENCE-ABSTAIN lines (77 in launch 2).

## Progress

- 2026-12-10: Fixed on offline/hc-land-2026-12-10: a SEATED sample in a NOT LIVE window counts as a human Catch; MISSED still needs a live window.
