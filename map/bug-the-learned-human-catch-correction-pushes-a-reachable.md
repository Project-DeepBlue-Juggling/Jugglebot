---
id: BUG-208
kind: bug
title: The learned human Catch correction pushes a reachable Landing out of the settle box, and the lob is refused SETTLE_SITE
status: complete
created: '2026-12-10'
updated: '2026-12-10T10:07:19Z'
owners: []
priority: medium
effort: s
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- map/idea-jp-17-three-ball-cascade-with-the-owner-as-the-second-hand.md
- logbook/2026-12-10-learned-correction-never-refuses.md
filed_by: claude
---

The learned human Catch Landing correction (on by default since 2026-12-10) is added before the settle-box check, so it can move an aim that the edge aim could have reached to one it cannot. Sitting 2026-12-10: the mean correction was (+13, +46) mm over 92 lobs. Lob 30's Fit Landing (-68, 150) was inside the 150 mm box and lob 146's (6, 162) was 12 mm out; corrected they were 39 and 61 mm out and both were refused SETTLE_SITE. Lobs 131 and 196 were 37 mm out before it (edge aim reach 35 mm).

Of the 12 refusals that Sitting, 8 were outside the box by 53 to 196 mm with or without the correction, so this is 2 to 4 lobs of 92. Proposed fix (no limit changes): when the Fit Landing is within the edge aim's reach, bound the corrected aim to that reach as well, so the correction never turns a plannable lob into a refusal. Lob 30 also shows the edge re-aim arriving too late (DECLINED as a later revision). Report: logbook/2026-12-10-sitting-debrief.md.

## Progress

- 2026-12-10: Fixed 2026-12-10: HumanCatchPolicy.corrected_aim bounds the corrected aim to the box edge when the Fit alone was within the edge reach, on the first plan and on re-aims; I-LEARN-3 amended. Unflown; expect about 2 more attempts per 90 lobs.
