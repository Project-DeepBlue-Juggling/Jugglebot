---
id: BUG-183
kind: bug
title: A lost Catch whose Cup evidence window is not live gets no verdict, and the next Throw from the empty Cup ends ABORTED_NO_RELEASE
status: in_progress
created: '2026-12-06'
updated: '2026-12-10T07:43:21Z'
owners: []
priority: medium
effort: s
hardware: none
owner: none
radius: local
diagnosis: hypothesis
area: skill-stack
blocked_by: []
links:
- map/bug-aborted-no-release-three-goals-ended-because-the-throw-never.md
- logbook/2026-12-06-sitting-debrief.md
- logbook/2026-12-06-sitting-debrief-2.md
filed_by: claude
night_skip: owner-session
night_skip_on: '2026-12-10'
night_skip_note: Attempt 11 of 2026-12-09 is this bug exactly; a new end code waits on the tracker's launch event reaching the executor.
---

Sitting 2026-12-06, fed Columns Attempts 8 and 12 (launch.log lines 5958 and 8311). The Catch before each lost its ball, but the Cup evidence window read NOT LIVE (49 and 43 valid samples, 0 SEATED, max gap 54 and 38 ms), so no miss was declared. The Schedule then threw from an empty Cup and the Attempt ended ABORTED_NO_RELEASE.

BUG-33 relabels such an end only when the Cup read EMPTY; an abstaining window escapes it. 194 windows read NOT LIVE in this launch. In Attempt 12 a marker dwelt under the Hand for 307 ms.

## Progress

- 2026-12-06: Sitting of 2026-12-06: in both ABORTED_NO_RELEASE ends (Throws 38 and 28) the Ball did leave the Hand, wild at 350 and 221 mm, and was refused by the tracker identity bound (200 mm); Item text needs revisiting after a bag check of the Cup read
- 2026-12-07: Wording fix on the held branch offline/fixes-2026-12-06-int (see BUG-187). Study recommends keeping end code ABORTED_NO_RELEASE: text only; a new code waits for the tracker's confirmed-launch event to reach the executor.
- 2026-12-09: both ABORTED_NO_RELEASE ends follow a missed Throw and abstained Cup windows. Attempt 11 is this bug exactly (windows NOT LIVE, then a Throw from the empty Cup). Attempt 14 is a variant: windows read SEATED, then the ball rolled out before the Stop Throw. The release in the bag is unread.
- 2026-12-10: Sitting 2026-12-10: seen again. The columns try (74 of 75) lost Ball 1 on a Throw that landed (+62, -17) mm, got no verdict, and the next Ball 1 Throw was released from an empty Cup (ball_held False 392.15 to 392.96 s); the Attempt only ended one flight later.
