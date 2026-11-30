---
id: TKT-112
kind: ticket
title: 'BUG-150 held on night-shift/2026-11-28-BUG-150: apply the audit''s 2 small fixes and merge, merge as is in your Session, or drop?'
status: complete
created: '2026-11-29'
updated: '2026-11-28T23:47:46Z'
owners: []
priority: medium
effort: xs
hardware: none
owner: decision
radius: local
area: gui
blocked_by: []
links: []
parent: bug-odrive-charts-throw-catch-markers-disappear-for-future-event
type: question
---

BUG-150 is built as you asked in TKT-108. With no IMU capture selected, the ODrive charts now read every Throw and Catch marker of the whole recording, so all markers in the visible window draw. With a capture selected nothing changed, and live mode needed nothing. It was not gated tonight: the audit left two small findings open, and the test lock was busy until after 05:00.

## Open findings

1. The fallback is pinned only by a test that reads the source; the JS harness cannot drive the capture selection, which needs a page. The fix makes that test also check the whole-recording key and says why it reads the source.
2. If the replay source is not set yet when the replay state arrives, the markers would stay empty until you change the selection. The reviewer thinks that order cannot happen but did not trace it. The fix retries on the next replay state.

## Options

1. Apply both: the next night makes the two changes, re-audits, gates and merges on MERGE.
2. Merge as is in your Session, with the GUI open to look at it.
3. Drop the branch.

## What each answer unblocks

1: a merge the next night if the gate says MERGE. 2: your Session merges. 3: the Item reopens without a branch.

Recommendation: 1, then look at a replay once with no capture selected. In replay the ODrive window is anchored to the playhead, so markers past it only show once the x range reaches past the playhead.

## Answer

Agreed. Go with Option 1
