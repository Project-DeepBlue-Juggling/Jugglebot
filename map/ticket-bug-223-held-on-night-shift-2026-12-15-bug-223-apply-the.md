---
id: TKT-132
kind: ticket
title: 'BUG-223 held on night-shift/2026-12-15-BUG-223: apply the audit''s 1 fix (exemption tests) and fly it, fly it as is, or drop?'
status: complete
created: '2026-12-15'
updated: '2026-12-14T22:17:45Z'
owners: []
priority: low
effort: xs
hardware: none
owner: decision
radius: local
area: skill-stack
blocked_by: []
links: []
parent: bug-a-splice-inside-a-tilt-slew-computes-a-seam-hand-rate-up-to
type: question
---

BUG-223's fix is held on night-shift/2026-12-15-BUG-223: a tilted Splice seam now takes the Hand rate the joined Knots are smooth against, which offline accepts the 7 Splices main refused HAND_LIMIT_C2 with no seam step; its full suite passed. It is held at (c) because it changes the streamed Hand rate (unflown; its `## Sitting` section is written), and at (b) for one open audit finding.

The open finding: only the all-level exemption is tested; the saturated-seam-Knot and declared-release-step exemptions have no test, so a regression dropping either guard would pass.

Options:

- A. Apply the finding: the night adds the two exemption tests (no product change), re-gates, and the branch then waits only on its Sitting; `/sitting-debrief` merges it on a pass.
- B. Merge as is after the Sitting: the finding stays a known gap.
- C. Drop the branch: the Splices stay refused at the seam (fail-closed, no worse than before).

Recommendation: A. The tests are cheap and guard the paths a later edit is most likely to break.

## Answer

Agreed. Go with Option A
