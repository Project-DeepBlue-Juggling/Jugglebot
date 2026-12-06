---
id: BUG-184
kind: bug
title: Emitter step backstop compares frames 2 Knots apart against a one-Knot bound after a skipped tick, freezing the Hand mid-Throw
status: inbox
created: '2026-12-06'
updated: '2026-12-06T05:47:28Z'
owners: []
priority: high
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-06-sitting-debrief-2.md
filed_by: claude
---

The emitter's per-tick step backstop compares the new frame with the last shipped frame against a one-Knot bound, but after a skipped tick the two frames are 2 Knots apart. It then trips on a healthy plan.

## Found
- Rotating Columns Attempt 3, 2026-12-06 15:53:49: the emitter skipped one tick, so it compared frames 50 ms apart against a 25 ms bound (5.780 rev against 5.000 rev) at Ball 1's Throw release, froze the Hand mid-stroke and the Attempt ended LANE_REFUSED.
- Delivery on the wire was on time (bridge loop gap 6.2 ms, frame age at most 14.9 ms), so this is not the Hand step handover that plan stream-delivery-contract.md open question 5 accepted. Option A stands.
- The same backstop tripped on 2026-11-06 (Hand, 5.310 rev) and 2026-12-02 (Leg, 0.354 rev against 0.3).

## Wanted
- In `trajectory_node._emit_once`, scale the Leg and Hand step bounds by the Knots elapsed since the last shipped frame. The 200 rev/s Hand bound and the Leg velocity bounds stay unchanged; only the time base is corrected.
- Owner approved this fix on 2026-12-06. Build it on a held branch for a Sitting check.

Evidence: `logbook/2026-12-06-sitting-debrief-2.md`.
