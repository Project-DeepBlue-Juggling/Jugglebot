---
id: FEAT-86
kind: feature
title: 'Fixture clearance check at plan time: refuse or log a Catch whose Ball passes within a clearance of the Platform pillar'
status: inbox
created: '2026-12-14'
updated: '2026-12-14T09:49:01Z'
owners: []
priority: low
effort: l
hardware: none
owner: decision
radius: subsystem
area: skill-stack
blocked_by: []
links: []
filed_by: claude
night_skip: waiting-trigger
night_skip_on: '2026-12-15'
night_skip_note: Waits on BUG-229's Sitting measuring the pillar. The clearance and refuse-or-log choice are asked once the geometry exists.
---

Owner ask, 2026-12-14, after a Platform pillar struck Balls in turned Columns (see the Bug filed the same day): look at a collision-avoidance check in the path planning. Preliminary look only; filed for later.

Smallest useful shape: a plan-time clearance test of the Ball's predicted descent line (and the released Ball's ascent) against a few capsules fixed in the Platform frame, sampled along the Segment's pose trajectory, enforced in the existing Catch feasibility gate.

Start log-only; no re-timing on the first pass. Estimated size: about 5 files, one new invariant, 6 to 10 tests. It needs the pillar's measured geometry and the Cup height against stroke. The clearance, refuse against log, and any settle time are owner decisions.

Cheaper options that need no collision model: finish the Site-to-Site transit earlier before a Catch (a minimum settle time, or Dwell 0.27 to 0.22 s); choose Sites and turned angles so no Catch approaches from -y; change the pillar in hardware; give the pillar a collision geom in the sim so the gate sees a strike.
