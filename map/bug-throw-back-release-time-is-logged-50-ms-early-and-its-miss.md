---
id: BUG-218
kind: bug
title: Throw back release time is logged 50 ms early and its miss scores phantom tracks
status: complete
created: '2026-12-12'
updated: '2026-12-12T07:08:26Z'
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
- logbook/2026-12-12-sitting-debrief-2.md
- logbook/2026-12-12-exchange-ready-gap-and-release-clock.md
filed_by: claude
---

Sitting 2026-12-12 (IDEA-16): _hx_install maps the release onto ROS time with the tick time from before the blocking install, so the release, record end, miss crossing and OWN_THROW window are about 51 ms early. _hx_miss picks the track with most samples: the seated Ball's PRE track or a static object won 3 of 14 times (580 mm, 1224 mm, NO_TRACK).

## Progress

- 2026-12-12: Fixed 2026-12-12: the release is mapped onto ROS time with both clocks read together (was about 51 ms early), and the miss scores the track declined as the robot's own Ball, else a plausible free flight, not the longest track. Pinned on the three real phantom cases. Unflown.
