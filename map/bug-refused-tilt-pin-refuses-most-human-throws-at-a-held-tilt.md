---
id: BUG-176
kind: bug
title: 'REFUSED_TILT_PIN refuses most human Throws at a held Tilt: the seed attitude is 0.06 to 0.09 deg off the receive attitude against a 0.057 deg tolerance'
status: inbox
created: '2026-12-03'
updated: '2026-12-02T21:27:31Z'
owners: []
priority: high
hardware: robot
area: skill-stack
blocked_by: []
links:
- map/feature-a-cup-solver-in-the-tilted-frame-so-a-human-throw-can-be.md
filed_by: claude
---

Sitting of 2026-12-02, launch 3: in three tilted human_catch goals the Catch was refused REFUSED_TILT_PIN (seed attitude off the held receive attitude, unified_cycle.py near line 2583) on 7 of 10, 6 of 6 and 9 of 15 Throws, gap 0.061 to 0.087 deg over a 0.0573 deg (0.001 rad) tolerance. It began before the Leg 0 fault of that launch. This is why the owner saw no attempt to catch in the 8 deg goal (0 of 15). Why the seed gap varies per goal is not known.
