---
id: BUG-188
kind: bug
title: Human lob aim is a mean 22 mm lower in y than the latest Fit landing
status: inbox
created: '2026-12-06'
updated: '2026-12-06T05:48:04Z'
owners: []
priority: medium
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-06-sitting-debrief-2.md
filed_by: claude
---

The owner saw at the robot that the Platform aims too far negative y for human lobs. The log confirms it in sign and size.

## Measured (Sitting 2026-12-06 robot-2, 35 flown lobs, refused and edge-clipped aims excluded)
- The committed aim sits a mean 22.1 mm (sd 15.0 mm) lower in y than the latest Fit landing, in 32 of 35 lobs. x has no offset (+1.4 mm, sd 19.9).
- Level +23.1 mm, Tilt +21.1 mm, so it is not a Tilt frame conversion. With no re-aim installed (the aim is the first Fit) it is +28.2 mm (sd 6.1).
- It does not correlate with the aim's x or y or with lead. Re-asks arrive at 0.31 to 0.46 s against the 0.49 s minimum and are declined, so they do not fix it.

## Open question
A +y aim bias constant, or a y term in the early-Fit extrapolation, is a model constant: not applied. First check in the bag (`tools/probes/human_catch_replay.py`) that the late Fit is the true crossing at the Cup height, and whether it is the unexplained horizontal acceleration of (124, 44) mm/s^2 measured on 2026-12-04. One thrower only, so a fixed-frame y and an along-heading offset cannot be told apart.

Evidence: `logbook/2026-12-06-sitting-debrief-2.md`.
