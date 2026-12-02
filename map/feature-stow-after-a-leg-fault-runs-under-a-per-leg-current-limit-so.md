---
id: FEAT-76
kind: feature
title: Stow after a Leg fault runs under a per-Leg current limit, so a Leg with a lost encoder reference cannot drive hard into its end stop
status: inbox
created: '2026-12-03'
updated: '2026-12-02T21:27:50Z'
owners: []
priority: high
hardware: robot
area: can-bridge
blocked_by: []
links:
- map/bug-leg-0-tripped-spinout-detected-at-its-20-a-current-clamp.md
filed_by: claude
---

Owner ask at the debrief of the Sitting of 2026-12-02. At 22:52 Leg 0 disarmed CURRENT_LIMIT_VIOLATION (34.1 A measured against a 20 A setpoint) after its position estimate froze mid-move.

clear_errors treated its reference as kept, re-engaged it, and the Platform went to Stow. Leg 0's reference had shifted: it stopped at +0.049 rev and the descent ended in SPINOUT_DETECTED at the 20 A clamp.

The owner liked that the Platform could Stow and wants that kept, with the return-to-Stow move limited in current per Leg, as Homing is, so a Leg whose reference is wrong meets its end stop gently.
