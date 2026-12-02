---
id: FEAT-76
kind: feature
title: Stow after a Leg fault runs under a per-Leg current limit, so a Leg with a lost encoder reference cannot drive hard into its end stop
status: in_progress
created: '2026-12-03'
updated: '2026-12-02T22:31:31Z'
owners: []
priority: high
effort: m
hardware: robot
owner: decision
radius: cross-cutting
area: can-bridge
blocked_by: []
links:
- map/bug-leg-0-tripped-spinout-detected-at-its-20-a-current-clamp.md
filed_by: claude
---

Owner ask at the debrief of the Sitting of 2026-12-02. At 22:52 Leg 0 disarmed CURRENT_LIMIT_VIOLATION (34.1 A measured against a 20 A setpoint) after its position estimate froze mid-move.

clear_errors treated its reference as kept, re-engaged it, and the Platform went to Stow. Leg 0's reference had shifted: it stopped at +0.049 rev and the descent ended in SPINOUT_DETECTED at the 20 A clamp.

The owner liked that the Platform could Stow and wants that kept, with the return-to-Stow move limited in current per Leg, as Homing is, so a Leg whose reference is wrong meets its end stop gently.

## Built, held on a branch (2026-12-03)

Branch `offline/feat76-stow-current-limit`: every return to Stow runs each Leg under an 8 A limit (`stow_leg_curr_limit_a`, the owner's number to set), sent with the same ODrive limits frame Homing uses. The 20 A flight limit is put back at every end of the descent and at every Activate. Invariant I-FW-23.

It is firmware, so it needs a flash. It is built on FW 53 without a version bump and must go on after the FW 54 work of another Session, as FW 55. Healthy Stows peaked at 4.4 A over nine descents on 2026-12-02; the static hold is at most 2.6 A.

## Sitting

- setup: level, tilt, armed
- branch: offline/feat76-stow-current-limit
- why: A Stow limit set too low would let the Platform sag, and one that is not put back would starve the next flight; only powered Stows show the margin and the restore.
- do:
  - Only after a Session has rebased the branch, bumped the firmware version, flashed it and confirmed the version on the bridge. Activate, then Stow from the Active pose.
  - Activate, Tilt the Platform to the largest Tilt flown that day with a ball in the Cup, then Stow.
  - Activate and press the Soft E-stop in the GUI while the Platform is still rising, and let it return to Stow.
  - Activate and fly one short fed Columns goal.
- pass: every Stow arrives and ends Idle, no Leg lags its neighbours at arrival, peak Leg current setpoint in every descent is 6 A or less, and the Columns goal shows Leg currents above 8 A with no Guard trip (the debrief reads the currents from the bag).
- record: the clock time of each Stow and anything seen or heard at the Platform during the descents.
- minutes: 15

## Progress

- 2026-12-03: Built 2026-12-03 on offline/feat76-stow-current-limit (I-FW-23, 8 A proposed). Held: needs the 8 A number confirmed by the owner, a rebase onto FW 54, a flash as FW 55 and its Sitting check.
