---
id: FEAT-76
kind: feature
title: Stow after a Leg fault runs under a per-Leg current limit, so a Leg with a lost encoder reference cannot drive hard into its end stop
status: complete
created: '2026-12-03'
updated: '2026-12-06T02:43:22Z'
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
- logbook/2026-12-03-offline-after-the-sitting-of-2026-12-02.md
- logbook/2026-12-06-sitting-debrief.md
filed_by: claude
---

Owner ask at the debrief of the Sitting of 2026-12-02. At 22:52 Leg 0 disarmed CURRENT_LIMIT_VIOLATION (34.1 A measured against a 20 A setpoint) after its position estimate froze mid-move.

clear_errors treated its reference as kept, re-engaged it, and the Platform went to Stow. Leg 0's reference had shifted: it stopped at +0.049 rev and the descent ended in SPINOUT_DETECTED at the 20 A clamp.

The owner liked that the Platform could Stow and wants that kept, with the return-to-Stow move limited in current per Leg, as Homing is, so a Leg whose reference is wrong meets its end stop gently.

## Built, ships as FW 55 (2026-12-03)

Branch `offline/feat76-fw55`: every return to Stow runs each Leg under an 8 A limit (`stow_leg_curr_limit_a`, 8 A confirmed by the owner 2026-12-03), sent with the same ODrive limits frame Homing uses. The 20 A flight limit is put back at every end of the descent and at every Activate. Invariant I-FW-23.

It is firmware, so it needs a flash: can-bridge FW 55 (54 is left by name to the unlanded stream-delivery firmware). Healthy Stows peaked at 4.4 A over nine descents on 2026-12-02; the static hold is at most 2.6 A.

## Sitting

- setup: level, tilt, armed
- why: A Stow limit set too low would let the Platform sag, and one that is not put back would starve the next flight; only powered Stows show the margin and the restore.
- do:
  - The launch log must show the bridge at FW 55. Activate, then Stow from the Active pose.
  - Activate, Tilt the Platform to the largest Tilt flown that day with a ball in the Cup, then Stow.
  - Activate and press the Soft E-stop in the GUI while the Platform is still rising, and let it return to Stow.
  - Activate and fly one short fed Columns goal.
- pass: every Stow arrives and ends Idle, no Leg lags its neighbours at arrival, peak Leg current setpoint in every descent is 6 A or less, and the Columns goal shows Leg currents above 8 A with no Guard trip (the debrief reads the currents from the bag).
- record: the clock time of each Stow and anything seen or heard at the Platform during the descents.
- minutes: 15

## Sitting result (2026-12-06 13:40)

- verdict: pass
- notes (split into bullets):
  - (sheet 2026-12-06-robot, step 13) [derived: Owner flipped inconclusive to pass 2026-12-06: the limit and its restore are shown on 4 powered Stows; the Tilt and Soft E-stop Stows are accepted as unflown. bag /robot_state: 4 Stows ended Idle, peak Leg current setpoint 3.5 A (bar 6 A); Columns Leg currents to 14.9 A, no Guard trip.
  - Not judged: Leg 1 arrived last in all four (0.3 s behind, 0.7 s at stand-down) and the criterion gives no bar; the Tilt Stow and Soft E-stop Stows were not flown]

## Progress

- 2026-12-03: Built 2026-12-03 on offline/feat76-stow-current-limit (I-FW-23, 8 A proposed). Held: needs the 8 A number confirmed by the owner, a rebase onto FW 54, a flash as FW 55 and its Sitting check.
- 2026-12-03: The owner confirmed 8 A and authorised the flash. Prepared as can-bridge FW 55 on offline/feat76-fw55 (54 is left to the unlanded stream-delivery firmware); the Sitting check waits on the flash and a launch log showing the bridge at FW 55.
- 2026-12-03: Audit 2026-12-03: nothing blocks the flash. Follow-ups: reject a host limit push during a descent, count failed lowerings, native tests for the deferred stow and the RETURN exits, a bench-Leg deferred stow (its stop is a velocity step).
- 2026-12-03: Flashed 2026-12-03 12:38 as can-bridge FW 55 (main 5fec16a1). Receipt: the BridgeIdentity frame read fw_version=53 before and fw_version=55, protocol_version=14 after. Full gate green on the FW 55 tree. Waits on its Sitting check; no FW 55 Stow has been flown.
- 2026-12-04: Sheet 2026-12-04-robot leaves out this Item's Soft E-stop step: the GUI has no control that raises a Soft E-stop (the Guard raises it), so the step cannot be done as written. The owner is asked which operator action should stand for it.
- 2026-12-06: Passed at the Sitting of 2026-12-06 (owner ruling): 4 Stows ended Idle, peak Leg current setpoint 3.5 A (bar 6 A), Columns Leg currents to 14.9 A with no Guard trip. Leg 1 arrived last each time (0.3 s, 0.7 s at stand-down). The Tilt Stow and Soft E-stop Stows are accepted as unflown.
