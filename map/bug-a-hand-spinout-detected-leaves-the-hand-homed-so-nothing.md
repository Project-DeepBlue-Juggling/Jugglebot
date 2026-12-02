---
id: BUG-173
kind: bug
title: A Hand SPINOUT_DETECTED leaves the Hand homed, so nothing forces a re-home after it strikes the top stop
status: inbox
created: '2026-12-02'
updated: '2026-12-01T23:30:29Z'
owners: []
priority: medium
effort: s
hardware: none
owner: decision
radius: subsystem
diagnosis: confirmed
area: hand
blocked_by: []
links:
- logbook/2026-12-01-sitting-debrief.md
- bug-hand-spinout-at-the-throw-peak-after-a-setpoint-12-6-ms-late
- bug-hand-drive-missing-estimate-at-rest-lost-exactly-five-turns
filed_by: claude
---

At the Sitting of 2026-12-02 the Hand tripped SPINOUT_DETECTED four times, each time after overshooting past its 10.501 rev clip into the top stop (10.52 to 10.80 rev). After the fourth (08:45:59, log `~/.ros/log/2026-12-02-08-43-19-589238-jetson-2111740/launch.log` lines 1723 to 1751) the recovery went FAULT, BOOT, IDLE, ACTIVE with no Homing, and the next Attempt flew. After the other three the operator homed again.

SPINOUT_DETECTED does not clear the Hand's homed flag, so nothing forces the re-home. A Hand that has struck its top stop under a hard brake is the case where the position reference is most in doubt (BUG-57's slip candidate; BUG-125 lost five turns after an impact). BUG-122 (complete) clears the flag for MISSING_ESTIMATE and the E-stop button, not for this.

Proposed: after a Hand SPINOUT_DETECTED the FAULT exit clears the Hand's homed flag, or routes through Homing, as it does for a lost reference. This changes the recovery path, so it wants the owner's yes. No harm showed on 2026-12-02: the Hand parked at -0.01 rev and the next Attempt completed 20/20.
