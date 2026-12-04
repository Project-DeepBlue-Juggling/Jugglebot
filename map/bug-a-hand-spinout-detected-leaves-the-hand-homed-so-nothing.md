---
id: BUG-173
kind: bug
title: A Hand SPINOUT_DETECTED leaves the Hand homed, so nothing forces a re-home after it strikes the top stop
status: complete
created: '2026-12-02'
updated: '2026-12-04T15:48:48Z'
owners: []
priority: medium
effort: s
hardware: robot
owner: none
radius: subsystem
diagnosis: confirmed
area: hand
blocked_by: []
links:
- logbook/2026-12-01-sitting-debrief.md
- bug-hand-spinout-at-the-throw-peak-after-a-setpoint-12-6-ms-late
- bug-hand-drive-missing-estimate-at-rest-lost-exactly-five-turns
- logbook/2026-12-04-hand-spinout-clears-homed.md
- logbook/2026-12-05-reference-loss-per-bit-edge.md
filed_by: claude
---

At the Sitting of 2026-12-02 the Hand tripped SPINOUT_DETECTED four times, each time after overshooting past its 10.501 rev clip into the top stop (10.52 to 10.80 rev). After the fourth (08:45:59, log `~/.ros/log/2026-12-02-08-43-19-589238-jetson-2111740/launch.log` lines 1723 to 1751) the recovery went FAULT, BOOT, IDLE, ACTIVE with no Homing, and the next Attempt flew. After the other three the operator homed again.

SPINOUT_DETECTED does not clear the Hand's homed flag, so nothing forces the re-home. A Hand that has struck its top stop under a hard brake is the case where the position reference is most in doubt (BUG-57's slip candidate; BUG-125 lost five turns after an impact). BUG-122 (complete) clears the flag for MISSING_ESTIMATE and the E-stop button, not for this.

Proposed: after a Hand SPINOUT_DETECTED the FAULT exit clears the Hand's homed flag, or routes through Homing, as it does for a lost reference. This changes the recovery path, so it wants the owner's yes. No harm showed on 2026-12-02: the Hand parked at -0.01 rev and the next Attempt completed 20/20.

## Options (2026-12-03)

`is_homed` is one flag for the robot, so clearing it means a full seven-axis Homing, not a Hand-only one. The clear already exists: `reference_loss.py` turns a rising MISSING_ESTIMATE or INITIALIZING bit into one clear of `is_homed` (BUG-122), and its docstring excludes SPINOUT_DETECTED on purpose, because the 2026-11-20 SPINOUT kept position continuity.

1. Treat a Hand (axis 6) SPINOUT_DETECTED as a reference loss in `reference_loss.py`: the bridge clears `is_homed` and the FAULT exit goes through Homing. Legs unchanged. About s effort, offline-testable.
2. As 1, but only when the Hand was past its 10.501 rev clip at the trip (it struck the top stop). Spares a Homing for a SPINOUT elsewhere, at the cost of trusting the position read at the trip.
3. No code: the Sitting sheet and runbook tell the operator to home again after any Hand SPINOUT_DETECTED, as they did 3 of 4 times on 2026-12-02.
4. Leave it as it is: both observed cases (2026-11-20 and 2026-12-02's fourth) kept the reference.

Recommendation: 1. The cost is one Homing, which the operator chose anyway three times in four, and it closes the case where the reference is most in doubt. The change alters the recovery path, so it needs a Sitting to confirm the FAULT exit homes as expected.

## Fix (2026-12-04)

Built on the owner's TKT-121 answer (option 1): `reference_loss.py` counts a Hand SPINOUT_DETECTED as a reference loss, so the bridge clears `is_homed` and the FAULT exit homes (all seven axes). Legs unchanged. Held for a Sitting: it changes the recovery path. Logbook: `logbook/2026-12-04-hand-spinout-clears-homed.md`.

On the owner's TKT-123 answer (option 1, 2026-12-05) the watch takes its edge per bit, so a MISSING_ESTIMATE rising behind a latched SPINOUT (and a Leg reboot behind a latched MISSING_ESTIMATE) is its own event. Logbook: `logbook/2026-12-05-reference-loss-per-bit-edge.md`.

## Sitting

- setup: level, armed
- why: the branch makes a Hand SPINOUT_DETECTED clear the homed flag, and only flight shows the FAULT exit then goes through Homing.
- do:
  - Launch with the branch checked out; Boot > Home > Level > Activate, and confirm the launch log has no `homed flag cleared` line at start-up unless the previous run ended on a Hand SPINOUT_DETECTED (a sticky one is counted on the first frame, by design).
  - Fly the Sitting's planned Attempts; whenever the Hand trips SPINOUT_DETECTED, recover from FAULT as usual.
- pass: after a Hand SPINOUT_DETECTED the launch log shows one `homed flag cleared: hand reported SPINOUT_DETECTED` line and the FAULT exit goes BOOT then HOMING, not BOOT then IDLE; with no Hand SPINOUT the run is data, not a pass.
- record: each Hand SPINOUT's time, the `homed flag cleared` line, and the state sequence of the FAULT exit that followed.
- minutes: 5
- branch: night-shift/2026-12-04-BUG-173

## Progress

- 2026-12-04: Night Shift 2026-12-04: held on night-shift/2026-12-04-BUG-173: built TKT-121 option 1, suite green; 1 audit finding open (per-bit edge), (c) robot; unblocked by TKT answer and a Sitting
