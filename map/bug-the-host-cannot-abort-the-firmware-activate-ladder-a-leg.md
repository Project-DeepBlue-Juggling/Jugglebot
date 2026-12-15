---
id: BUG-213
kind: bug
title: 'The host cannot abort the firmware Activate ladder: a Leg with a wrong commutation reference sits at its current cap until the 10 s timeout'
status: in_progress
created: '2026-12-12'
updated: '2026-12-15T16:22:26Z'
owners: []
priority: medium
effort: m
hardware: robot
owner: hands
radius: subsystem
diagnosis: confirmed
area: can-bridge
blocked_by: []
links:
- logbook/2026-12-12-activate-current-check.md
- logbook/2026-12-15-fw58-activate-current-check-and-reboot.md
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-16'
night_skip_note: Option B built as FW 58, on main and flashed 2026-12-15; its Sitting section (one watched six-Leg Activate, read the activate-iq line) is ready.
---

The host cannot abort the firmware Activate ladder. A Leg with a wrong commutation reference therefore sits at its current cap until the ladder's own 10 s timeout, even though the host's current check (BUG-174) names the fault after about 2.1 s.

## Findings

- Only the firmware can end a running ladder: on a Soft E-stop, a bus-health refusal, or its timeout `A_TIMEOUT_US` (10 s, `leg_activate.cpp`).
- The host has no lever: DEACTIVATE and HOME are refused while an Activate runs, and no RPC raises a Soft E-stop.
- On 2026-12-11 Leg 0 drew 20 A for 9.8 s before the ladder timed out.

## Wanted

- An `ACTIVATE_ABORT` command in the can-bridge firmware that ends the ladder and runs the existing return to Stow. The host check would send it at its 2.0 s trip, cutting the time at the clamp from about 10 s to about 2 s.
- It needs a flash and a bench proof first, so it is an owner decision (the firmware is the safety authority on the Leg path).

## Options (2026-12-15)

- A. `ACTIVATE_ABORT` as wanted above: the host's current check sends it at its 2.0 s trip and the firmware runs its existing return to Stow. Effort s in firmware plus the host call.
- B. The firmware runs the current check itself inside the ladder (a Leg above 3x the median of the others and above 8 A for 2.0 s ends the ladder by name), with no host round trip. Effort s to m; the thresholds move into firmware.
- C. A host RPC that raises the Soft E-stop, which already ends a running ladder. Effort s; broader than this case (a host Soft E-stop is a new lever on every state).
- D. Leave it: 10 s at the 20 A cap is what the drive already survives. No build.

Recommendation: B. The firmware is the safety authority on the Leg path, and the host check was blind at the Sitting of 2026-12-12 (it could not read all six Legs), so an abort that waits on the host inherits that blindness. A is the smaller build if you want the host to stay the detector.

## Decision (2026-12-15)

Option B, built as can-bridge FW 58 (logbook `2026-12-15-fw58-activate-current-check-and-reboot`; on `main` and flashed to the robot can-bridge board 2026-12-15).

- The firmware is the Leg path's safety authority and receives every Leg's Iq about every 9 ms. The host saw Leg current only in the roughly 1 Hz Diagnostic frame, which is why the host check was blind on 2026-12-12.
- Enforced from the first flash: report-only would leave the Leg at the cap for 10 s.
- The rule: a Leg above 3 times the median of the other five and above 8 A, for 2.0 s, in a six-Leg Activate rise only. Measured Iq; a reading older than 50 ms counts as unknown. No firmware at-rest window (the host check keeps it).
- Margin: healthy rises measured at most 5.6 A for about 1.1 s, from Diagnostic-rate data. The raw 9 ms peaks of every checked rise are printed on the USB console as `[activate-iq]` to confirm it.
- Accepted consequence: the bench Leg rig cannot trip a six-Leg rule, so the proof is the native tests plus one watched robot Activate.

## Sitting

- setup: level, armed
- why: FW 58 enforces the Leg current check inside the Activate ladder; a normal Activate measures the raw per-Leg peaks that confirm the 8 A floor has margin.
- do:
  - Capture the can-bridge USB console to a file, then run a normal six-Leg Activate and watch the Platform rise.
  - Read the `[activate-iq]` line for that rise.
- pass: the Activate completes, no `LEG_CURRENT_IMBALANCE` is raised, and every Leg's raw peak in the `[activate-iq]` line is below 8 A. A real trip is not provoked on hardware (it needs a deliberately wrong commutation reference) and is covered by the native tests.
- record: the six per-Leg peaks (they are the margin measurement), `max_run_s`, and whether the line ends ARRIVED.
- minutes: 15

## Progress

- 2026-12-15: Owner chose option B; built as can-bridge FW 58 now on main and flashed 2026-12-15; the check has not yet seen an Activate and awaits its Sitting (detail above)
