---
id: BUG-194
kind: bug
title: The bridge Activate ladder timed out on an unparked Hand and its return to Stow stepped all six Legs down at the drives' 12 rev/s limit
status: inbox
created: '2026-12-07'
updated: '2026-12-09T09:34:28Z'
owners: []
priority: high
effort: m
hardware: robot
owner: hands
radius: cross-cutting
diagnosis: confirmed
area: firmware
blocked_by: []
links:
- logbook/2026-12-07-sitting-debrief.md
filed_by: claude
night_skip: frozen-path
night_skip_on: '2026-12-10'
night_skip_note: The five fixes are can-bridge firmware (ladder owns its drives, Hand-only timeout); a day Session builds them, bench first.
---

The can-bridge Activate ladder timed out after 10 s on a Hand that never reached its park band. Its return to Stow then stepped all six Legs down at the drives' 12 rev/s limit (11.8 to 12.4 rev/s over 0.26 s, 2.2 rev to Stow, 4.7 times a normal Stow). The Legs reached the bottom and overshot to -0.12 rev. This needs no bus fault: any Hand outside its park band for 10 s reproduces it.

## Mechanism (2026-12-07 11:34:44)

- ACTIVATE_TO is AXIS_ALL, so the firmware waits for the Hand to reach 0.0 rev within 0.01 rev. The Hand sat at 0.0613 rev for 10 s and its park target never took effect (not delivered or overwritten; undetermined).
- The host watched only the Legs. It declared success at 11:34:35.60, switched the Legs to PASSTHROUGH and armed at 35.83.
- At the 10 s timeout the ladder ran its return to Stow: Hand IDLE, Set_Limits 8 A, Set_Input_Pos 0.0 on six Legs now in PASSTHROUGH. The bag shows iq_setpoint exactly -8.0 A on all six.
- For 8.6 s the firmware sent no stream frame while the host believed it was streaming to an armed Platform. A Catch planned then would not have moved.

## The class

A Leg move whose safety depends on the drive input mode, set by an earlier TRAP_TRAJ mode frame that is never read back, while another owner can change that mode in between. There are nine direct Set_Input_Pos send sites: leg_activate.cpp:226, :328, :775; leg_deactivate.cpp:311, :356; leg_stow_gate.cpp:281; leg_interp.cpp:1804, :2387, :2450. The upward ACTIVATE step (about 2.2 rev) is in the same class. Only the firmware deferred Stow is immune.

## Non-threshold fixes (no number to choose)

1. A ladder owns its drives: refuse SET_CONTROLLER_MODE and limit RPCs on its axes while it runs, refuse or name an arm edge, and uplink ladder state in the reserved HeartbeatT2J flag bits.
2. A Hand that has not parked when the Legs are done is IDLEd and reported, and the Legs end ACTIVATE_OK. A timeout whose only unfinished axis is the Hand must never return the Legs.
3. RETURN and DEACTIVATE check the commanded-mode record and freeze and report if it is not TRAP_TRAJ.
4. Ignored send results are counted and surfaced: command_targets, idle_hand_now, idle_hand_if_targeted.
5. Every ladder abort and RETURN logs at ERROR on the host.

## Owner limits, with numbers

- Per-frame slew bound at one choke point: 0.024 rev per tick (12 rev/s x 2 ms) as the hard backstop, 0.005 rev per tick (2.5 rev/s) for ladder moves.
- A Stow deceleration ramp: 0.31 rev of travel at 10 rev/s2, 0.10 rev at 30 rev/s2.
- Hand park tolerance: 0.01 rev today (0.33 mm); the rough Hand hunts plus or minus 0.015 rev. For example 0.03 rev for the Hand only, or fix 2 makes it moot.

## Record to add

A ladder event uplink (ladder, phase, reason, holding axis, per axis target, position and mode record), ladder-active heartbeat bits, a count of ticks with output enabled but TX suppressed, and a 64-frame TX ring dumped on a Guard latch or ladder abort.

## Mechanical check

The Legs overshot to -0.12 rev past the -0.11 rev Stow window (STOW_WINDOW_MIN) at about 850 mm/s. Check the Legs and their stops before the next armed Sitting.

## Sitting

- setup: bridge-cycled
- why: Firmware change to the Activate ladder: prove it on the bench before the robot is armed.
- do:
  - Bench first: flash the build, Activate with the Hand held 0.05 rev off its park and confirm the Legs end ACTIVATE_OK and nothing steps.
  - Repeat with a SET_CONTROLLER_MODE sent during the ladder and confirm it is refused.
  - On the robot, inspect the Legs and stops for damage, then Activate once and watch the ladder-active edges in the log.
- pass: No Leg moves faster than 3 rev/s in any Activate, Deactivate or Stow, and a Hand outside its band never returns the Legs.
- record: Peak Leg velocity per ladder move, the ladder event line, the Hand park position and the inspection result.
- minutes: 45

## Progress

- 2026-12-09: 2026-12-09 on FW 56: all Activates were clean (1.2-1.3 s, no ladder timeout) with the Hand read before each and 15 s standing clear. The log does not print the Hand position at Activate, so this is no evidence the class is closed.
