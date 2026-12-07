---
id: BUG-194
kind: bug
title: The bridge Activate ladder timed out on an unparked Hand and its return to Stow stepped all six Legs down at the drives' 12 rev/s limit
status: in_progress
created: '2026-12-07'
updated: '2026-12-07T11:04:52Z'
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
- why: FW 57 changes how every Leg ladder moves (a bridge-generated lane, no far one-shot target); it is built and gated but never flashed, so prove it bench first, then robot unarmed, and only then armed.
- do:
  - Launch down. Drive power off. This board serves both the bench and the robot, and main's host (FW 56 / protocol 15) will refuse FW 57, so the flash and the branch checkout go together, and so does the way back (flash FW 56 from main, check out main, rebuild).
  - In ros_ws/src/jugglebot/Teensy_code_canbridge flash with the bare command pio run -e teensy41 -t upload, power-cycle the bridge after, check out offline/fw57-ladder-lane and colcon build jugglebot_interfaces and jugglebot. Launch; the log must read BRIDGE_FW_CHECK OK can-bridge v57.
  - Bench Leg (Hand not fitted or IDLE): home the Leg, then Activate and Deactivate three times each. Read peak abs velocity and the ladder bits from the bag; read leg_slew_clamps from the console. A Soft E-stop is not part of this step.
  - Bench Leg, mode independence: set the Leg to PASSTHROUGH by RPC and Activate; Deactivate; set it to TRAP_TRAJ by RPC and Activate. The two profiles must match.
  - Bench Leg, ownership: during an Activate send SET_CONTROLLER_MODE (the host must name the ladder refusal) and send an arm (set_setpoint_output true; refused, MPC_ACTIVE stays 0).
  - Bench Leg, forced RETURN: a Soft E-stop mid-rise with the bench exemption off for this check (or let the ladder time out); watch the smooth reversal at 2.5 rev/s to Stow and the LADDER_EVENT line at ERROR.
  - Bench Hand (get the top stop first: the bench stroke is shorter than production): Activate with the Hand held 0.05 rev off park, then 0.02 rev off park. A stuck Hand must end Legs ACTIVATE_OK and Hand Idle with the HAND_PARK_TIMEOUT event; the arm must then be refused until a clean Activate.
  - Robot, unarmed and only if every bench check passed: inspect the Legs and their stops for damage (the 2026-12-07 overshoot reached -0.12 rev), then Homing of every axis, one Activate and one Stow from the GUI, console open.
  - Robot, armed, last: arm after Activate; fly one short Pattern run.
- pass: Bench Leg, each of the 3 Activates and 3 Deactivates, in the bag: peak abs Leg velocity 2.6 rev/s or less, acceleration and brake edges visible at about 30 rev/s^2, and the launch log has no line containing the words slew clamp and leg_slew_clamps reads 0 on /link_status. The PASSTHROUGH and the TRAP_TRAJ pre-set Activates have peak velocity within 0.1 rev/s of each other.
  - The SET_CONTROLLER_MODE during the ladder is logged as RPC refused by a firmware ladder naming the ladder, the arm during the ladder leaves MPC_ACTIVE at 0 with arm_refused_ladder up by 1. Forced RETURN: no Leg frame step above 0.005 rev, Legs end at Stow within 0.01 rev, one ERROR line starting firmware ladder.
  - Hand 0.05 rev off: one ERROR line containing HAND_PARK_TIMEOUT and axis 6 (Hand), the Legs ACTIVATE_OK with no Leg motion after their arrival, the Hand Idle, the next arm refused with the words the last Activate ended abnormally; 0.02 rev off: Activate OK and the arm allowed.
  - Robot unarmed, per Leg from the bag: peak abs velocity 3 rev/s or less in Activate and in Stow, leg_slew_clamps 0, stream_suppressed_ticks 0, no ERROR line from the ladder, no overshoot below -0.11 rev. Armed Pattern run: leg_slew_clamps 0 and stream_suppressed_ticks 0 at the end.
- record: Peak abs velocity per Leg per ladder move; the ladder event lines; the Hand park position and the Hand-outside-band outcome; leg_slew_clamps, stream_suppressed_ticks, ladder_tx_fail, txq_jb_overwrites, arm_refused_ladder at the end of each step; the inspection result; the Leg and Hand IDs and the rig.
- minutes: 90
- branch: offline/fw57-ladder-lane

## Progress

- 2026-12-07: FW 57 built on offline/fw57-ladder-lane (U1-U8), gated in pieces, NOT flashed, NOT flown. Lane, choke, ladder ownership, Hand 0.03 rev. Bench first; Sitting section rewritten. Logbook: 2026-12-07-fw57-ladder-lane.
