---
title: "Homing after a drive reboot (BUG-209): any Leg drive that reports a reboot or a lost estimate now makes the next Homing run the encoder index search, a failed Homing holds in FAULT with its reason until clear_errors (no automatic retry), and the GUI's one-click recovery releases that hold. Unflown."
type: bugfix
date: 2026-12-11
status: complete
phase: "Sitting follow-up"
related_issues: [BUG-209, BUG-174, BUG-122]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - ros_ws/src/jugglebot/jugglebot/orchestrator_node.py
  - ros_ws/src/jugglebot/jugglebot/ARMING_CONTRACT.md
  - ros_ws/src/jugglebot_interfaces/action/HomeMotors.action
  - ros_ws/gui/js/state-minimap.js
---

# Homing after a drive reboot

## What happened

At the Sitting of 2026-12-11 Leg 0 spun out and the owner recalibrated it from the ODrive GUI. The drive rebooted. From 18:46:19 to 18:47:01 the orchestrator went HOMING, FAULT, BOOT, HOMING about twelve times, every 1.6 s. Each FAULT line read "no robot_state.error[] strings", and `clear_errors` was refused because the robot was in HOMING for all but 100 ms of each cycle. A Home was sent to Leg 0 on every cycle while the owner was working on it (`logbook/2026-12-11-sitting-debrief.md`).

## Discussion

Two defects, and one correction to the first diagnosis.

The bridge node kept its "encoder index search done this session" state across a drive reboot, so Homing skipped the search and asked a Leg with no position estimate to home. The first diagnosis placed the fix where the homed flag is cleared. That would have missed this very case: the robot was already not homed when Leg 0 rebooted, and that path returns early. The invariant is therefore stated on the event, not on the flag: every INITIALIZING or MISSING_ESTIMATE edge on a Leg invalidates the search state, through one helper, before any early return. The state is one bit for the session, not per Leg: the search command runs all six Legs, and a per-Leg bit would add a partial-search path that nothing else has. The Hand is excluded (it has no index search).

A drive reports INITIALIZING while its DC bus is down, so an E-stop button press and release now also leads to an index search before the Home. Keying on a NaN estimate instead would avoid that, but the 18:44:26 power cut is the counterexample: the estimate was kept and the reference was still wrong (about 80 electrical degrees on the next Activate). The owner accepted the extra search on 2026-12-11.

A failed Homing put nothing in `robot_state.error[]`, so FAULT left for BOOT at once and BOOT started Homing again. Three bounds were considered: hold until `clear_errors` (A), N retries then hold (B), A with one retry after a firmware gate rejection (C). C classifies by message text, which this code avoids. B still sends up to N commands to a drive someone may be working on. The owner chose A. The cost is one keypress after a transient rejection that used to heal itself.

The hold applies to any FAULT entered from HOMING, including an E-stop button press during Homing: after release the robot waits for `clear_errors` instead of homing by itself. It is an added condition; a guard latch, an error string or an undervoltage keep every existing rule.

## Fix

- `teensy_bridge_node.py`: one helper invalidates the encoder-search state on every Leg reference-loss edge.
- `HomeMotors.action` gains a result `message`; `orchestrator_node.py` carries the Homing failure reason into the FAULT cause line and holds a FAULT entered from HOMING until FaultHandler takes a `clear_errors`. The line ends "FAULT holds: send clear_errors to try Homing again". Each taken clear allows one more Homing.
- `state-minimap.js`: the FAULT-to-IDLE recovery publishes the orchestrator `clear_errors` after the bridge clear, so one click releases the hold; texts no longer say FAULT exits by itself.
- `ARMING_CONTRACT.md` step 6 and the A2 row name the Homing hold.

Both ROS packages must be built (the action changed).

## Not done

- The first automatic Homing after a drive reboot still starts by itself, about 6 s after the reboot.
- A drive that rebooted while the bridge process was down shows no INITIALIZING edge (the existing BUG-122 gap).
- SPINOUT_DETECTED alone is still not a reference loss (owner decision, on BUG-174).
- The GUI change is pinned by a string test only and has not been clicked through.
- The audit's one finding is left as it is: a `clear_errors` that arrives in the tick after Homing fails is accepted, because the robot is already in FAULT, and buys one Homing. That is the rule working, not a leak; the operator who was pressing the key during the old loop no longer needs to.
- Unflown: the first Homing of the next Sitting and one deliberate E-stop button press exercise it.

## Verification

Scoped, 2026-12-11: the new tests fail with each fix patched out (4 for the search state, 2 for the reason, 9 for the hold). See the commit message for the (date, command, result) triple of the full gate.
