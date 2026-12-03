---
title: "FEAT-76: every return to Stow runs each Leg under an 8 A current limit (I-FW-23), restored on every exit; ships as can-bridge FW 55"
type: feature
date: 2026-12-03
status: in-progress
phase: "FEAT-76"
subsystem: [can-bridge, safety]
related_plan: null
related_issues: [FEAT-76, BUG-174]
files_changed:
  - config/hardware_config.yaml
  - ros_ws/src/jugglebot/Teensy_code_canbridge/leg_stow_gate.h
  - ros_ws/src/jugglebot/Teensy_code_canbridge/leg_stow_gate.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/leg_deactivate.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/leg_activate.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/fault_machine.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/rpc.cpp
  - ros_ws/src/jugglebot/Teensy_code_canbridge/canbridge_config.h
  - ros_ws/src/jugglebot/Teensy_code_canbridge/can_buses.h
  - teensy_link/rpc_args.py
  - tests/firmware/native/coldstart_hal.h
  - tests/firmware/native/coldstart_hal.cpp
  - tests/firmware/test_bridge_fw_version_xref.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tests/firmware/native/test_leg_deactivate.cpp
  - tests/firmware/native/test_leg_activate.cpp
  - tests/firmware/test_stow_current_limit.py
---

# FEAT-76: the return-to-Stow current limit

**What.** Owner ask, 2026-12-03: keep the Stow that followed the Leg 0 fault of 2026-12-02 22:52, but limit
the current each Leg can use on the way down, as Homing does, so a Leg whose encoder reference has shifted
meets its end stop gently. On that night Leg 0's reference had shifted, it met its stop at +0.049 rev and
pushed at the 20 A clamp until SPINOUT_DETECTED. New invariant **I-FW-23** (`motion/skills/INVARIANTS.md`):
every Stow descent (DEACTIVATE's COMMAND, ACTIVATE's RETURN, the deferred stow at reconnect) puts an ODrive
Set_Limits frame with `JBOp::STOW_LEG_CURR_LIMIT_A` (new key `jugglebot_operational.stow_leg_curr_limit_a`,
**8 A, an owner decision**) on each Leg just before its first Stow target, and the flight limit
(`axis_shipped_curr_limit`: the live override, else 20 A) goes back on at every end that can transmit. The
helpers live in `leg_stow_gate.cpp`, beside the descent monitor that already owns every end of a descent.

**Not changed:** when a Stow happens, which Legs a recovery re-engages (the owner declined that change
2026-12-02), the Hand, the drive's own trips. No wire change: Set_Limits is the frame Homing already sends.
The Stow limit ships in FW 55 (FW_VERSION 55, `EXPECTED_BRIDGE_FW_VERSION` 55, PROTOCOL stays 14); the owner confirmed the 8 A value on 2026-12-03 (see Sequencing).

## Discussion

**Every Stow, not only after a fault.** The only signal that a fault came first is the one that failed:
on 2026-12-02 the software judged Leg 0's reference kept (`leg_reference.py` KEEPS_REFERENCE) and it was not.
A limit applied only "after a fault" would therefore have been off in the one case it was built for, and it
would run so rarely that a limit too low for a healthy Stow would first show itself on a real fault. Applied
to every Stow, every Sitting's routine Stows rehearse it.

**The number.** Measured (the 2026-12-02 bags, nine Stows, two from tilted poses; |Iq setpoint|, any Leg,
from 1 s before to 2 s after the descent): static holds 0.2-2.6 A, the descent itself 1-3.7 A, the
largest value 4.4 A. Physics: the descent's deceleration is 30 rev/s^2 x 0.0704 m/rev = 2.1 m/s^2, 0.21 g
over the static hold for the last 0.08 s; a 4 deg Tilt puts at most 0.29 of the load on one Leg against
0.17 level (x1.7); a Ball in the Cup adds a few per cent. Stacking all of these on the largest hold gives
about 6 A. A Stow cannot drop the Platform unless the limit is below the static hold (at most 2.6 A seen);
below about 6 A the deceleration could saturate briefly (a late, softer arrival, not a drop). 8 A is
Homing's wire limit (5 A detect + 3 A headroom), so the stops see no more force than they already take at
every Homing: about 41 N string tension (Kt 0.057 Nm/A, spool 11.2 mm) against about 102 N at 20 A.
`tests/firmware/test_stow_current_limit.py` refuses a value below 6 A or at the flight limit.

**What happens at the stop with a shifted reference.** A healthy Stow ends 0.1 rev above the stop (Homing's
stop is -0.1 rev), so the limit never binds there. A Leg whose reference reads high by more than 0.1 rev
meets the stop during the deceleration (about 1.7 rev/s at a 0.15 rev shift): the impact is the same
(kinetic), then it pushes at 8 A, not 20 A. It never enters the arrival band, so the descent ends at its
10 s timeout: the Platform is not at Stow, every Leg is frozen at its position (HELD) and the flight limit
is restored after the freeze frame, so the Leg's push ends with its error. If the commutation itself is
wrong (the 2026-12-02 signature: motion against its own torque), the wrong-frame torque is 2.5x smaller;
the drive's SPINOUT check may then not fire, and the timeout's freeze ends the episode instead.

**Restore order and the exits.** Freeze or IDLE first, then the restore: the freeze frame (Set_Input_Pos, CAN
ID 0x0C) and the IDLE frame (Set_Requested_State, 0x07) outrank Set_Limits (0x0F) on the bus, so they reach the
drive first and a Leg's authority rises only once it is re-targeted to a stopping point. The same rule means the
lowering may land up to one frame time (about 0.13 ms) after the Stow target. The freeze after a
dropped Leg runs at the flight limit on purpose: that hold has flown twice at 20 A, five Legs carry more
than one sixth each, and an 8 A hold of that case has never been tested. A dead bus gets no frame
(I-FW-13); the lowered bit stays, the deferred stow lowers again and restores at its end, and ACTIVATE's
SETUP now sends every Leg the flight limit whatever the bit says, which also covers a bridge reboot
mid-descent (the bit lost with the ODrive still at 8 A). A power cycle restores the drive's saved 20 A.
A SET_VEL_CURR_LIMITS RPC during a descent sends min(request, 8 A) and caches the request for the restore.

**Ruled out.** Lowering in SETUP (the pre-descent aborts hold the posed Platform; they keep flight
authority). A host-side limit push from `teensy_bridge_node` (the deferred stow and the RETURN have no host
in the loop, and a second writer of the limit is a race). Reusing `Homing::LEG_CURRENT_LIMIT_A + HEADROOM`
directly (the two numbers would then move together by accident; they are equal today by choice). A per-Leg
position-error trip at the stop (the ODrive has none in TRAP_TRAJ; the timeout already ends the push).

## Sequencing

FW 54 is the name of another, unlanded body of work (`offline/stall-fw54-int`: stream-delivery contract, PROTOCOL 15,
I-FW-20..22, awaiting bench validation). The number 54 is left to it by name; this change ships first as **FW 55**,
PROTOCOL unchanged (14), I-FW-23. The owner confirmed 8 A and authorised the flash on 2026-12-03. When the FW 54 branch
lands it rebases onto this: expect textual conflicts in `canbridge_config.h` (the version and its history line),
`rpc_args.py` (the expected version), the INVARIANTS.md rows and `logbook/INDEX.md` (regenerate).

Update, 2026-12-03 (later): the stall work was merged over this image and renumbered **FW 56 / PROTOCOL 15** on `offline/stall-fw56-int` (held, not flashed); "FW 54" above is that work under its former name, and 54 is skipped.

## Verification

- 2026-12-03, native drivers built and run directly from `tests/firmware/native/build.py`'s object and link lists
  (`test_leg_deactivate`, `test_leg_activate`, `test_fault_machine`, `test_rpc_dispatch`, `test_leg_stow_gate`,
  `test_leg_homing`): all pass (deactivate 1002/1002 assertions, activate 1094/1094, fault machine 931/931,
  rpc 587/587, stow gate 684/684, homing 163/163). Before the test HAL's `cs_record_limits` switch the new frames
  failed 62 deactivate and 9 activate assertions in the pre-FEAT-76 cases: the limit frames really are on the wire.
- 2026-12-03, `flock /tmp/jugglebot-tests.lock python -m pytest tests/firmware/test_native_firmware.py
  tests/firmware/test_stow_current_limit.py tests/firmware/test_deactivate_xref.py tests/firmware/test_stow_gate_xref.py
  tests/firmware/test_leg_deenergise_lint.py tests/firmware/test_config_drift.py tests/ros/test_config_identity.py
  tests/sim/test_logbook_index.py tests/sim/test_logbook_front_matter.py tests/sim/test_docs_links.py
  tests/sim/test_no_legacy_item_ids.py -q -p no:cacheprovider`: **127 passed in 429.06 s**.
- 2026-12-03, FW 55 bump (commit 24a6f8db): `pytest tests/firmware tests/teensy_link` + scoped ros/sim/mapkit set,
  `-n 4 --dist loadfile -m "not nightly"`: 2018 passed, 4 skipped; `pio run -e teensy41` SUCCESS (compile only).
- Audit fix (2026-12-03): the lowering sends min(shipped limit, Stow limit), never a raise; new native case
  "I-FW-23: the lowering never raises a Leg whose shipped limit is already below the Stow limit".
- Full gate, 2026-12-03, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full` on the FW 55 tree with the audit fixes: parallel 12516 passed, 54 skipped, 1 xfailed; serial 18 passed.
- Not flashed, not flown.

## Known limits (audit 2026-12-03)

1. A host limit push (SET_VEL_CURR_LIMITS) that lands in the same sub-millisecond window as a descent's restore can
   leave a Leg at 8 A until the next Activate, or at 20 A through the descent. The Activate backstop covers every
   rise; rejecting that RPC during a descent is the follow-up.
2. Neither the lowering nor the restore is read back, and a lowering that fails to send is silent: that descent
   runs at 20 A as before FW 55.
3. The deferred stow (after a CAN-bus loss) ends with a velocity step, not the 30 rev/s^2 ramp the 6 A budget was
   derived for. Estimated overshoot is under 0.015 rev at 8 A, unmeasured; a bench-Leg deferred stow is the check.
4. "The post-drop hold runs at the flight limit" holds from the tick the drop is detected; for up to about
   100-200 ms before that the other Legs are at 8 A.
5. Exits with no native test yet: the deferred stow's lowering and both `end_stow` restores, RETURN's dropped,
   timed-out and bus-down exits, a failed restore and a failed lowering, ACTIVATE SETUP aborting on a failed
   flight-limit send, and the RPC clamp's wire value.

