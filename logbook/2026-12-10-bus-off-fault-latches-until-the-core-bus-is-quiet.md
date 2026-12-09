---
title: "A BUS_OFF Fault latches until the core bus has read quiet for 5 s (BUG-195, TKT-124 Option A)"
type: bugfix
date: 2026-12-10
status: complete
phase: "Fault handling"
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/state_machine.py
  - ros_ws/src/jugglebot/jugglebot/orchestrator_node.py
  - tests/ros/test_state_machine.py
  - tests/ros/test_orchestrator_node.py
  - logbook/2026-12-10-bus-off-fault-latches-until-the-core-bus-is-quiet.md
  - logbook/INDEX.md
---

# A BUS_OFF Fault latches until the core bus has read quiet for 5 s

**What.** One 100 ms /robot_state sample of BUS_OFF on the core bus (CAN3) forces ACTIVE to FAULT and a Stow, but the BUS_OFF
self-recovers in about 1.4 ms, so the Fault cleared itself on the next sample and the operator re-armed onto the same storm
(three times on 2026-12-07). Owner decision TKT-124: "Option A with a 5 second window".
- `state_machine.py`: `CoreBusQuiet` (on `ctx.core_bus_quiet`) times the quiet run from the /link_status samples; a sample is
  not quiet unless `bus1_health == 'OK'` and `tecInc` did not grow; no sample within 1.0 s reads 0 s, and a gap restarts the
  window. `parse_core_bus_sample` reads `bus1_health` and the `tecInc` field of `can3_errors`. `CORE_BUS_QUIET_S = 5.0`.
- `FaultHandler`: a visit that sees `ctx.fatal_can_error` on any tick is latched. The exit Stow is requested exactly as before
  (the Platform comes down at once); only the return to BOOT is held. `clear_errors` under the latch with less than 5 s of quiet
  is refused with a one-line notice: it is not routed, it does not re-arm a failed Stow and does not seal the Leg drop evidence. The first
  `clear_errors` after 5 s releases the latch and is routed as today. Unlatched visits are unchanged.
- `orchestrator_node._on_link_status` feeds the class (thin: parse and feed).

**Doc to follow up.** `ARMING_CONTRACT.md` (line ~402, "one retry per operator `clear_errors`") does not mention that a
latched `clear_errors` can be refused; not edited here (the unit's scope).

## Verification

2026-12-10, `python -m pytest tests/ros/test_state_machine.py tests/ros/test_state_machine_deactivate_confirm.py
tests/ros/test_orchestrator_node.py tests/ros/test_orchestrator_conduit_contract.py tests/ros/test_orchestrator_conduit_integration.py -q -p no:cacheprovider`
(under the Night Shift wrapper): **416 passed in 9.06 s**. With the latch neutralised, 6 of the 7 `TestCoreBusFaultLatch`
tests fail (the unlatched-unchanged one passes, as it should).
