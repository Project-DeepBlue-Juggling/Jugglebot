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
- `FaultHandler`: a visit that sees `ctx.fatal_can_error` on any tick is latched. That flag is the bridge's
  `has_fatal_can_error`, so CAN bus down and link loss latch too, not only a core-bus BUS_OFF. The exit Stow is requested exactly as before
  (the Platform comes down at once); only the return to BOOT is held. `clear_errors` under the latch with less than 5 s of quiet
  is refused with a one-line notice: it is not routed, it does not re-arm a failed Stow and does not seal the Leg drop evidence. The first
  `clear_errors` after 5 s releases the latch and is routed as today. Unlatched visits are unchanged.
- `orchestrator_node._on_link_status` feeds the class (thin: parse and feed).

**Doc.** `ARMING_CONTRACT.md` (the real-fault exit paragraph) now says a latched `clear_errors` is refused until 5 s of quiet bus.

**Open from the audit (behaviour, held for the owner).** (1) The quiet window is not anchored to the Fault: a bus that read OK on
/link_status for 5 s before a BUS_OFF the 10 Hz samples never caught lets the first clear through at once. (2) The refusal also
drops a clear sent to clear an ODrive error or a Teensy guard latch, so neither can be cleared for 5 s.

## Verification

2026-12-10, `python -m pytest tests/ros/test_state_machine.py tests/ros/test_state_machine_deactivate_confirm.py
tests/ros/test_orchestrator_node.py tests/ros/test_orchestrator_conduit_contract.py tests/ros/test_orchestrator_conduit_integration.py -q -p no:cacheprovider`
(under the Night Shift wrapper): **416 passed in 9.06 s**. With the latch neutralised, 6 of the 7 `TestCoreBusFaultLatch`
tests fail (the unlatched-unchanged one passes, as it should).

Re-run after the audit's narrative fixes, 2026-12-10, the same five files plus `tests/sim/test_logbook_front_matter.py`
and `tests/sim/test_logbook_index.py` (wrapper): **436 passed in 21.57 s**.
