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
  - ros_ws/src/jugglebot/jugglebot/ARMING_CONTRACT.md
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
  (the Platform comes down at once); only leaving FAULT is held. As first landed, `clear_errors` under the latch with less than
  5 s of quiet was refused outright; the audit fixes below replaced that with routing. The first `clear_errors` after 5 s
  releases the latch and is routed as today. Unlatched visits are unchanged.
- `orchestrator_node._on_link_status` feeds the class (thin: parse and feed).

**Doc.** `ARMING_CONTRACT.md` (the real-fault exit paragraph) now says a latched visit does not leave FAULT until a
`clear_errors` that FaultHandler takes after 5 s of quiet bus (judged when taken: one queued behind the in-flight Stow is
judged when the Stow resolves), and that earlier clears are routed.

**Open from the audit (behaviour, held for the owner).** (1) The quiet window is not anchored to the Fault: a bus that read OK on
/link_status for 5 s before a BUS_OFF the 10 Hz samples never caught lets the first clear through at once. (2) The refusal also
drops a clear sent to clear an ODrive error or a Teensy guard latch, so neither can be cleared for 5 s. Both applied the
next day, below.

## Audit fixes (2026-12-11, owner answer TKT-127)

The owner answered "apply both" (option A).
- **Fix 1, the window is anchored to the Fault.** `CoreBusQuiet.restart(now)` sets the start of the quiet run to `now` and
  leaves the `tecInc` baseline and the 1.0 s sample-age rule alone. `FaultHandler` calls it in `on_enter` and on every `execute`
  tick where `ctx.fatal_can_error` is true, so the run counts from the later of the last tick the Fault saw the fatal CAN error
  and the last not-quiet sample. The 2026-12-07 re-arm case (bus OK on /link_status for 5 s, BUS_OFF missed by the 10 Hz
  samples) now holds FAULT for 5 s from the Fault.
- **Fix 2, only the exit waits, never the clear.** Every `clear_errors` is routed exactly as on `main` (`ctx.request =
  'clear_errors'`, `boot_timed_out` reset, the Leg drop evidence sealed, the failed Stow's one retry re-armed). A clear that
  is taken with less than 5 s of quiet does not release the latch and says so in one line (`clear_errors routed; FAULT holds
  until the core bus (CAN3) has been quiet 5.0 s (now 1.2 s); clear again then`); the operator clears again after the window.
- **Every exit out of FAULT checked.** `FaultHandler.execute` returns a next state in two places only. The real-fault exit
  (`_real_fault_exit` returning BOOT, which covers the all-six Stow done, the no-Stow BOOT and the mixed case) is gated by
  `not self._bus_latched`. The Guard-only resume to ACTIVE cannot be reached while latched: `on_enter` classifies a visit with
  `fatal_can_error` as real (`has_fatal_error` includes it), and an `execute` tick that sees it latches and then promotes a
  Guard-only visit to real in the same tick. That exit now also carries `not self._bus_latched`, so the rule holds by
  construction. A routed clear never releases the latch on its own.

**Control-system check.** One Fault visit, tick by tick (the orchestrator ticks the machine; /link_status at 10 Hz). Tick 0:
ACTIVE to FAULT on the BUS_OFF sample; `on_enter` latches, restarts the window and requests `disarm_setpoints` as before.
Tick 1: the errors clear; `_real_fault_exit` requests the Stow (`deactivate`) on this very tick, unchanged. While the Stow is
in flight, commands stay queued as before. At +1 s a `clear_errors` is routed (ODrive clear, Teensy Guard clear, and if the
Stow failed its one retry is re-armed and requested on the next tick once the clear resolves); FAULT holds and the notice
says why. Past 5 s of quiet a `clear_errors` releases the latch and is routed; the next tick the real-fault exit goes to BOOT
as it did before the latch. Nothing here commands motion beyond the existing Stow and clear paths: the change only routes
clears that were dropped and moves the start of a timer that gates a state exit, so no new feedforward, profile or timing path
exists.

Tests (each failed before the code change, run 2026-12-11 under the wrapper: 9 failed, 20 passed with `-k CoreBus`):
`TestCoreBusQuiet::test_restart_counts_from_now_and_keeps_the_tec_inc_baseline`,
`TestCoreBusFaultLatch::test_fault_restarts_the_window_after_a_long_quiet_run`,
`test_every_tick_with_the_fatal_error_restarts_the_window`, `test_early_clear_sets_the_clear_request`,
`test_early_clear_is_routed_and_rearms_a_failed_stow_but_fault_holds`, and the four refusal tests rewritten to the routing
(`test_walk_through_held_at_2s_released_at_6s`, `test_tx_error_growth_during_the_window_holds`, `test_a_stale_link_holds`,
`test_latch_set_on_a_later_tick_of_the_visit`).

## Verification

2026-12-10, `python -m pytest tests/ros/test_state_machine.py tests/ros/test_state_machine_deactivate_confirm.py
tests/ros/test_orchestrator_node.py tests/ros/test_orchestrator_conduit_contract.py tests/ros/test_orchestrator_conduit_integration.py -q -p no:cacheprovider`
(under the Night Shift wrapper): **416 passed in 9.06 s**. With the latch neutralised, 6 of the 7 `TestCoreBusFaultLatch`
tests fail (the unlatched-unchanged one passes, as it should).

Re-run after the audit's narrative fixes, 2026-12-10, the same five files plus `tests/sim/test_logbook_front_matter.py`
and `tests/sim/test_logbook_index.py` (wrapper): **436 passed in 21.57 s**.

Audit fixes, 2026-12-11, `python -m pytest -q -p no:cacheprovider tests/ros/test_state_machine.py tests/ros/test_orchestrator_node.py`
(wrapper): **377 passed in 3.99 s**; the five files of the first run (wrapper, `-q -p no:cacheprovider`): **420 passed in 9.10 s**.
After this entry's edit, 2026-12-11, `python -m pytest -q -p no:cacheprovider tests/sim/test_logbook_front_matter.py
tests/sim/test_logbook_index.py tests/sim/test_glossary_avoid_words.py` (wrapper): **24 passed in 3.82 s**.

Second audit, 2026-12-11: wording only in code comments, `ARMING_CONTRACT.md` and this entry (the clear is judged when FaultHandler
takes it, a clear queued behind the in-flight Stow when the Stow resolves), plus three tests in `TestCoreBusFaultLatch` pinning
that and the BUG-196 combination (a Guard-only visit, Legs not Closed-loop, whose Guard clears on the tick the core bus goes
fatal: the latch promotes it to real first, so it never resumes ACTIVE and is not left until a clear is taken after 5 s of quiet).
The branch merged main with BUG-196 (same `FaultHandler.execute`; a latched visit is never Guard-only, so the two do not overlap).
2026-12-11, `python -m pytest -q -p no:cacheprovider tests/ros/test_state_machine.py tests/ros/test_orchestrator_node.py`
(wrapper): **384 passed in 4.66 s**.
