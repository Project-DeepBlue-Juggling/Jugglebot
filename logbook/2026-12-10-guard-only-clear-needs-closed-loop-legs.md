---
title: "A Guard-only Fault resumes ACTIVE on clear only if all six Legs are Closed-loop; otherwise it takes the real-fault exit (BUG-196)"
type: bugfix
date: 2026-12-10
status: complete
phase: "BUG-196 offline"
related_plan: null
related_issues: [BUG-196]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/state_machine.py
  - tests/ros/test_state_machine.py
  - tests/ros/test_orchestrator_node.py
---

## What

`FaultHandler.execute` returned ACTIVE the moment a Guard-only latch cleared, on the unchecked claim that the Legs never disarmed. Sitting 2026-12-07: after the fast lowering all six Legs were Idle at Stow, `clear_errors` sent FAULT to ACTIVE, the arm was refused 11 times, then ACTIVE went to FAULT with no cause string.

Fix: at the EXIT moment only (guard cleared) a Guard-only visit now requires `ctx.legs_closed_loop`, the predicate `_real_fault_exit` uses. If false it demotes as the error promotion does: `_guard_only = False`, `control_mode = 'ERROR'`, `request = 'disarm_setpoints'`, one operator notice, and it holds that tick so the disarm is dispatched on its own (the real-fault exit can request a stow `deactivate`, which would overwrite it in the same tick). The real-fault branch runs from the next tick (BOOT when the Legs are not all Closed-loop and no single dropped Leg is provable). While the Guard is still latched nothing changes, so the profiled guard descent is never abandoned by a transient reading.

`legs_closed_loop` is recomputed from every `/robot_state` (orchestrator_node.py ~281), with no freshness term: it is False for a short message and holds its last value if `/robot_state` stops. It cannot flap on its own while the Legs are really Closed-loop, so a one-shot check at exit is sound.

Tests: three new in `TestFaultHandler` (Legs not Closed-loop at clear: held one tick with 'ERROR', disarm and notice, then BOOT; Closed-loop: ACTIVE no-rearm; latched with the flag False: stays guard-only), plus one from the audit (Legs read Closed-loop on the tick after the demotion: the exit stow, never ACTIVE). Existing resume tests now set `legs_closed_loop = True` (`test_exits_fault_when_guard_clears`, two in `TestGuardLatch` in test_orchestrator_node.py); `TestFaultExitStow.test_guard_only_clear_resumes_active_without_stow` already pinned it.

## Verification

- 2026-12-10, `pytest tests/ros/test_state_machine.py -k guard_only` with the fix reverted (Night Shift wrapper): the new Legs-not-Closed-loop test FAILED (1 failed, 9 passed).
- 2026-12-10, `pytest tests/ros/test_state_machine.py tests/ros/test_state_machine_deactivate_confirm.py tests/ros/test_orchestrator_node.py -q -p no:cacheprovider` (wrapper): **380 passed in 5.00 s**; re-run after the one-tick hold and the audit's added test, **381 passed in 4.50 s**.
