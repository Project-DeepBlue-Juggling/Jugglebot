---
title: "A Hand SPINOUT_DETECTED clears is_homed, so the FAULT exit homes after a top-stop strike (BUG-173)"
type: bugfix
date: 2026-12-04
status: complete
phase: "Night Shift 2026-12-04"
subsystem: hand
files_changed:
  - ros_ws/src/jugglebot/jugglebot/reference_loss.py
  - tests/ros/test_teensy_bridge_node_reference_loss.py
---

# A Hand SPINOUT_DETECTED clears is_homed (BUG-173)

**What.** `ReferenceLossWatch.observe` (`jugglebot/reference_loss.py`) now counts a rising edge of `SPINOUT_DETECTED` on the Hand (axis 6) as a reference loss, alongside `MISSING_ESTIMATE` and `INITIALIZING` on every homed axis. The bridge's existing BUG-122 path does the rest: the local view drops to `is_homed=False`, one ERROR line names the Hand and `SPINOUT_DETECTED` (the line does not claim a cause: not every Hand SPINOUT is a strike on the stop), the clear is written through the relay `STATE_WRITE` (levelling and pose kept), and the FAULT exit goes BOOT -> HOMING. A Leg's SPINOUT still does not count.

**Why.** On 2026-12-02 the Hand tripped SPINOUT_DETECTED four times, each after overshooting its 10.501 rev clip into the top stop under a hard brake, when its position reference is most in doubt. After the fourth, the FAULT exit skipped Homing because SPINOUT did not clear the flag. The owner chose option 1 on TKT-121. `is_homed` is one flag for the robot, so the cost is a full seven-axis Homing, which the operator chose anyway three times in four.

**Physics and recovery.** No motion path changes: the edit only decides when the Homing gate is armed. One consequence: a Hand whose `disarm_reason` still holds a SPINOUT from before the bridge started counts on its first Diagnostic frame (the module's rule that a loss predating the process is still a loss), so that launch homes. A Hand SPINOUT during a Homing disarms the Hand and fails that Homing, and the clear stays owed (the BUG-122 rule for any loss during a Homing), so the next Homing is required: the intended answer. The flown check is held for a Sitting (the Item's `## Sitting` section).

## Verification

- New `test_watch_hand_spinout_is_a_loss_once_per_edge` and `test_hand_spinout_clears`; `test_spinout_does_not_clear` became `test_leg_spinout_does_not_clear`. Fail-before (2026-12-04, `reference_loss.py` stashed, `night_shift_nonet.sh python -m pytest -q tests/ros/test_teensy_bridge_node_reference_loss.py`): **2 failed, 12 passed**.
- Scoped (2026-12-04, `night_shift_nonet.sh python -m pytest -q tests/ros/test_teensy_bridge_node_reference_loss.py tests/ros/test_teensy_bridge_node_ctor_ordering.py`, every importer of `reference_loss`): **17 passed**. The other Diagnostic SPINOUT tests (2026-12-04, `night_shift_nonet.sh python -m pytest -q tests/ros/test_teensy_bridge_node_read.py tests/ros/test_leg_reference.py tests/ros/test_state_machine.py`): **300 passed**.
- The merge gate (`tools/night_shift_gate.py`) runs `./run_tests.sh --full`.
