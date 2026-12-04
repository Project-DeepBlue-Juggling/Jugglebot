---
title: "The reference-loss watch takes its edge per bit, so a loss behind a latched bit is not masked (BUG-173, TKT-123)"
type: bugfix
date: 2026-12-05
status: complete
phase: "Night Shift 2026-12-05"
subsystem: hand
files_changed:
  - ros_ws/src/jugglebot/jugglebot/reference_loss.py
  - tests/ros/test_teensy_bridge_node_reference_loss.py
---

# The reference-loss watch takes its edge per bit (BUG-173, TKT-123)

**What.** `ReferenceLossWatch.observe` (`jugglebot/reference_loss.py`) now keeps the watched bits it saw last frame per axis, not one boolean, and raises an event when any bit rises. The event's reason names only the bits that rose. Before, the edge was on all the watched bits together, so a bit rising while another was still latched in the sticky `disarm_reason` gave no event.

**Why.** The audit of `logbook/2026-12-04-hand-spinout-clears-homed.md` left this one finding open, and the owner chose to fix it (TKT-123, option 1). Two cases were masked: a Hand MISSING_ESTIMATE rising behind a latched SPINOUT_DETECTED after a Homing that did not clear errors, and (already on main since BUG-122) a Leg drive reboot (INITIALIZING) during a latched MISSING_ESTIMATE.

**Physics and recovery.** No motion path changes. The edit can only add events in the masked case; a bit that stays set does not re-fire, and a bit that falls while another stays set fires nothing. Held for the Sitting already named in BUG-173's `## Sitting` section.

## Verification

- New `test_watch_edge_is_per_bit` and `test_hand_missing_estimate_behind_a_latched_spinout_clears_again`. Fail-before (2026-12-05, `reference_loss.py` stashed, `night_shift_nonet.sh python -m pytest tests/ros/test_teensy_bridge_node_reference_loss.py -q`): **2 failed, 14 passed**.
- Scoped (2026-12-05, `night_shift_nonet.sh python -m pytest -q tests/ros/test_teensy_bridge_node_reference_loss.py tests/ros/test_teensy_bridge_node_ctor_ordering.py`, every importer of `reference_loss`): **19 passed**.
- The merge gate (`tools/night_shift_gate.py`) runs `./run_tests.sh --full`.
