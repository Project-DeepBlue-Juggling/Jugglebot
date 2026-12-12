---
title: "The Leg current check at Activate (I-ACT-1) could not trip on the robot: it read a quiet Leg's Diagnostic as unknown after 0.5 s, and the firmware sends one about once a second. A reading now counts for 2.2 s while the Telemetry stream is live; the real 2026-12-11 fault trips at 2.0 s on replay. Host only; unflown."
type: bugfix
date: 2026-12-12
status: complete
phase: "Legs"
related_issues: [BUG-174]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/activate_current_check.py
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - ros_ws/src/jugglebot/jugglebot/ARMING_CONTRACT.md
  - tests/ros/test_activate_current_check.py
  - tests/ros/test_teensy_bridge_node_activate_current.py
  - tests/fixtures/activate_current/arrivals.csv
  - .gitignore
  - logbook/2026-12-12-activate-current-check.md
subsystem:
  - ros
  - can
tags:
  - safety
  - unflown
---

# The Leg current check could not see (I-ACT-1)

## What

The Leg current check ([2026-12-12-activate-current-check](2026-12-12-activate-current-check.md)) flew on four Activates on 2026-12-12 and logged "could not read all six Legs for 1.5-1.7 s" each time. That WARN was the check being blind. Replayed by Diagnostic arrival time, it would not have tripped on the 2026-12-11 Leg 0 fault it was built for either: the longest over run was 1.45 s against the 2.0 s window.

## Discussion

- **Why the check was blind.** A Leg's measured Iq reaches the host only in the can-bridge's Diagnostic frame. The firmware (`telemetry.cpp`) sends it on change: iq_setpoint moved more than 0.5 A, or state, errors, temperature or bus voltage changed. Otherwise it sends a forced refresh at the Leg's stagger slot once a second, and a missed slot slips that to two seconds. A Leg at rest sends about once a second, and so does a Leg pegged at its 20 A clamp, because a pegged setpoint does not change. The host read any Diagnostic older than 0.5 s as unknown. With staggered 1 Hz refreshes the six Legs are never all known at once while the Platform is at rest. All six were known together only during the rise and settle, about 1.6 s, which is shorter than the 2.0 s window. The return to Stow sees them again, but by then the bad Leg is under the 8 A Stow limit. So the check could not trip.
- **What the tests assumed.** The replay fixtures were 10 Hz samples of `/robot_state`'s held cache, and every sample was fed as fresh. That is the no-freshness behaviour, so the 2.07 s trip in the first entry's table holds only with no bound at all. The bridge tests monkeypatched the reader with a function that knew all six Legs on every poll, and they shortened the hold to 0.15 s. The one reader test used a single stale Leg. No test modelled the firmware's emission cadence.
- **Why host only, now.** The owner approved this 2026-12-12. The firmware's on-change contract already defines the meaning: while frames flow, an unchanged cache means an unchanged setpoint. Reading the cache that way needs no flash. The durable source is the firmware sending Leg Diagnostics every tick during an Activate (FW 58 and a flash), and it is not done here. The 3x, 8 A and 2.0 s numbers are unchanged.
- **What the wider bound accepts.** A change frame lost on UDP leaves the previous value cached until the next change or refresh, 2.2 s at most. A false trip would need that, and above 8 A, and above 3 times the median of five, for 2.0 s. The gate is on iq_setpoint, so a cached iq_measured can drift by more than 0.5 A while the setpoint is steady. At the clamp the two agree (19.9 against 20 A).

## Fix

- `activate_current_check.py`: new `reading_iq_abs(iq, age, link_live, hb_stale)`. The constants are `FW_DIAG_REFRESH_S = 1.0` (from `telemetry.cpp` `DIAG_FORCE_PERIOD_US`; a test reads the .cpp so they cannot drift), `DIAG_FRESH_S = 2 x 1.0 + 0.2 = 2.2 s`, `TELEMETRY_LIVE_S = 0.2 s` (a dead link still reads unknown) and `UNKNOWN_LOUD_S = IQ_HOLD_S / 4 = 0.5 s`.
- `teensy_bridge_node.py`: `_on_telemetry` stamps `_latest_telemetry_mono`, and `_activate_leg_iq_abs` reads through `reading_iq_abs`. `_ACTIVATE_IQ_FRESH_S` (0.5 s) is removed. A passing Activate whose check could not read all six Legs for more than 0.5 s now logs an ERROR, "Leg current check BLIND: ...; I-ACT-1 was not enforced over that span", so the blindness cannot sit unread in a WARN again. This changes log wording only and raises no new Fault.
- I-ACT-1 in `ARMING_CONTRACT.md` now states the reading rule.

Replay over the new fixture (`tests/fixtures/activate_current/arrivals.csv`, 12.7 kB: per-Leg Diagnostic arrivals cut from the bags 2026-12-11_18-36-50 and 2026-12-12_16-22-40, 50 ms polls):

| Activate | 0.5 s bound (as built) | 2.2 s bound, link live |
|---|---|---|
| 12-11 18:44 (Leg 0 bad) | no trip, max over 1.45 s, 13.85 s unknown | **Leg 0 trips at 2.00 s over** (t0 + 3.45 s), 0 s unknown |
| 12-11 18:37, 18:47 | 1.60, 1.55 s unknown | no trip, 0 s unknown |
| 12-12 16:22, 16:23, 16:25, 16:28 | 1.5, 1.8, 1.7, 1.6 s unknown (log: 1.5, 1.7, 1.7, 1.7) | no trip, 0 s unknown |

## Verification

- 2026-12-12, `python -m pytest -q tests/ros/test_activate_current_check.py tests/ros/test_teensy_bridge_node_activate_current.py`: 36 passed in 14.21 s. Mutation check, same command with `DIAG_FRESH_S = 0.5`: 11 failed, including the bridge test with the pegged Leg and the six good replays.
- The new bridge tests feed Telemetry and Diagnostics at the firmware cadence through the real `_on_telemetry` / `_on_diagnostic` / `_activate_leg_iq_abs` path. That cadence is on-change above 0.5 A plus the staggered refresh, worst-case slipped to 2 s. The tests run the owner's full 2.0 s window: a healthy Activate reports no unreadable span, and Leg 0 pegged at 20 A trips at about 2.3 s.
- 2026-12-12, `flock /tmp/jugglebot-tests.lock python -m pytest -q -n 4 --dist loadfile tests/ros -k "activate or bridge"`: 1002 passed in 153.61 s. Same day, `... tests/ros/test_state_machine.py tests/ros/test_orchestrator_node.py tests/rclpy_smoke tests/sim/test_logbook_front_matter.py tests/sim/test_docs_links.py tests/sim/test_no_legacy_item_ids.py tests/ros/test_hand_capture.py tests/ros/test_bridge_merge_timers.py`: 462 passed in 28.89 s; `python -m pytest -q tests/ros/test_gui_replay_chart.py tests/ros/test_teensy_bridge_node_ctor_ordering.py`: 19 passed. `./run_tests.sh` was not run here; `logbook/INDEX.md` is not regenerated in this commit.
- **Unverified until an Activate flies:** that the robot's Activate logs no "could not read" note, and a real trip. The check has still never tripped on hardware. After the next Sitting's first Activate, confirm in the launch log that the note is absent.
