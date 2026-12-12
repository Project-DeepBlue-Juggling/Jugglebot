---
title: "Activate now watches the six Leg currents (BUG-174, I-ACT-1): a Leg above 3 times the median of the other five and above 8 A for 2.0 s fails the Activate by name and holds FAULT until clear_errors. Replayed on 8 recorded rises; unflown; the host cannot shorten the firmware ladder."
type: feature
date: 2026-12-12
status: in-progress
phase: "Legs"
related_issues: [BUG-174]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/activate_current_check.py
  - ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py
  - ros_ws/src/jugglebot/jugglebot/state_machine.py
  - ros_ws/src/jugglebot/jugglebot/orchestrator_node.py
  - ros_ws/src/jugglebot/jugglebot/ARMING_CONTRACT.md
  - tests/ros/test_activate_current_check.py
  - tests/ros/test_teensy_bridge_node_activate_current.py
  - tests/ros/test_state_machine.py
subsystem:
  - ros
  - can
tags:
  - safety
  - unflown
---

# The Leg current check at Activate (BUG-174)

## What and why

On 2026-12-11 (18:44) an Activate went wrong: Leg 0 never reached the pose and sat at its 20 A clamp (commutation reference wrong, 87 times the median of the others at worst) until the firmware's 10 s ladder timeout returned the Platform to Stow. The host saw nothing wrong until then. The check gives that failure a name and a hold.

The rule (owner's numbers, module constants in `activate_current_check.py`, not parameters): a Leg whose current is above 3 times the median of the other five **and** above 8 A, for 2.0 s without a fresh sample under the rule, fails the Activate. Enforcement point: `teensy_bridge_node._run_activate` (six-Leg activates only; a one-Leg bench activate has no median of five). The failed Activate carries the reason `LEG_CURRENT_IMBALANCE: Leg N draws X A against a median of Y A: its commutation reference is suspect; recalibrate that drive ...` as the FAULT cause. FAULT then holds until a taken `clear_errors`, and nothing re-activates automatically (`state_machine.py`, same shape as the BUG-209 Homing hold). Stale, missing or non-finite current is unknown: it never trips and never reads as healthy, and a passing Activate says how long it could not read all six. (Correction, same day: "stale" was first a Diagnostic older than 0.5 s, which made the check blind on the robot; it is now 2.2 s while the Telemetry stream is live. See [2026-12-12-activate-current-check-could-not-see](2026-12-12-activate-current-check-could-not-see.md).) Contract: I-ACT-1 in `ARMING_CONTRACT.md`.

## Replay (2026-12-12, 100 Hz `/robot_state` `iq_measured` from the bags of 2026-12-10 and 2026-12-11)

| Rise start (local) | What | Rise | max abs Iq (Leg) | Verdict |
|---|---|---|---|---|
| 12-11 18:44:40 | the bad Activate | never settled | 20.1 A (Leg 0) | **trips Leg 0 at 2.07 s** (with no freshness bound; under the 0.5 s bound as built it could not trip, see the correction below) |
| 12-11 18:37:08 | `level` rise | 1.07 s | 5.1 A (Leg 2) | no trip |
| 12-11 18:37:40 | Activate | 1.11 s | 4.8 A (Leg 2) | no trip |
| 12-11 18:47:07 | Activate | 1.05 s | 4.9 A (Leg 2) | no trip |
| 12-10 17:47:26 | `level` rise | 1.11 s | 5.2 A (Leg 1) | no trip |
| 12-10 17:48:13 | Activate | 1.03 s | 5.6 A (Leg 2) | no trip |
| 12-10 18:04:12 | Activate | 1.11 s | 4.8 A (Leg 2) | no trip |
| 12-10 18:05:19 | Activate | 1.14 s | 4.3 A (Leg 2) | no trip |

Correction (same day): these samples are `/robot_state`'s held Diagnostic cache, fed as if every one were fresh. The bridge's 0.5 s freshness bound as first built would have marked most of them unknown, and replayed by frame arrival time the bad Activate does not trip under it. The replay by arrival time and the 2.2 s bound are in [2026-12-12-activate-current-check-could-not-see](2026-12-12-activate-current-check-could-not-see.md).

The ratio alone passes 3 routinely on good rises (up to 6.24), so the 8 A floor is the margin that matters: largest good-rise current 5.6 A, 2.4 A under it. All Closed-loop time outside Activates (12-11: 760 s, 12-10: 905 s): no trip (report only; the check stays Activate-only).

## Discussion: the limit, the window, the return

- **The host cannot abort the firmware ladder.** DEACTIVATE and HOME are refused while an Activate runs, and no RPC raises a Soft E-stop. So on the 12-11 signature (the Leg never reaches the pose) the check trips at about 2.1 s but the Leg still sits at its cap until the 10 s ladder timeout. The check adds the name and the hold, not a shorter time at the clamp. Cutting it needs an ACTIVATE_ABORT command in the firmware and a flash (filed as its own Item). Firmware not touched.
- **The window is the rise plus a hold.** After all Legs arrive, the bridge keeps watching 2.0 s more (up to 4.0 s), because at rest a miscommutated Leg's current can climb as the position integrator takes the static load. Cost: every six-Leg Activate and `level_activate` returns about 2 s later.
- **Return to Stow kept over an immediate disarm.** An immediate Soft E-stop or IDLE would drop a Platform held at the Active pose (I-FW-19, owner rule 2026-11-25: Stow is the safe state), and a hold leaves the bad Leg at its clamp. So the existing failed-Activate path is kept: FAULT, then the profiled DEACTIVATE to Stow. On 12-11 the firmware's own return moved Leg 0 up at 1.6 rev/s under -8 A while the other five lowered the Platform, and every Leg still IDLEd at Stow. Both returns run the same descent monitor and the 8 A Stow current limit, so a Leg pushing the wrong way is bounded at 8 A against five at 8 A. The MAX_DEVIATION Guard is not in this loop (Activate and its returns are unarmed).

## Items

- BUG-213: the host cannot abort the firmware Activate ladder (an ACTIVATE_ABORT command, needs a flash).
- BUG-174: progress note, and a step in its `## Sitting` section (the first Activate of the next robot Sitting: about 2 s longer, no `Leg N draws` Fault line).

## Verification

- 2026-12-12, `python -m pytest -q tests/ros/test_activate_current_check.py`: 13 passed. `... tests/ros/test_teensy_bridge_node_activate_current.py`: 6 passed. `... tests/ros/test_state_machine.py -k ActivateCurrentHold`: 3 passed (mutation: `_iq_held` returning False fails 2 of 3).
- 2026-12-12, scoped readers (`flock /tmp/jugglebot-tests.lock python -m pytest -q -n 4 --dist loadfile` over the check's tests, `test_state_machine*`, `test_orchestrator*`, `test_teensy_bridge_node_*` activate/deactivate/recover/read/version, `tests/teensy_link/test_activate.py`, `tests/rclpy_smoke/test_rclpy_smoke.py`): 716 passed, 1 failed in 47.93 s. The failure, `test_bridge_node_sigint_during_boot_read_runs_shutdown_bug141`, passes alone (1 passed); a SIGINT-timing test under four-worker load, no code of this change. Not proven a flake beyond that one rerun.
- Unflown. Not built into `ros_ws/install`. `./run_tests.sh` is the caller's gate.
