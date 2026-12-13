---
title: "The joined exchange Segment is an upgrade spliced onto the plain Catch by ONE install whose own plan is the verdict (I-EXCH-4): the check-then-install pair, two solves 0.1 s apart, refused every joined lob on the robot; the sim gate and the nomination now charge every solve 0.125 s"
type: investigation
date: 2026-12-13
status: complete
phase: "Offline after the second Sitting of 2026-12-13"
related_plan: human-partner-juggling.md
related_issues: [FEAT-82, IDEA-16]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/segments.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py
  - ros_ws/src/jugglebot_interfaces/srv/InstallSegment.srv
  - sim/human_exchange_gate.py
  - sim/skills_gate.py
  - tests/motion/test_joined_exchange.py
  - tests/motion/test_joined_upgrade.py
  - tests/ros/conftest.py
  - tests/ros/test_skill_node_joined_exchange.py
  - tests/ros/test_install_segment.py
  - tests/ros/test_skill_node_check.py
  - tests/sim/test_human_exchange_gate.py
---

# The joined Segment is an upgrade on the plain Catch

## Summary

On the second Sitting of 2026-12-13 every joined lob was checked OK by `check_only` at a lead of about 0.61 s and then refused at the install, a second solve 0.10 to 0.15 s later. Nothing moved on any lob. The joined Segment is now planned and installed the way the stand-still Catch is (the plain Catch first, at the plain plan lead), and the joined Segment follows as a splice of the same Landing carrying the Throw: ONE install whose own plan is the verdict (`CatchTerminal.require_margin`, `InstallSegment.require_margin`, I-EXCH-4). A refused upgrade leaves the plain Catch streaming and the lob falls back to the stand-still Throw back. The sim gate and the nomination table now model that flow and charge every solve 0.125 s. Held on `joined-upgrade`, unflown; sim gate lines J4 and J6 still fail exactly as before.

## Discussion

**The withdrawn belief.** The earlier entries (`2026-12-13-joined-throw-under-the-continuous-release.md`, `...-ready-at-tail-end.md`) treated "the offline check passes" as vouching for the robot. That belief was that one solve done offline (or `check_only` on the robot) vouches for the robot's install, which is a SECOND solve of the same Segment 0.1 s later. It does not. A Catch from rest has a lead cliff near 0.50 s: past it the Hand and Leg acceleration limits bind (Hand 4605.9 to 4810.6 against 4500 rev/s^2, Leg 5330 to 6070 against 5200 mm/s^2 on the refused lobs). The check at lead 0.61 s sat above the cliff and the install, one solve later, sat below it; the plain fallback, planned later still, was refused too. The sim gate hid this because it called `check_segment` and then installed at zero latency, so the two solves were the same instant. Zero latency is not a valid model of the flow.

**Options weighed.**
- Longer plan lead, 0.75 to 0.90 s: rejected. It buys headroom against the cliff, but every 0.05 s of lead costs aim accuracy (the owner set 0.62 s on 2026-11-21 for that reason) and the Fit is older by the same amount at the Landing.
- Check-then-install with the check made tighter (a margin on the check): rejected. Any pair of solves can disagree by the solve-to-solve drift; a margin only moves the cliff and still lets a refusal land after the check passed.
- Catch first, upgrade after (chosen). The plain Catch is installed exactly as in stand-still mode, with nothing solved in front of it. Once it is accepted, the joined Segment is asked as a splice of the same Landing. The upgrade install is its own verdict: it is refused `MARGIN` unless the plan it just solved has margin >= 0, so there is no second solve to disagree with. A refusal costs nothing: the plain Catch streams on and the lob flies the stand-still Throw back.

**Accepted tradeoff.** The upgrade is asked only 12 to 15 ms above the 0.43 s re-aim floor when the plain solve takes the robot's p99 of 0.125 s (plain installed at planner lead about 0.57 s, reply 0.125 s later, ask at lead about 0.445 s). A plain solve slower than about 0.14 s declines the upgrade (`UPGRADE-LEAD`, before any solve) and the lob takes the stand-still Throw back. At about 0.15 s the plain Catch is itself refused (`ORIGIN_TOO_LATE`, the existing fresh-origin fence, independent of this change). No limit, margin, guard or tolerance was changed, and the 0.43 s floor is reused as the upgrade's lead floor. If Sitting logs show many `UPGRADE-LEAD` declines the levers are an owner decision: a joined-only plan lead above 0.62 s, or a separate lower upgrade floor (splices measured OK down to a lead of 0.42 s in the probe; nothing lower is measured).

**Control walk (dt 25 ms).** The plain CATCH is dispatched at planner lead about 0.57 s as a fresh origin: the Hand holds the rest pose and strokes on the plain plan. The reply returns at lead about 0.45 to 0.49 s and `_jx_upgrade_service` asks in the same tick. The emitter splices at the first knot k_s >= t + LEAD_S (9 knots, 0.225 s: 3 of wire read and 6 of solve budget); knots up to k_s stay bit for bit, so no discontinuity enters the stream. The new plan covers the remaining STEADY window to the same touch-down with the Braking knot and contact rules unchanged, then the release and the 0.40 s tail to rest. It installs only if its margin >= 0 and k_s is still more than `WIRE_READ_KNOTS` ahead of the wire (`SPLICE_TOO_LATE` otherwise); while it solves, and after any refusal, the plain plan streams unchanged.

## Fix

- `segments.py`: `CatchTerminal.require_margin` (default False, every other Catch unchanged).
- `executor.py`: the one enforcement point in `install_segment` (margin computed straight after the solve, before the lateness test or the splice; refusal `MARGIN` with the binding quantity, record untouched); `InstallResult.margin` also on the fresh acceptance; codes `MARGIN`, `UPGRADE-NO-CATCH`, `UPGRADE-LEAD`, `UPGRADE-MIN-WINDOW`, `UPGRADE-CONTACT-WINDOW`; `SkillExecutor.upgrade_live_catch` (refusal restores the carried-release record and appends nothing; acceptance swaps the skill in and moves the MISSED_CATCH close).
- `InstallSegment.srv`: `require_margin` request field; `trajectory_node.py` decodes it and returns the margin on accepted and refused replies. Both ROS packages must be rebuilt: a stale interfaces build refuses every upgrade `REQUIRE_MARGIN_NOT_ON_WIRE` (nothing sent, the lob stays plain).
- `skill_node.py`: `_hc_plan` always plans the plain Catch and queues the upgrade only behind a plain Catch that was swapped in; `_jx_prepare` only does `begin_joined`; `_jx_upgrade_service` (new, run right after the executor tick) replaces `_jx_check_and_install`; fail-closed on an error after an accepted upgrade (Attempt ends `HC_PLAN_ERROR`).
- `INVARIANTS.md`: I-EXCH-4 (new), I-EXCH-2 amended.
- `sim/human_exchange_gate.py`: `SOLVE_LATENCY_S = 0.125`, the plain Catch installed first, the upgrade asked one solve latency later, no `check_segment`; report line "JOINED UPGRADE" and pass line J8 (rate >= 0.90); `sim/skills_gate.py` `_make_installer` takes an optional `solve_latency_s` (default 0, other gates unchanged).
- `nominate.py`: `walk_joined_exchange` runs per cell a plain Catch at lead 0.57 s then the `require_margin` upgrade at +0.125 s.
- Tests: new `tests/motion/test_joined_upgrade.py`; `tests/ros/test_skill_node_joined_exchange.py` rewritten for the new flow; `tests/ros/conftest.py` mock gains `require_margin`; `tests/motion/test_joined_exchange.py` and `tests/sim/test_human_exchange_gate.py` updated to the plain-plus-upgrade contract; `tests/ros/test_install_segment.py` (wire map) and `tests/ros/test_skill_node_check.py` (expected request) gain `require_margin`.

## Verification

- 2026-12-13, nomination at the measured stand, 0.125 s per solve: plain Catch OK at lead 0.570 s in 9 of 9 cells, upgrade OK at lead 0.445 s in 9 of 9 (margins 0.342 to 0.527). Latency sensitivity (W cell): 0.13 s and 0.135 s OK; 0.14 s and 0.145 s `UPGRADE-LEAD`; 0.15 s the plain Catch refused `ORIGIN_TOO_LATE`.
- 2026-12-13, sim gate `python sim/skills_gate.py --pattern human_exchange --joined --partner-point-mm 550 300 --point-z-mm 1100 --joined-dwell-s 0.70 --seeds 0 1 2 3 4 --n-throws 10 --inject-miss-every 5`: 50 of 50 joined Segments planned, 50 of 50 upgrades installed (ask lead 0.442 s, smallest margin 0.117), 40 of 40 real lobs caught, Catch to release error max 0.020 s, 0 keep-out breaches. J1 J2 J3 J5 J7 J8 pass. **J4 (crossing p50 14.3 mm against 10 mm) and J6 (ready max 0.554 s against 0.50 s on the empty strokes) still FAIL, as before this change** (baseline 16.9 mm and 0.554 s in `2026-12-13-joined-throw-ready-at-tail-end.md`); the gate verdict is FAIL on those two lines.
- 2026-12-13, `python -m pytest -q tests/ros/test_skill_node_joined_exchange.py`: first run 16 passed, 4 failed in 447.67 s (a test ordering bug and a too-strict call count in the tests, fixed); then `-k "refused_upgrade or error_in_the_upgrade"` 4 passed in 221.25 s.
- 2026-12-13, every case of `tests/motion/test_joined_upgrade.py` run directly from a script: 21 of 21 pass in 738.6 s. Old flow with every solve charged: all 8 Sitting lobs check OK and refuse at the install; new flow: all 8 install plain at lead 0.57 s and upgrade at 0.445 s with margin >= 0.
- 2026-12-13, `flock /tmp/jugglebot-tests.lock python -m pytest -q -p no:cacheprovider -n 3 tests/motion/test_joined_exchange.py tests/motion/test_joined_upgrade.py tests/sim/test_human_exchange_gate.py`: 74 passed in 1264.78 s.
- 2026-12-13 (green-up, box load 12 to 17 from other sessions), `flock /tmp/jugglebot-tests.lock timeout 1500 python -m pytest -q -n 3 -rf -p no:cacheprovider` per group. Group `tests/motion/test_joined_exchange.py tests/motion/test_skills_install_origin.py tests/motion/test_solver_worker.py`: 64 passed in 225 s. Group `tests/motion/test_joined_upgrade.py tests/sim/test_human_exchange_gate.py`: 50 passed in 453 s.
- 2026-12-13, group `tests/ros/test_install_segment.py tests/ros/test_skill_node_human_exchange.py tests/ros/test_skill_node_check.py`: 6 failed, 178 passed. Five failures were tests asserting the OLD request shape, updated to the new contract: `test_every_catch_terminal_field_is_wire_mapped_or_excluded` (the wire-map table gains `require_margin`) and the four `test_installer_request_is_field_for_field_what_it_was` cases (the expected request gains `require_margin=False`, the rosidl default every non-upgrade request carries). The sixth, `test_a_fresh_throw_installs_through_the_real_worker_process`, failed with `SOLVER_UNAVAILABLE worker died; restarting` under load and passed on the rerun. No assertion weakened, no limit changed.
- 2026-12-13, after those two test edits, each file alone with `-n 3`: `tests/ros/test_install_segment.py` 115 passed, 1 skipped (179 s); `test_skill_node_check.py` 32 passed; `test_skill_node_human_catch.py` 60 passed; `test_trajectory_node.py` 182 passed; `test_skill_node_joined_exchange.py` 20 passed (153 s); `tests/motion/test_skills_nominate_human_exchange.py` 40 passed; `test_skills_nominate_human_catch.py` 22 passed; `tests/sim/test_skills_gate_nominate.py` 15 passed; `tests/sim/test_skills_gate.py` 39 passed (276 s); `tests/motion/test_skills_executor.py` 348 passed (400 s); `test_skills_segments.py` 43 passed; `test_skills_executor_human_catch.py` 23 passed.
- 2026-12-13, `tests/ros/test_skill_node_nominate.py` and `tests/motion/test_skills_nominate.py` stalled under `-n 3` (1500 s timeout, no failure named) at the columns_highlow phase-gate tests, which this change does not touch (`nominate.py` changed only in the joined walk); run serially without xdist they pass: 69 passed in 35 s and 52 passed in 65 s. The stalled test passes in 3 s on this branch and on the base `origin/offline/joined-exchange`. Treated as an xdist or load stall, not a regression; not investigated further.

## Open

- Unflown. The ask sits 12 to 15 ms above the floor; the first Sitting shows whether `UPGRADE-LEAD` declines occur.
- Rebuild BOTH `jugglebot_interfaces` and `jugglebot` before flying.
- J4 and J6 as above. The full gate (`./run_tests.sh --full`) is owed before merge.
