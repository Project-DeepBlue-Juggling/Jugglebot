---
title: "Throws that never released are no longer counted CAUGHT after a LANE_REFUSED end, nor announced to the Tracker (BUG-167)"
type: bugfix
date: 2026-11-30
status: complete
phase: "Sitting 2026-11-30 offline"
related_plan: ""
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - tests/motion/test_skills_executor.py
  - tests/ros/test_skill_node.py
subsystem: [skills, records]
tags: [lane-refused, records, tracker]
---

## Summary

Two columns_rotating Attempts of the 2026-11-30 Sitting (launch 2, lines 14896-14902 and 15644-15657) ended LANE_REFUSED reading 9/9 and 21/21 caught. Throws 8-9 and 19-21 were logged CAUGHT with "no landing estimate was ever observed", and one Throw was announced to the Tracker 325 ms after the firmware STOP.

## Trace (why a Throw with no release got CAUGHT)

1. A Throw's pending outcome is registered at its dispatch, up to a beat before its release (`_register_outcome`).
2. The firmware STOP and Guard latch end the Attempt (`attempt_ended`, LANE_REFUSED); the Hand is held, so the later Throws never release.
3. `_advance_release_evidence` (which sets `release_confirmed`, and aborts the unconfirmed) runs only while the Attempt is running, so these rows stay unconfirmed and are never dropped.
4. `_advance_outcomes` keeps finalising rows after the end (by design: a ball already flying still gets its row). It reads the cup history over the row's window: the cup still holds the PREVIOUS ball, reads SEATED, latches `caught_seen`, and `_report` writes `caught=True`. `_finalise_outcome` never asked whether the Throw was released.
5. `end_line`, `record_counts`, `caught_count`, `drop_count` and the feedback all read those reports, so the overcount reached the end line, the Result and the records ledger. No Memory row was written for these Throws: a row needs a fitted landing (`best_landing`), and none ever existed.
6. The announcement: `trajectory_node` accepted the install planned before the latch (answer 208.027, latch 207.934), and `_maybe_announce` published it at 208.040 although the refusal was already known.

## Fix

- `SkillExecutor`: `_look_for_release` (the evidence step, factored out) keeps running after the end via `_confirm_releases_after_end` (it only ever sets `release_confirmed`). `_finalise_outcome` returns early, with no report, row or `_last_flight`, for a row whose release is unconfirmed, with no fitted landing, on an ended Attempt with observations wired: the OUTCOME line says "never released (the attempt ended first) -- not counted, no row". A Throw released before the end keeps its report (cup EMPTY after SEATED, or a fitted landing).
- `SkillNode._maybe_announce`: returns before publishing or arming a FlightLatch when the lane refusal or the Guard latch is currently fresh.
- No limit, timing or feed-forward path changed: this is end accounting and an announcement gate; the streamed plan and the hold are untouched. A host-accepted install that the firmware will never play is simply no longer advertised.

## Records and Memory

The ledger rows for the two Attempts overstated by 2 and 3 Catches (and counted the unreleased Throws as thrown). No phantom rows in temp/learn/jugglebot/memory_v2.csv: its rows run to release time 135.2081 (throw 7, event 2) and 207.2008 (throw 18, event 3), none for throws 8-9 or 19-21, none after the LANE_REFUSED ends. Event 1 (launch time 190.5, columns) had throw 6 logged MISSED, no row.

## Verification

- 2026-11-30, `pytest tests/motion/test_skills_executor.py -q -k "lane_refused_end or released_before_the_end"`: 2 passed (the first fails on the unfixed executor, 1 failed).
- 2026-11-30, `pytest tests/ros/test_skill_node.py -q -k "bug_167 or announce"`: 31 passed.
- 2026-11-30, `pytest tests/motion/test_skills_executor.py tests/motion/test_skills_executor_human_catch.py tests/motion/test_skills_executor_online.py tests/motion/test_skills_executor_beats.py tests/motion/test_skills_executor_learner.py tests/motion/test_skills_report.py tests/motion/test_records.py tests/motion/test_skills_landing_offset.py tests/sim/test_skills_gate_online.py tests/sim/test_skills_gate_beats.py tests/sim/test_sitting_times.py -q -n 4`: 679 passed in 1989 s (box load ~45).
