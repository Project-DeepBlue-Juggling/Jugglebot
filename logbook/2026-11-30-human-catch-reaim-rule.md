---
title: "human_catch (IDEA-16): re-asks under 0.49 s of lead or after the Throw's one re-aim are declined before the solve; one HUMAN-CATCH-LOB summary line per human Throw"
type: feature
date: 2026-11-30
status: complete
phase: "PWAY-11 P3 offline"
related_plan: null
related_issues: [IDEA-16]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - tools/probes/human_catch_replay.py
  - tests/motion/test_skills_human_catch_policy.py
  - tests/ros/test_skill_node_human_catch.py
subsystem: [skills]
tags: [human-catch, reaim, jerk]
---

**What.** (1) `HumanCatchPolicy(reaim_min_lead_s=0.49, max_reaims_per_throw=1)` and `reaim_declined(evt, now, installed, current)`: a re-aim asked with less lead than that, or after the Throw's re-aim is installed, is declined BEFORE the solve and the Catch keeps its committed aim (as after a refused install); one `HUMAN-CATCH-REAIM-DECLINED LEAD|COUNT id seq rev: lead .. s (min ..), installed n of m` line per Throw and reason, printed only for a real ask (the revision is more than 10 mm, the executor's tolerance, from the held aim). The node also caps the executor's `resend_max_per_catch` at `min(resend_max, max_reaims_per_throw)`, the exact enforcement. `reaim_min_lead_s=0` with a large `max_reaims_per_throw` is today's behaviour (node params `human_catch_reaim_min_lead_s`, `human_catch_max_reaims_per_throw`). (2) `HUMAN-CATCH-LOB id= seq= outcome=CAUGHT|MISSED|REFUSED_<code>|NOT_CONFIRMED lead_first_s= lead_plan_s= fit_err_plan_mm= aim=(x,y) reaims=<installed>/<asked> arrival_deg= landing=(x,y)` at each human Throw's end, from values the node already holds (the final Fit is the last revision received, `aim` the last admitted aim, `asked` = solved re-sends plus declined asks). The `done: 0/0` line is untouched (BUG-169).

**Why 0.49 and not the 0.53 the sim cliff suggests.** The 2026-11-30 launch log and `/human_throws` events (`launch.log`, bag `2026-11-30_19-47-17`): installed re-aims were asked at tick leads 0.486 (lob 462, driven by revision 4 at 0.500 s of lead; revision 3 at 0.547 s was only 9.8 mm from the aim, inside the 10 mm tolerance), 0.529 (520, revision 8 at 0.535), 0.537 (522, revision 8 at 0.545) and 0.511 (561; event outside the extracted window, lead at least 0.511). Refused asks: LIMIT_JERK at tick leads 0.432-0.507, REPLAN_WINDOW at 0.541 (532, not a lead matter, unaffected). 0.53 would decline 462's installed re-aim (a CAUGHT Throw); 0.49 declines none of the four. The cost of too low a default is only the saved solve (40-130 ms each), the install gate still refuses what it refuses, so the sample leans low. OWNER DECISION: 0.49 (all four installs kept) against 0.53 (the sim cliff, drops 462's); the evidence is four installs. No Throw installed two re-aims, so `max_reaims_per_throw=1` removes only asks the gate refused 3 of 3 times.

**Control path.** No plan, limit or feed-forward changes: a declined ask is the same state as today's refused install (`_live_catch` kept, the held aim streaming), reached without the solve; `ctx.latest` is not advanced on a decline, so the tracker keeps returning the held aim and the executor reads WITHIN-TOLERANCE.

**Verification.** 2026-12-01, `python -m pytest tests/motion/test_skills_human_catch_policy.py tests/ros/test_skill_node_human_catch.py tests/ros/test_skill_node_human_catch_book.py tests/ros/test_skill_node_human_catch_audit.py tests/tracking/test_human_catch_replay.py tests/sim/test_human_catch_gate.py -q`: 173 passed in 126.16 s (the commit-2 tree); the commit-1 tree ran `pytest tests/motion/test_skills_human_catch_policy.py tests/ros/test_skill_node_human_catch.py -q`: 134 passed in 52.77 s. 2026-12-01, `tools/probes/human_catch_replay.py <bag> --frames-pkl .. --frame hand --sweep` on the 2026-11-30 bag: planned and within 35 mm 15/22 (68 %) in all three variants, rule on (0.49, count 1), rule off (0, unbounded) and 0.53: the rule changes no replay outcome. The harness's own re-aim check is harsher than the live gate (it admits none of 15 asks with the rule off, live installed 4), so it confirms "no outcome change", not the install list above, which comes from the launch log and bag events. `sim/human_catch_gate.py` plans first Catches only and is unaffected.
