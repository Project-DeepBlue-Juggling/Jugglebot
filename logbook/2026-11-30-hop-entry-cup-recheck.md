---
title: "BUG-168: the Cup is re-read just before the first Ball Butler Feed, so a Ball that left during goal setup no longer draws an uncancellable Feed"
type: bugfix
date: 2026-11-30
status: complete
phase: "Sitting debrief follow-up"
related_plan: learner-efficacy.md
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - tests/ros/test_skill_node_columns_rotating.py
  - logbook/2026-11-30-hop-entry-cup-recheck.md
subsystem: [skills, ball-butler]
tags: [bug-168, cup, feed, accept]
---

## Summary

Sitting 2026-11-30, launch 2: two `columns_rotating` goals read the Cup SEATED at accept (THROW_FIRST, hop entry), the Ball left 0.4 to 0.9 s later, and the goal was accepted about 10 s after the read (nomination, memory load and the Learner fit run in between). Ball Butler was still asked for a Feed that cannot be cancelled once thrown, and the THROW ladder then ended each goal `REJECTED_NO_BALL`.

## Change

`SkillNode._accept_cup_decision` records the evidence it decided on (`_accept_cup_evidence`). `_start_reload` (the one place a Feed is requested; every runner reaches it after nomination, memory and Learner build) calls the new `_cup_changed_refusal()` first, for accept-path calls only (`chain_ctx is None`; a chain step is a later phase of an accepted goal). It re-reads the debounced `_cup_state()`:

- SEATED at accept, EMPTY now: `REJECTED_NO_BALL`, no bridge REST started, no `bb/reload`, no throw request. Chosen over silently switching to the two-feed entry: the operator seated the Ball and the entry changes the Attempt (landing-offset and TRAJECTORY refusals were already evaluated for the other entry), so the goal is refused and the next request decides afresh.
- EMPTY at accept, SEATED now (the opposite case): `REJECTED_BALL_IN_HAND`, same nothing-dispatched result; the goal was built to open with a catch-only reload that a seated Ball would meet.
- Now UNKNOWN: `REJECTED_BALL_UNKNOWN`, as at accept.
- Unchanged: accepted as before. Entry rule table (`_CUP_RULE`) untouched; it only picks the entry. Patterns that open with no Feed (self-toss, hop, one-ball THROW_FIRST) never reach `_start_reload`, so they keep the THROW ladder as the second line (no Ball Butler involvement to waste); this fix is scoped to the Feed.

No limit, timing, schedule or Segment changes; the THROW ladder is unchanged. Control path: the check sits before the bridge `SkillExecutor` exists, so no tick, feed-forward or emitted Segment sees it. `_prelevel` (a level-to-Idle tilt move) still runs before it, as in every existing refusal after it.

## Verification

2026-11-30, `pytest tests/ros/test_skill_node_columns_rotating.py -q`: 9 passed (3 new: injected delayed accept flips the Cup SEATED->EMPTY and EMPTY->SEATED during the Learner build, asserting the refusal code, zero `bb/reload`/throw calls and no executor; an unchanged Cup still accepts). With the check stubbed out the two refusal tests fail (2 failed, 7 passed, same date). Wider scoped run: see the commit message.
