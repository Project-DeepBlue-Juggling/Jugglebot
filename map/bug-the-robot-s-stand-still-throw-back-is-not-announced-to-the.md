---
id: BUG-214
kind: bug
title: The robot's stand-still Throw back is not announced to the Tracker, so its own Ball can be promoted to a human Throw
status: in_progress
created: '2026-12-12'
updated: '2026-12-12T14:54:31Z'
owners: []
priority: medium
effort: m
hardware: robot
owner: none
radius: subsystem
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-12-human-exchange-throw-back.md
- logbook/2026-12-12-sitting-debrief-2.md
- logbook/2026-12-13-sitting-debrief.md
filed_by: claude
---

The robot's stand-still Throw back (Pattern `human_exchange`) is not announced to the Tracker, so the Tracker can promote the robot's own Ball to a human Throw. The policy's `OWN_THROW` decline is the only guard.

## Findings

- `_release_physics` in `skill_node.py` returns None for a MAGAZINE Throw, so `_maybe_announce` returns early. Only a THROW and a CATCH carrying `then_throw` are announced. (The P4 design note said MAGAZINE releases were announced; that was wrong.)
- The Tracker's shape rule for a human Throw (up at least 2500 mm/s, horizontal at most 1500 mm/s) admits the robot's Throw: about 4.4 m/s up.
- In the sim the policy declined 22 of 22 own events and planned 0. On the robot it is unproven that the Tracker's first event for the Ball arrives inside the decline window.

## Wanted

- Decide whether to announce the MAGAZINE release. It would change the `magazine` Pattern too, so it needs its own gate run.
- Until then, the first flight watches for any `HUMAN-CATCH-PLANNED` line after a Throw back.

## Sitting

- setup: level, armed
- why: the robot's own Throw is now told apart from yours by where the flight began (within 75 mm of the Cup box, or below 500 mm), not by a time window. On replay it classed 14 of 14 robot Throws and 103 of 103 of your lobs right. The old time window stays on as a backstop for this flight; if it never has to act, it can be switched off, which the three-ball cascade needs.
- do:
  - Fly on `offline/joined-exchange` (the exchange goals of IDEA-16 or FEAT-82 are the flight; nothing extra to throw).
  - After those goals: `grep -n "OWN-THROW-BACKSTOP\|rule identity\|rule window" ~/Desktop/Jugglebot/temp/logs/launch_<date>_1.log | tail -40`
- pass: over at least 15 Throws back, every decline of the robot's own Ball names `rule identity`, none is caught only by `rule window`, and no `HUMAN-CATCH-PLANNED` follows on an own Ball.
- record: the lines the grep prints, and the `OWN-THROW-BACKSTOP` count on each result line (a lob of yours that the window declined).
- minutes: 5
- branch: offline/joined-exchange

## Sitting result (2026-12-13 01:53)

- verdict: inconclusive
- notes: (sheet 2026-12-13-robot, step 14) [derived: Not flown: step skipped; the identity rule is only on the branch and the exchange flew on main.]

## Progress

- 2026-12-12: Sitting 2026-12-12: the Tracker reported the robot's own Throw back as a human lob 14 times; the skill's OWN_THROW window declined all 14 (first event 1.44 to 1.50 s in, about 0.9 s margin). No Catch was planned on an own Ball. The seated Ball seen during the PRE also becomes a phantom track.
- 2026-12-12: 2026-12-12: identity rule I-HX-OWN-1 built on offline/joined-exchange: a flight that began within 75 mm of the Cup box or below 500 mm is the robot's. Replay: 14 of 14 robot Throws and 103 of 103 owner lobs classed right. The time window stays as a backstop (human_exchange_own_throw_window). Unflown.
- 2026-12-13: Flown at the Sitting of 2026-12-13, verdict unresolved: step skipped, the identity rule is only on the branch and the exchange flew on main (7 own Balls, all declined by main's window).
