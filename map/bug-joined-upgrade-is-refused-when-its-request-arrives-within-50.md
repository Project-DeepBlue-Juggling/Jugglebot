---
id: BUG-227
kind: bug
title: Joined upgrade is refused when its request arrives within 50 ms of the plain Catch install
status: complete
created: '2026-12-14'
updated: '2026-12-14T10:08:16Z'
owners: []
priority: high
effort: s
hardware: robot
owner: none
radius: local
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- map/feature-joined-exchange-throw-the-throw-back-is-committed-with-the.md
- logbook/2026-12-13-sitting-debrief-4.md
- logbook/2026-12-14-splice-rule-applies-only-after-a-release.md
- logbook/2026-12-14-sitting-debrief.md
parent: human-partner-juggling
filed_by: claude
---

In joined mode the plain Catch installs first and a second request upgrades it to the joined Segment. When that second request arrives within 50 ms of the plain install, the upgrade is refused and the lob gets the slow stand-still Throw back.

## Findings
- 10 of 40 upgrades fell back at the Sitting of 2026-12-13, all with the same text: splice knot 2 <= detach knots 2.
- The rule `_refuse_splice_into_a_detach_cone` refuses any Splice at Knot 2 or earlier. A plain Catch from rest follows no release, so it holds no detach cone and the rule has nothing to protect there.
- Those lobs sat about 1.8 s in the Cup against 0.6 s for an upgraded lob.
- Diagnosis is confirmed (logbook 2026-12-13-sitting-debrief-4). The offline tools charged one fixed latency of 0.125 s, so they always spliced at Knot 5 and never saw the refusal.

## Fix
Scope the rule to a record that follows a release. It is on held branch `offline/splice-rule-scope`, unflown and not on main.

## Sitting
- setup: level, armed
- why: confirm that scoping the Splice rule removes the fallbacks of joined mode.
- do: Launch on branch `offline/splice-rule-scope`, built for both ROS packages, with detection on and joined mode on. Fly one joined `human_exchange` goal of 15 Throws.
- pass: no lob falls back with `REPLAN_WINDOW` and at least 12 of 15 upgrades install.
- record: the `human_catch result:` line and the count of `HUMAN-EXCHANGE-JOINED-REFUSED` lines.
- minutes: 10
- branch: offline/splice-rule-scope

## Sitting result (2026-12-14 19:45)

- verdict: pass
- notes: (sheet 2026-12-14-robot, step 12) [derived: temp/logs/launch_2026-12-14_1.log L1066-1296 (dwell 0.70): 15 HUMAN-EXCHANGE-JOINED-PLANNED, 0 JOINED-REFUSED, 0 REPLAN_WINDOW, 15 of 15 upgrades installed (11 caught and thrown, 4 empty strokes); whole launch 60 PLANNED, 5 REFUSED (1 SPLICE_TOO_LATE at 0.40, 4 EXCHANGE_JOINED_MARGIN at 0.35), 0 with REPLAN_WINDOW.]

## Progress

- 2026-12-14: Diagnosis confirmed; fix on held branch offline/splice-rule-scope (unflown, not on main)
- 2026-12-14: Fix built 2026-12-14 on held branch offline/splice-rule-scope (tip 9e637c7f): the Knot 1..2 splice bound applies only to a plan that follows a release (I-PLAN-11 amended). Full gate 2026-12-14, flock /tmp/jugglebot-tests.lock ./run_tests.sh --full -q: RESULT PASS, 1139 s. Unflown. The rehearsal now sweeps the gap between the two installs from 0.025 to 0.125 s.
- 2026-12-14: Passed at the Sitting of 2026-12-14: 15 of 15 upgrades installed at Dwell 0.70 and no REPLAN_WINDOW refusal in 60 joined lobs (10 of 40 on 2026-12-13). The fix landed on main 2026-12-14.
