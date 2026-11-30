---
id: BUG-168
kind: bug
title: A hop entry is accepted on a Cup reading taken about 10 s earlier, so an empty Cup still draws a Feed
status: complete
created: '2026-11-30'
updated: '2026-11-30T12:44:30Z'
owners: []
priority: medium
effort: s
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-11-30-sitting-debrief.md
- idea-jp-11-rotating-columns-the-pair-turns-a-few-degrees-every
- logbook/2026-11-30-hop-entry-cup-recheck.md
filed_by: claude
---

Sitting of 2026-11-30, launch 2 (~/.ros/log/2026-11-30-19-47-17-083322-jetson-3915016/launch.log, lines 16922-16950 and 17046-17077). Two columns_rotating goals chose the hop entry (Ball 1 held, thrown cross-site at the Feed) and ended REJECTED_NO_BALL at the THROW, 0/0.

The Cup read SEATED when the goal was requested (skill_node.py _start_pattern_body, the _accept_cup_decision call), the Ball left the Cup 0.4 to 0.9 s later, and the goal was accepted about 10 s after the read (nomination and the Learner fit run in between). The ladder's refusal was right (Hand sensor held 0 for 12 s before it), but Ball Butler had already been asked for a Feed that could not be cancelled.

Fix direction: read the Cup again just before the first Feed request; if a THROW_FIRST Pattern no longer reads SEATED, refuse REJECTED_NO_BALL with nothing dispatched (or fall back to the two-feed entry). Why the Ball left the Cup is not known.

## Progress

- 2026-11-30: Fixed 2026-11-30: the Cup is read again just before the first Feed request. Seated at accept and empty now ends REJECTED_NO_BALL; empty at accept and seated now ends REJECTED_BALL_IN_HAND; in both nothing is asked of Ball Butler. The pre-level tilt still runs before the check.
