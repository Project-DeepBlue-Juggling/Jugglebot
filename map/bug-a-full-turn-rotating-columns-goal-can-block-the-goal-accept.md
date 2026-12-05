---
id: BUG-155
kind: bug
title: A full-turn rotating Columns goal can block the goal accept for minutes while it nominates
status: complete
created: '2026-11-28'
updated: '2026-11-28T23:54:12Z'
owners: []
priority: low
effort: s
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-11-29-nominate-cli-blas-cap.md
parent: pattern-progression-columns-to-centre-and-orbit
filed_by: claude
---

Found 2026-11-27 building JP-11 (IDEA-12). The goal accept nominates the whole Attempt in the goal callback. A 38-Throw rotating Columns nomination took 6 min 48 s on a loaded box (about a minute idle; one 74-Throw case took 47 min overnight, not looked into). The accept is instant only when /skills/nominate ran first with the same fields and count, which the Sitting section requires. Possible fixes: nominate a bounded prefix at the accept, or split the three flight rungs across processes.

## Progress

- 2026-11-29: Not the nomination: the command line ran an uncapped BLAS pool. One thread: 38 Throws 9.7 s, 74 Throws 14.5 s, linear. skill_node is already capped, so the goal accept never blocked for minutes. skills_gate now caps itself.
