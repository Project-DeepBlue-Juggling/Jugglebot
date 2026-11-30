---
id: TKT-118
kind: ticket
title: 'BUG-170: Columns refused NO_ADMISSIBLE_COMMAND at 92 to 96 % of the Leg acceleration limit: MARGIN_FRAC 0.94, a 5800 limit, fly more Attempts first, or price the Mocap frame change?'
status: complete
created: '2026-12-01'
updated: '2026-11-30T21:44:45Z'
owners: []
priority: medium
effort: xs
hardware: none
owner: decision
radius: local
area: learner
blocked_by: []
links: []
parent: bug-no-admissible-command-ended-2-of-6-columns-attempts-with
type: question
---

BUG-170: two of six Columns Attempts ended NO_ADMISSIBLE_COMMAND at the 2026-11-30 Sitting, margins -0.021 and -0.061; the plain model command was refused too, at 92 to 96 % of the 5200 mm/s^2 Leg acceleration limit. The gate refused correctly; the open question is whether to move the margin or the limit.

## Options

1. MARGIN_FRAC 0.94: admits the model command in both Attempts.
2. Leg acceleration limit about 5800: peaks at 82 to 86 %, but 5230 lifted Leg 1 (BUG-78).
3. Change nothing; fly more Attempts with the new binding-quantity line.
4. Price the Mocap frame change between the launches first.

## What each answer unblocks

1 or 2: a config change for a day Session (the night cannot merge `config/`), then a Sitting. 3: a Sitting step. 4: a night replay of the two launches.

Recommendation: 3, because two refusals are thin evidence and both changes move the Leg-limit margin BUG-78 showed is real.

## Answer

Agreed. Let's wait for more evidence to come in.
