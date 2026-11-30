---
id: TKT-113
kind: ticket
title: 'BUG-75: most second re-aims are installed (1,365 of 1,795 solves); decline only the late ones, drop them all, or change nothing?'
status: complete
created: '2026-11-29'
updated: '2026-11-29T04:44:32Z'
owners: []
priority: medium
effort: xs
hardware: none
owner: decision
radius: local
area: skill-stack
blocked_by: []
links: []
parent: bug-catch-re-aim-refused-infeasible-on-8-4-of-throws-at-the-p2
type: question
---

Your TKT-110 answer proposed sending no second re-aim, because it is very often impossible. The November logs do not support that for most Patterns, so nothing was built. Three in four second re-aims that reach a solve are installed, and the refused ones are almost all the late ones.

## What the logs show

Every launch log of November 2026 (120 logs, about 6,500 Throws), second re-aims on the re-solve path:

| Pattern | Installed | Refused |
|---|---|---|
| Columns | 663 | 135 |
| Turned pair | 115 | 173 |
| High-low Columns | 39 | 66 |
| One-ball (`self_toss`) | 126 | 29 |
| Hop | 32 | 10 |
| One-ball oval | 52 | 2 |
| Goals logged without a Pattern name | 338 | 15 |
| All | 1,365 | 430 |

- Columns also installed 1,063 second re-aims through the BUMP.
- The time left between the splice and the landing separates them:

| Time left after the splice | Installed | Refused |
|---|---|---|
| under 0.20 s | 23 | 237 |
| 0.20 to 0.26 s | 128 | 149 |
| over 0.26 s | 1,214 | 44 |

- Missed Catches on Columns: 14 of 2,265 with one re-aim, 5 of 1,907 with two, 3 of 138 where the second was refused. Small counts and not a controlled comparison, but they give no sign that the second re-aim is worthless.

## Options

1. Decline a second re-aim before the solve when under 0.20 s is left after its splice. Removes 237 of the 430 refused solves and gives up 23 of the 1,365 installed.
2. The same at 0.26 s. Removes 386 of 430 and gives up 151 installed (11 %).
3. No second re-aim at all. Removes all 430 and gives up 1,365 installed re-solves and the 1,063 on the BUMP.
4. Change nothing.

## What each answer unblocks

1 to 3: the next night builds it on a branch with a replay of the logged asks and holds it for a Sitting, since it changes which re-aims fly. 4: the next night closes BUG-75 as accepted.

Recommendation: 1. It removes the wasted solves you objected to and keeps almost every second re-aim that works. Option 3 would also stop the re-aims that take back about 22 % of the first one's noise, which your TKT-103 answer wanted kept.

## Answer

Owner, in a day Session on 2026-11-29: "I agree with your recommendation: please modify (and test and validate) this process to decline all second re-aims before the solve when under 0.20 s is left after its splice." Option 1, built the same day: logbook/2026-11-29-second-reaim-window-fence.md.
