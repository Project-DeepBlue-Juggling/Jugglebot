---
id: IDEA-36
kind: idea
title: Glossary term Partner point for the plan's hand point
status: inbox
created: '2026-12-12'
updated: '2026-12-14T15:51:52Z'
owners: []
priority: low
effort: xs
hardware: none
owner: decision
radius: normative
area: docs
blocked_by: []
links:
- logbook/2026-12-12-human-exchange-throw-back.md
filed_by: claude
---

Add the glossary term **Partner point**: the point a Throw back aims at, in the schedule frame. It is the running mean of the owner's lob origins (each lob's Fit run back on its ascending branch to a release height), seeded by a parameter default.

## Why

- The plan `human-partner-juggling.md` says "hand point", which collides with the glossary's Hand (the robot's stroke axis).
- Identifiers already use `partner_point` and the logs print "Partner point" (`HUMAN-EXCHANGE-*` lines, `exchange.py`).

## How

Through the `grilling` and `domain-modeling` skills, not by hand. Put "hand point" on the term's `_Avoid_` line.

## Options (2026-12-15)

- A. Add **Partner point** as written above in a day Session, through `grilling` and `domain-modeling`, with "hand point" on its `_Avoid_` line. `GLOSSARY.md` is frozen for the Night Shift, so it cannot do it.
- B. A different name (for example "Throw-back point"), same route.
- C. Drop it: the identifiers and log lines already say Partner point, and the plan wording is fixed by hand.

Recommendation: A. The code and the logs already use the name, and "hand point" collides with the glossary's Hand.
