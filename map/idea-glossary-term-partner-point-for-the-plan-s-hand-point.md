---
id: IDEA-36
kind: idea
title: Glossary term Partner point for the plan's hand point
status: inbox
created: '2026-12-12'
updated: '2026-12-12T01:58:49Z'
owners: []
priority: low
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
